#!/usr/bin/env python3
"""Passive latency probe for the driving path (docs/LATENCY.md section 3, step 1).

Records, for every message on the path, the time it reached this probe (monotonic clock) and its header
stamp, without changing any node. Then it reports, for each node, how old its newest input was when it
published (the "added wait" of a timer-driven node is 0 to one period; an event-driven node shows only
its processing time), and the rates.

    record:  python3 ros/latency_probe.py record --seconds 120 --out /tmp/lat.csv
    report:  python3 ros/latency_probe.py report /tmp/lat.csv

Subscriptions are raw (no deserialization) and best effort (matches reliable and best-effort publishers),
so the probe's own delay is the same small amount for every topic. The header stamp is read straight from
the CDR bytes (every topic here starts with std_msgs/Header).
"""
import argparse
import bisect
import csv
import statistics
import struct
import sys
import time

TOPICS = {
    "/scan": "sensor_msgs/msg/LaserScan",
    "/vesc/odom": "nav_msgs/msg/Odometry",
    "/car_state/odom": "nav_msgs/msg/Odometry",
    "/slam/odom": "nav_msgs/msg/Odometry",
    "/car_state/odom_frenet": "nav_msgs/msg/Odometry",
    "/tracking/obstacles": "ur_msgs/msg/ObstacleArray",
    "/behavior_strategy": "ur_msgs/msg/BehaviorStrategy",
    "/vesc/high_level/ackermann_cmd": "ackermann_msgs/msg/AckermannDriveStamped",
    "/vesc/ackermann_cmd": "ackermann_msgs/msg/AckermannDriveStamped",
}

# (input, output, node between them)
HOPS = [
    ("/scan", "/slam/odom", "slam_node"),
    ("/vesc/odom", "/slam/odom", "slam_node (wheel odom -> extrapolated pose)"),
    ("/car_state/odom", "/car_state/odom_frenet", "frenet_odom_republisher"),
    ("/scan", "/tracking/obstacles", "detect + tracking"),
    ("/tracking/obstacles", "/behavior_strategy", "state_machine"),
    ("/car_state/odom", "/vesc/high_level/ackermann_cmd", "controller_manager"),
    ("/behavior_strategy", "/vesc/high_level/ackermann_cmd", "controller_manager"),
    ("/vesc/high_level/ackermann_cmd", "/vesc/ackermann_cmd", "drive_gate"),
]


def stamp_ns(raw: bytes):
    # 4-byte CDR encapsulation header, then Header.stamp {int32 sec, uint32 nanosec}.
    if len(raw) < 12:
        return None
    sec, nsec = struct.unpack_from("<iI", raw, 4) if raw[1] == 1 else struct.unpack_from(">iI", raw, 4)
    return sec * 1_000_000_000 + nsec


def record(args):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from rosidl_runtime_py.utilities import get_message

    rclpy.init()
    node = rclpy.create_node("latency_probe")
    qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
    rows = []
    subs = []
    for topic, typ in TOPICS.items():
        def cb(raw, topic=topic):
            rows.append((topic, time.monotonic_ns(), stamp_ns(raw)))
        subs.append(node.create_subscription(get_message(typ), topic, cb, qos, raw=True))
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    with open(args.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["topic", "recv_ns", "stamp_ns"])
        w.writerows(rows)
    print(f"{len(rows)} messages -> {args.out}")


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(round(p / 100 * (len(xs) - 1))))]


def summary(xs_ms):
    if not xs_ms:
        return "n=0"
    return (f"n={len(xs_ms):5d}  mean {statistics.fmean(xs_ms):6.2f}  p50 {pct(xs_ms, 50):6.2f}  "
            f"p95 {pct(xs_ms, 95):6.2f}  max {max(xs_ms):6.2f} ms")


def report(args):
    recv = {t: [] for t in TOPICS}
    stamps = {t: [] for t in TOPICS}
    with open(args.csv) as f:
        for r in csv.DictReader(f):
            recv[r["topic"]].append(int(r["recv_ns"]))
            stamps[r["topic"]].append(int(r["stamp_ns"]) if r["stamp_ns"] not in ("", "None") else None)
    t0 = min(v[0] for v in recv.values() if v)
    t1 = max(v[-1] for v in recv.values() if v)
    lo = t0 + int(args.skip * 1e9)  # skip the start (nodes still connecting)

    print("## Rates (probe receive times)\n")
    for t, v in recv.items():
        v = [x for x in v if x >= lo]
        if len(v) > 2:
            gaps = [(b - a) / 1e6 for a, b in zip(v, v[1:])]
            print(f"{t:34s} {len(v) / ((v[-1] - v[0]) / 1e9):6.1f} Hz   gap p50 {pct(gaps, 50):6.2f}  max {max(gaps):7.2f} ms")
        else:
            print(f"{t:34s} no messages")

    print("\n## Age of the newest input when the node published (output receive - newest input receive)\n")
    for a, b, who in HOPS:
        ins, outs = recv[a], [x for x in recv[b] if x >= lo]
        ages = []
        for o in outs:
            k = bisect.bisect_right(ins, o)
            if k:
                ages.append((o - ins[k - 1]) / 1e6)
        print(f"{who:44s} {a} -> {b}\n    {summary(ages)}")

    print("\n## First output after each input (next output receive - input receive; the wait for new information)\n")
    for a, b, who in HOPS:
        outs, ins = recv[b], [x for x in recv[a] if x >= lo]
        waits = []
        for i in ins:
            k = bisect.bisect_right(outs, i)
            if k < len(outs):
                waits.append((outs[k] - i) / 1e6)
        print(f"{who:44s} {a} -> {b}\n    {summary(waits)}")

    print("\n## Same header stamp in and out (output receive - input receive; the node's whole delay)\n")
    for a, b in [("/scan", "/slam/odom"), ("/scan", "/tracking/obstacles")]:
        by_stamp = {s: r for s, r in zip(stamps[a], recv[a]) if s}
        d = [(r - by_stamp[s]) / 1e6 for s, r in zip(stamps[b], recv[b]) if s in by_stamp and r >= lo]
        print(f"{a} -> {b}: {summary(d)}")

    print("\n## Pose age at the wheel command (chained: gate output <- controller output <- pose)\n")
    hl, odom = recv["/vesc/high_level/ackermann_cmd"], recv["/car_state/odom"]
    ages = []
    for o in [x for x in recv["/vesc/ackermann_cmd"] if x >= lo]:
        k = bisect.bisect_right(hl, o)
        if not k:
            continue
        j = bisect.bisect_right(odom, hl[k - 1])
        if j:
            ages.append((o - odom[j - 1]) / 1e6)
    print(f"/car_state/odom -> /vesc/ackermann_cmd: {summary(ages)}")
    print(f"\nrecorded {(t1 - t0) / 1e9:.1f} s, skipped the first {args.skip} s")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    r = sp.add_parser("record")
    r.add_argument("--seconds", type=float, default=120.0)
    r.add_argument("--out", default="/tmp/latency_probe.csv")
    p = sp.add_parser("report")
    p.add_argument("csv")
    p.add_argument("--skip", type=float, default=10.0)
    args = ap.parse_args()
    record(args) if args.cmd == "record" else report(args)


if __name__ == "__main__":
    sys.exit(main())
