#!/usr/bin/env python3
"""Runs a launch file over real ROS, engages autodrive, and records what happened.

Measures laps, states, collisions, topic rates, and CPU and memory per process, from outside the
stack, so the same script can observe either implementation. Run inside docker/run.sh.
"""
import argparse
import collections
import json
import math
import os
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ackermann_msgs.msg import AckermannDriveStamped
try:  # Rust stack
    from ur_msgs.msg import BehaviorStrategy, ObstacleArray
except ImportError:  # original stack (baseline image)
    from f110_msgs.msg import BehaviorStrategy, ObstacleArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import Float32, String
from std_msgs.msg import String as StdString

HZ = os.sysconf("SC_CLK_TCK")
PAGE = os.sysconf("SC_PAGE_SIZE")


def proc_table(root):
    """pid -> (name, cpu seconds, rss MB) for root's descendants."""
    children = collections.defaultdict(list)
    info = {}
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            raw = open(f"/proc/{d}/stat").read()
            cmd = open(f"/proc/{d}/cmdline").read().split("\0")
        except OSError:
            continue
        rest = raw[raw.rindex(")") + 2:].split()
        ppid, ut, st, rss = int(rest[1]), int(rest[11]), int(rest[12]), int(rest[21])
        name = next((a for a in cmd if "__node:=" in a), None)
        name = name.split(":=")[1] if name else os.path.basename(cmd[0] if cmd[0] else "?")
        children[ppid].append(int(d))
        info[int(d)] = (name, (ut + st) / HZ, rss * PAGE / 1e6)
    out, stack = {}, [root]
    while stack:
        p = stack.pop()
        for c in children[p]:
            stack.append(c)
            if c in info:
                out[c] = info[c]
    return out


def opp_command(odom, wps, scale, lookahead=1.0, wheelbase=0.33):
    """Pure pursuit along the raceline at scale x raceline speed, for either stack."""
    p = odom.pose.pose
    x, y = p.position.x, p.position.y
    yaw = math.atan2(2 * (p.orientation.w * p.orientation.z + p.orientation.x * p.orientation.y),
                     1 - 2 * (p.orientation.y ** 2 + p.orientation.z ** 2))
    n = len(wps)
    i0 = min(range(n), key=lambda i: (wps[i]["x_m"] - x) ** 2 + (wps[i]["y_m"] - y) ** 2)
    j = i0
    for k in range(n):
        j = (i0 + k) % n
        if math.hypot(wps[j]["x_m"] - x, wps[j]["y_m"] - y) >= lookahead:
            break
    dx, dy = wps[j]["x_m"] - x, wps[j]["y_m"] - y
    lx = math.cos(-yaw) * dx - math.sin(-yaw) * dy
    ly = math.sin(-yaw) * dx + math.cos(-yaw) * dy
    l2 = lx * lx + ly * ly
    cmd = AckermannDriveStamped()
    if l2 > 1e-6 and lx > 0:
        cmd.drive.steering_angle = max(-0.4, min(0.4, math.atan(wheelbase * 2 * ly / l2)))
    cmd.drive.speed = wps[i0]["vx_mps"] * scale
    return cmd


def cmd_gap_stats(gaps):
    if not gaps:
        return None
    g = sorted(x * 1e3 for x in gaps)
    return {"p50": round(g[len(g) // 2], 2), "p99": round(g[int(len(g) * 0.99)], 2), "max": round(g[-1], 2)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--launch", default="unicorn_nodes race_sim.launch.xml")
    ap.add_argument("--args", nargs="*", default=[])
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--startup", type=float, default=8.0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--log", default="/tmp/launch.log")
    ap.add_argument("--spawn-s", type=float, default=None, help="Spawn the opponent at this raceline s [m]")
    ap.add_argument("--opp-mode", default=None, help="Set /sim/opp_mode after spawning")
    ap.add_argument("--opp-speed-delta", type=float, default=None, help="Publish on /sim/opp_speed_delta")
    ap.add_argument("--opp-scale", type=float, default=None,
                    help="Drive the opponent at this fraction of raceline speed with a pure-pursuit helper here")
    ap.add_argument("--opp-drive-topic", default="/opp_drive")
    ap.add_argument("--opp-odom-topic", default="/opp_racecar/odom")
    ap.add_argument("--map", default="f", help="Used for spawning; launch takes map:= separately")
    a = ap.parse_args()

    log = open(a.log, "w")
    launch = subprocess.Popen(["ros2", "launch", *a.launch.split(), *a.args], stdout=log, stderr=subprocess.STDOUT,
                              start_new_session=True)
    rclpy.init()
    n = Node("scenario_recorder")
    rec = collections.defaultdict(int)
    state_time = collections.Counter()
    transitions = []
    last = {"state": None, "t": None}
    odom = []
    frenet = []
    speeds = []
    events = []
    opp_seen = [0]
    gaps = []
    last_cmd = [None]
    first_behavior = [None]
    track_len = [None]

    def on_state(m):
        rec["behavior"] += 1
        if first_behavior[0] is None:
            first_behavior[0] = time.monotonic() - t_start
        now = time.monotonic()
        if last["state"] is not None:
            state_time[last["state"]] += now - last["t"]
        if m.state != last["state"]:
            transitions.append([round(now - t_start, 2), m.state])
        last.update(state=m.state, t=now)

    def on_odom(m):
        rec["odom"] += 1
        odom.append((time.monotonic() - t_start, m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x))

    def on_frenet(m):
        rec["frenet"] += 1
        frenet.append((time.monotonic() - t_start, m.pose.pose.position.x, m.pose.pose.position.y))

    def on_cmd(m):
        rec["cmd"] += 1
        speeds.append(m.drive.speed)
        now = time.monotonic()
        if last_cmd[0] is not None:
            gaps.append(now - last_cmd[0])
        last_cmd[0] = now

    def on_auto(m):
        rec["auto_cmd"] += 1

    def on_scan(m):
        rec["scan"] += 1

    def on_obs(m):
        rec["obstacles"] += 1
        opp_seen[0] += 1 if m.obstacles else 0

    def on_event(m):
        events.append([round(time.monotonic() - t_start, 2), m.data[:200]])

    t_start = time.monotonic()
    n.create_subscription(BehaviorStrategy, "/behavior_strategy", on_state, 10)
    n.create_subscription(Odometry, "/car_state/odom", on_odom, 10)
    n.create_subscription(Odometry, "/car_state/odom_frenet", on_frenet, 10)
    n.create_subscription(AckermannDriveStamped, "/vesc/ackermann_cmd", on_cmd, 10)
    n.create_subscription(AckermannDriveStamped, "/vesc/high_level/ackermann_cmd", on_auto, 10)
    n.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
    n.create_subscription(ObstacleArray, "/tracking/obstacles", on_obs, 10)
    n.create_subscription(String, "/pitwall/events", on_event, 50)
    joy_pub = n.create_publisher(Joy, "/joy", 10)
    goal_pub = n.create_publisher(PoseStamped, "/goal_pose", 10)
    opp_pose = [None]
    opp_drive_pub = n.create_publisher(AckermannDriveStamped, a.opp_drive_topic, 10)
    n.create_subscription(Odometry, a.opp_odom_topic, lambda m: opp_pose.__setitem__(0, m), 10)
    wp_all = json.load(open("/work/unicorn-racing-stack/stack_master/maps/f/global_waypoints.json"))["global_traj_wpnts_iqp"]["wpnts"]
    mode_pub = n.create_publisher(StdString, "/sim/opp_mode", 10)
    delta_pub = n.create_publisher(Float32, "/sim/opp_speed_delta", 10)

    while time.monotonic() - t_start < a.startup:
        rclpy.spin_once(n, timeout_sec=0.05)
    ready = dict(rec)
    if a.spawn_s is not None:
        wp = json.load(open("/work/unicorn-racing-stack/stack_master/maps/f/global_waypoints.json"))
        w = min(wp["global_traj_wpnts_iqp"]["wpnts"], key=lambda w: abs(w["s_m"] - a.spawn_s))
        g = PoseStamped()
        g.header.frame_id = "map"
        g.pose.position.x, g.pose.position.y = w["x_m"], w["y_m"]
        g.pose.orientation.z, g.pose.orientation.w = math.sin(w["psi_rad"] / 2), math.cos(w["psi_rad"] / 2)
        for _ in range(5):
            goal_pub.publish(g)
            rclpy.spin_once(n, timeout_sec=0.1)
        if a.opp_mode:
            for _ in range(5):
                mode_pub.publish(StdString(data=a.opp_mode))
                rclpy.spin_once(n, timeout_sec=0.1)
        if a.opp_speed_delta is not None:
            # Cumulative on the receiving side, so it must be delivered exactly once.
            deadline = time.monotonic() + 5.0
            while delta_pub.get_subscription_count() == 0 and time.monotonic() < deadline:
                rclpy.spin_once(n, timeout_sec=0.05)
            delta_pub.publish(Float32(data=a.opp_speed_delta))
            rclpy.spin_once(n, timeout_sec=0.1)
    joy = Joy()
    joy.axes = [0.0] * 8
    joy.buttons = [0, 0, 0, 0, 0, 1, 0, 0]
    joy_pub.publish(joy)
    engage_t = time.monotonic() - t_start

    cpu0 = proc_table(launch.pid)
    t0 = time.monotonic()
    rec.clear()
    mark = {}
    next_opp = 0.0
    while time.monotonic() - t0 < a.duration:
        rclpy.spin_once(n, timeout_sec=0.005 if a.opp_scale else 0.05)
        if a.opp_scale and opp_pose[0] is not None and time.monotonic() >= next_opp:
            next_opp = time.monotonic() + 0.02
            opp_drive_pub.publish(opp_command(opp_pose[0], wp_all, a.opp_scale))
        # A late joystick subscriber misses the first press; keep pressing until the car moves.
        if not any(v > 0.1 for *_, v in odom[-5:]) and time.monotonic() - t0 < 10:
            joy_pub.publish(joy)
    wall = time.monotonic() - t0
    cpu1 = proc_table(launch.pid)

    os.killpg(launch.pid, signal.SIGINT)
    try:
        launch.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(launch.pid, signal.SIGKILL)

    per = collections.defaultdict(lambda: {"cpu_s": 0.0, "rss_mb": 0.0, "procs": 0})
    for pid, (name, cpu, rss) in cpu1.items():
        base = cpu0.get(pid, (name, 0.0, 0.0))[1]
        per[name]["cpu_s"] += cpu - base
        per[name]["rss_mb"] += rss
        per[name]["procs"] += 1
    per = {k: {"cpu_pct": round(100 * v["cpu_s"] / wall, 2), "rss_mb": round(v["rss_mb"], 1), "procs": v["procs"]}
           for k, v in sorted(per.items(), key=lambda kv: -kv[1]["cpu_s"])}

    moving = [o for o in odom if o[0] >= engage_t]
    dist = sum(math.hypot(b[1] - a_[1], b[2] - a_[2]) for a_, b in zip(moving, moving[1:]))
    # Lap count from s wrapping downwards by more than half the raceline.
    laps, last_wrap, lap_times = 0, None, []
    s_max = max((f[1] for f in frenet), default=1.0)
    for f0, f1 in zip(frenet, frenet[1:]):
        if f0[1] - f1[1] > s_max / 2:
            laps += 1
            if last_wrap is not None:
                lap_times.append(round(f1[0] - last_wrap, 3))
            last_wrap = f1[0]
    d_after = [abs(f[2]) for f in frenet if f[0] >= engage_t]
    settled = [o for o in moving if o[0] >= engage_t + 6.0]
    stopped_s = sum(b[0] - a_[0] for a_, b in zip(settled, settled[1:]) if b[3] < 0.1)
    result = {
        "launch": a.launch, "args": a.args, "duration_s": round(wall, 2),
        "seconds_to_first_behavior_msg": round(first_behavior[0], 2) if first_behavior[0] else None,
        "cmd_gap_ms": cmd_gap_stats(gaps),
        "msgs_before_engage": ready,
        "rates_hz": {k: round(v / wall, 2) for k, v in rec.items()},
        "started_moving": any(o[3] > 0.1 for o in moving),
        "distance_m": round(dist, 2), "top_speed": round(max((o[3] for o in moving), default=0.0), 3),
        "s_wraps": laps, "lap_times_s": lap_times, "stopped_s": round(stopped_s, 2),
        "mean_abs_d": round(sum(d_after) / max(len(d_after), 1), 4), "max_abs_d": round(max(d_after, default=0.0), 4),
        "state_time_s": {k: round(v, 2) for k, v in state_time.items()}, "transitions": transitions, "transition_count": len(transitions),
        "tracking_msgs_with_obstacles": opp_seen[0], "events": events, "event_count": len(events),
        "total_cpu_pct": round(sum(v["cpu_pct"] for v in per.values()), 1),
        "total_rss_mb": round(sum(v["rss_mb"] for v in per.values()), 1), "per_process": per,
    }
    with open(a.out, "w") as f:
        json.dump(result, f, indent=1)
    print(json.dumps({k: v for k, v in result.items() if k not in ("per_process", "transitions", "events")}, indent=1))


main()
