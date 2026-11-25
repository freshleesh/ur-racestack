#!/usr/bin/env python3
"""Bench tests for a car on a stand (wheels off the ground). Run inside the car container:

    python3 cars/unicorn3/bench_test.py step      # speed steps 0.5 -> 1.0 -> 0 m/s: delay and rise time
    python3 cars/unicorn3/bench_test.py timeout   # 0.5 m/s, then commands stop with no zero: does the VESC stop by itself?
    python3 cars/unicorn3/bench_test.py gate      # drive gate running, no deadman: a high-level 0.5 m/s must not reach the wheels

`step` and `timeout` publish on /vesc/ackermann_cmd directly: stop the drive gate first. They always end with zeros.
Measured speed: /vesc/sensors/core (erpm, converted with the car's speed_to_erpm_gain) and /vesc/odom.
"""
import sys
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from vesc_msgs.msg import VescStateStamped

GAIN = 4614.0  # speed_to_erpm_gain (stack_master CAR vehicle_config); printed values are m/s
MAX_SPEED = 1.0  # bench limit, m/s


class Bench(Node):
    def __init__(self):
        super().__init__("bench_test")
        self.pub = self.create_publisher(AckermannDriveStamped, "/vesc/ackermann_cmd", 10)
        self.hl = self.create_publisher(AckermannDriveStamped, "/vesc/high_level/ackermann_cmd", 10)
        self.core = []  # (t, m/s)
        self.odom = []
        self.out = []  # (t, speed) on /vesc/ackermann_cmd from anyone (the gate in the gate test)
        self.create_subscription(VescStateStamped, "/vesc/sensors/core", self.on_core, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/vesc/odom", lambda m: self.odom.append((time.monotonic(), m.twist.twist.linear.x)), 10)
        self.create_subscription(AckermannDriveStamped, "/vesc/ackermann_cmd", lambda m: self.out.append((time.monotonic(), m.drive.speed)), 10)

    def on_core(self, m):
        self.core.append((time.monotonic(), m.state.speed / GAIN))

    def wait(self, s):
        end = time.monotonic() + s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def send(self, speed, seconds, pub=None, hz=50.0):
        assert abs(speed) <= MAX_SPEED
        pub = pub or self.pub
        m = AckermannDriveStamped()
        m.header.frame_id = "base_link"
        m.drive.speed = float(speed)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            pub.publish(m)
            self.wait(1.0 / hz)

    def stop(self):
        self.send(0.0, 0.5)

    def speed_at(self, t0, t1):
        return [v for t, v in self.core if t0 <= t <= t1]


def first(samples, t0, pred):
    for t, v in samples:
        if t >= t0 and pred(v):
            return t - t0
    return None


def fmt(x, unit="s"):
    return "—" if x is None else f"{x * 1000:.0f} ms" if unit == "s" else f"{x:.2f}"


def step(b):
    b.stop()
    res = []
    for target, hold in [(0.5, 2.0), (1.0, 2.0), (0.0, 1.5)]:
        prev = b.core[-1][1] if b.core else 0.0
        t0 = time.monotonic()
        b.send(target, hold)
        d = target - prev
        delay = first(b.core, t0, lambda v: abs(v - prev) > 0.05 * max(abs(d), 0.1) + 0.02)
        r10 = first(b.core, t0, lambda v: (v - prev) / d >= 0.1) if d else None
        r90 = first(b.core, t0, lambda v: (v - prev) / d >= 0.9) if d else None
        tail = b.speed_at(t0 + hold - 0.5, t0 + hold)
        steady = sum(tail) / len(tail) if tail else None
        res.append((target, delay, None if r10 is None or r90 is None else r90 - r10, steady,
                    max((abs(v - target) for v in tail), default=None)))
    b.stop()
    print("step  target  first move  rise 10-90%  steady (last 0.5 s)  max dev")
    for target, delay, rise, steady, dev in res:
        print(f"      {target:4.1f}    {fmt(delay):>9}  {fmt(rise):>10}  {fmt(steady, ''):>8} m/s  {fmt(dev, ''):>8}")
    under = min((v for t, v in b.core[-200:]), default=0.0)
    print(f"      reverse dip after the stop: {under:.2f} m/s")


def timeout(b):
    b.stop()
    b.send(0.5, 1.5)
    t_last = time.monotonic()  # no more commands from here, and no zero
    stopped = None
    while time.monotonic() - t_last < 3.0:
        b.wait(0.02)
        if b.core and b.core[-1][0] > t_last and abs(b.core[-1][1]) < 0.05:
            stopped = b.core[-1][0] - t_last
            break
    b.stop()
    if stopped is None:
        print("timeout  the wheel was still turning 3 s after the last command: the VESC has no command timeout (stopped with zeros)")
    else:
        print(f"timeout  last command -> wheel below 0.05 m/s: {stopped * 1000:.0f} ms (VESC timeout + spin-down)")


def gate(b):
    b.wait(1.0)
    t0 = time.monotonic()
    b.send(0.5, 2.0, pub=b.hl, hz=40.0)
    b.wait(0.5)
    out = [v for t, v in b.out if t >= t0]
    wheel = b.speed_at(t0, time.monotonic())
    print(f"gate  high-level 0.5 m/s for 2 s, no deadman: gate output {len(out)} msgs, max |speed| {max(map(abs, out), default=0):.2f} m/s; "
          f"wheel max |v| {max(map(abs, wheel), default=0):.2f} m/s  ->  {'PASS (blocked)' if out and max(map(abs, out)) < 1e-6 and max(map(abs, wheel), default=0) < 0.05 else 'CHECK'}")


def main():
    tests = sys.argv[1:] or ["step"]
    rclpy.init()
    b = Bench()
    b.wait(1.0)
    if not b.core:
        print("no /vesc/sensors/core: is the VESC module running (battery in)?")
        return 1
    try:
        for t in tests:
            {"step": step, "timeout": timeout, "gate": gate}[t](b)
    finally:
        if any(t != "gate" for t in tests):
            b.stop()
        b.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
