#!/usr/bin/env python3
"""Smoke test of the drive_gate node over real DDS. Run through docker/run.sh."""
import subprocess
import sys
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from sensor_msgs.msg import Joy


def main():
    gate = subprocess.Popen(["/work/unicorn-rs/ros/target/release/drive_gate"] + sys.argv[1:])
    rclpy.init()
    n = Node("smoke")
    outs = []
    n.create_subscription(AckermannDriveStamped, "/vesc/ackermann_cmd", lambda m: outs.append(m.drive.speed), 10)
    auto_pub = n.create_publisher(AckermannDriveStamped, "/vesc/high_level/ackermann_cmd", 10)
    joy_pub = n.create_publisher(Joy, "/joy", 10)

    def run(seconds, buttons, speed, send_joy=True, send_auto=True):
        """Publishes for a while, returns speeds received in the last half of that time."""
        t0 = time.time()
        del outs[:]
        mark = None
        while time.time() - t0 < seconds:
            if send_auto:
                c = AckermannDriveStamped()
                c.header.stamp = n.get_clock().now().to_msg()
                c.drive.speed = speed
                auto_pub.publish(c)
            if send_joy:
                j = Joy()
                j.axes = [0.0] * 4
                j.buttons = buttons
                joy_pub.publish(j)
            rclpy.spin_once(n, timeout_sec=0.01)
            if mark is None and time.time() - t0 > seconds / 2:
                mark = len(outs)
        return outs[mark:]

    time.sleep(1.0)
    results = {}
    results["no button"] = run(1.5, [0] * 6, 3.0)
    results["hold auto"] = run(1.5, [0, 0, 0, 0, 0, 1], 3.0)
    results["release"] = run(1.5, [0] * 6, 3.0)
    results["hold, 50 m/s"] = run(1.5, [0, 0, 0, 0, 0, 1], 50.0)
    results["radio lost"] = run(2.0, [0, 0, 0, 0, 0, 1], 3.0, send_joy=False)
    gate.terminate()
    ok = True
    expect = {"no button": 0.0, "hold auto": 3.0, "release": 0.0, "hold, 50 m/s": 10.0, "radio lost": 0.0}
    for name, speeds in results.items():
        good = bool(speeds) and all(abs(v - expect[name]) < 1e-3 for v in speeds)
        ok &= good
        print(f"{name:14s} expect {expect[name]:5.1f}  got n={len(speeds)} min={min(speeds, default=None)} max={max(speeds, default=None)} {'OK' if good else 'FAIL'}")
    sys.exit(0 if ok else 1)


main()
