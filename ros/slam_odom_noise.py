#!/usr/bin/env python3
"""Realistic wheel odometry for live sim runs: the gym's /vesc/odom carries the TRUE pose, so
this integrates its body twist with a per-run speed scale error, speed noise and a yaw-rate
bias + noise (the simgen `real` profile) and publishes /slam/wheel_odom. A teleport of the
truth (sim reset) is passed through as a jump of the integrated pose only when re-seeded."""
import math, random, sys
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class Noise(Node):
    def __init__(self, seed):
        super().__init__('ur_slam_odom_noise')
        r = random.Random(seed); self.r = r
        self.scale = 1.0 + r.uniform(-0.03, 0.03); self.bias = r.uniform(-0.01, 0.01)
        import os
        if os.environ.get('UR_SLAM_ODOM_SCALE'):  # A/B: same random stream, scale overridden
            self.scale = float(os.environ['UR_SLAM_ODOM_SCALE'])
        self.x = self.y = self.th = 0.0; self.t = None
        self.pub = self.create_publisher(Odometry, '/slam/wheel_odom', 50)
        self.create_subscription(Odometry, '/vesc/odom', self.cb, 50)
        self.get_logger().info('odom noise: scale %.4f yaw bias %.4f rad/s' % (self.scale, self.bias))

    def cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        v = m.twist.twist.linear.x * self.scale + self.r.gauss(0, 0.05)
        w = m.twist.twist.angular.z + self.bias + self.r.gauss(0, 0.02)
        if self.t is not None and 0 < t - self.t < 0.5:
            dt = t - self.t
            self.x += v * math.cos(self.th) * dt; self.y += v * math.sin(self.th) * dt; self.th += w * dt
        self.t = t
        o = Odometry(); o.header.stamp = m.header.stamp; o.header.frame_id = 'odom'; o.child_frame_id = 'base_link'
        o.pose.pose.position.x = self.x; o.pose.pose.position.y = self.y
        o.pose.pose.orientation.z = math.sin(self.th / 2); o.pose.pose.orientation.w = math.cos(self.th / 2)
        o.twist.twist.linear.x = v; o.twist.twist.angular.z = w
        self.pub.publish(o)


def main():
    rclpy.init(); rclpy.spin(Noise(int(sys.argv[1]) if len(sys.argv) > 1 else 1))


if __name__ == '__main__':
    main()
