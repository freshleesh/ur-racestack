#!/usr/bin/env python3
"""Records /tracked_pose (geometry_msgs/PoseStamped) to CSV: stamp (shifted back by the bag
time offset), x, y, yaw, and the wall-clock lag between the message stamp's sim time and
reception (sim clock). Runs inside unicorn-slam-baseline:jazzy."""
import math, sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Clock


class Rec(Node):
    def __init__(self, out, offset):
        super().__init__('ur_slam_recorder', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.f = open(out, 'w'); self.f.write('t,x,y,theta,lag_s\n'); self.offset = offset
        self.create_subscription(PoseStamped, '/tracked_pose', self.cb, 100)

    def cb(self, m):
        q = m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        self.f.write('%.6f,%.6f,%.6f,%.6f,%.6f\n' % (t - self.offset, m.pose.position.x, m.pose.position.y, yaw, now - t))
        self.f.flush()


def main():
    rclpy.init()
    n = Rec(sys.argv[1], float(sys.argv[2]))
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
