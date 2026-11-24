#!/usr/bin/env python3
"""slam_toolbox harness helper (runs in unicorn-slam-baseline:jazzy):
 - republishes /odom (from the bag) as TF odom->base_link (slam_toolbox needs the odom frame);
 - at every /scan, records map->base_link = (latest map->odom from slam_toolbox) * (odom->base_link
   at the scan stamp) to CSV (time shifted back by the bag offset)."""
import bisect, math, sys
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


class H(Node):
    def __init__(self, out, offset, scan_dt):
        super().__init__('ur_slam_st_helper', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.f = open(out, 'w'); self.f.write('t,x,y,theta\n'); self.off = offset; self.scan_dt = scan_dt
        self.ot, self.op = [], []
        self.map_odom = None
        self.tfpub = self.create_publisher(TFMessage, '/tf', 100)
        self.create_subscription(Odometry, '/odom', self.on_odom, 200)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 200)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_odom(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.pose.pose
        self.ot.append(t); self.op.append((p.position.x, p.position.y, yaw(p.orientation)))
        tf = TransformStamped(); tf.header = m.header; tf.header.frame_id = 'odom'; tf.child_frame_id = 'base_link'
        tf.transform.translation.x = p.position.x; tf.transform.translation.y = p.position.y; tf.transform.rotation = p.orientation
        self.tfpub.publish(TFMessage(transforms=[tf]))

    def on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                q = t.transform.rotation
                self.map_odom = (t.transform.translation.x, t.transform.translation.y, yaw(q))

    def on_scan(self, m):
        if self.map_odom is None or not self.ot:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 + self.scan_dt
        i = min(max(bisect.bisect_left(self.ot, t), 0), len(self.ot) - 1)
        p = compose(self.map_odom, self.op[i])
        self.f.write('%.6f,%.6f,%.6f,%.6f\n' % (t - self.off, p[0], p[1], p[2])); self.f.flush()


def main():
    rclpy.init(); n = H(sys.argv[1], float(sys.argv[2]), float(sys.argv[3]))
    try:
        rclpy.spin(n)
    except Exception:
        pass


if __name__ == '__main__':
    main()
