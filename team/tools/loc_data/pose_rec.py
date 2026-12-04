"""Record /kiss_loc/odometry (header stamp, x, y, yaw) to <out>.npy until SIGINT/SIGTERM."""
import math, signal, sys
import numpy as np, rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
out, rows = sys.argv[1], []
def cb(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    rows.append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z,
                 math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))])
def save(*_):
    np.save(out, np.array(rows)); print(f'saved {len(rows)} poses -> {out}', flush=True); sys.exit(0)
signal.signal(signal.SIGINT, save); signal.signal(signal.SIGTERM, save)
rclpy.init(); n = rclpy.create_node('gt_pose_rec')
n.create_subscription(Odometry, '/kiss_loc/odometry', cb, qos_profile_sensor_data)
rclpy.spin(n)
