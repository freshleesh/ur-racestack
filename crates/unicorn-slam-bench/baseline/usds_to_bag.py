#!/usr/bin/env python3
"""Converts a unicorn-slam .usds dataset (written by our own generator) to a rosbag2 (sqlite3).

Topics: /scan (sensor_msgs/LaserScan, frame 'laser'), /imu (sensor_msgs/Imu, frame 'base_link',
linear acceleration includes +9.81 z), /odom (nav_msgs/Odometry odom->base_link),
/tf_static (base_link->laser). Times are shifted by TIME_OFFSET so they are valid ROS stamps.
Runs inside unicorn-slam-baseline:jazzy.
"""
import json, math, os, struct, sys
import rosbag2_py
from rclpy.serialization import serialize_message
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped

TIME_OFFSET = 1_700_000_000.0  # replaced by 0.0 for logs that already carry Unix stamps


def stamp(t):
    return Time(nanoseconds=int(round((t + TIME_OFFSET) * 1e9))).to_msg()


def ns(t):
    return int(round((t + TIME_OFFSET) * 1e9))


def yaw_quat(q, yaw):
    q.z = math.sin(yaw / 2); q.w = math.cos(yaw / 2); q.x = 0.0; q.y = 0.0


def read_usds(path):
    with open(path, 'rb') as f:
        b = f.read()
    assert b[:8] == b'USDS0001', 'bad magic'
    p = 8
    (ml,) = struct.unpack_from('<I', b, p); p += 4
    meta = json.loads(b[p:p + ml]); p += ml
    (n,) = struct.unpack_from('<Q', b, p); p += 8
    scans = []
    for _ in range(n):
        t, amin, ainc, tinc, nb = struct.unpack_from('<dfffI', b, p); p += 24
        r = struct.unpack_from('<%df' % nb, b, p); p += 4 * nb
        scans.append((t, amin, ainc, tinc, r))
    (n,) = struct.unpack_from('<Q', b, p); p += 8
    imu = [struct.unpack_from('<4d', b, p + 32 * i) for i in range(n)]; p += 32 * n
    (n,) = struct.unpack_from('<Q', b, p); p += 8
    odom = [struct.unpack_from('<6d', b, p + 48 * i) for i in range(n)]; p += 48 * n
    return meta, scans, imu, odom


def main(src, out, storage='sqlite3'):
    global TIME_OFFSET
    meta, scans, imu, odom = read_usds(src)
    if scans and scans[0][0] > 1e8:
        TIME_OFFSET = 0.0
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=out, storage_id=storage), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for i, (name, typ) in enumerate([('/scan', 'sensor_msgs/msg/LaserScan'), ('/imu', 'sensor_msgs/msg/Imu'),
                                     ('/odom', 'nav_msgs/msg/Odometry'), ('/tf_static', 'tf2_msgs/msg/TFMessage')]):
        w.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=typ, serialization_format='cdr'))
    lx, ly, lth = meta['laser_to_base']
    t0 = min(x[0] for x in imu) if imu else scans[0][0]
    tf = TransformStamped()
    tf.header.stamp = stamp(t0); tf.header.frame_id = 'base_link'; tf.child_frame_id = 'laser'
    tf.transform.translation.x = lx; tf.transform.translation.y = ly
    yaw_quat(tf.transform.rotation, lth)
    w.write('/tf_static', serialize_message(TFMessage(transforms=[tf])), ns(t0))
    msgs = []
    for (t, amin, ainc, tinc, r) in scans:
        m = LaserScan()
        # ROS LaserScan stamp = time of the FIRST beam.
        m.header.stamp = stamp(t - tinc * (len(r) - 1)); m.header.frame_id = 'laser'
        m.angle_min = amin; m.angle_increment = ainc; m.angle_max = amin + ainc * (len(r) - 1)
        m.time_increment = tinc; m.scan_time = 1.0 / meta['scan_hz']
        m.range_min = 0.0; m.range_max = float(meta['range_max'])
        m.ranges = [float(x) for x in r]
        msgs.append((t, '/scan', m))
    for (t, gz, ax, ay) in imu:
        m = Imu(); m.header.stamp = stamp(t); m.header.frame_id = 'base_link'
        m.orientation_covariance[0] = -1.0
        m.angular_velocity.z = gz
        if os.environ.get('UR_SLAM_IMU_GRAVITY_ONLY') == '1':  # diagnostic (RESULTS §2.1)
            ax = ay = 0.0
        m.linear_acceleration.x = ax; m.linear_acceleration.y = ay; m.linear_acceleration.z = 9.81
        msgs.append((t, '/imu', m))
    for (t, x, y, th, v, wz) in odom:
        m = Odometry(); m.header.stamp = stamp(t); m.header.frame_id = 'odom'; m.child_frame_id = 'base_link'
        m.pose.pose.position.x = x; m.pose.pose.position.y = y; yaw_quat(m.pose.pose.orientation, th)
        m.twist.twist.linear.x = v; m.twist.twist.angular.z = wz
        msgs.append((t, '/odom', m))
    # Receive time = message stamp, except scans arrive at their last beam.
    msgs.sort(key=lambda x: x[0])
    for t, topic, m in msgs:
        w.write(topic, serialize_message(m), ns(t))
    del w
    print(json.dumps({'bag': out, 'scans': len(scans), 'imu': len(imu), 'odom': len(odom), 'time_offset': TIME_OFFSET}))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else 'sqlite3')
