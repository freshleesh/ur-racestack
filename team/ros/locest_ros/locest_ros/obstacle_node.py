"""obstacle_node: obstacles on the track from the GL-5 scan + the locest pose (2026-12-02, obstacles.py).

In : /scan, /car_state/odom (locest or racestack's slam_node) (each beam placed with the pose at its own time), TF base_link -> the scan's frame (gl5_laser in our stack, laser in racestack).
Out: /obstacles/markers  (visualization_msgs/MarkerArray: cylinder + id/speed text per confirmed obstacle)
     /obstacles/poses    (geometry_msgs/PoseArray: confirmed obstacle centres, frame map)
     /obstacles/points   (sensor_msgs/PointCloud2: this scan's candidate points inside the race area)
     /obstacles/tracks   (std_msgs/Float32MultiArray, for planners: one row per confirmed obstacle,
                          [id, x, y, vx, vy, radius, hits, missed], frame map, layout.dim = [rows, 8])
Live parameters (ros2 param set /obstacles ... or the RViz System panel sliders): margin [m], confirm [scans],
min_pts, gap [m], gate [m], miss_max [scans], max_range [m].
"""
import math
import os
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from tf2_ros import Buffer, TransformListener
from std_msgs.msg import Float32MultiArray, MultiArrayDimension
from visualization_msgs.msg import Marker, MarkerArray

from locest_ros.curvefield import CurveField
from locest_ros.obstacles import Detector

LIVE = {'margin': float, 'confirm': int, 'min_pts': int, 'gap': float, 'gate': float, 'miss_max': int, 'max_range': float}


class ObstacleNode(Node):
    def __init__(self):
        super().__init__('obstacles')
        P = lambda n, d: self.declare_parameter(n, d).value
        root = os.path.expanduser(P('maps_root', '~/unicorn_ws/maps')); name = P('map', 'map_1127_1959')
        self.map_frame = P('map_frame', 'map'); self.base_frame = P('base_frame', 'base_link')
        self.min_range = P('min_range', 0.3)
        F = CurveField.load(os.path.join(root, name, 'locest', 'curves.npz'))
        self.det = Detector(F)
        for k, typ in LIVE.items():
            setattr(self.det, k, typ(P(k, getattr(self.det, k))))
        self.add_on_set_parameters_callback(self.on_params)
        self.tfbuf = Buffer(); self.tfl = TransformListener(self.tfbuf, self); self.laser = None
        self.od = deque(maxlen=400)                       # (t, x, y, yaw unwrapped)
        self.pub_m = self.create_publisher(MarkerArray, '/obstacles/markers', 5)
        self.pub_p = self.create_publisher(PoseArray, '/obstacles/poses', 5)
        self.pub_c = self.create_publisher(PointCloud2, '/obstacles/points', qos_profile_sensor_data)
        self.pub_t = self.create_publisher(Float32MultiArray, '/obstacles/tracks', 5)
        self.create_subscription(Odometry, P('odom_topic', '/car_state/odom'), self.odom_cb, qos_profile_sensor_data)
        self.create_subscription(LaserScan, P('scan_topic', '/scan'), self.scan_cb, qos_profile_sensor_data)
        self.n_prev = 0
        self.get_logger().info(f'map {name}, margin {self.det.margin} m, confirm {self.det.confirm} scans')

    def on_params(self, params):
        new = {}
        for q in params:
            if q.name in LIVE:
                try:
                    new[q.name] = LIVE[q.name](q.value)
                except (TypeError, ValueError) as e:
                    return SetParametersResult(successful=False, reason=f'{q.name}: {e}')
        for k, v in new.items():
            setattr(self.det, k, v); self.get_logger().info(f'{k} = {v}')
        return SetParametersResult(successful=True)

    def odom_cb(self, m):
        q = m.pose.pose.orientation; yaw = 2 * math.atan2(q.z, q.w)
        if self.od:
            yaw = self.od[-1][3] + (yaw - self.od[-1][3] + math.pi) % (2 * math.pi) - math.pi
        self.od.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.pose.pose.position.x, m.pose.pose.position.y, yaw))

    def laser_tf(self, frame):
        if self.laser is None:
            try:
                t = self.tfbuf.lookup_transform(self.base_frame, frame, Time()).transform
                q = t.rotation
                self.laser = (t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            except Exception:
                return None
        return self.laser

    def scan_cb(self, m):
        L = self.laser_tf(m.header.frame_id)
        if L is None or len(self.od) < 2:
            return
        O = np.array(self.od)
        rr = np.asarray(m.ranges, np.float32); n = len(rr); idx = np.arange(n)
        t0 = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec; tb = t0 + m.time_increment * idx
        if tb[-1] - O[-1, 0] > 0.3:                       # no recent pose
            return
        ok = np.isfinite(rr) & (rr > self.min_range); k = idx[ok]; r = rr[ok]
        x = np.interp(tb[ok], O[:, 0], O[:, 1]); y = np.interp(tb[ok], O[:, 0], O[:, 2]); a = np.interp(tb[ok], O[:, 0], O[:, 3])
        ang = m.angle_min + m.angle_increment * k + L[2]
        bx = L[0] + r * np.cos(ang); by = L[1] + r * np.sin(ang)
        wx = x + np.cos(a) * bx - np.sin(a) * by; wy = y + np.sin(a) * bx + np.cos(a) * by
        cand, tracks = self.det.update(tb[-1], wx, wy, r)
        self.publish(m.header.stamp, wx[cand], wy[cand], tracks)

    def publish(self, st, cx, cy, tracks):
        pc = PointCloud2(); pc.header.stamp = st; pc.header.frame_id = self.map_frame
        xyz = np.zeros((len(cx), 3), np.float32); xyz[:, 0] = cx; xyz[:, 1] = cy
        pc.height = 1; pc.width = len(xyz); pc.is_bigendian = False; pc.point_step = 12; pc.row_step = 12 * len(xyz); pc.is_dense = True
        pc.fields = [PointField(name=k, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, k in enumerate('xyz')]
        pc.data = xyz.tobytes(); self.pub_c.publish(pc)
        pa = PoseArray(); pa.header = pc.header; ma = MarkerArray()
        clear = Marker(); clear.header = pc.header; clear.action = Marker.DELETEALL; ma.markers.append(clear)
        for tr in tracks:
            p = Pose(); p.position.x = tr['x']; p.position.y = tr['y']; p.orientation.w = 1.0; pa.poses.append(p)
            c = Marker(); c.header = pc.header; c.ns = 'obstacle'; c.id = tr['id']; c.type = Marker.CYLINDER; c.action = Marker.ADD
            c.pose = p; c.scale.x = c.scale.y = max(0.1, 2 * tr['r']); c.scale.z = 0.15
            c.color.r, c.color.g, c.color.b, c.color.a = 1.0, 0.2, 0.2, 0.8; ma.markers.append(c)
            tx = Marker(); tx.header = pc.header; tx.ns = 'obstacle_text'; tx.id = tr['id']; tx.type = Marker.TEXT_VIEW_FACING
            tx.pose.position.x = tr['x']; tx.pose.position.y = tr['y']; tx.pose.position.z = 0.3; tx.pose.orientation.w = 1.0
            tx.scale.z = 0.15; tx.color.r = tx.color.g = tx.color.b = tx.color.a = 1.0
            tx.text = '%d  %.1f m/s' % (tr['id'], math.hypot(tr['vx'], tr['vy'])); ma.markers.append(tx)
        self.pub_p.publish(pa); self.pub_m.publish(ma)
        ta = Float32MultiArray()
        ta.layout.dim = [MultiArrayDimension(label='obstacle', size=len(tracks), stride=8 * len(tracks)),
                         MultiArrayDimension(label='id x y vx vy radius hits missed', size=8, stride=8)]
        ta.data = [float(v) for tr in tracks for v in (tr['id'], tr['x'], tr['y'], tr['vx'], tr['vy'], tr['r'], tr['hits'], tr['miss'])]
        self.pub_t.publish(ta)


def main():
    rclpy.init()
    n = ObstacleNode()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
