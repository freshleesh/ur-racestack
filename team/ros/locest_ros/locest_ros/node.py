"""locest_node: live 2D localization, GL-5 + MicroStrain yaw rate + wheel speed on a distance field map.

Same estimator as the offline evaluation (loc_data/locest, "v3": Cauchy 3 cm, n_eff 80, scan_dt 0):
  predict at IMU rate (yaw rate about base z + /vesc/odom speed; the wheel odometry's rotation is NOT used),
  per-beam deskew, MAP Gauss-Newton scan-to-distance-field match with the prediction as prior.
Map ('map' frame, same frame as the raceline): maps/<map>/locest/curves.npz (track boundaries as closed curves,
  loc_data/curvemap, 2026-11-28): signed distance + normal field, back-face check, incidence weight (curve_est.py).
  The curves are published once (latched) on /locest/curves (visualization_msgs/MarkerArray) for RViz.
  (The cell map, source=cells, was removed 2026-12-02.)
Estimate (2026-12-02): two-stage (twostage.py) - lidar odometry on its own 3 s local map, that local map matched to the
  curve map at every scan (est.two_sub_T sets the length, live from the RViz System panel).
/locest/submap (sensor_msgs/PointCloud2, frame map, submap_hz): the local map the estimate is matched with, placed on the
  map (the scans of the last est.two_sub_L metres driven, or est.two_sub_T seconds with two_sub_L 0; one point per 5 cm).
With est.two_odo 1 (default since 2026-12-02) the wheel is not used for the pose: the LO predicts with its own speed and
  /car_state/odom twist.linear.x is the LO speed (the wheel is only used to see that the car stands still for the gyro bias).
/locest/path_current, /locest/path_previous (nav_msgs/Path, frame map, 2 Hz; previous latched): the lap being driven and
  the last full lap (laps.py: a lap ends back at the point where the car started driving).
Wheel speed corrected with the VESC motor current (/vesc/sensors/core, est.wheel_cur) when vesc_msgs is available.
Output:  /car_state/odom (nav_msgs/Odometry, frame map, child base_link from the launch files, IMU rate,
  twist = LO speed + yaw rate), TF map -> base_link. Same topic and frames as racestack's localization (slam_node), so
  either can feed the rest of a stack (2026-12-04; was /locest/odometry). ff_controller reads it by default.
Map grid (grid_topic, '' = off): maps/<map>/grid/<map>.yaml + .pgm as a latched OccupancyGrid, published here (no
  nav2 map_server needed): /locest/grid for our RViz, /map in racestack (ur-pit shows /map).
Start: hold the car still >= 1 s (gyro bias), then give the pose with RViz "2D Pose Estimate" (/initialpose),
  or let it take the first pose of another odometry topic (init_from param, '' = off).
"""
import math
import os
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from locest_ros.curve_est import CurveEstimator, CurveParams
from locest_ros.laps import Laps
try:
    from vesc_msgs.msg import VescStateStamped
except ImportError:                      # laptop without the VESC driver package: no current correction
    VescStateStamped = None


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def quat_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LocestNode(Node):
    def __init__(self):
        super().__init__('locest')
        P = lambda n, d: self.declare_parameter(n, d).value
        self.map_name = P('map', 'map_1121_1425')
        self.maps_root = os.path.expanduser(P('maps_root', '~/unicorn_ws/maps'))
        self.source = P('source', 'curve')          # only 'curve' (kept so old launch lines still work)
        self.map_frame = P('map_frame', 'map')
        self.base_frame = P('base_frame', 'base_link')                 # car frame the sensors' TFs refer to
        self.out_frame = P('child_frame', 'locest_base_link')          # published child frame
        # sensor frames: '' = take them from the messages' header.frame_id (gl5_laser in our stack, laser in racestack;
        # imu_link in both). Was hard-coded gl5_laser until 2026-12-04.
        self.laser_frame = P('laser_frame', '') or None
        self.imu_frame = P('imu_frame', '') or None
        self.publish_tf = P('publish_tf', True)
        self.init_from = P('init_from', '')          # '' = only /initialpose
        self.bias_s = P('bias_still_s', 1.0)
        if self.source != 'curve':
            self.get_logger().error(f"source '{self.source}' is gone (cell map removed 2026-12-02); using the curve map")
            self.source = 'curve'
        self.curve = True
        prm = CurveParams()
        for k, v in list(prm.__dict__.items()):                        # every estimator parameter is a ROS param
            setattr(prm, k, type(v)(P('est.' + k, v)))
        prm.init_reg = False
        self.prm = prm
        self.add_on_set_parameters_callback(self.on_params)
        self.F = self.load_map()
        self.Est = CurveEstimator
        if self.curve:
            self.curve_pub = self.create_publisher(MarkerArray, '/locest/curves', QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.curve_pub.publish(self.curve_markers())
        self.tfbuf = Buffer(); self.tfl = TransformListener(self.tfbuf, self)
        self.laser = None; self.Rz = None
        self.est = None
        self.imu_still = deque(maxlen=2000)       # (t, w) while the wheels are still, for the gyro bias
        self.odom = deque(maxlen=400)              # (t, v)
        self.i_motor = None                        # latest VESC motor current [A]
        self.scans = deque(maxlen=20)
        self.bias = None
        self.n_upd = 0; self.n_rej = 0; self.t_upd = deque(maxlen=200); self.inl = deque(maxlen=40)
        self.pub = self.create_publisher(Odometry, P('odom_topic', '/car_state/odom'), 20)
        self.publish_grid(P('grid_topic', ''))
        self.tfb = TransformBroadcaster(self)
        # the scan as locest sees it (beams outside est.min_range..est.max_range -> inf), same frame as /scan: for RViz
        out = P('scan_out_topic', '/locest/scan')
        self.scan_pub = self.create_publisher(LaserScan, out, qos_profile_sensor_data) if out else None
        # lap paths: the lap being driven and the last full lap, for RViz
        self.laps = Laps(); self.t_path = 0.0
        self.path_cur_pub = self.create_publisher(Path, P('path_current_topic', '/locest/path_current'), 1)
        self.path_prev_pub = self.create_publisher(Path, P('path_previous_topic', '/locest/path_previous'), QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # the local map (submap) on the map, for RViz
        self.sub_hz = float(P('submap_hz', 5.0)); self.t_sub = 0.0
        self.sub_pub = self.create_publisher(PointCloud2, P('submap_topic', '/locest/submap'), qos_profile_sensor_data) if self.sub_hz > 0 else None
        self.create_subscription(LaserScan, P('scan_topic', '/scan'), self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(Imu, P('imu_topic', '/microstrain/imu/data_raw'), self.imu_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, P('wheel_topic', '/vesc/odom'), self.odom_cb, qos_profile_sensor_data)
        if VescStateStamped is not None:
            self.create_subscription(VescStateStamped, P('core_topic', '/vesc/sensors/core'), self.core_cb, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initpose_cb, 5)
        if self.init_from:
            self.create_subscription(Odometry, self.init_from, self.init_from_cb, 5)
        self.create_timer(2.0, self.status)
        self.get_logger().info(f'map {self.map_name} ({self.source}), waiting for TFs, IMU bias '
                               f'(car still {self.bias_s:.1f} s) and an initial pose (2D Pose Estimate or {self.init_from or "-"})')

    def publish_grid(self, topic):
        """maps/<map>/grid/<map>.yaml (map_server format, P5 pgm) -> latched OccupancyGrid on `topic`."""
        if not topic:
            return
        y = os.path.join(self.maps_root, self.map_name, 'grid', self.map_name + '.yaml')
        if not os.path.isfile(y):
            self.get_logger().warn(f'no grid {y}: {topic} not published'); return
        import yaml
        meta = yaml.safe_load(open(y))
        raw = open(os.path.join(os.path.dirname(y), meta['image']), 'rb').read()
        tok, pos = [], 0
        while len(tok) < 4:                                    # P5 header: magic, width, height, maxval (comments skipped)
            while raw[pos:pos + 1].isspace(): pos += 1
            if raw[pos:pos + 1] == b'#':
                pos = raw.index(b'\n', pos) + 1; continue
            end = pos
            while not raw[end:end + 1].isspace(): end += 1
            tok.append(raw[pos:end]); pos = end
        if tok[0] != b'P5':
            self.get_logger().warn(f'{meta["image"]}: not a binary pgm, {topic} not published'); return
        w, h, mx = int(tok[1]), int(tok[2]), int(tok[3])
        img = np.frombuffer(raw[pos + 1:pos + 1 + w * h], np.uint8).reshape(h, w).astype(float) / mx
        occ = img if meta.get('negate', 0) else 1.0 - img
        data = np.full(occ.shape, -1, np.int8)
        data[occ > meta.get('occupied_thresh', 0.65)] = 100
        data[occ < meta.get('free_thresh', 0.196)] = 0
        g = OccupancyGrid()
        g.header.frame_id = self.map_frame; g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution = float(meta['resolution']); g.info.width = w; g.info.height = h
        o = meta.get('origin', [0.0, 0.0, 0.0])
        g.info.origin.position.x, g.info.origin.position.y = float(o[0]), float(o[1])
        g.info.origin.orientation.z, g.info.origin.orientation.w = math.sin(o[2] / 2), math.cos(o[2] / 2)
        g.data = np.flipud(data).ravel().tolist()               # pgm row 0 = top, grid row 0 = origin (bottom)
        self.grid_pub = self.create_publisher(OccupancyGrid, topic, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.grid_pub.publish(g)
        self.get_logger().info(f'grid {w}x{h} @ {g.info.resolution} m on {topic}')

    def on_params(self, params):
        # est.* live (2026-11-30): e.g. ros2 param set /locest est.max_range 3.0 -> next scan, no restart / re-init.
        # The estimator holds this same Params object, so the change applies to the running estimate.
        new = {}
        for q in params:
            if not q.name.startswith('est.'):
                continue
            k = q.name[4:]
            if not hasattr(self.prm, k):
                return SetParametersResult(successful=False, reason=f'unknown estimator parameter {k}')
            try:
                new[k] = type(getattr(self.prm, k))(q.value)
            except (TypeError, ValueError) as e:
                return SetParametersResult(successful=False, reason=f'{k}: {e}')
        for k, v in new.items():
            setattr(self.prm, k, v)
            self.get_logger().info(f'est.{k} = {v}')
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ setup
    def load_map(self):
        d = os.path.join(self.maps_root, self.map_name)
        from locest_ros.curvefield import CurveField
        f = os.path.join(d, 'locest', 'curves.npz')
        F = CurveField.load(f)
        self.get_logger().info(f'curves: {len(F.curves)} closed curves, ' +
                               ', '.join(f'{np.sum(np.hypot(*np.diff(np.vstack([c, c[:1]]), axis=0).T)):.1f} m' for c in F.curves))
        self.get_logger().info(f'map: {f}  ({F.W}x{F.H} cells, {F.res} m)')
        return F

    def curve_markers(self):
        ma = MarkerArray()
        for i, c in enumerate(self.F.curves):
            m = Marker()
            m.header.frame_id = self.map_frame; m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'locest_curves'; m.id = i; m.type = Marker.LINE_STRIP; m.action = Marker.ADD
            m.pose.orientation.w = 1.0; m.scale.x = 0.03
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.85, 0.1, 1.0
            pts = np.vstack([c[::2], c[:1]])           # 2 cm, closed
            m.points = [Point(x=float(x), y=float(y), z=0.02) for x, y in pts]
            ma.markers.append(m)
        return ma

    def tfs_ready(self):
        if self.laser is not None:
            return True
        if self.laser_frame is None or self.imu_frame is None:
            return False                                   # no scan / IMU message seen yet
        try:
            tl = self.tfbuf.lookup_transform(self.base_frame, self.laser_frame, Time())
            ti = self.tfbuf.lookup_transform(self.base_frame, self.imu_frame, Time())
        except Exception:
            return False
        t = tl.transform
        self.laser = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        self.Rz = quat_mat(ti.transform.rotation)[2]
        self.get_logger().info(f'{self.laser_frame} in {self.base_frame}: {np.round(self.laser, 3).tolist()}, IMU frame {self.imu_frame}')
        return True

    def v_at(self, t):
        if not self.odom:
            return 0.0
        a = np.array(self.odom)
        return float(np.interp(t, a[:, 0], a[:, 1]))

    def start(self, x, y, yaw, why):
        if self.bias is None:
            self.get_logger().warn(f'initial pose from {why} ignored: no gyro bias yet (keep the car still)')
            return
        if not self.tfs_ready():
            self.get_logger().warn('initial pose ignored: TF base_link -> laser / IMU frame not available yet')
            return
        self.est = self.Est(self.F, self.laser, (x, y, yaw), params=self.prm)
        self.est.b = self.bias
        self.scans.clear()
        self.laps.reset()
        self.get_logger().info(f'started from {why}: [{x:.2f} {y:.2f} {math.degrees(yaw):.1f} deg], gyro bias {math.degrees(self.bias):+.3f} deg/s')

    # ------------------------------------------------------------------ callbacks
    def initpose_cb(self, m):
        p = m.pose.pose
        self.start(p.position.x, p.position.y, yaw_of(p.orientation), '/initialpose')

    def init_from_cb(self, m):
        if self.est is None and self.bias is not None:
            p = m.pose.pose
            self.start(p.position.x, p.position.y, yaw_of(p.orientation), self.init_from)

    def core_cb(self, m):
        self.i_motor = float(m.state.current_motor)

    def odom_cb(self, m):
        self.odom.append((stamp(m.header), m.twist.twist.linear.x))

    def scan_cb(self, m):
        if self.laser_frame is None:
            self.laser_frame = m.header.frame_id
        r = np.asarray(m.ranges, np.float32)
        self.scans.append((stamp(m.header), m.time_increment, m.angle_min, m.angle_increment, r))
        if self.scan_pub is not None:
            rr = r.copy(); rr[~((rr > self.prm.min_range) & (rr < self.prm.max_range))] = np.inf
            m.ranges = rr.tolist(); m.range_min = float(self.prm.min_range); m.range_max = float(self.prm.max_range)
            if len(m.intensities) == len(rr):
                ii = np.asarray(m.intensities, np.float32); ii[~np.isfinite(rr)] = 0.0; m.intensities = ii.tolist()
            self.scan_pub.publish(m)

    def imu_cb(self, m):
        if self.imu_frame is None:
            self.imu_frame = m.header.frame_id
        if not self.tfs_ready():
            return
        t = stamp(m.header)
        a = m.angular_velocity
        w = float(self.Rz @ np.array([a.x, a.y, a.z]))
        v = self.v_at(t)
        if self.est is None:
            if abs(v) < 0.02:
                self.imu_still.append((t, w))
                if self.imu_still[-1][0] - self.imu_still[0][0] >= self.bias_s:
                    ws = [q for (tq, q) in self.imu_still if tq > t - self.bias_s]
                    self.bias = float(np.median(ws))
            else:
                self.imu_still.clear()
            return
        e = self.est
        if self.prm.two and int(self.prm.two_odo) == 1 and getattr(e, 'twost', None) is not None:
            v = e.twost.lo_speed()           # no wheel (est.two_odo 1): prediction and published speed = lidar odometry speed
        e.predict(t, w, v, self.i_motor)
        while self.scans:
            s = self.scans[0]
            t_ref = s[0] + self.prm.scan_dt + s[1] * (len(s[4]) - 1)
            if t_ref > t:
                break
            self.scans.popleft()
            c0 = time.perf_counter()
            ok = e.update(s)
            self.t_upd.append(time.perf_counter() - c0)
            if e.log:
                self.inl.append(e.log[-1][1])
            self.n_upd += 1; self.n_rej += (not ok)
            if len(e.log) > 200:
                e.log = e.log[-50:]
        self.publish(m.header.stamp, v, w - e.b)
        if self.sub_pub is not None and t - self.t_sub >= 1.0 / self.sub_hz and getattr(e, 'twost', None) is not None:
            self.t_sub = t
            self.publish_submap(m.header.stamp)

    def publish_submap(self, st):
        ts = self.est.twost
        P = getattr(ts, 'last_P', None)                        # the submap of the last map match (no extra work)
        if P is None or not len(P):
            return
        T = ts.T; c, s = math.cos(T[2]), math.sin(T[2])
        xyz = np.zeros((len(P), 3), np.float32)
        xyz[:, 0] = T[0] + c * P[:, 0] - s * P[:, 1]; xyz[:, 1] = T[1] + s * P[:, 0] + c * P[:, 1]
        msg = PointCloud2()
        msg.header.stamp = st; msg.header.frame_id = self.map_frame
        msg.height = 1; msg.width = len(xyz)
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
        msg.is_bigendian = False; msg.point_step = 12; msg.row_step = 12 * len(xyz); msg.is_dense = True
        msg.data = xyz.tobytes()
        self.sub_pub.publish(msg)

    def publish(self, st, v, w):
        x, y, yaw = self.est.X
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
        o = Odometry()
        o.header.stamp = st; o.header.frame_id = self.map_frame; o.child_frame_id = self.out_frame
        o.pose.pose.position.x = float(x); o.pose.pose.position.y = float(y)
        o.pose.pose.orientation.z = qz; o.pose.pose.orientation.w = qw
        P = self.est.P
        cov = [0.0] * 36
        cov[0], cov[1], cov[6], cov[7] = P[0, 0], P[0, 1], P[1, 0], P[1, 1]
        cov[5], cov[11], cov[30], cov[31], cov[35] = P[0, 2], P[1, 2], P[2, 0], P[2, 1], P[2, 2]
        o.pose.covariance = [float(c) for c in cov]
        o.twist.twist.linear.x = float(v); o.twist.twist.angular.z = float(w)
        self.pub.publish(o)
        t = st.sec + st.nanosec * 1e-9
        if self.laps.update(t, float(x), float(y), float(yaw), float(v)):
            self.get_logger().info(f'lap {self.laps.n}: {self.laps.lap_time:.2f} s')
            self.path_prev_pub.publish(self.path_msg(self.laps.prev, st))
        if t - self.t_path >= 0.5:
            self.t_path = t
            self.path_cur_pub.publish(self.path_msg(self.laps.cur, st))
        if self.publish_tf:
            tf = TransformStamped()
            tf.header = o.header; tf.child_frame_id = self.out_frame
            tf.transform.translation.x = float(x); tf.transform.translation.y = float(y)
            tf.transform.rotation.z = qz; tf.transform.rotation.w = qw
            self.tfb.sendTransform(tf)

    def path_msg(self, pts, st):
        m = Path(); m.header.stamp = st; m.header.frame_id = self.map_frame
        for x, y, yaw in pts:
            p = PoseStamped(); p.header = m.header
            p.pose.position.x = x; p.pose.position.y = y
            p.pose.orientation.z = math.sin(yaw / 2); p.pose.orientation.w = math.cos(yaw / 2)
            m.poses.append(p)
        return m

    def status(self):
        if self.est is None:
            self.get_logger().info(f'waiting: TFs {"ok" if self.laser else "- (" + self.base_frame + " -> " + str(self.laser_frame) + ", " + str(self.imu_frame) + ")"}, gyro bias '
                                   f'{"%+.3f deg/s" % math.degrees(self.bias) if self.bias is not None else "- (keep still)"}, initial pose -',
                                   throttle_duration_sec=10.0)
            return
        um = np.median(self.t_upd) * 1000 if self.t_upd else float('nan')
        sx, sy, sa = np.sqrt(np.diag(self.est.P))
        self.get_logger().info(f'scans {self.n_upd} rej {self.n_rej}  inlier {np.median(self.inl) if self.inl else 0:.2f}  '
                               f'update {um:.1f} ms  sigma {sx*100:.1f}/{sy*100:.1f} cm {math.degrees(sa):.2f} deg',
                               throttle_duration_sec=10.0)


def main():
    rclpy.init()
    n = LocestNode()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
