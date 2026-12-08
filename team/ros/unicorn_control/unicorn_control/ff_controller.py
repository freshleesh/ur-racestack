"""ff path-tracking controller node: raceline + localization -> /drive.

    ros2 launch unicorn_control ff_controller.launch.py map:=<map> [speed_scale:=0.3]

Inputs : /car_state/odom (pose in map: locest or racestack's slam_node, pose_topic), /vesc/odom (wheel speed),
         /microstrain/imu/data (yaw rate, rotated into base_link via TF), raceline maps/<map>/raceline/raceline.csv
Output : /drive (-> cmd_gate -> VESC)
Debug  : /ff/raceline (Path, latched), /ff/target (PointStamped: preview point),
         /ff/debug (Float64MultiArray: e, e_psi, kappa_ff, kappa_cmd, delta, v_cmd, g, s, v, yaw_rate, on raceline 1/0)

Safety (car stops: speed 0, steering held; cmd_gate also zeroes after its own timeout):
  - pose older than pose_timeout          -> stop until fresh poses return
  - off_line_stop (default false, live): |e| > max_lateral_error or |e_psi| > max_heading_error -> stop. With auto_resume (default) it drives
    again once the car is back on the line (|e| < resume_lateral_error, |e_psi| < resume_heading_error)
    and has stood still there for resume_hold seconds (e.g. carried back by hand). auto_resume false =
    latched until `ros2 param set /ff_controller resume true` or a profile restart.
  - param `enabled` false                  -> stop (live: ros2 param set /ff_controller enabled false)
Speed ramps up from 0 with `accel` at every (re)start.
"""
import json
import math
import os

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray, String
from tf2_ros import Buffer

from unicorn_control.ff_core import FFController, GainLearner, Raceline


def _quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _quat_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def static_tf_buffer(node):
    """tf2 Buffer fed from /tf_static only. A TransformListener also decodes the dynamic /tf, which cost this
    Python node 10-20 % CPU for nothing: only static frames (sensor mounts) are looked up here."""
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from tf2_msgs.msg import TFMessage
    buf = Buffer()

    def cb(msg):
        for t in msg.transforms:
            buf.set_transform_static(t, 'static_tf_buffer')
    qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node._static_tf_sub = node.create_subscription(TFMessage, '/tf_static', cb, qos)
    return buf


class FFNode(Node):
    LIVE = ('ilc', 'g_right', 'slip_per_ay', 'slip_ff', 'slip_right', 'slip_offset', 'speed_scale', 'v_max', 'tau', 'ff_preview', 'zeta', 'l_min', 'enabled', 'resume', 'learn_g',
            'auto_resume', 'off_line_stop')

    def __init__(self):
        super().__init__('ff_controller')
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        ws = os.environ.get('UNICORN_WS', os.path.expanduser('~/unicorn_ws'))
        self.map = P('map', '')
        csv_path = P('raceline', '') or os.path.join(ws, 'maps', self.map, 'raceline', 'raceline.csv')
        self.rate = P('rate', 50.0)
        self.pose_timeout = P('pose_timeout', 0.2)
        self.max_e = P('max_lateral_error', 0.6)
        self.max_epsi = P('max_heading_error', 1.0)
        self.auto_resume = P('auto_resume', True)
        self.off_line_stop = P('off_line_stop', False)   # stop when off the raceline (disabled 2026-11-23)
        self.resume_e = P('resume_lateral_error', 0.15)
        self.resume_epsi = P('resume_heading_error', 0.35)
        self.resume_hold = P('resume_hold', 1.0)
        self.resume_since = None
        self.base, self.imu_frame = P('base_frame', 'base_link'), P('imu_frame', 'imu_link')
        line = Raceline(csv_path)
        self.global_line = line
        # local plan to follow instead of the raceline (2026-12-04): /behavior_strategy local_wpnts (racestack's
        # planners, UNICORN's A* planner); '' = raceline only. Falls back to the raceline when no plan is fresh.
        self.path_topic = P('path_topic', '')
        self.path_timeout = P('path_timeout', 0.3)
        self.path = None                 # (t_recv, Raceline) of the last local plan
        self.ghint = None                # raceline index near the car (laps, resume)
        self.ctrl = FFController(
            line, L=P('wheelbase', 0.33), tau=P('tau', 0.08), zeta=P('zeta', 0.9), l_min=P('l_min', 1.0),
            g=P('g0', 1.0), steer_max_left=P('steer_max_left', 0.31), steer_max_right=P('steer_max_right', 0.31),
            steer_rate=P('steer_rate', 8.0), speed_scale=P('speed_scale', 0.3), v_max=P('v_max', 2.0),
            v_min_cmd=P('v_min_cmd', 0.5), accel=P('accel', 1.5), decel=P('decel', 3.0),
            speed_preview=P('speed_preview', 0.25), ff_preview=P('ff_preview', 0.2),
            g_table_v=list(P('g_table_v', [0.0])), g_table_g=list(P('g_table_g', [0.0])),
            slip_per_ay=P('slip_per_ay', 0.0), g_right=P('g_right', 1.0), slip_ff=P('slip_ff', 0.0),
            slip_right=(lambda v: None if v < 0 else v)(P('slip_right', -1.0)), slip_offset=P('slip_offset', 0.0))   # slip_right < 0: as slip_per_ay
        self.learner = GainLearner(g0=self.ctrl.g, tau=P('learn_delay', self.ctrl.tau), L=self.ctrl.L,
                                   g_min=P('g_min', 0.6), g_max=P('g_max', 1.8))
        if self.ctrl.g_tv is not None:
            self.learner.norm = self.ctrl.g_table      # learn the multiplier on top of the speed table
        self.learner.right = self.ctrl.g_right
        self.learn_g = P('learn_g', True)
        # freeze g learning near the grip limit: there the yaw rate falls short because the tires saturate,
        # not because the steering gain changed (rec_1121_2002: g 1.15 -> 0.78 above |a_y| 4.5, learned 0.90
        # then the hairpin needed more steering than the limit)
        self.learn_ay_max = P('learn_ay_max', 3.5)
        # ILC (2026-12-08): the ilc node (ros/src/bin/ilc.rs) learns a curvature correction per raceline position from
        # the laps; it is added to the feed-forward while ff follows the raceline (not a local plan). Live: ilc false.
        self.use_ilc = P('ilc', True)
        self.ilc_table = None
        self.enabled = P('enabled', True)
        self.declare_parameter('resume', False)
        self.add_on_set_parameters_callback(self.on_params)

        self.pose = None          # (t_recv, x, y, yaw)
        self.v = 0.0
        self.yaw_rate = 0.0
        self.R_base_imu = None
        self.latched = None
        self.lap_s, self.lap_t0, self.laps = None, None, 0
        self.buf = static_tf_buffer(self)
        self.create_subscription(Odometry, P('pose_topic', '/car_state/odom'), self.pose_cb,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/vesc/odom', self.wheel_cb, 10)
        self.create_subscription(Imu, P('imu_topic', '/microstrain/imu/data'), self.imu_cb, qos_profile_sensor_data)   # racestack: /imu/data
        # /drive -> our cmd_gate; racestack: /vesc/high_level/ackermann_cmd -> its drive gate (same slot as its L1 controller)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, P('drive_topic', '/drive'), 10)
        self.dbg_pub = self.create_publisher(Float64MultiArray, '/ff/debug', 10)
        self.tgt_pub = self.create_publisher(PointStamped, '/ff/target', 10)
        self.state_pub = self.create_publisher(String, '/ff/state', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        path_pub = self.create_publisher(Path, '/ff/raceline', latched)
        path_pub.publish(self._path_msg(line))
        self.t_last = None
        if self.path_topic:
            try:
                from ur_msgs.msg import BehaviorStrategy
                self.create_subscription(BehaviorStrategy, self.path_topic, self.path_cb, 5)
                self.get_logger().info(f'following the local plan on {self.path_topic} (raceline when none for {self.path_timeout} s)')
            except ImportError:
                self.get_logger().error(f'path_topic {self.path_topic}: ur_msgs not available, following the raceline')
        self.create_subscription(Float64MultiArray, '/ilc/kappa', self.ilc_cb, latched)
        self.create_timer(1.0 / self.rate, self.tick)
        self.create_timer(1.0, self.publish_state)
        self.get_logger().info(
            f'raceline {csv_path}: {line.n} pts, {line.length:.1f} m | speed_scale {self.ctrl.speed_scale}, '
            f'v_max {self.ctrl.v_max}, tau {self.ctrl.tau}, ff_preview {self.ctrl.ff_preview}, g0 {self.ctrl.g}, learn_g {self.learn_g}'
            + (f' | g table v {self.ctrl.g_tv.tolist()} -> {self.ctrl.g_tg.tolist()}, learn_delay {self.learner.tau}'
               if self.ctrl.g_tv is not None else ' | no g table'))

    # ------------------------------------------------------------------ params
    def on_params(self, params):
        for p in params:
            if p.name == 'g_right':
                self.ctrl.g_right = float(p.value); self.learner.right = float(p.value)
            elif p.name == 'slip_per_ay':
                self.ctrl.slip_per_ay = float(p.value)
            elif p.name == 'ilc':
                self.use_ilc = bool(p.value)
            elif p.name == 'slip_ff':
                self.ctrl.slip_ff = float(p.value)
            elif p.name == 'slip_right':
                self.ctrl.slip_right = None if float(p.value) < 0 else float(p.value)
            elif p.name == 'slip_offset':
                self.ctrl.slip_offset = float(p.value)
            elif p.name == 'speed_scale':
                if not 0.0 <= p.value <= 1.0:
                    return SetParametersResult(successful=False, reason='speed_scale in [0, 1]')
                self.ctrl.speed_scale = float(p.value)
            elif p.name == 'v_max':
                self.ctrl.v_max = float(p.value)
            elif p.name == 'tau':
                self.ctrl.tau = float(p.value)
            elif p.name == 'ff_preview':
                self.ctrl.ff_preview = float(p.value)
            elif p.name == 'zeta':
                self.ctrl.zeta = float(p.value)
            elif p.name == 'l_min':
                self.ctrl.l_min = float(p.value)
            elif p.name == 'auto_resume':
                self.auto_resume = bool(p.value)
            elif p.name == 'off_line_stop':
                self.off_line_stop = bool(p.value)
            elif p.name == 'learn_g':
                self.learn_g = bool(p.value)
            elif p.name == 'enabled':
                self.enabled = bool(p.value)
                if not self.enabled:
                    self.ctrl.v_cmd = 0.0
            elif p.name == 'resume' and p.value:
                self.get_logger().warn(f'resume after latched stop ({self.latched})')
                self.latched = None
                self.ctrl.reset()
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ inputs
    def pose_cb(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (self.get_clock().now().nanoseconds * 1e-9, p.x, p.y, _quat_yaw(q))

    def wheel_cb(self, m):
        self.v = m.twist.twist.linear.x

    def imu_cb(self, m):
        if self.R_base_imu is None:
            try:
                self.R_base_imu = _quat_mat(self.buf.lookup_transform(self.base, self.imu_frame, Time())
                                            .transform.rotation)
            except Exception:
                return
        w = m.angular_velocity
        self.yaw_rate = float(self.R_base_imu[2] @ [w.x, w.y, w.z])

    def path_cb(self, m):
        w = m.local_wpnts
        if len(w) < 3:
            return
        line = Raceline.from_points([p.x_m for p in w], [p.y_m for p in w], [p.kappa_radpm for p in w],
                                    [p.vx_mps for p in w])
        self.path = (self.get_clock().now().nanoseconds * 1e-9, line)

    # ------------------------------------------------------------------ loop
    def stop(self, steer=None):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.speed = 0.0
        msg.drive.steering_angle = float(self.ctrl.delta if steer is None else steer)
        self.ctrl.v_cmd = 0.0
        self.drive_pub.publish(msg)

    def ilc_cb(self, m):
        d = list(m.data)
        if len(d) > 9 and d[0] > 0:
            self.ilc_table = (float(d[0]), np.asarray(d[1:], float))

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 1.0 / self.rate if self.t_last is None else min(max(now - self.t_last, 1e-3), 0.1)
        self.t_last = now
        if self.pose is None or now - self.pose[0] > self.pose_timeout:
            self.get_logger().warn('no fresh pose -> stop', throttle_duration_sec=2.0)
            return self.stop()
        _, x, y, yaw = self.pose
        if self.latched:
            self._try_resume(x, y, yaw, now)
            if self.latched:
                return self.stop()
        if not self.enabled:
            return self.stop()
        line = self.path[1] if self.path is not None and now - self.path[0] < self.path_timeout else self.global_line
        if line is not self.ctrl.line:
            self.ctrl.line, self.ctrl.hint = line, None      # another line: its indices differ
        if self.use_ilc and self.ilc_table is not None and line is self.global_line:
            self.ctrl.ilc_ds, self.ctrl.ilc_k = self.ilc_table
        else:
            self.ctrl.ilc_k = None
        out = self.ctrl.step(x, y, yaw, self.v, dt)
        if self.off_line_stop and (abs(out['e']) > self.max_e or abs(out['e_psi']) > self.max_epsi):
            self.latched = f"e {out['e']:.2f} m, e_psi {math.degrees(out['e_psi']):.0f} deg at s {out['s']:.1f}"
            self.get_logger().error(f'off the raceline ({self.latched}) -> stop'
                                    + (', resumes when back on the line' if self.auto_resume else ' (latched)'))
            return self.stop()
        self.learner.push_cmd(now, out['delta'])
        if self.learn_g:
            near_limit = abs(self.v * self.yaw_rate) > self.learn_ay_max
            self.ctrl.g = self.learner.update(now, self.v, self.yaw_rate, dt,
                                              frozen=out['saturated'] or near_limit)
        if line is self.global_line:
            self.ghint, s_glob = out['i'], out['s']
        else:
            self.ghint, _, s_glob, _, _ = self.global_line.project(x, y, self.ghint)
        self._lap(s_glob, now)

        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base
        msg.drive.speed = float(out['v_cmd'])
        msg.drive.steering_angle = float(out['delta'])
        self.drive_pub.publish(msg)

        d = Float64MultiArray()
        d.data = [out['e'], out['e_psi'], out['kappa_ff'], out['kappa_cmd'], out['delta'], out['v_cmd'],
                  out['g_eff'], out['s'], self.v, self.yaw_rate, 1.0 if line is self.global_line else 0.0]
        self.dbg_pub.publish(d)
        line = self.ctrl.line
        sp = out['s'] + max(self.v, 0.0) * (self.ctrl.ff_preview or self.ctrl.tau)
        t = PointStamped()
        t.header.stamp, t.header.frame_id = msg.header.stamp, 'map'
        t.point.x, t.point.y = line.at(sp, line.x), line.at(sp, line.y)
        self.tgt_pub.publish(t)

    def _try_resume(self, x, y, yaw, now):
        if not self.auto_resume:
            return
        _, _, s, e, psi = self.global_line.project(x, y, None)      # global search: the car may be anywhere
        ok = (abs(e) < self.resume_e and abs(math.atan2(math.sin(yaw - psi), math.cos(yaw - psi))) < self.resume_epsi
              and abs(self.v) < 0.2)
        if not ok:
            self.resume_since = None
            return
        if self.resume_since is None:
            self.resume_since = now
        elif now - self.resume_since >= self.resume_hold:
            self.get_logger().warn(f'back on the line (e {e:.2f} m at s {s:.1f}) -> resume (was: {self.latched})')
            self.latched, self.resume_since = None, None
            self.ctrl.reset()
            self.lap_s, self.lap_t0 = None, None

    def _lap(self, s, now):
        if self.lap_s is not None and s < self.lap_s - self.global_line.length / 2:
            if self.lap_t0 is not None:
                self.laps += 1
                self.get_logger().info(f'lap {self.laps}: {now - self.lap_t0:.2f} s, g {self.ctrl.g:.3f}')
            self.lap_t0 = now
        self.lap_s = s

    def publish_state(self):
        st = {'latched': self.latched, 'enabled': self.enabled, 'laps': self.laps, 'g': round(self.ctrl.g, 3),
              'speed_scale': self.ctrl.speed_scale, 'pose_ok': self.pose is not None}
        self.state_pub.publish(String(data=json.dumps(st)))

    @staticmethod
    def _path_msg(line):
        p = Path()
        p.header.frame_id = 'map'
        for x, y, yaw in zip(line.x, line.y, line.psi):
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            p.poses.append(ps)
        return p


def main():
    rclpy.init()
    n = FFNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            n.stop(0.0)
        except Exception:
            pass
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
