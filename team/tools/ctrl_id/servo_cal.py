#!/usr/bin/env python3
"""Servo gain / offset calibration drive (2026-12-07): the car follows the raceline slowly and, where the track has
room, holds the steering at a fixed command for a short arc. Afterwards servo_cal_fit.py turns the holds of the bag
(servo command vs yaw rate / speed, both from the car's own topics) into steering_angle_to_servo_gain / offset.

Why arcs and not circles: the track is too narrow for full circles. At ~0.9 m/s the tyres hardly slip, so during a
hold the yaw rate over the speed is the kinematic curvature of the steering actually reached: tan(delta) = L * r / v.

Safety (all inside this node; the drive gate and the arbiter stay in front of it):
  * constant low speed (v_cal, default 0.9 m/s), ramped; stop when the pose is older than 0.3 s
  * a hold starts only where the next 4 m of the line are wide (>= 0.30 m to the walls) and gentle (|kappa| < 0.6),
    the car is on the line (|e| < 0.12 m, |heading error| < 9 deg) and the predicted arc
    (steering effectiveness anywhere between k_lo and k_hi of the command, hold + reaction time) keeps the car body
    >= margin from the walls of the locest curve map; otherwise it waits for a better place
  * during a hold the body is checked every tick: < margin_abort from a wall -> the hold ends at once
  * |e| > 0.6 m -> stop (latched); all holds done or t_max reached -> stop
Between holds the UNICORN ff tracker (ff_core) brings the car back to the line.

ROS:  python3 servo_cal.py --ros-args -p map_dir:=<cars/nuc14/maps/<map>> [-p v_cal:=0.9] [-p holds:="0.08,..."]
Out:  /vesc/high_level/ackermann_cmd (like ff_controller), /servo_cal/state (String JSON), log lines "HOLD ..."
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TEAM = os.path.normpath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(TEAM, 'ros', 'unicorn_control'))
sys.path.insert(0, os.path.join(TEAM, 'ros', 'locest_ros'))
from unicorn_control.ff_core import FFController, Raceline, wrap  # noqa: E402
from locest_ros.curvefield import CurveField  # noqa: E402

# the car's body around base_link (rear axle): 0.5 x 0.3 m, centre 0.15 m ahead (as in the planner / sim)
BODY = np.array([(u, v) for u in (0.40, 0.15, -0.10) for v in (0.15, -0.15)])


class CalDriver:
    def __init__(self, map_dir, v_cal=0.9, holds=None, reps=2, hold_s=0.8, gap_s=1.5, margin=0.25, margin_abort=0.12,
                 k_lo=0.35, k_hi=1.05, t_max=300.0, L=0.33):
        self.line = Raceline(os.path.join(map_dir, 'raceline', 'raceline.csv'))
        A = np.genfromtxt(os.path.join(map_dir, 'raceline', 'raceline.csv'), delimiter=',', names=True)
        self.room = np.minimum(A['d_left'], A['d_right'])                  # [m] raceline to the (dilated) walls
        self.F = CurveField.load(os.path.join(map_dir, 'locest', 'curves.npz'))
        self.L, self.v_cal, self.hold_s, self.gap_s = L, v_cal, hold_s, gap_s
        self.margin, self.margin_abort, self.k_lo, self.k_hi, self.t_max = margin, margin_abort, k_lo, k_hi, t_max
        holds = holds or [0.08, -0.08, 0.16, -0.16, 0.24, -0.24, 0.32, -0.32, 0.38, -0.38]
        self.todo = [h for _ in range(reps) for h in holds]                 # commanded wheel angles [rad], in order
        # slow tracker: constant speed v_cal; the steering is about half as effective as the table says (12-07)
        self.ff = FFController(self.line, L=L, tau=0.12, zeta=0.9, l_min=0.8, g=0.75, steer_max_left=0.38,
                               steer_max_right=0.38, steer_rate=6.0, speed_scale=1.0, v_max=v_cal, v_min_cmd=v_cal,
                               accel=1.0, decel=2.0, ff_preview=0.1)
        self.t0 = None; self.hold = None; self.t_last_hold = -1e9; self.fault = None; self.done = False; self.log = []

    def clearance(self, x, y, yaw):
        """smallest signed distance of the body points to the walls (+ = on the track side)"""
        c, s = math.cos(yaw), math.sin(yaw)
        px = x + c * BODY[:, 0] - s * BODY[:, 1]; py = y + s * BODY[:, 0] + c * BODY[:, 1]
        return float(np.min(self.F.query(px, py)[0]))

    def hold_len(self, delta):
        return self.hold_s if abs(delta) <= 0.16 else 0.6 * self.hold_s    # big commands: shorter arcs (still > 0.3 s steady)

    def arc_ok(self, x, y, yaw, v, delta):
        T = self.hold_len(delta) + 0.3                                      # hold + reaction / ramp back
        for k in (self.k_lo, 0.7, self.k_hi):
            kap = math.tan(k * delta) / self.L
            for tt in np.arange(0.1, T + 1e-9, 0.1):
                d = v * tt
                if abs(kap) < 1e-6:
                    xx, yy, th = x + d * math.cos(yaw), y + d * math.sin(yaw), yaw
                else:
                    th = yaw + kap * d
                    xx = x + (math.sin(th) - math.sin(yaw)) / kap; yy = y - (math.cos(th) - math.cos(yaw)) / kap
                if self.clearance(xx, yy, th) < self.margin:
                    return False
        return True

    def easy_ahead(self, s, length=4.0):
        """the next metres of the line are wide and gentle: room to recover from a hold"""
        ss = (s + np.arange(-0.5, length, 0.1)) % self.line.length
        i = np.searchsorted(self.line.s, ss).clip(0, self.line.n - 1)
        return bool(self.room[i].min() >= 0.30 and np.abs(self.line.kappa[i]).max() < 0.6)

    def step(self, t, x, y, yaw, v, dt):
        """-> (steering angle [rad], speed [m/s], state dict)"""
        if self.t0 is None:
            self.t0 = t
        out = self.ff.step(x, y, yaw, v, dt)
        st = {'t': round(t - self.t0, 2), 'e': round(out['e'], 3), 'left': len(self.todo), 'hold': None}
        if self.fault or self.done:
            self.ff.v_cmd = 0.0
            return self.ff.delta, 0.0, {**st, 'stop': self.fault or 'done'}
        if abs(out['e']) > 0.6:
            self.fault = f"off the line e {out['e']:.2f} m"
            return self.ff.delta, 0.0, {**st, 'stop': self.fault}
        if t - self.t0 > self.t_max or not self.todo:
            self.done = True
            return self.ff.delta, 0.0, {**st, 'stop': 'done'}
        clr = self.clearance(x, y, yaw)
        if self.hold is not None:
            t_h, d_h = self.hold
            if t - t_h >= self.hold_len(d_h) or clr < self.margin_abort:
                self.log.append((t_h, t, d_h, clr < self.margin_abort))
                print(f"HOLD {d_h:+.3f} rad from {t_h - self.t0:.2f} to {t - self.t0:.2f} s"
                      + (f' (ended early, {clr:.2f} m from a wall)' if clr < self.margin_abort else ''), flush=True)
                if clr >= self.margin_abort or t - t_h > 0.5 * self.hold_len(d_h):
                    self.todo.remove(d_h)                                    # done (or long enough to use)
                self.hold = None; self.t_last_hold = t
                self.ff.delta = d_h                                          # the tracker ramps away from it
            else:
                return d_h, self.v_cal, {**st, 'hold': d_h, 'clr': round(clr, 2)}
        if (t - self.t_last_hold > self.gap_s and v > 0.6 * self.v_cal and abs(out['e']) < 0.12
                and abs(out['e_psi']) < math.radians(9) and self.easy_ahead(out['s'])):
            # the first command of the list that fits here (big ones need room on their side)
            for d in dict.fromkeys(self.todo):
                if self.arc_ok(x, y, yaw, v, d):
                    self.hold = (t, d)
                    return d, self.v_cal, {**st, 'hold': d, 'clr': round(clr, 2)}
        return out['delta'], out['v_cmd'], {**st, 'clr': round(clr, 2)}


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    class CalNode(Node):
        def __init__(self):
            super().__init__('servo_cal')
            P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
            holds = [float(h) for h in str(P('holds', '')).split(',') if h.strip()] or None
            self.cal = CalDriver(P('map_dir', ''), v_cal=P('v_cal', 0.9), holds=holds, reps=P('reps', 2),
                                 hold_s=P('hold_s', 0.8), margin=P('margin', 0.25), t_max=P('t_max', 300.0))
            self.pose = None; self.v = 0.0; self.t_last = None; self.n = 0
            self.create_subscription(Odometry, P('pose_topic', '/car_state/odom'), self.pose_cb, 20)
            self.create_subscription(Odometry, '/vesc/odom', self.wheel_cb, qos_profile_sensor_data)
            self.pub = self.create_publisher(AckermannDriveStamped, P('drive_topic', '/vesc/high_level/ackermann_cmd'), 10)
            self.spub = self.create_publisher(String, '/servo_cal/state', 10)
            self.create_timer(0.02, self.tick)
            self.get_logger().info(f'servo_cal: {len(self.cal.todo)} holds {self.cal.todo[:10]} ... at {self.cal.v_cal} m/s')

        def pose_cb(self, m):
            q = m.pose.pose.orientation
            self.pose = (self.get_clock().now().nanoseconds * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
                         math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

        def wheel_cb(self, m):
            self.v = m.twist.twist.linear.x

        def send(self, steer, speed):
            msg = AckermannDriveStamped(); msg.header.stamp = self.get_clock().now().to_msg(); msg.header.frame_id = 'base_link'
            msg.drive.steering_angle = float(steer); msg.drive.speed = float(speed); self.pub.publish(msg)

        def tick(self):
            now = self.get_clock().now().nanoseconds * 1e-9
            dt = 0.02 if self.t_last is None else min(max(now - self.t_last, 1e-3), 0.1); self.t_last = now
            if self.pose is None or now - self.pose[0] > 0.3:
                self.get_logger().warn('no fresh pose -> stop', throttle_duration_sec=2.0)
                return self.send(0.0, 0.0)
            _, x, y, yaw = self.pose
            steer, speed, st = self.cal.step(now, x, y, yaw, self.v, dt)
            self.send(steer, speed)
            self.n += 1
            if self.n % 5 == 0 or st.get('hold') is not None:
                self.spub.publish(String(data=json.dumps(st)))
            if st.get('stop'):
                self.get_logger().info(f"stopped: {st['stop']}", throttle_duration_sec=5.0)

    rclpy.init()
    n = CalNode()
    try:
        rclpy.spin(n)
    finally:
        n.send(0.0, 0.0)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
