#!/usr/bin/env python3
"""Steering delay tau and steering gain g from a driving bag (for the ff controller).

    python3 team/tools/control/steer_sysid.py <bag_dir> [--vmin 0.8] [--save <yaml>]

Model (kinematic bicycle with a gain):  r(t) = g * v(t) * tan(delta_cmd(t - tau)) / L
  delta_cmd : /vesc/ackermann_cmd drive.steering_angle   (what the controller asks for)
  v         : /vesc/odom twist.linear.x                  (wheel speed)
  r         : MicroStrain /microstrain/imu/data angular velocity, rotated into base_link
              (imu_link rotation from team/config/sensors_tf.yaml)
tau = shift that maximizes the fit, g = least squares slope at that shift (only |v| > vmin and
moving samples). g > 1: the car turns tighter than the commanded angle (steering calibration /
servo), g < 1: understeer. Also prints g per |lateral acceleration| bin (MAP-style table).
"""
import argparse
import math
import os

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

WS = os.environ.get('UNICORN_TEAM', os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')))   # team/ of ur-racestack (was ~/unicorn_ws)


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def read(bag, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in topics}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    out = {t: [] for t in types}
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, types[topic])
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        out[topic].append((st, m))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--vmin', type=float, default=0.8, help='[m/s] use samples faster than this')
    ap.add_argument('--wheelbase', type=float, default=0.33)
    ap.add_argument('--save', help='write tau/g to this yaml')
    a = ap.parse_args()

    tf = yaml.safe_load(open(os.path.join(WS, 'config', 'sensors_tf.yaml')))
    imu = tf['transforms']['imu_link']
    R =rpy_matrix(imu['roll'], imu['pitch'], imu['yaw'])     # base <- imu

    d = read(a.bag, ['/vesc/ackermann_cmd', '/vesc/odom', '/microstrain/imu/data'])
    cmd = np.array([(t, m.drive.steering_angle) for t, m in d['/vesc/ackermann_cmd']])
    odo = np.array([(t, m.twist.twist.linear.x) for t, m in d['/vesc/odom']])
    im = np.array([(t, *(R @ [m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z]))
                   for t, m in d['/microstrain/imu/data']])
    t0 = max(cmd[0, 0], odo[0, 0], im[0, 0]) + 0.5
    t1 = min(cmd[-1, 0], odo[-1, 0], im[-1, 0]) - 0.5
    dt = 0.005
    t = np.arange(t0, t1, dt)
    v = np.interp(t, odo[:, 0], odo[:, 1])
    r = np.interp(t, im[:, 0], im[:, 3])
    use = np.abs(v) > a.vmin
    print(f'{a.bag}: {t1 - t0:.1f} s, moving (|v|>{a.vmin}) {use.mean() * 100:.0f}%, '
          f'|delta_cmd| max {np.abs(cmd[:, 1]).max():.3f} rad')
    if use.sum() < 200:
        raise SystemExit('not enough moving samples')

    best = None
    for tau in np.arange(0.0, 0.301, 0.005):
        de = np.interp(t - tau, cmd[:, 0], cmd[:, 1])
        x = v * np.tan(de) / a.wheelbase                  # geometric yaw rate
        xs, ys = x[use], r[use]
        g = float(xs @ ys / (xs @ xs))
        res = ys - g * xs
        r2 = 1 - (res @ res) / ((ys - ys.mean()) @ (ys - ys.mean()))
        if best is None or r2 > best[0]:
            best = (r2, tau, g, x)
    r2, tau, g, x = best
    print(f'tau = {tau * 1000:.0f} ms,  g = {g:.3f}  (R^2 {r2:.3f})')
    ay = np.abs(v * r)
    for lo, hi in ((0, 1), (1, 2), (2, 3), (3, 5), (5, 99)):
        k = use & (ay >= lo) & (ay < hi) & (np.abs(x) > 0.2)
        if k.sum() > 50:
            gb = float(x[k] @ r[k] / (x[k] @ x[k]))
            print(f'  |a_y| {lo}-{hi} m/s^2: g {gb:.3f}  (n {int(k.sum())})')
    eff = math.atan(g * math.tan(0.31))
    print(f'effective max steering at cmd 0.31 rad: {eff:.3f} rad -> min radius {a.wheelbase / math.tan(eff):.2f} m')
    if a.save:
        with open(a.save, 'w') as f:
            yaml.safe_dump({'bag': os.path.abspath(a.bag), 'tau': round(float(tau), 3), 'g': round(g, 3),
                            'r2': round(float(r2), 3)}, f)
        print('saved', a.save)


if __name__ == '__main__':
    main()
