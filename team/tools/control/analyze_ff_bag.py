#!/usr/bin/env python3
"""Analyse an ff_controller driving bag against the map's raceline.

    python3 team/tools/control/analyze_ff_bag.py <bag_dir> <map> [--out <dir>]

Uses bag receive times (all topics share the car clock). Reports:
  - steering response: pure delay + first-order lag fit  r = g * LP_T(v tan(delta(t - td)) / L)
  - per lap: time, lateral error to the raceline (locest pose), speed, |a_y| = |v r|, steering saturation
  - margin: peak |a_y| vs the raceline ggv limit (4.5 m/s^2), where the error is largest
Writes <out>/ff_analysis.png (map: raceline vs driven, colored by error; time series).
"""
import argparse
import math
import os
import sys

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

WS = os.environ.get('UNICORN_TEAM', os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')))   # team/ of ur-racestack (was ~/unicorn_ws)
sys.path.insert(0, os.path.join(WS, 'ros', 'unicorn_control'))
from unicorn_control.ff_core import Raceline, wrap  # noqa: E402


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def read(bag, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    T = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in topics}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(T)))
    out = {t: [] for t in T}
    while r.has_next():
        tp, data, rt = r.read_next()
        out[tp].append((rt * 1e-9, deserialize_message(data, T[tp])))
    return out


def lowpass(x, dt, T):
    if T <= 0:
        return x
    a = dt / (T + dt)
    y = np.empty_like(x)
    acc = x[0]
    for i, v in enumerate(x):
        acc += a * (v - acc)
        y[i] = acc
    return y


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('map')
    ap.add_argument('--out')
    ap.add_argument('--L', type=float, default=0.33)
    a = ap.parse_args()
    out_dir = a.out or os.path.join(WS, 'maps', a.map, 'raceline')
    line = Raceline(os.path.join(WS, 'maps', a.map, 'raceline', 'raceline.csv'))
    imu_tf = yaml.safe_load(open(os.path.join(WS, 'config', 'sensors_tf.yaml')))['transforms']['imu_link']
    Rb = rpy(imu_tf['roll'], imu_tf['pitch'], imu_tf['yaw'])

    D = read(a.bag, ['/vesc/ackermann_cmd', '/vesc/odom', '/microstrain/imu/data', '/car_state/odom', '/locest/odometry'])
    pose_topic = '/car_state/odom' if D.get('/car_state/odom') else '/locest/odometry'   # bags before 2026-12-04: /locest/odometry
    cmd = np.array([(t, m.drive.steering_angle, m.drive.speed) for t, m in D['/vesc/ackermann_cmd']])
    od = np.array([(t, m.twist.twist.linear.x) for t, m in D['/vesc/odom']])
    im = np.array([(t, (Rb @ [m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])[2])
                   for t, m in D['/microstrain/imu/data']])
    ps = np.array([(t, m.pose.pose.position.x, m.pose.pose.position.y,
                    math.atan2(2 * (m.pose.pose.orientation.w * m.pose.pose.orientation.z),
                               1 - 2 * m.pose.pose.orientation.z ** 2)) for t, m in D[pose_topic]])
    dt = 0.01
    t = np.arange(max(cmd[0, 0], od[0, 0], im[0, 0], ps[0, 0]) + 0.5,
                  min(cmd[-1, 0], od[-1, 0], im[-1, 0], ps[-1, 0]) - 0.5, dt)
    v = np.interp(t, od[:, 0], od[:, 1])
    yr = np.interp(t, im[:, 0], im[:, 1])
    dcmd = np.interp(t, cmd[:, 0], cmd[:, 1])
    vcmd = np.interp(t, cmd[:, 0], cmd[:, 2])
    moving = np.abs(v) > 0.8

    # ---- steering response: delay + first-order lag
    best = None
    for td in np.arange(0.0, 0.201, 0.01):
        geo = v * np.tan(np.interp(t - td, cmd[:, 0], cmd[:, 1])) / a.L
        for T in np.arange(0.0, 0.401, 0.02):
            x = lowpass(geo, dt, T)
            xs, ys = x[moving], yr[moving]
            g = xs @ ys / (xs @ xs)
            res = ys - g * xs
            r2 = 1 - res @ res / ((ys - ys.mean()) @ (ys - ys.mean()))
            if best is None or r2 > best[0]:
                best = (r2, td, T, g)
    r2, td, Tlag, g = best
    print(f'steering response: delay {td * 1000:.0f} ms + lag T {Tlag * 1000:.0f} ms, g {g:.3f} (R^2 {r2:.3f})'
          f'  -> equivalent tau ~ {(td + Tlag) * 1000:.0f} ms')

    # ---- tracking vs raceline
    px = np.interp(t, ps[:, 0], ps[:, 1])
    py = np.interp(t, ps[:, 0], ps[:, 2])
    pyaw = np.interp(t, ps[:, 0], np.unwrap(ps[:, 3]))
    hint, S, E, EP = None, [], [], []
    for x, y, yaw in zip(px, py, pyaw):
        i, _, s, e, psi = line.project(x, y, hint)
        hint = i
        S.append(s)
        E.append(e)
        EP.append(wrap(yaw - psi))
    S, E, EP = np.array(S), np.array(E), np.array(EP)
    ay = v * yr
    sat = np.abs(np.abs(dcmd) - 0.31) < 1e-3
    lap_idx = np.r_[0, np.nonzero(np.diff(S) < -line.length / 2)[0] + 1, len(S)]
    print(f'raceline {line.length:.1f} m; bag {t[-1] - t[0]:.1f} s')
    for k in range(len(lap_idx) - 1):
        m = slice(lap_idx[k], lap_idx[k + 1])
        full = 0 < k < len(lap_idx) - 2
        e = np.abs(E[m])
        print(f"  lap {k}{'' if full else ' (partial)'}: {t[m][-1] - t[m][0]:.2f} s, |e| median {np.median(e) * 100:.1f}"
              f" p95 {np.percentile(e, 95) * 100:.1f} max {e.max() * 100:.1f} cm, v max {v[m].max():.2f} "
              f"(cmd {vcmd[m].max():.2f}), |a_y| p95 {np.percentile(np.abs(ay[m]), 95):.2f} max {np.abs(ay[m]).max():.2f}"
              f" m/s^2, steer sat {sat[m].mean() * 100:.0f}%")
    mv = moving
    print(f'overall (moving): |e| p95 {np.percentile(np.abs(E[mv]), 95) * 100:.1f} cm, max {np.abs(E[mv]).max() * 100:.1f}'
          f' cm at s {S[mv][np.argmax(np.abs(E[mv]))]:.1f} m; |e_psi| p95 {math.degrees(np.percentile(np.abs(EP[mv]), 95)):.1f} deg')
    print(f'speed: v cmd vs actual (moving) mean ratio {np.mean(v[mv]) / max(np.mean(vcmd[mv]), 1e-3):.2f}')
    # where is the error / saturation (by raceline s bins)
    bins = np.linspace(0, line.length, 12)
    print('by raceline section (s m): |e| p95 cm / steer sat % / |a_y| max / planned v x0.3')
    for lo, hi in zip(bins[:-1], bins[1:]):
        m = mv & (S >= lo) & (S < hi)
        if m.sum() < 20:
            continue
        kap = np.abs(line.kappa[(line.s >= lo) & (line.s < hi)]).max()
        print(f'  {lo:5.1f}-{hi:5.1f}: {np.percentile(np.abs(E[m]), 95) * 100:5.1f} / {sat[m].mean() * 100:3.0f} / '
              f'{np.abs(ay[m]).max():4.2f} / max|kappa| {kap:.2f}')

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig = plt.figure(figsize=(15, 9))
        ax = fig.add_subplot(1, 2, 1)
        ax.plot(line.x, line.y, 'k-', lw=1, label='raceline')
        sc = ax.scatter(px[mv], py[mv], c=np.abs(E[mv]) * 100, s=2, cmap='turbo', vmin=0, vmax=20)
        plt.colorbar(sc, ax=ax, shrink=0.6, label='|e| [cm]')
        ax.set_aspect('equal')
        ax.legend()
        ax.set_title(os.path.basename(a.bag.rstrip('/')))
        for j, (yv, lab) in enumerate(((E * 100, 'e [cm]'), (np.c_[dcmd, np.full_like(dcmd, 0.31)], 'delta cmd [rad]'),
                                         (np.c_[v, vcmd], 'v, v_cmd [m/s]'), (ay, 'a_y [m/s^2]'))):
            axj = fig.add_subplot(4, 2, 2 * j + 2)
            axj.plot(t - t[0], yv, lw=0.8)
            axj.set_ylabel(lab)
        fig.tight_layout()
        p = os.path.join(out_dir, 'ff_analysis.png')
        fig.savefig(p, dpi=90)
        print('plot', p)
    except Exception as ex:
        print('plot skipped:', ex)


if __name__ == '__main__':
    main()
