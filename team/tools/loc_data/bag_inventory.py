#!/usr/bin/env python3
"""Inventory of driving bags for the 2D localization work (no car needed).

    python3 bag_inventory.py <bag_dir>... --map-pgm ref.pgm --out out/ [--jobs 8]

Per bag -> out/<bag>.json (summary) + out/<bag>.npz (10 Hz time series):
  - topics: count, rate, biggest gaps (receive time)
  - motion: wheel distance, speed, |yaw rate| (MicroStrain rotated into base_link via the bag's /tf_static),
    |a_y| = v * yaw rate, driving mode (ff = /drive present, RC = ROS commands all zero)
  - KISS: output gaps, jumps vs dead reckoning (wheel speed + gyro) per 0.1 s
  - map check: GL-5 /scan placed with the recorded KISS pose (+ base->gl5_laser) against the map_1121_1425
    2D walls: fraction of scan points within 10 cm of a wall. A KISS run on another map scores low.
Progress lines "PROGRESS <bag> <stage> <pct>" go to stdout (and the --log file) for a watchdog.
"""
import argparse
import json
import math
import os
import sys
import time
from multiprocessing import Pool

import numpy as np
import rosbag2_py
import yaml
from PIL import Image
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.ndimage import distance_transform_edt

TOPICS = ['/scan', '/livox/lidar', '/livox/imu', '/microstrain/imu/data_raw', '/vesc/odom', '/vesc/ackermann_cmd',
          '/drive', '/kiss_loc/odometry', '/tf_static', '/vesc/sensors/core']
DECODE = {'/scan', '/microstrain/imu/data_raw', '/vesc/odom', '/vesc/ackermann_cmd', '/drive', '/kiss_loc/odometry',
          '/tf_static', '/vesc/sensors/core'}
LOG = None


def say(msg):
    line = f'{time.strftime("%H:%M:%S")} {msg}'
    print(line, flush=True)
    if LOG:
        with open(LOG, 'a') as f:
            f.write(line + '\n')


def quat_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def load_map(pgm):
    meta = yaml.safe_load(open(os.path.splitext(pgm)[0] + '.yaml'))
    im = np.array(Image.open(pgm).convert('L'))
    occ = np.flipud(im < 128)                      # row 0 = y origin
    dist = distance_transform_edt(~occ) * meta['resolution']
    return dist, meta['resolution'], meta['origin']


def process(args):
    bag, map_pgm, out = args
    name = os.path.basename(bag.rstrip('/'))
    t0w = time.time()
    try:
        dist, res, org = load_map(map_pgm)
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
        meta = r.get_metadata()
        n_total = sum(t.message_count for t in meta.topics_with_message_count if t.topic_metadata.name in TOPICS)
        types = {t.name: t.type for t in r.get_all_topics_and_types()}
        msgcls = {t: get_message(types[t]) for t in TOPICS if t in types and t in DECODE}
        r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in TOPICS if t in types]))
        recv = {t: [] for t in TOPICS}
        scan, imu, odo, cmd, drv, kiss, core, tfs = [], [], [], [], [], [], [], []
        n, last = 0, 0
        while r.has_next():
            tp, data, rt = r.read_next()
            t = rt * 1e-9
            recv[tp].append(t)
            n += 1
            if tp in msgcls:
                m = deserialize_message(data, msgcls[tp])
                if tp == '/scan':
                    if len(recv['/scan']) % 4 == 0:        # 10 Hz is enough for the map check
                        scan.append((t, m.angle_min, m.angle_increment, np.asarray(m.ranges, np.float32),
                                     m.range_min, m.range_max))
                elif tp == '/microstrain/imu/data_raw':
                    imu.append((t, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
                elif tp == '/vesc/odom':
                    odo.append((t, m.twist.twist.linear.x))
                elif tp == '/vesc/ackermann_cmd':
                    cmd.append((t, m.drive.speed, m.drive.steering_angle))
                elif tp == '/drive':
                    drv.append((t, m.drive.speed, m.drive.steering_angle))
                elif tp == '/kiss_loc/odometry':
                    p = m.pose.pose
                    kiss.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
                elif tp == '/vesc/sensors/core':
                    core.append((t, m.state.current_motor, m.state.voltage_input, m.state.fault_code))
                elif tp == '/tf_static':
                    tfs.extend(m.transforms)
            if n * 100 // max(n_total, 1) >= last + 25:
                last = n * 100 // max(n_total, 1)
                say(f'PROGRESS {name} read {last}%')
        A = lambda x: np.array(x) if len(x) else np.zeros((0, 4))  # noqa: E731
        imu, odo, cmd, drv, kiss, core = map(A, (imu, odo, cmd, drv, kiss, core))
        st = {f'{t.header.frame_id}->{t.child_frame_id}': t.transform for t in tfs}
        R_imu = quat_mat(st['base_link->imu_link'].rotation) if 'base_link->imu_link' in st else np.diag([-1, 1, -1])
        las = st.get('base_link->gl5_laser')
        las_xy = (las.translation.x, las.translation.y, yaw_of(las.rotation)) if las else (0.27, 0.0, 0.0)

        S = {'bag': name, 'path': bag, 'start': meta.starting_time.nanoseconds * 1e-9,
             'duration_s': meta.duration.nanoseconds * 1e-9, 'size_mb': round(meta.bag_size / 1e6, 1), 'topics': {}}
        for tp in TOPICS:
            ts = np.array(recv[tp])
            if len(ts) < 2:
                S['topics'][tp] = {'count': int(len(ts))}
                continue
            g = np.diff(ts)
            S['topics'][tp] = {'count': int(len(ts)), 'hz': round(1 / np.median(g), 1),
                               'max_gap_ms': round(float(g.max()) * 1000, 1),
                               'gaps_over_3x': int((g > 3 * np.median(g)).sum())}
        # ---- motion
        if len(odo) and len(imu):
            wz = (imu[:, 1:4] @ R_imu.T)[:, 2]
            tt = np.arange(max(odo[0, 0], imu[0, 0]), min(odo[-1, 0], imu[-1, 0]), 0.01)
            v = np.interp(tt, odo[:, 0], odo[:, 1])
            yr = np.interp(tt, imu[:, 0], wz)
            ay = v * yr
            mv = np.abs(v) > 0.3
            S['motion'] = {'distance_m': round(float(np.sum(np.abs(v)) * 0.01), 1), 'v_max': round(float(v.max()), 2),
                           'v_median_moving': round(float(np.median(v[mv])), 2) if mv.any() else 0.0,
                           't_moving_s': round(float(mv.sum() * 0.01), 1), 't_over_3mps_s': round(float((v > 3).sum() * 0.01), 1),
                           't_over_5mps_s': round(float((v > 5).sum() * 0.01), 1),
                           'yaw_rate_abs_max': round(float(np.abs(yr).max()), 2),
                           'yaw_rate_abs_p99': round(float(np.percentile(np.abs(yr[mv]), 99)), 2) if mv.any() else 0.0,
                           'ay_abs_max': round(float(np.abs(ay).max()), 2),
                           'ay_abs_p99': round(float(np.percentile(np.abs(ay[mv]), 99)), 2) if mv.any() else 0.0}
        else:
            tt = v = yr = ay = np.zeros(0)
        nz_cmd = len(cmd) and (np.abs(cmd[:, 1]).max() > 0 or np.abs(cmd[:, 2]).max() > 0)
        S['mode'] = 'ff (autonomous /drive)' if len(drv) else ('ROS command' if nz_cmd else 'RC (ROS commands all zero)')
        if len(core):
            S['vesc'] = {'v_in_min': round(float(core[:, 2].min()), 2), 'v_in_median': round(float(np.median(core[:, 2])), 2),
                         'faults': sorted(set(int(f) for f in core[:, 3] if f != 0))}
        # ---- KISS gaps / jumps
        S['kiss'] = {'present': bool(len(kiss))}
        jumps = []
        if len(kiss) > 10:
            g = np.diff(kiss[:, 0])
            S['kiss'].update(hz=round(1 / np.median(g), 1), gaps_over_80ms=int((g > 0.08).sum()),
                             max_gap_ms=round(float(g.max()) * 1000, 1))
            if len(tt):
                for w0 in np.arange(kiss[0, 0], kiss[-1, 0] - 0.1, 0.1):
                    m = (kiss[:, 0] >= w0) & (kiss[:, 0] < w0 + 0.1)
                    if m.sum() < 2:
                        continue
                    k = kiss[m]
                    dt = k[-1, 0] - k[0, 0]
                    step = math.hypot(k[-1, 1] - k[0, 1], k[-1, 2] - k[0, 2])
                    dyaw = math.atan2(math.sin(k[-1, 3] - k[0, 3]), math.cos(k[-1, 3] - k[0, 3]))
                    vv = float(np.interp(w0 + 0.05, tt, v))
                    iy = float(np.interp(w0 + 0.05, tt, yr)) * dt
                    if abs(step - abs(vv) * dt) > 0.15 or abs(dyaw - iy) > math.radians(10):
                        jumps.append((round(w0 - S['start'], 2), round(step - abs(vv) * dt, 2),
                                      round(math.degrees(dyaw - iy), 1), round(vv, 2)))
            S['kiss']['jumps'] = len(jumps)
            S['kiss']['jump_list'] = jumps[:40]
        # ---- map check: GL-5 scan at the KISS pose vs map_1121_1425 walls
        fit_t, fit_v = [], []
        if len(kiss) > 10 and scan:
            H, W = dist.shape
            for t, a0, da, rng, rmin, rmax in scan:
                j = np.searchsorted(kiss[:, 0], t)
                if j <= 0 or j >= len(kiss) or kiss[j, 0] - kiss[j - 1, 0] > 0.05:
                    continue
                f = (t - kiss[j - 1, 0]) / (kiss[j, 0] - kiss[j - 1, 0])
                x = kiss[j - 1, 1] + f * (kiss[j, 1] - kiss[j - 1, 1])
                y = kiss[j - 1, 2] + f * (kiss[j, 2] - kiss[j - 1, 2])
                yw = kiss[j - 1, 3] + f * math.atan2(math.sin(kiss[j, 3] - kiss[j - 1, 3]), math.cos(kiss[j, 3] - kiss[j - 1, 3]))
                ok = np.isfinite(rng) & (rng > max(rmin, 0.15)) & (rng < min(rmax, 12.0))
                if ok.sum() < 50:
                    continue
                ang = a0 + da * np.nonzero(ok)[0] + las_xy[2]
                px = las_xy[0] + rng[ok] * np.cos(ang)
                py = las_xy[1] + rng[ok] * np.sin(ang)
                c, s_ = math.cos(yw), math.sin(yw)
                mx, my = x + c * px - s_ * py, y + s_ * px + c * py
                ci = ((mx - org[0]) / res).astype(int)
                ri = ((my - org[1]) / res).astype(int)
                inb = (ci >= 0) & (ci < W) & (ri >= 0) & (ri < H)
                d = np.full(len(mx), 9.9)
                d[inb] = dist[ri[inb], ci[inb]]
                fit_t.append(t)
                fit_v.append(float(np.mean(d < 0.10)))
        fit_v = np.array(fit_v)
        if len(fit_v):
            S['map_check'] = {'scans': int(len(fit_v)), 'fit_median': round(float(np.median(fit_v)), 3),
                              'fit_p10': round(float(np.percentile(fit_v, 10)), 3),
                              'frac_scans_fit_below_0.5': round(float(np.mean(fit_v < 0.5)), 3)}
            S['map_check']['verdict'] = ('map_1121_1425' if S['map_check']['fit_median'] > 0.6 else
                                         'other map / KISS lost' if S['map_check']['fit_median'] < 0.35 else 'unclear')
        # ---- 10 Hz series for the page
        if len(tt):
            ts10 = np.arange(tt[0], tt[-1], 0.1)
            ser = {'t': ts10 - S['start'], 'v': np.interp(ts10, tt, v), 'yaw_rate': np.interp(ts10, tt, yr),
                   'ay': np.interp(ts10, tt, ay)}
            if len(kiss) > 10:
                ser['x'] = np.interp(ts10, kiss[:, 0], kiss[:, 1])
                ser['y'] = np.interp(ts10, kiss[:, 0], kiss[:, 2])
                ser['kiss_age'] = ts10 - kiss[np.clip(np.searchsorted(kiss[:, 0], ts10) - 1, 0, None), 0]
            if len(fit_v):
                ser['fit'] = np.interp(ts10, np.array(fit_t), fit_v, left=np.nan, right=np.nan)
            np.savez_compressed(os.path.join(out, name + '.npz'), **ser)
        S['processing_s'] = round(time.time() - t0w, 1)
        with open(os.path.join(out, name + '.json'), 'w') as f:
            json.dump(S, f, indent=1)
        say(f'DONE {name} in {S["processing_s"]} s: {S["duration_s"]:.0f} s bag, mode {S["mode"]}, '
            f'map {S.get("map_check", {}).get("verdict", "-")}')
        return name, True
    except Exception as e:  # report and keep the other bags going
        import traceback
        say(f'ERROR {name}: {e!r} | ' + traceback.format_exc().replace("\n", " | ")[-400:])
        return name, False


def main():
    global LOG
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--map-pgm', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--log')
    a = ap.parse_args()
    LOG = a.log
    os.makedirs(a.out, exist_ok=True)
    say(f'START {len(a.bags)} bags, {a.jobs} jobs')
    with Pool(a.jobs) as p:
        res = p.map(process, [(b, a.map_pgm, a.out) for b in a.bags], chunksize=1)
    bad = [n for n, ok in res if not ok]
    say(f'ALL_DONE ok {len(res) - len(bad)} failed {len(bad)} {bad}')


if __name__ == '__main__':
    main()
