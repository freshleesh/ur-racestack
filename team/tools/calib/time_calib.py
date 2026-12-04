"""Time-offset calibration from the hand-rotation bag (run on the car, unicorn env).

    python3 time_calib.py <rotate_bag_dir> <static_bag_dir>

offset convention: true_time = header.stamp + offset
  GL-5 /scan     : yaw rate from consecutive-scan 2D ICP  vs  MicroStrain gyro (rotated into base_link)
  IMUs           : |w| cross-correlation vs MicroStrain, 0.5 ms steps + parabolic refinement
"""
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot
from sensor_msgs.msg import Imu, LaserScan

IMU_TOPICS = {'/livox/imu': 'livox', '/microstrain/imu/data_raw': 'microstrain',
              '/vesc/sensors/imu/raw': 'vesc'}
# base_link <- imu rotations from sensors_tf.yaml
R_BASE = {
    'microstrain': Rot.from_euler('xyz', [0.0167, -0.0035, 3.0955]).as_matrix(),
}


def read(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions('', ''))
    imu = {k: [] for k in IMU_TOPICS.values()}
    scans = []
    while r.has_next():
        topic, raw, _ = r.read_next()
        if topic in IMU_TOPICS:
            m = deserialize_message(raw, Imu)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            imu[IMU_TOPICS[topic]].append((t, m.angular_velocity.x, m.angular_velocity.y,
                                           m.angular_velocity.z))
        elif topic == '/scan':
            m = deserialize_message(raw, LaserScan)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            rr = np.array(m.ranges)
            a = m.angle_min + np.arange(len(rr)) * m.angle_increment
            ok = np.isfinite(rr) & (rr > 0.15) & (rr < 8.0)
            scans.append((t, np.c_[rr[ok] * np.cos(a[ok]), rr[ok] * np.sin(a[ok])]))
    return {k: np.array(v) for k, v in imu.items()}, scans


def icp_yaw(src, dst, iters=20):
    tree = cKDTree(dst)
    R, t = np.eye(2), np.zeros(2)
    for _ in range(iters):
        cur = src @ R.T + t
        d, i = tree.query(cur)
        k = d < max(0.05, np.quantile(d, 0.8))
        A, B = src[k], dst[i[k]]
        ca, cb = A.mean(0), B.mean(0)
        U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
        Rn = (U @ Vt).T
        if np.linalg.det(Rn) < 0:
            Vt[1] *= -1
            Rn = (U @ Vt).T
        R, t = Rn, cb - ca @ Rn.T
    d, _ = tree.query(src @ R.T + t)
    return math.atan2(R[1, 0], R[0, 0]), np.median(d)


def best_offset(ts, xs, tr, xr, lo=-0.1, hi=0.1, step=0.0005):
    """offset maximizing corr(x(t_stamp + off), ref) on the ref time base."""
    offs = np.arange(lo, hi + step / 2, step)
    cs = np.array([np.corrcoef(np.interp(tr, ts + o, xs), xr)[0, 1] for o in offs])
    i = int(np.argmax(cs))
    if 0 < i < len(cs) - 1:                                  # parabolic sub-step refinement
        y0, y1, y2 = cs[i - 1], cs[i], cs[i + 1]
        den = y0 - 2 * y1 + y2
        frac = 0.5 * (y0 - y2) / den if den != 0 else 0.0
    else:
        frac = 0.0
    return offs[i] + frac * step, cs[i]


def main(rot_dir, static_dir):
    imu_s, _ = read(static_dir)
    bias = {k: v[:, 1:4].mean(0) for k, v in imu_s.items() if len(v)}
    imu, scans = read(rot_dir)

    # ---- GL-5: yaw rate from consecutive scans (scan k-1 -> k), at the midpoint stamp
    yaw_t, yaw_w, errs = [], [], []
    for (t0, p0), (t1, p1) in zip(scans[:-1], scans[1:]):
        if len(p0) < 200 or len(p1) < 200 or not (0.01 < t1 - t0 < 0.06):
            continue
        dyaw, e = icp_yaw(p1, p0)                            # rotation that maps scan k into scan k-1
        yaw_t.append(0.5 * (t0 + t1))
        yaw_w.append(dyaw / (t1 - t0))
        errs.append(e)
    yaw_t, yaw_w, errs = map(np.array, (yaw_t, yaw_w, errs))
    good = errs < 0.03
    print(f'GL-5: {len(scans)} scans, {good.sum()}/{len(errs)} scan pairs matched well (median err < 3 cm)')

    ms = imu['microstrain']
    w_base = (ms[:, 1:4] - bias['microstrain']) @ R_BASE['microstrain'].T
    wz_t, wz = ms[:, 0], w_base[:, 2]

    # correlate on the IMU time base (dense), interpolating the scan-derived yaw rate
    tr = yaw_t[good]
    sel = (wz_t > tr[0] + 0.2) & (wz_t < tr[-1] - 0.2)
    off, c = best_offset(tr, yaw_w[good], wz_t[sel], wz[sel], lo=-0.15, hi=0.15)
    scale = np.polyfit(np.interp(wz_t[sel], tr + off, yaw_w[good]), wz[sel], 1)[0]
    print(f'GL-5 /scan offset vs MicroStrain: {off*1000:+.1f} ms (corr {c:.3f}, gyro/scan rate ratio {scale:.3f})')

    # ---- IMU <-> IMU on |w|, MicroStrain as reference
    ref_t = ms[:, 0]
    ref = np.linalg.norm(ms[:, 1:4] - bias['microstrain'], axis=1)
    sel = (ref_t > ref_t[0] + 1) & (ref_t < ref_t[-1] - 1)
    for k in ('livox', 'vesc'):
        d = imu[k]
        n = np.linalg.norm(d[:, 1:4] - bias[k], axis=1)
        o, cc = best_offset(d[:, 0], n, ref_t[sel], ref[sel])
        print(f'{k:6s} IMU offset vs MicroStrain: {o*1000:+.1f} ms (corr {cc:.4f})')
    print('(offset > 0: the stamp is EARLY, true time is later; < 0: the stamp is LATE)')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
