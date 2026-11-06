"""IMU extrinsic rotation calibration from two bags (run on the car, unicorn env).

    python3 imu_calib.py <static_bag_dir> <rotate_bag_dir> <base_link->livox_frame roll pitch yaw>

Reference IMU = Mid-360 internal IMU (/livox/imu), whose axes coincide with livox_frame
(Livox Mid-360 spec). For each other IMU:
  static bag : gravity direction -> roll/pitch check, gyro bias
  rotate bag : time offset (|w| cross-correlation) + rotation R_livox<-imu (Kabsch on w)
Outputs base_link -> imu rotation as roll/pitch/yaw.
"""
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation as Rot
from sensor_msgs.msg import Imu

TOPICS = {
    'livox': '/livox/imu',
    'microstrain': '/microstrain/imu/data_raw',
    'vesc': '/vesc/sensors/imu/raw',
}


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path),
                rosbag2_py.ConverterOptions('', ''))
    want = {v: k for k, v in TOPICS.items()}
    data = {k: [] for k in TOPICS}
    while reader.has_next():
        topic, raw, t_rec = reader.read_next()
        if topic not in want:
            continue
        m = deserialize_message(raw, Imu)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        data[want[topic]].append((t, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
                                  m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
    return {k: np.array(v) for k, v in data.items() if v}


def resample(t, x, grid):
    return np.vstack([np.interp(grid, t, x[:, i]) for i in range(x.shape[1])]).T


def kabsch(A, B):
    """R minimizing |R A_i - B_i|: maps vectors of A's frame into B's frame."""
    H = A.T @ B
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    return Vt.T @ np.diag([1, 1, d]) @ U.T


def main(static_dir, rotate_dir, base_livox_rpy):
    R_base_livox = Rot.from_euler('xyz', base_livox_rpy).as_matrix()

    S = read_bag(static_dir)
    print('=== static bag')
    bias, up = {}, {}
    for k, d in S.items():
        bias[k] = d[:, 1:4].mean(0)
        a = d[:, 4:7].mean(0)
        up[k] = a / np.linalg.norm(a)
        print(f'{k:12s} n={len(d):5d} gyro bias {np.round(bias[k], 4)} rad/s  '
              f'|acc| {np.linalg.norm(a):.3f}  up(imu) {np.round(up[k], 4)}  '
              f'acc std {d[:, 4:7].std(0).mean():.4f}')
    up_livox_base = R_base_livox @ up['livox']
    print(f'check: Mid-360 IMU up in base_link {np.round(up_livox_base, 4)} '
          f'(tilt vs floor normal {math.degrees(math.acos(min(1, up_livox_base[2]))):.2f} deg)')

    R = read_bag(rotate_dir)
    print('\n=== rotate bag')
    ref = R['livox']
    t0, t1 = ref[0, 0] + 1.0, ref[-1, 0] - 1.0
    grid = np.arange(t0, t1, 0.005)                             # 200 Hz
    w_ref = resample(ref[:, 0], ref[:, 1:4] - bias['livox'], grid)
    n_ref = np.linalg.norm(w_ref, axis=1)
    ev = np.linalg.eigvalsh(np.cov(w_ref[n_ref > 0.2].T))
    print(f'excitation (eigenvalues of w covariance, all three should be clearly > 0): {np.round(ev, 3)}')
    print(f'max |w| {n_ref.max():.2f} rad/s, samples with |w|>0.2: {(n_ref > 0.2).sum()}')

    results = {}
    for k in ('microstrain', 'vesc'):
        if k not in R:
            print(f'{k}: no data')
            continue
        d = R[k]
        w = d[:, 1:4] - bias[k]
        # time offset: maximize correlation of |w| (rotation-invariant)
        best = None
        for dt in np.arange(-0.2, 0.2001, 0.0025):
            n = np.linalg.norm(resample(d[:, 0] + dt, w, grid), axis=1)
            c = np.corrcoef(n, n_ref)[0, 1]
            if best is None or c > best[1]:
                best = (dt, c)
        dt = best[0]
        w_i = resample(d[:, 0] + dt, w, grid)
        m = (n_ref > 0.2) & (np.linalg.norm(w_i, axis=1) > 0.2)
        R_livox_imu = kabsch(w_i[m], w_ref[m])
        res = np.linalg.norm(w_i[m] @ R_livox_imu.T - w_ref[m], axis=1)
        R_base_imu = R_base_livox @ R_livox_imu
        rpy = Rot.from_matrix(R_base_imu).as_euler('xyz')
        # independent check: static gravity rotated into base_link should point straight up
        up_b = R_base_imu @ up[k]
        tilt = math.degrees(math.acos(min(1.0, up_b[2])))
        # gravity-only roll/pitch for comparison
        print(f'{k:12s} time offset {dt*1000:+.1f} ms (corr {best[1]:.3f}) | '
              f'gyro fit residual median {np.median(res):.3f} rad/s ({np.median(res)/np.median(n_ref[m])*100:.1f} %) | '
              f'gravity check tilt {tilt:.2f} deg')
        print(f'{"":12s} base_link->{k}: roll {rpy[0]:+.4f} pitch {rpy[1]:+.4f} yaw {rpy[2]:+.4f} rad '
              f'({math.degrees(rpy[0]):+.2f} / {math.degrees(rpy[1]):+.2f} / {math.degrees(rpy[2]):+.2f} deg)')
        results[k] = (rpy, dt, tilt)
    return results


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], [float(x) for x in sys.argv[3:6]])
