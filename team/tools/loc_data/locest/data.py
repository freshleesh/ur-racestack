"""Bag -> time-ordered sensor arrays for the 2D localization estimator (offline, causal replay).

load(bag) returns a dict with
  imu   : (N, 2)  [stamp, yaw rate about base_link z]   (MicroStrain data_raw rotated by base_link->imu_link)
  odom  : (M, 2)  [stamp, wheel speed m/s]              (/vesc/odom twist.linear.x only, rotation ignored)
  scans : list of (stamp_first_beam, time_increment, angle_min, angle_increment, ranges float32)
  laser : (x, y, yaw) of gl5_laser in base_link
  start : bag start time
Arrays are cached as <cache>/<bag>.npz (scans as a ragged pack) because reading the bag is the slow part.
"""
import math
import os

import numpy as np

CACHE = os.environ.get('LOCEST_CACHE', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'cache'))
BAGS = os.environ.get('LOCEST_BAGS', '/media/unicorn/T7/bag/2026_11')


def quat_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _read(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(BAGS, bag), storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    meta = r.get_metadata()
    # nuc2 (base car): no MicroStrain / Livox, the VESC IMU (/vesc/sensors/imu/raw, frame vesc_imu) is the yaw-rate source
    # nuc14 since 2026-12: the MicroStrain driver publishes /imu/data_raw (was /microstrain/imu/data_raw)
    want = ['/scan', '/microstrain/imu/data_raw', '/imu/data_raw', '/vesc/odom', '/tf_static', '/livox/imu', '/vesc/sensors/imu/raw']
    T = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in want}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(T)))
    imu_raw, odom, scans, tfs, liv, vimu = [], [], [], [], [], []
    imu_frame = {}
    while r.has_next():
        tp, d, _ = r.read_next()
        m = deserialize_message(d, T[tp])
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 if hasattr(m, 'header') else 0.0
        if tp in ('/microstrain/imu/data_raw', '/imu/data_raw'):
            imu_raw.append((st, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
        elif tp == '/vesc/sensors/imu/raw':
            vimu.append((st, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
            imu_frame.setdefault('vesc', m.header.frame_id)
        elif tp == '/livox/imu':
            liv.append((st, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
        elif tp == '/vesc/odom':
            odom.append((st, m.twist.twist.linear.x))
        elif tp == '/scan':
            scans.append((st, m.time_increment, m.angle_min, m.angle_increment, np.asarray(m.ranges, np.float32)))
        else:
            tfs.extend(m.transforms)
    st = {f'{t.header.frame_id}->{t.child_frame_id}': t.transform for t in tfs}
    def chain(child):
        # rotation base_link <- child through the static tree (nuc2: base_link -> imu_link -> vesc_imu)
        Rc, f = np.eye(3), child
        while f != 'base_link':
            e = [k for k in st if k.endswith('->' + f)]
            if not e:
                raise KeyError(f'no static TF from base_link to {child} (stuck at {f})')
            Rc = quat_mat(st[e[0]].rotation) @ Rc; f = e[0].split('->')[0]
        return Rc
    if not imu_raw and vimu:
        imu_raw = vimu; R = chain(imu_frame.get('vesc') or 'imu_link')
    else:
        R = quat_mat(st['base_link->imu_link'].rotation)
    rpy = os.environ.get('LOCEST_IMU_RPY')      # "roll,pitch,yaw" [rad]: override a stale base_link->imu_link in the bag
    if rpy and imu_raw is not None:
        from scipy.spatial.transform import Rotation
        R = Rotation.from_euler('xyz', [float(v) for v in rpy.split(',')]).as_matrix()
    imu_raw = np.array(imu_raw)
    imu = np.c_[imu_raw[:, 0], imu_raw[:, 1:4] @ R[2]]
    las = st.get('base_link->gl5_laser') or st['base_link->laser']    # nuc14 since 2026-12: frame 'laser'
    q = las.rotation
    laser = (las.translation.x, las.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    out = {'imu': imu, 'odom': np.array(odom), 'scans': scans, 'laser': laser, 'start': meta.starting_time.nanoseconds * 1e-9}
    if liv and 'base_link->livox_frame' in st:
        L = np.array(liv); Rl = quat_mat(st['base_link->livox_frame'].rotation)
        out['imu_livox'] = np.c_[L[:, 0], L[:, 1:4] @ Rl[2]]       # [stamp, yaw rate about base z] (Mid-360 gyro, rad/s)
    return out


def load(bag):
    os.makedirs(CACHE, exist_ok=True)
    f = os.path.join(CACHE, bag + '.npz')
    if not os.path.exists(f):
        D = _read(bag)
        sc = D['scans']
        tmp = f + f'.tmp{os.getpid()}.npz'
        extra = {'imu_livox': D['imu_livox']} if 'imu_livox' in D else {}
        np.savez(tmp, **extra, imu=D['imu'], odom=D['odom'], laser=np.array(D['laser']), start=D['start'],
                 sc_meta=np.array([s[:4] for s in sc]), sc_len=np.array([len(s[4]) for s in sc]),
                 sc_ranges=np.concatenate([s[4] for s in sc]))
        os.replace(tmp, f)                       # atomic: parallel readers never see a partial file
    with np.load(f) as Z:                       # read every array ONCE (NpzFile re-reads on each [key])
        Z = {k: Z[k] for k in Z.files}
    off = np.r_[0, np.cumsum(Z['sc_len'])]
    rng, meta = Z['sc_ranges'], Z['sc_meta']
    # LOCEST_SCAN_MASK="-86:-68,74:94" (deg, laser frame): blank beams blocked by the car itself;
    # LOCEST_SCAN_MINR=0.3: blank everything closer (mixed returns at the edge of a blocked sector)
    mask, minr = os.environ.get('LOCEST_SCAN_MASK'), float(os.environ.get('LOCEST_SCAN_MINR', '0') or 0)
    if mask or minr > 0:
        rng = rng.copy()
        for i in range(len(Z['sc_len'])):
            r = rng[off[i]:off[i + 1]]
            if minr > 0:
                r[r < minr] = np.nan
            if mask:
                a = np.degrees(meta[i][2] + meta[i][3] * np.arange(len(r)))
                for seg in mask.split(','):
                    lo, hi = (float(v) for v in seg.split(':'))
                    r[(a >= lo) & (a <= hi)] = np.nan
    scans = [(*meta[i], rng[off[i]:off[i + 1]]) for i in range(len(Z['sc_len']))]
    odom = Z['odom'].copy()
    ws = float(os.environ.get('LOCEST_WHEEL_SCALE', '1') or 1)   # wheel speed correction (VESC speed gain off)
    odom[:, 1] *= ws
    laser = tuple(Z['laser'])
    ly = os.environ.get('LOCEST_LASER_YAW')     # [rad] override a stale base_link->laser yaw in the bag (2026-12-08:
    if ly:                                      # mapping_control_test_1207_1629 still had 0.86 deg, remounted at 0)
        laser = (laser[0], laser[1], float(ly))
    out = {'imu': Z['imu'], 'odom': odom, 'scans': scans, 'laser': laser, 'start': float(Z['start'])}
    if 'imu_livox' in Z:
        out['imu_livox'] = Z['imu_livox']
    if os.environ.get('LOCEST_IMU') == 'livox' and 'imu_livox' in out:   # run the estimator / mapper on the Livox IMU
        out['imu'] = out['imu_livox']
    return out
