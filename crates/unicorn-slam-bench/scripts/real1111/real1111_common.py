"""Shared constants and helpers for the real 1111 localization evaluation.

Frames (map README, data/maps/kd_1111_v1_real/README.md):
- map: GLIM map frame of the GT; the 2D map is its xy plane.
- V: MicroStrain IMU frame rotated 180 deg about z (x forward, y left, origin at the IMU).
  GT pose of V = GT pose of the IMU * Rz(pi).
- laser in V: (dx, dy, dyaw) from the joint calibration fit (numbers.json, extrinsic.joint_slow).
- base (tracking frame of both localizers): the stack's base_link, the rear-axle centre, 0.266 m
  behind and 0.033 m left of the IMU (nominal chain), with its x axis along the laser x axis
  (the stack's TF has base_link -> laser with zero yaw; the GT travel direction on no-slip
  straights agrees within ~0.3 deg, check_inputs.py). Wheel odometry /vesc/odom is a base pose.
Every error is evaluated at V (the IMU point the GT refers to).
"""
import json
import math
import os
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation as R
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import ur_paths  # noqa: E402

RAW = ur_paths.REAL1111_RAW
MAP_DIR = os.path.join(ur_paths.REPO, 'data', 'maps', 'kd_1111_v1_real')
MAP_YAML = os.path.join(MAP_DIR, 'kd_1111_v1_real.yaml')
MAP_NUMBERS = os.path.join(ur_paths.RESULTS, '2026-11-14-real-room-map', 'numbers.json')
DATA = os.path.join(ur_paths.REPO, 'data', 'real_1111')
RESULTS = os.path.join(ur_paths.RESULTS, '2026-11-14-real-localization-eval')

# Joint fit over the slow runs (numbers.json extrinsic.joint_slow).
TAU_S = -0.028182782177908457
LASER_IN_V = (0.04624562903269739, 0.04577366941575859, math.radians(-1.935809106630177))
BASE_IN_V = (-0.266, 0.033, LASER_IN_V[2])

# Floor band (map README): bearing -45..+90 deg in the laser frame, range < 5 m.
FLOOR_BEARING_DEG = (-45.0, 90.0)
FLOOR_RANGE_M = 5.0

# Runs that built the map (in-sample for localization).
MAP_RUNS = ['slow_1', 'slow_normal_1', 'slow_slick_1', 'fast_normal_1', 'fast_slick_1', 'very_fast_normal_1']

GROUPS = ['slow', 'fast', 'very_fast', 'overshoot', 'launch', 'spin', 'donut', 'grip_low']


def all_runs(include_damaged=False):
    names = sorted(f[:-4] for f in os.listdir(RAW) if f.endswith('.npz'))
    return [n for n in names if include_damaged or not n.startswith('damaged')]


def group_of(run):
    base = run.rsplit('_', 1)[0]
    for suf in ('_normal', '_slick'):
        if base.endswith(suf):
            base = base[: -len(suf)]
    return base


def tire_of(run):
    base = run.rsplit('_', 1)[0]
    if base.endswith('_normal'):
        return 'normal'
    if base.endswith('_slick'):
        return 'slick'
    return 'tape'


# ---- SE(2) on arrays: poses are (..., 3) [x, y, theta] ----
def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def compose(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([a[..., 0] + c * b[..., 0] - s * b[..., 1],
                     a[..., 1] + s * b[..., 0] + c * b[..., 1],
                     a[..., 2] + b[..., 2]], axis=-1)


def inverse(a):
    a = np.asarray(a, float)
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([-(c * a[..., 0] + s * a[..., 1]), -(-s * a[..., 0] + c * a[..., 1]), -a[..., 2]], axis=-1)


V_IN_BASE = tuple(inverse(np.array(BASE_IN_V)).tolist())
LASER_IN_BASE = tuple(compose(np.array(V_IN_BASE), np.array(LASER_IN_V)).tolist())


class GT:
    """GT pose of V from the 10 Hz GLIM poses at their header times: cubic splines of x, y and
    the unwrapped yaw (heading of the x axis in the map xy plane)."""

    def __init__(self, z):
        g, t = z['gt'], z['gt_th']
        m = R.from_quat(g[:, 3:7]).as_matrix()
        yaw_imu = np.arctan2(m[:, 1, 0], m[:, 0, 0])
        self.t = t
        self.sx = CubicSpline(t, g[:, 0])
        self.sy = CubicSpline(t, g[:, 1])
        self.syaw = CubicSpline(t, np.unwrap(yaw_imu) + np.pi)

    def v_pose(self, t):
        return np.stack([self.sx(t), self.sy(t), self.syaw(t)], axis=-1)

    def v_twist(self, t):
        """Velocity of V in V (vx, vy) and yaw rate."""
        th = self.syaw(t)
        vx, vy = self.sx(t, 1), self.sy(t, 1)
        c, s = np.cos(th), np.sin(th)
        return c * vx + s * vy, -s * vx + c * vy, self.syaw(t, 1)

    def valid(self, t, margin=0.0):
        return (t >= self.t[0] + margin) & (t <= self.t[-1] - margin)


def map_offsets():
    """Per-run rigid offset of the GT-placed scans onto this map (numbers.json, to_map):
    tx, ty, yaw about the centroid of the scan points (not stored; the GT path centroid is used)."""
    with open(MAP_NUMBERS) as f:
        d = json.load(f)
    return {k: v['to_map'] for k, v in d['rigid_offset_per_run'].items()}


def apply_offset(pose_v, off, centroid):
    """T_off * pose: rotate by off.yaw about `centroid`, then translate by (tx, ty)."""
    th = math.radians(off['yaw_deg'])
    c, s = math.cos(th), math.sin(th)
    p = np.array(pose_v, float)
    dx, dy = p[..., 0] - centroid[0], p[..., 1] - centroid[1]
    out = p.copy()
    out[..., 0] = centroid[0] + c * dx - s * dy + off['tx_m']
    out[..., 1] = centroid[1] + s * dx + c * dy + off['ty_m']
    out[..., 2] = p[..., 2] + th
    return out


def load_map():
    """Trinary map as (state[h, w] with 1 occ / 0 free / -1 unknown, row 0 at the TOP), origin, res."""
    import yaml
    with open(MAP_YAML) as f:
        y = yaml.safe_load(f)
    from PIL import Image
    img = np.array(Image.open(os.path.join(MAP_DIR, y['image'])).convert('L'))
    occ = 1.0 - img / 255.0
    st = np.full(img.shape, -1, np.int8)
    st[occ > float(y['occupied_thresh'])] = 1
    st[occ < float(y['free_thresh'])] = 0
    return st, (float(y['origin'][0]), float(y['origin'][1])), float(y['resolution'])


def read_usds(path, scans=True):
    """Reads a .usds file (format in crates/unicorn-slam-bench/src/dataset.rs)."""
    import struct
    with open(path, 'rb') as f:
        assert f.read(8) == b'USDS0001'
        (ml,) = struct.unpack('<I', f.read(4))
        meta = json.loads(f.read(ml))
        (n,) = struct.unpack('<Q', f.read(8))
        head = f.read(24)
        nb = struct.unpack('<I', head[20:24])[0]
        f.seek(-24, 1)
        dt = np.dtype([('t', '<f8'), ('amin', '<f4'), ('ainc', '<f4'), ('tinc', '<f4'), ('n', '<u4'), ('r', '<f4', (nb,))])
        if scans:
            sc = np.frombuffer(f.read(n * dt.itemsize), dtype=dt)
        else:
            f.seek(n * dt.itemsize, 1)
            sc = None
        out = dict(meta=meta, scans=sc)
        for name, k in (('imu', 4), ('odom', 6), ('truth', 4)):
            (m,) = struct.unpack('<Q', f.read(8))
            out[name] = np.frombuffer(f.read(m * k * 8), dtype='<f8').reshape(m, k)
    return out
