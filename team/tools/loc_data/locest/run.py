#!/usr/bin/env python3
"""Run the estimator on bags (causal replay of the recorded sensor data) and write poses for eval/score.py.

    python3 -m locest.run <run_name> [--bags ...] [--set key=value ...] [--jobs 8]

Works in the Cartographer map frame (carto_map, map_1121_1425.pgm) like the car would; output is converted to
the GLIM map frame of the ground truth with maps/<map>/carto_to_glim.yaml.
Output: eval/runs/<run_name>/<bag>_poses.npy [stamp, x, y, z, yaw, stamp] (state after every IMU step = what a
controller would read at that moment), plus <bag>_meta.json.
"""
import argparse, glob, json, math, os, time
from multiprocessing import Pool

import numpy as np
import yaml

from locest.data import load
from locest.estimator import Estimator, Params
from locest.field import DistanceField

L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MAPD = os.environ.get('LOCEST_MAPD', os.path.join(L, '..', 'car_mirror', 'maps', 'map_1121_1425'))


MAP = os.environ.get('LOCEST_MAP', 'carto')     # carto: Cartographer pgm (carto_map frame) | glim: wall band of the GLIM pcd (map frame)


def map_tf_carto():
    c = yaml.safe_load(open(os.path.join(MAPD, 'carto_to_glim.yaml')))
    return c['x'], c['y'], c['yaw']


def map_tf():
    if MAP != 'carto':
        return 0.0, 0.0, 0.0
    c = yaml.safe_load(open(os.path.join(MAPD, 'carto_to_glim.yaml')))
    return c['x'], c['y'], c['yaw']


def load_field():
    if MAP.startswith('cells:'):                 # cells:<name> = cache/map_<name>.npz from locest.mapper (GLIM frame)
        Z = np.load(os.path.join(L, 'cache', f'map_{MAP[6:]}.npz'))
        return DistanceField.from_cells(Z['cells'], float(Z['res']))
    if MAP == 'gl5':
        Z = np.load(os.path.join(L, 'cache', 'gl5map_1425.npz'))
        return DistanceField.from_cells(Z['cells'], float(Z['res']))
    if MAP == 'glim':
        return DistanceField.from_pcd(os.path.join(MAPD, 'glim', os.path.basename(os.path.normpath(MAPD)) + '.pcd'))
    return DistanceField(os.path.join(MAPD, 'map_1121_1425.yaml'))


def to_carto(x, y, yaw, T):
    tx, ty, ta = T
    dx, dy = x - tx, y - ty
    c, s = math.cos(-ta), math.sin(-ta)
    return c * dx - s * dy, s * dx + c * dy, yaw - ta


def to_glim(A, T):
    tx, ty, ta = T
    c, s = math.cos(ta), math.sin(ta)
    out = A.copy()
    out[:, 1] = tx + c * A[:, 1] - s * A[:, 2]
    out[:, 2] = ty + s * A[:, 1] + c * A[:, 2]
    out[:, 4] = np.arctan2(np.sin(A[:, 4] + ta), np.cos(A[:, 4] + ta))
    return out


def init_align(F, D, X0, t_start, n=5):
    """Start pose = what the car would get from a rough initial pose: best of a yaw/position grid around X0, refined by
    free Gauss-Newton on the first n scans (car still)."""
    from locest.calib import register
    est = Estimator(F, D['laser'], X0, params=Params(deskew=False, beam_step=2))
    sc = [s for s in D['scans'] if s[0] >= t_start][:n]
    pts = [est.scan_points(*s)[1:] for s in sc]
    px = np.concatenate([p[0] for p in pts]); py = np.concatenate([p[1] for p in pts])
    best = None
    for dy in np.radians(np.arange(-5, 5.1, 1.0)):
        for dx in (-0.5, -0.25, 0, 0.25, 0.5):
            for dl in (-0.2, 0, 0.2):
                a = X0[2] + dy
                Xs = (X0[0] + dx * math.cos(a) - dl * math.sin(a), X0[1] + dx * math.sin(a) + dl * math.cos(a), a)
                X, inl, _ = register(F, px, py, Xs, iters=15)
                if best is None or inl > best[1]:
                    best = (X, inl)
    return tuple(best[0])


def run_bag(args):
    bag, out_dir, overrides = args
    t_wall = time.time()
    D = load(bag)
    F = load_field()
    T = map_tf()
    g = np.load(os.path.join(L, 'gt', bag + '_gt.npz'))
    i0 = int(np.argmax(g['valid']))
    t_start = g['t'][i0]
    X0 = to_carto(g['x'][i0], g['y'][i0], g['yaw'][i0], T)
    prm = Params(**overrides)
    if prm.init_reg:
        X0 = init_align(F, D, X0, t_start)
    est = Estimator(F, D['laser'], X0, params=prm)
    imu, odom, scans = D['imu'], D['odom'], D['scans']
    # gyro bias from the still start
    still = (imu[:, 0] >= t_start) & (imu[:, 0] < t_start + prm.bias_init_s)
    vs = np.interp(imu[still, 0], odom[:, 0], odom[:, 1]) if still.any() else np.zeros(0)
    if still.any() and np.all(np.abs(vs) < 0.05):
        est.b = float(np.median(imu[still, 1]))
    if prm.gyro_bias >= 0:
        est.b = math.radians(prm.gyro_bias)
    imu = imu[imu[:, 0] >= t_start]
    sc_t_ref = np.array([s[0] + prm.scan_dt + s[1] * (len(s[4]) - 1) for s in scans])
    order = np.argsort(sc_t_ref)
    k = int(np.searchsorted(sc_t_ref[order], t_start))
    out = []
    t_comp = []
    for t, w in imu:
        v = float(np.interp(t, odom[:, 0], odom[:, 1]))
        est.predict(t, w, v)
        while k < len(order) and sc_t_ref[order[k]] <= t:
            c0 = time.perf_counter()
            est.update(scans[order[k]])
            t_comp.append(time.perf_counter() - c0)
            k += 1
        out.append((t, est.X[0], est.X[1], 0.0, est.X[2], t))
    A = to_glim(np.array(out), T)
    np.save(os.path.join(out_dir, bag + '_poses.npy'), A)
    meta = {'bag': bag, 'scans': est.stats['scans'], 'rejected': est.stats['rejected'], 'gyro_bias': est.b,
            'update_ms_median': round(float(np.median(t_comp)) * 1000, 2) if t_comp else None,
            'update_ms_p95': round(float(np.percentile(t_comp, 95)) * 1000, 2) if t_comp else None,
            'wall_s': round(time.time() - t_wall, 1)}
    json.dump(meta, open(os.path.join(out_dir, bag + '_meta.json'), 'w'))
    return meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('name'); ap.add_argument('--bags', nargs='*'); ap.add_argument('--set', nargs='*', default=[])
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--quiet', action='store_true')
    a = ap.parse_args()
    ov = {}
    for kv in a.set:
        k, v = kv.split('=')
        cur = getattr(Params(), k)
        ov[k] = (v.lower() in ('1', 'true')) if isinstance(cur, bool) else type(cur)(v)
    bags = a.bags or sorted(os.path.basename(f)[:-7] for f in glob.glob(os.path.join(L, 'gt', 'rec_*_gt.npz')))
    out_dir = os.path.join(L, 'eval', 'runs', a.name)
    os.makedirs(out_dir, exist_ok=True)
    json.dump({'params': {**Params().__dict__, **ov}}, open(os.path.join(out_dir, 'params.json'), 'w'), indent=1)
    with Pool(a.jobs) as p:
        for m in p.imap_unordered(run_bag, [(b, out_dir, ov) for b in bags]):
            print('DONE' if a.quiet else 'DONE ' + json.dumps(m), m['bag'] if a.quiet else '', flush=True)


if __name__ == '__main__':
    main()
