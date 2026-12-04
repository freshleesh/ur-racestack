"""Which tyre model explains the steering the car needed? Inverse form: the wheel angle needed for the yaw rate the car
actually had,  delta_needed = f(kappa = r / v, a_y = v r, a_x, v),  compared with the wheel angle it got (servo command,
delay 0.04 s + lag 0.02 s, right turns x c_right). Signals low-passed at 2 Hz (chassis vibration out).
Train on 2150/2203/2207/2216, test on 1350. Error in mrad of wheel angle (1 mrad ~ 0.3 % of the 0.3 rad range).
Models
  table_car : the car's speed table + g_right (no fit)
  table_v   : free 7-point speed table + c_right            (8 params, the 'how good can speed-based get' reference)
  K_v       : one understeer constant in v: L k (1 + K v^2)  (2)
  D         : linear compliance: L k + D a_y                 (2)
  D_sat     : D a_y / (1 - (a_y/a_max)^2)                    (3)
  D_circ    : D a_y / (1 - (a_y^2 + a_x^2)/a_max^2)          (3)  friction circle
  D_circ_lt : D (1 + h a_x) a_y / (1 - (a_y^2+a_x^2)/a_max^2) (4)  + load transfer
  table_ay  : free 7-point table over |a_y| + c_right        (8)  reference
"""
import numpy as np
from scipy.optimize import least_squares
from scipy.signal import butter, filtfilt
from plantdata import load
from delayfit import actuate
from kf_us import car_g

L = 0.33
TRAIN = ['rec_1127_2150', 'rec_1127_2203', 'rec_1127_2207', 'rec_1127_2216']; TEST = 'rec_1128_1350'
TV = np.array([1.5, 2.25, 2.75, 3.25, 3.75, 4.5, 6.0]); TA = np.array([0.5, 1.5, 2.25, 2.75, 3.25, 3.75, 4.5])


import os
RUNS = os.environ.get('CURVE_RUNS', os.path.expanduser('~/.config/Claude/scratch-workspaces/df18d750-4ce8-49b3-b148-0bb2c5797ee4/'
                      '480dd2d3-03fb-44fc-ab9d-1461bd38f507/scratch-2026-11-06-7370a4/laptop/loc_data/curvemap/runs'))
VSRC = os.environ.get('VSRC', 'wheel')        # wheel | pose: ground speed from the locest (curve map) replay poses


def ground_speed(bag, t):
    A = np.load(os.path.join(RUNS, f'cP_{bag}.npz'))['poses']           # [t, x, y, yaw] at the IMU stamps (irregular)
    o = np.argsort(A[:, 0], kind='stable'); A = A[o]
    tu = np.arange(A[0, 0], A[-1, 0], 0.01)
    x, y = np.interp(tu, A[:, 0], A[:, 1]), np.interp(tu, A[:, 0], A[:, 2])
    b, a = butter(2, 3.0 / 50); x, y = filtfilt(b, a, x), filtfilt(b, a, y)
    v = np.hypot(np.gradient(x), np.gradient(y)) / 0.01
    return np.interp(t, tu, v)


def prep(bag):
    P = load(bag)
    b, a = butter(2, 2.0 / 50)
    vw = ground_speed(bag, P['t']) if VSRC == 'pose' else P['v']
    t, v = P['t'], filtfilt(b, a, vw); r = filtfilt(b, a, P['r'])
    d = filtfilt(b, a, actuate(t, P['delta'], 0.04, 0.02))
    ax = np.gradient(v) / 0.01                           # uniform 100 Hz grid (plantdata)
    m = (v > 1.2) & (np.abs(d) > 0.02) & (np.abs(r) > 0.1)
    return dict(v=v[m], r=r[m], d=d[m], ax=ax[m], k=(r / v)[m], ay=(v * r)[m], side=(d < 0)[m].astype(int))


TD = np.array([0.0, 0.05, 0.10, 0.15, 0.20, 0.25, 0.31])     # |servo angle| nodes for the steering-map models


def got(D, cR, smap=None):
    d = np.where(D['side'] == 1, D['d'] * cR, D['d'])
    if smap is not None:                                   # wheel angle = servo angle * s(|servo angle|), per side
        d = d * np.interp(np.abs(D['d']), TD, smap)
    return d


def need(name, p, D):
    k, ay, ax, v = D['k'], D['ay'], D['ax'], D['v']
    if name == 'table_car':
        g = car_g(v, D['side']) / np.where(D['side'] == 1, 0.82, 1.0)      # the side factor goes on the 'got' side
        return np.arctan(L * k / g)
    if name == 'table_v':
        return np.arctan(L * k / np.interp(v, TV, p[1:]))
    if name == 'table_ay':
        return L * k * 0 + np.arctan(L * k) + np.interp(np.abs(ay), TA, p[1:]) * ay
    if name == 'K_v':
        return np.arctan(L * k * (1 + p[1] * v * v))
    sat = 1.0
    if name in ('D_sat',):
        sat = 1 / np.maximum(1 - (ay / p[2]) ** 2, 0.15)
    if name in ('D_circ', 'D_circ_lt'):
        sat = 1 / np.maximum(1 - (ay ** 2 + ax ** 2) / p[2] ** 2, 0.15)
    lt = (1 + p[3] * ax) if name == 'D_circ_lt' else 1.0
    return np.arctan(L * k) + p[1] * lt * ay * sat


SPEC = {  # name: (x0, lb, ub)
    'table_car': None,
    'table_v': ([0.82] + [1.0] * 7, [0.5] + [0.2] * 7, [1.2] + [2.0] * 7),
    'K_v': ([0.82, 0.03], [0.5, -0.05], [1.2, 0.5]),
    'D': ([0.82, 0.02], [0.5, -0.05], [1.2, 0.2]),
    'D_sat': ([0.82, 0.02, 6.0], [0.5, -0.05, 4.5], [1.2, 0.2, 30.0]),
    'D_circ': ([0.82, 0.02, 6.0], [0.5, -0.05, 4.5], [1.2, 0.2, 30.0]),
    'D_circ_lt': ([0.82, 0.02, 6.0, 0.0], [0.5, -0.05, 4.5, -0.3], [1.2, 0.2, 30.0, 0.3]),
    'smap_D': ([0.82, 0.01] + [1.0] * 6, [0.5, -0.05] + [0.5] * 6, [1.2, 0.2] + [1.5] * 6),
    'smap2_D': ([0.82, 0.01] + [1.0] * 12, [0.5, -0.05] + [0.5] * 12, [1.2, 0.2] + [1.5] * 12),
    'table_ay': ([0.82] + [0.02] * 7, [0.5] + [-0.1] * 7, [1.2] + [0.3] * 7),
}


def err(name, p, D):
    cR = 0.82 if name == 'table_car' else p[0]
    if name == 'smap_D':          # steering map (7 nodes, left; right = c_right * same map) + linear compliance
        return np.arctan(L * D['k']) + p[1] * D['ay'] - got(D, cR, np.r_[1.0, p[2:]])
    if name == 'smap2_D':         # separate maps left / right
        sm = np.where(D['side'] == 1, 0, 1)
        gl = got(D, 1.0, np.r_[1.0, p[2:8]]); gr = got(D, 1.0, np.r_[p[0], p[8:14]])
        return np.arctan(L * D['k']) + p[1] * D['ay'] - np.where(D['side'] == 1, gr, gl)
    return need(name, p, D) - got(D, cR)


if __name__ == '__main__':
    tr = [prep(b) for b in TRAIN]; te = prep(TEST)
    cat = {k: np.concatenate([D[k] for D in tr]) for k in tr[0]}
    print(f'samples train {len(cat["v"])}, test {len(te["v"])}')
    print(f'{"model":10s} {"params":>3s}  {"train rms":>9s}  {"test rms":>8s}  {"test |a_y|>3":>12s}  {"test braking":>12s}  fitted')
    for name, sp in SPEC.items():
        if sp is None:
            p = [0.82]
        else:
            p = least_squares(lambda q: err(name, q, cat), sp[0], bounds=(sp[1], sp[2])).x
        etr = err(name, p, cat); ete = err(name, p, te)
        hi = np.abs(te['ay']) > 3.0; br = te['ax'] < -1.5
        print(f'{name:10s} {len(p) if sp else 0:>3d}  {1000 * np.sqrt(np.mean(etr ** 2)):8.1f}m  {1000 * np.sqrt(np.mean(ete ** 2)):7.1f}m  '
              f'{1000 * np.sqrt(np.mean(ete[hi] ** 2)):11.1f}m  {1000 * np.sqrt(np.mean(ete[br] ** 2)):11.1f}m  '
              + ' '.join(f'{x:.3g}' for x in p))
