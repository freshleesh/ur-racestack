"""Shared helpers for the dataset documentation figures."""
import json
import os
import sys  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import ur_paths  # noqa: E402
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.image as mpimg

STACK = os.path.join(ur_paths.STACK, 'stack_master', 'maps')
SELFSIM_S = [(40.0, 52.0), (60.0, 68.0)]   # RESULTS §8.12: most self-similar sections, real map
plt.rcParams.update({'font.size': 9, 'figure.dpi': 110,
                     'font.family': ['NanumGothic', 'DejaVu Sans'], 'axes.unicode_minus': False})


def csv(path):
    return np.genfromtxt(path, delimiter=',', names=True)


def raceline(track):
    d = json.load(open(f'{STACK}/{track}/global_waypoints.json'))
    w = d['global_traj_wpnts_iqp']['wpnts']
    return {k: np.array([p[k] for p in w]) for k in ('s_m', 'x_m', 'y_m', 'kappa_radpm', 'vx_mps')}


def straights(rl, kmax=0.1, min_len=4.0):
    """s ranges where the raceline |kappa| < kmax for at least min_len (closed loop)."""
    s, k = rl['s_m'], np.abs(rl['kappa_radpm'])
    ok = k < kmax
    out, start = [], None
    for i in range(len(s)):
        if ok[i] and start is None:
            start = s[i]
        if (not ok[i] or i == len(s) - 1) and start is not None:
            end = s[i]
            out.append([start, end])
            start = None
    # merge wrap-around
    if len(out) > 1 and out[0][0] == s[0] and ok[-1]:
        out[-1][1] = out[-1][1] + out[0][1] - s[0] + (s[1] - s[0])
        out = out[1:]
    return [(a, b) for a, b in out if b - a >= min_len]


def load_map(track):
    import yaml_lite
    y = yaml_lite.load(f'{STACK}/{track}/{track}.yaml')
    img = mpimg.imread(f"{STACK}/{track}/{y['image']}")
    if img.ndim == 3:
        img = img[..., 0]
    if img.dtype != np.float32 and img.max() > 1:
        img = img / 255.0
    res, ox, oy = float(y['resolution']), float(y['origin'][0]), float(y['origin'][1])
    h, w = img.shape
    return img, [ox, ox + w * res, oy, oy + h * res]


def in_range(s, ranges, total):
    m = np.zeros(len(s), bool)
    for a, b in ranges:
        if b <= total:
            m |= (s >= a) & (s <= b)
        else:
            m |= (s >= a) | (s <= b - total)
    return m


def speed(t, x, y, dt=0.1, smooth=0.5):
    """Speed on a regular dt grid from (possibly irregular) positions, moving-average smoothed."""
    tg = np.arange(t[0], t[-1], dt)
    xg, yg = np.interp(tg, t, x), np.interp(tg, t, y)
    v = np.hypot(np.diff(xg), np.diff(yg)) / dt
    k = max(1, int(round(smooth / dt)))
    v = np.convolve(v, np.ones(k) / k, mode='same')
    return tg[1:], v, xg[1:], yg[1:]


def nearest_s(px, py, rl):
    d2 = (px[:, None] - rl['x_m'][None]) ** 2 + (py[:, None] - rl['y_m'][None]) ** 2
    i = d2.argmin(1)
    return rl['s_m'][i], np.sqrt(d2[np.arange(len(px)), i])
