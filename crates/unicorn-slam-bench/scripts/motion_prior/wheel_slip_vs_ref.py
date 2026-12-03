#!/usr/bin/env python3
"""Wheel-speed slip corrections against a reference path (no ground truth): 1 s window distance error.

For recordings without ground truth (bag_to_npz.py output with ref_*), the reference is another
localizer's pose (e.g. a lidar-odometry + map estimate). For each window of --win s (start every
0.2 s, car moving), the error is (integral of the model's wheel speed) - (reference path length),
in % of the reference length. Reported: rms and mean (bias) over windows.

Models (v = forward wheel speed, a_x = IMU longitudinal acceleration in base_link, I = motor current):
  B0  v
  B1s v / (1 + c0 + kp a_x+ + kn a_x-)     (IMU acceleration, fitted)
  B2  v / (1 + c0 + cp I+ + cn I-)         (VESC motor current, fitted)
  B3  v / (1 + c0 + kp a_x+ + kn a_x- + cp I+ + cn I-)
  B2p B2 with --b2 coefficients given (e.g. another team's fit), not refitted
Coefficients are fitted on the --fit runs (window-level least squares on the slip ratio) and tested on the rest.

    python3 wheel_slip_vs_ref.py --npz <dir of npz> --out <dir> --fit rec_a rec_b ... [--b2 c0 cp cn]
"""
import argparse
import glob
import json
import os

import numpy as np


def series(Z, acc_win_s=0.1):
    t = Z['odom_t']; v = Z['odom_vx']
    ax = np.interp(t, Z['imu_t'], Z['acc'][:, 0])
    n = max(1, int(round(acc_win_s / np.median(np.diff(t)))))
    k = np.ones(n) / n
    ax = np.convolve(ax, k, 'same') / np.convolve(np.ones_like(ax), k, 'same')
    cur = np.interp(t, Z['core_t'], Z['i_motor'])
    return t, v, ax, cur


def windows(Z, t, win, step=0.2, vmin=0.5, ref_hz=10.0, max_gap=0.1):
    """(i0, i1, reference length) per window on the odometry time grid. The reference path length is
    taken on the reference resampled at ref_hz (its pose jitter would otherwise add length); windows
    with a reference gap > max_gap s are skipped."""
    rt0, xy0 = Z['ref_t'], Z['ref_xy']
    rt = np.arange(rt0[0], rt0[-1], 1.0 / ref_hz)
    xy = np.stack([np.interp(rt, rt0, xy0[:, 0]), np.interp(rt, rt0, xy0[:, 1])], 1)
    seg = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])
    gap_t = rt0[1:][np.diff(rt0) > max_gap]
    out = []
    t0 = max(t[0], rt[0]); t1 = min(t[-1], rt[-1])
    s = t0
    while s + win <= t1:
        i0, i1 = np.searchsorted(t, [s, s + win])
        L = np.interp(s + win, rt, seg) - np.interp(s, rt, seg)
        gap = np.any((gap_t > s) & (gap_t <= s + win + 1.0 / ref_hz))
        if L / win > vmin and i1 - i0 > 3 and not gap:
            out.append((i0, i1, L))
        s += step
    return out


def feats(ax, cur):
    return {'ax+': np.maximum(ax, 0), 'ax-': np.minimum(ax, 0), 'I+': np.maximum(cur, 0), 'I-': np.minimum(cur, 0)}


COLS = {'B1s': ['ax+', 'ax-'], 'B2': ['I+', 'I-'], 'B3': ['ax+', 'ax-', 'I+', 'I-']}


def corrected(v, f, cols, coef):
    den = 1.0 + coef[0] + sum(c * f[k] for c, k in zip(coef[1:], cols))
    return v / np.maximum(den, 0.5)


def fit(samples, cols):
    """Per-sample least squares of s = v / v_ref - 1, v_ref from the window distance (window mean)."""
    A, y = [], []
    for t, v, f, wins in samples:
        for i0, i1, L in wins:
            dt = np.diff(t[i0:i1 + 1]) if i1 + 1 <= len(t) else np.diff(t[i0:i1])
            n = len(dt)
            d_w = float(np.sum(v[i0:i0 + n] * dt))
            row = [1.0] + [float(np.sum(f[k][i0:i0 + n] * v[i0:i0 + n] * dt) / max(d_w, 1e-6)) for k in cols]
            A.append(row); y.append(d_w / L - 1.0)
    return np.linalg.lstsq(np.array(A), np.clip(np.array(y), -0.5, 0.5), rcond=None)[0].tolist()


def errors(t, v, wins):
    e = []
    for i0, i1, L in wins:
        n = min(i1, len(t) - 1) - i0
        d = float(np.sum(v[i0:i0 + n] * np.diff(t[i0:i0 + n + 1])))
        e.append(100.0 * (d - L) / L)
    return np.array(e)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--npz', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--fit', nargs='+', required=True, help='run names (npz stem) of the fit set')
    ap.add_argument('--win', type=float, default=1.0)
    ap.add_argument('--b2', nargs=3, type=float, default=None, metavar=('C0', 'CP', 'CN'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    runs = {}
    for p in sorted(glob.glob(os.path.join(a.npz, '*.npz'))):
        Z = np.load(p)
        if 'ref_t' not in Z or 'core_t' not in Z:
            continue
        t, v, ax, cur = series(Z)
        runs[os.path.basename(p)[:-4]] = (t, v, feats(ax, cur), windows(Z, t, a.win))
    fit_runs = [r for r in runs if r in a.fit]
    test_runs = [r for r in runs if r not in a.fit]
    coefs = {m: fit([runs[r] for r in fit_runs], cols) for m, cols in COLS.items()}
    models = {'B0': lambda v, f: v}
    for m, cols in COLS.items():
        models[m] = (lambda cols, c: (lambda v, f: corrected(v, f, cols, c)))(cols, coefs[m])
    if a.b2:
        models['B2p'] = lambda v, f: corrected(v, f, COLS['B2'], a.b2)
    res = {}
    for m, fn in models.items():
        for split, rs in (('fit', fit_runs), ('test', test_runs)):
            e = np.concatenate([errors(runs[r][0], fn(runs[r][1], runs[r][2]), runs[r][3]) for r in rs]) if rs else np.array([])
            res.setdefault(m, {})[split] = {'windows': int(len(e)), 'rms_pct': float(np.sqrt(np.mean(e ** 2))) if len(e) else None,
                                            'mean_pct': float(e.mean()) if len(e) else None}
    out = {'win_s': a.win, 'fit_runs': fit_runs, 'test_runs': test_runs, 'coef': coefs, 'b2_given': a.b2, 'result': res}
    with open(os.path.join(a.out, 'wheel_slip_vs_ref.json'), 'w') as f:
        json.dump(out, f, indent=1)
    lines = [f"{a.win:g} s windows; fit {fit_runs}; test {test_runs}"]
    lines += [f"  {m}: c0 + {', '.join(COLS[m])} = {', '.join(f'{x:.4f}' for x in c)}" for m, c in coefs.items()]
    lines += ['', '| model | test rms % | test mean % | fit rms % | windows (test) |', '|---|---|---|---|---|']
    for m, r in res.items():
        lines.append(f"| {m} | {r['test']['rms_pct']:.2f} | {r['test']['mean_pct']:+.2f} | {r['fit']['rms_pct']:.2f} | {r['test']['windows']} |")
    with open(os.path.join(a.out, 'wheel_slip_vs_ref.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
