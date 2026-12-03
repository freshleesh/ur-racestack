#!/usr/bin/env python3
"""Wheel-speed slip corrections against ground truth: RTE of the corrected wheel speed (motion prior M1).

Input: aligned real-car runs (one `<run>.npz` per run, 200 Hz vehicle frame) with
  t, imu_gyro (N,3), imu_acc (N,3), erpm (N,), lin_vel_b (N,3, ground-truth body velocity),
  reset (N,), gt10_t, gt10_xy, gt10_yaw (10 Hz ground-truth poses).
(The 2026-11-11 real-car set has this layout; wheel speed = erpm / ERPM_GAIN, erpm positive forward.)

Models of the forward wheel speed (slip ratio s: v_wheel = v_true * (1 + s)):
  B0  v_wheel                                   (no correction)
  B1  v_wheel / (1 + k * a_x)                   (slip linear in the IMU longitudinal acceleration)
  B1s v_wheel / (1 + c0 + kp * a_x+ + kn * a_x-) (B1 with an offset and separate drive / brake slopes)
  B1g B1 only where |a_x| > a0 (--a0, default 2 m/s²; k fitted on those samples): IMU noise left alone
  GT  ground-truth forward speed                (floor of this evaluation: gyro heading, 10 Hz grid)
B2 (VESC motor current) needs the current, which this set does not have (see bag_to_npz.py).

The coefficients are fitted on the fit runs (default: names ending in _1) where the car moves
(|v| > 0.5 m/s) and tested on the others. RTE: each window starts at a ground-truth pose, integrates
the model's body velocity (forward only, lateral 0) with the common gyro heading for H s, and
measures the end-point error; reported as mean error and sum(error) / sum(distance).

    python3 wheel_slip_eval.py --runs <dir with run npz> --out <dir> [--gain 3196]
"""
import argparse
import glob
import json
import os

import numpy as np

H = (1.0, 2.0, 4.0)


def smooth(x, n):
    """Centered moving average over n samples (edges: shorter window)."""
    if n <= 1:
        return x
    k = np.ones(n) / n
    num = np.convolve(x, k, mode='same')
    den = np.convolve(np.ones_like(x), k, mode='same')
    return num / den


def load(path, gain, acc_win):
    L = np.load(path)
    v_wheel = L['erpm'].astype(float) / gain
    a_x = smooth(L['imu_acc'][:, 0].astype(float), acc_win)
    v_gt = L['lin_vel_b'][:, 0].astype(float)
    return L, v_wheel, a_x, v_gt


def features(v_wheel, a_x):
    return {'ax': a_x, 'axp': np.maximum(a_x, 0.0), 'axn': np.minimum(a_x, 0.0)}


def fit(samples, a0):
    """Least squares on the slip ratio s = v_wheel / v_gt - 1 (moving samples only)."""
    vw = np.concatenate([s[0] for s in samples]); ax = np.concatenate([s[1] for s in samples])
    vg = np.concatenate([s[2] for s in samples])
    m = (np.abs(vg) > 0.5) & np.isfinite(vw) & np.isfinite(ax)
    s = vw[m] / vg[m] - 1.0
    s = np.clip(s, -0.5, 0.5)
    k1 = float(np.linalg.lstsq(ax[m, None], s, rcond=None)[0][0])
    A = np.stack([np.ones(m.sum()), np.maximum(ax[m], 0), np.minimum(ax[m], 0)], 1)
    c0, kp, kn = (float(x) for x in np.linalg.lstsq(A, s, rcond=None)[0])
    g = np.abs(ax[m]) > a0
    kg = float(np.linalg.lstsq(ax[m][g, None], s[g], rcond=None)[0][0]) if g.sum() > 10 else 0.0
    return {'B1': {'k': k1}, 'B1s': {'c0': c0, 'kp': kp, 'kn': kn}, 'B1g': {'k': kg, 'a0': a0, 'n': int(g.sum())},
            'n': int(m.sum())}


def models(v_wheel, a_x, v_gt, co):
    den1 = np.maximum(1.0 + co['B1']['k'] * a_x, 0.5)
    b = co['B1s']
    den2 = np.maximum(1.0 + b['c0'] + b['kp'] * np.maximum(a_x, 0) + b['kn'] * np.minimum(a_x, 0), 0.5)
    g = co['B1g']
    den3 = np.where(np.abs(a_x) > g['a0'], np.maximum(1.0 + g['k'] * a_x, 0.5), 1.0)
    return {'B0': v_wheel, 'B1': v_wheel / den1, 'B1s': v_wheel / den2, 'B1g': v_wheel / den3, 'GT': v_gt}


def to_grid(t, v, gt_t):
    """Mean of v over each ground-truth step (gt_t[j-1], gt_t[j]]; index 0 is unused."""
    c = np.concatenate([[0.0], np.cumsum(v[1:] * np.diff(t))])
    ci = np.interp(gt_t, t, c)
    out = np.zeros(len(gt_t))
    dt = np.diff(gt_t)
    out[1:] = np.diff(ci) / np.where(dt > 0, dt, np.nan)
    return out


def rte(L, V, ok):
    """V: forward speed per ground-truth step (index j = step j-1 -> j). Returns {H: (E, D)}."""
    gt_t, xy, yaw0 = L['gt10_t'], L['gt10_xy'], L['gt10_yaw']
    t = L['t']
    yaw = np.concatenate([[0.0], np.cumsum(L['imu_gyro'][1:, 2] * np.diff(t))])
    yg = np.interp(gt_t, t, yaw)
    ym = 0.5 * (yg + np.roll(yg, 1))
    dt = np.diff(gt_t, prepend=gt_t[0])
    res = {}
    for h in H:
        n = int(round(h * 10)); E, D = [], []
        for s in range(0, len(gt_t) - n, 2):
            js = np.arange(s + 1, s + n + 1)
            if not ok[js].all():
                continue
            yw = ym[js] - yg[s] + yaw0[s]
            d = np.stack([np.cos(yw) * V[js], np.sin(yw) * V[js]], 1) * dt[js, None]
            E.append(np.linalg.norm(xy[s] + d.sum(0) - xy[s + n]))
            D.append(np.linalg.norm(np.diff(xy[s:s + n + 1], axis=0), axis=1).sum())
        res[h] = (np.array(E), np.array(D))
    return res


def tire(run):
    """Tire set from the run name (2026-11-11 set: *_normal_*, *_slick_*, else taped)."""
    return 'normal' if '_normal' in run else 'slick' if '_slick' in run else 'taped'


def group(run):
    r = run.rsplit('_', 1)[0]
    if r.startswith(('slow', 'fast', 'very_fast', 'grip')):
        return 'grip'
    return 'slip'  # donut, spin, launch, overshoot, damaged


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--runs', required=True, help='folder of aligned <run>.npz')
    ap.add_argument('--out', required=True)
    ap.add_argument('--gain', type=float, default=3196.0, help='ERPM per m/s of the wheel speed')
    ap.add_argument('--acc-win', type=int, default=20, help='moving-average samples of a_x (200 Hz: 20 = 0.1 s)')
    ap.add_argument('--a0', type=float, default=2.0, help='B1g: correct only where |a_x| exceeds this [m/s²]')
    ap.add_argument('--per-tire', action='store_true', help='fit the coefficients per tire set (tire())')
    ap.add_argument('--fit-suffix', default='_1', help='runs whose name ends with this are the fit set')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    paths = sorted(glob.glob(os.path.join(a.runs, '*.npz')))
    runs = {os.path.basename(p)[:-4]: p for p in paths}
    fit_runs = [r for r in runs if r.endswith(a.fit_suffix)]
    test_runs = [r for r in runs if r not in fit_runs]
    data = {r: load(p, a.gain, a.acc_win) for r, p in runs.items()}
    co = fit([(data[r][1], data[r][2], data[r][3]) for r in fit_runs], a.a0)
    co_t = {}
    if a.per_tire:
        for tt in sorted({tire(r) for r in runs}):
            fr = [r for r in fit_runs if tire(r) == tt]
            if fr:
                co_t[tt] = fit([(data[r][1], data[r][2], data[r][3]) for r in fr], a.a0)
    acc = {}  # (model, group, H) -> [E, D]
    per_run = {}
    for r in test_runs:
        L, vw, ax, vg = data[r]
        ms = models(vw, ax, vg, co_t.get(tire(r), co))
        gt_t = L['gt10_t']
        reset = np.interp(gt_t, L['t'], L['reset'].astype(float)) > 0
        grids = {m: to_grid(L['t'], v, gt_t) for m, v in ms.items()}
        ok = ~reset & np.all([np.isfinite(g) for g in grids.values()], axis=0)
        per_run[r] = {}
        for m, g in grids.items():
            res = rte(L, g, ok)
            for h, (E, D) in res.items():
                for grp in (group(r), 'all'):
                    k = (m, grp, h)
                    acc.setdefault(k, [[], []])
                    acc[k][0].append(E); acc[k][1].append(D)
                per_run[r].setdefault(m, {})[h] = float(E.mean()) if len(E) else None
    table = {}
    for (m, grp, h), (Es, Ds) in acc.items():
        E = np.concatenate(Es); D = np.concatenate(Ds)
        table.setdefault(grp, {}).setdefault(m, {})[h] = {
            'windows': int(len(E)), 'mean_m': float(E.mean()), 'median_m': float(np.median(E)),
            'pct': float(100 * E.sum() / D.sum())}
    out = {'coef': co, 'coef_per_tire': co_t, 'fit_runs': fit_runs, 'test_runs': test_runs, 'gain': a.gain, 'acc_win': a.acc_win,
           'table': table, 'per_run': per_run}
    with open(os.path.join(a.out, 'wheel_slip_rte.json'), 'w') as f:
        json.dump(out, f, indent=1)
    lines = [f"fit on {len(fit_runs)} runs ({co['n']} moving samples): B1 k = {co['B1']['k']:.4f} s²/m; "
             f"B1s c0 = {co['B1s']['c0']:.4f}, kp = {co['B1s']['kp']:.4f}, kn = {co['B1s']['kn']:.4f}; "
             f"B1g k = {co['B1g']['k']:.4f} above |a_x| {co['B1g']['a0']:g} ({co['B1g']['n']} samples)",
             *[f"  {tt}: B1 k = {c['B1']['k']:.4f}, B1s c0 = {c['B1s']['c0']:.4f} kp = {c['B1s']['kp']:.4f} "
               f"kn = {c['B1s']['kn']:.4f}, B1g k = {c['B1g']['k']:.4f}" for tt, c in co_t.items()],
             f"test: {len(test_runs)} runs", '',
             '| group | model | ' + ' | '.join(f'RTE {h:g} s mean [m] / %' for h in H) + ' | windows (1 s) |',
             '|---|---|' + '---|' * (len(H) + 1)]
    for grp in ('grip', 'slip', 'all'):
        for m in ('B0', 'B1', 'B1s', 'B1g', 'GT'):
            r = table.get(grp, {}).get(m)
            if not r:
                continue
            lines.append(f'| {grp} | {m} | ' + ' | '.join(f"{r[h]['mean_m']:.3f} / {r[h]['pct']:.2f}" for h in H)
                         + f" | {r[1.0]['windows']} |")
    with open(os.path.join(a.out, 'wheel_slip_rte.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
