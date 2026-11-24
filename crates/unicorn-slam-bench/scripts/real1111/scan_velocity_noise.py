#!/usr/bin/env python3
"""Noise of the scan-matched velocity of gyro + scans localization (phase 1 `slam-loc-noodom`
per-scan output, evaluate.py --per-scan-dir), against the GT velocity, per group: the reference
the slip gate compares the wheel speed with (phase 2, 2026-11-14-real-car-config).

Velocity of V from the estimated poses W scans apart (W = 1, 4, 8: 25 / 100 / 200 ms), in body
axes at the newer pose, against the GT velocity at the window centre expressed in the same axes.
Only scans within 0.3 m of the GT. Writes <out>/scan_velocity_noise.csv.
"""
import argparse, csv, json, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import real1111_common as C  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--per-scan', default=os.path.join(C.DATA, 'per_scan', 'slam-loc-noodom'))
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        idx = json.load(f)['runs']
    res = {}
    for run in C.all_runs():
        s = np.load(os.path.join(a.per_scan, run + '.npz'))
        gt = C.GT(np.load(os.path.join(C.RAW, run + '.npz')))
        t = s['t'] + idx[run]['t_ref']
        h = s['have'] & (s['e_raw'] < 0.3)
        for W in (1, 4, 8):
            i = np.arange(W, len(t))
            ok = h[i] & h[i - W]
            dt = t[i] - t[i - W]
            vxw = (s['est_x'][i] - s['est_x'][i - W]) / dt
            vyw = (s['est_y'][i] - s['est_y'][i - W]) / dt
            th = s['est_yaw'][i]
            vb = np.c_[np.cos(th) * vxw + np.sin(th) * vyw, -np.sin(th) * vxw + np.cos(th) * vyw]
            tm = np.clip(0.5 * (t[i] + t[i - W]), gt.t[0], gt.t[-1])
            gvx, gvy, _ = gt.v_twist(tm)
            dth = gt.syaw(tm) - gt.syaw(np.clip(t[i], gt.t[0], gt.t[-1]))
            gb = np.c_[np.cos(dth) * gvx - np.sin(dth) * gvy, np.sin(dth) * gvx + np.cos(dth) * gvy]
            d = (vb - gb)[ok]
            for key in ('group:' + C.group_of(run), 'all'):
                res.setdefault((key, W), []).append(d)
    rows = []
    for (key, W), ds in sorted(res.items()):
        d = np.concatenate(ds)
        n = np.hypot(d[:, 0], d[:, 1])
        rows.append(dict(set=key, window_scans=W, window_s=W * 0.025, n=int(len(d)),
                         rms_vx=float(np.sqrt(np.mean(d[:, 0] ** 2))), rms_vy=float(np.sqrt(np.mean(d[:, 1] ** 2))),
                         p95_abs_dv=float(np.percentile(n, 95)), p99_abs_dv=float(np.percentile(n, 99))))
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'scan_velocity_noise.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})
    for r in rows:
        print(' '.join(f'{k}={v:.3f}' if isinstance(v, float) else f'{k}={v}' for k, v in r.items()))


if __name__ == '__main__':
    main()
