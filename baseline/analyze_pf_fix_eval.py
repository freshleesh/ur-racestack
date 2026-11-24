#!/usr/bin/env python3
"""Per-flag PF accuracy from baseline/run_pf_fix_eval.sh: paired against all flags off."""
import json
import os
import sys

import numpy as np
from scipy import stats

W = sys.argv[1]
F = os.path.join(W, "fix")
CFGS = ["off", "fix_pf_nan_as_max", "fix_pf_covariance", "fix_pf_circular_mean", "fix_pf_laser_velocity", "all"]


def load(path):
    raw = open(path, "rb").read()
    beams = np.frombuffer(raw[:4], "<u4")[0]
    return np.frombuffer(raw[4:], np.dtype([("h", "<f8", 8), ("r", "<f4", beams)]))["h"]


heads = {s: load(os.path.join(W, f"d{s}.bin")) for s in range(1, 11)}


def errs(path, s):
    e = np.array(json.load(open(path))["est"])
    h = heads[s]
    p = np.hypot(e[:, 0] - h[:, 1], e[:, 1] - h[:, 2])
    y = np.abs((e[:, 2] - h[:, 3] + np.pi) % (2 * np.pi) - np.pi)
    return h[:, 0], p, y, h


def lateral_turning(path, s):
    """Signed position error in the car frame split by turning direction, to show a lateral bias."""
    e = np.array(json.load(open(path))["est"])
    h = heads[s]
    t = h[:, 0] > 2.0
    dx, dy = e[:, 0] - h[:, 1], e[:, 1] - h[:, 2]
    lat = -np.sin(h[:, 3]) * dx + np.cos(h[:, 3]) * dy
    w = h[:, 5]
    turn = t & (np.abs(w) > 1.0)
    return np.mean(lat[turn] * np.sign(w[turn]))


rows = {}
for cfg in CFGS:
    r = []
    for s in range(1, 11):
        for k in (100, 300, 400):
            f = os.path.join(F, f"{cfg}_{s}_{k}.json")
            t, p, y, _ = errs(f, s)
            m = t > 2.0
            r.append((np.sqrt(np.mean(p[m] ** 2)), np.percentile(p[m], 95), p[m].max(), np.sqrt(np.mean(y[m] ** 2)), lateral_turning(f, s)))
    rows[cfg] = np.array(r)
base = rows["off"]
print("| Setting | Pos RMSE median [min, max] (m) | Pos p95 median (m) | Worst pos (m) | Yaw RMSE median (rad) | Paired pos RMSE change, mean +- std (mm) | Wilcoxon p | Runs better | Yaw change (mrad) | Lateral error toward the turn (mm) |")
print("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|")
for cfg in CFGS:
    a = rows[cfg]
    d = (a[:, 0] - base[:, 0]) * 1e3
    p = stats.wilcoxon(a[:, 0], base[:, 0]).pvalue if np.any(d != 0) else float("nan")
    print(f"| {cfg} | {np.median(a[:, 0]):.4f} [{a[:, 0].min():.4f}, {a[:, 0].max():.4f}] | {np.median(a[:, 1]):.4f} | {a[:, 2].max():.3f} | {np.median(a[:, 3]):.4f} | "
          f"{d.mean():+.2f} +- {d.std(ddof=1):.2f} | {p:.2g} | {int(np.sum(d < 0))}/{len(d)} | {np.mean(a[:, 3] - base[:, 3]) * 1e3:+.2f} | {np.mean(a[:, 4]) * 1e3:+.1f} |")

print("\nGlobal init, 10 runs each: converged runs; yaw error over the first second; mean over the run")
for cfg in CFGS:
    conv, early, tm = [], [], []
    for s in range(1, 11):
        f = os.path.join(F, f"global_{cfg}_{s}.json")
        t, p, y, _ = errs(f, s)
        bad = np.flatnonzero(p > 0.3)
        ok = not len(bad) or bad[-1] + 1 < len(t)
        conv.append(ok)
        if ok:
            tm.append(0.0 if not len(bad) else t[bad[-1] + 1])
        early.append(np.mean(y[t < 1.0]))
    print(f"{cfg}: converged {sum(conv)}/10, median time {np.median(tm):.2f} s, mean yaw error in first second {np.mean(early):.3f} rad")

print("\nClosed loop, controller on the filter's pose, 10 seeds, 60 s")
print("| Setting | Collisions | Laps median | Pos RMSE median (m) | Worst pos (m) | Mean abs d median (m) | Worst abs d (m) |")
print("|---|---:|---:|---:|---:|---:|---:|")
for cfg in CFGS:
    r = [json.load(open(os.path.join(F, f"closed_{cfg}_{s}.json"))) for s in range(1, 11)]
    g = lambda k: np.array([x[k] for x in r])  # noqa: E731
    print(f"| {cfg} | {sum(x['collided_at'] is not None for x in r)} | {np.median(g('laps_true')):.2f} | {np.median(g('pos_rmse')):.4f} | {g('pos_max').max():.3f} | {np.median(g('mean_abs_d')):.4f} | {g('max_abs_d').max():.3f} |")
out = {c: rows[c].tolist() for c in CFGS}
json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results", "pf_fix_eval.json"), "w"), indent=1)
