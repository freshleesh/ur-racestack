#!/usr/bin/env python3
"""Tables for docs/reports/unicorn-pf.md from the outputs of baseline/run_pf_accuracy.sh."""
import glob
import json
import os
import sys

import numpy as np
from scipy import stats

W = sys.argv[1]
SEEDS = int(sys.argv[2]) if len(sys.argv) > 2 else 10
SETTLE = 2.0


def load(path):
    raw = open(path, "rb").read()
    beams = np.frombuffer(raw[:4], "<u4")[0]
    return np.frombuffer(raw[4:], np.dtype([("h", "<f8", 8), ("r", "<f4", beams)]))["h"]


def errs(j, h):
    e = np.array(j["est"])
    h = h[: len(e)]
    p = np.hypot(e[:, 0] - h[:, 1], e[:, 1] - h[:, 2])
    y = np.abs((e[:, 2] - h[:, 3] + np.pi) % (2 * np.pi) - np.pi)
    return h[:, 0], p, y


def metric(t, p, y):
    s = t > SETTLE
    return dict(pos_rmse=np.sqrt(np.mean(p[s] ** 2)), pos_p50=np.percentile(p[s], 50), pos_p95=np.percentile(p[s], 95), pos_max=p[s].max(),
                yaw_rmse=np.sqrt(np.mean(y[s] ** 2)), yaw_p95=np.percentile(y[s], 95), yaw_max=y[s].max())


def run(prefix, heads):
    rows = []
    for s in range(1, SEEDS + 1):
        f = os.path.join(W, f"{prefix}_{s}.json")
        if os.path.exists(f):
            j = json.load(open(f))
            t, p, y = errs(j, heads[s])
            m = metric(t, p, y)
            # First time from which the position error stays below 0.3 m.
            bad = np.flatnonzero(p > 0.3)
            m["converged_at"] = float(t[bad[-1] + 1]) if len(bad) and bad[-1] + 1 < len(t) else (float(t[0]) if not len(bad) else float("nan"))
            m["bad_frames"] = int(np.sum(p[t > SETTLE] > 0.5))
            rows.append(m)
    return rows


heads = {s: load(os.path.join(W, f"d{s}.bin")) for s in range(1, SEEDS + 1)}
summary = {}
print("| run | seeds | pos RMSE median [min, max] (m) | pos p95 median (m) | pos max worst (m) | yaw RMSE median [min, max] (rad) | yaw max worst (rad) | frames > 0.5 m |")
print("|---|---|---|---|---|---|---|---|")
for label, prefix in (("original Python + range_libc", "python"), ("Rust, table trig (default)", "rust_table"), ("Rust, exact trig", "rust_exact"),
                      ("original, global init", "python_global"), ("Rust, global init", "rust_global"),
                      ("Rust, 8000 particles", "rust_n8000"), ("Rust, 24000 particles", "rust_n24000")):
    rows = run(prefix, heads)
    summary[prefix] = rows
    if not rows:
        continue
    a = lambda k: np.array([r[k] for r in rows])  # noqa: E731
    print(f"| {label} | {len(rows)} | {np.median(a('pos_rmse')):.4f} [{a('pos_rmse').min():.4f}, {a('pos_rmse').max():.4f}] | {np.median(a('pos_p95')):.4f} | {a('pos_max').max():.3f} | "
          f"{np.median(a('yaw_rmse')):.4f} [{a('yaw_rmse').min():.4f}, {a('yaw_rmse').max():.4f}] | {a('yaw_max').max():.3f} | {int(a('bad_frames').sum())} |")
for a_, b_ in (("python", "rust_table"), ("python", "rust_exact"), ("python_global", "rust_global")):
    if summary[a_] and summary[b_] and len(summary[a_]) == len(summary[b_]):
        x = np.array([r["pos_rmse"] for r in summary[a_]])
        z = np.array([r["pos_rmse"] for r in summary[b_]])
        y1 = np.array([r["yaw_rmse"] for r in summary[a_]])
        y2 = np.array([r["yaw_rmse"] for r in summary[b_]])
        print(f"{a_} vs {b_}: paired mean difference pos RMSE (rust - py) {np.mean(z - x) * 1000:+.2f} mm, std {np.std(z - x, ddof=1) * 1000:.2f} mm; "
              f"Wilcoxon p pos {stats.wilcoxon(x, z).pvalue:.3f}, yaw {stats.wilcoxon(y1, y2).pvalue:.3f}; yaw diff {np.mean(y2 - y1):+.5f} rad")
for prefix in ("python_global", "rust_global"):
    if summary[prefix]:
        print(prefix, "converged_at", [round(r["converged_at"], 2) for r in summary[prefix]])

for impl in ("python", "rust"):
    times = []
    for s in range(1, SEEDS + 1):
        for k in (1, 2, 3):
            f = os.path.join(W, f"gm_{impl}_{s}_{k}.json")
            if os.path.exists(f):
                t, p, _ = errs(json.load(open(f)), heads[s])
                bad = np.flatnonzero(p > 0.3)
                times.append(float(t[0]) if not len(bad) else (float(t[bad[-1] + 1]) if bad[-1] + 1 < len(t) else None))
    ok = [x for x in times if x is not None]
    if times:
        print(f"global init {impl}: converged {len(ok)} of {len(times)}, median {np.median(ok):.2f} s, slowest {max(ok):.2f} s")

print("\nClosed loop (controller on the filter's pose):")
print("| impl | seed | collided at (s) | laps | pos RMSE (m) | pos max (m) | yaw RMSE (rad) | mean |d| (m) | max |d| (m) |")
print("|---|---|---|---|---|---|---|---|---|")
closed = {}
for impl in ("python", "rust"):
    rows = []
    for s in range(1, SEEDS + 1):
        f = os.path.join(W, f"{impl}_closed_{s}.json")
        if os.path.exists(f) and os.path.getsize(f):
            j = json.load(open(f))
            rows.append(j)
            print(f"| {impl} | {s} | {j['collided_at']} | {j['laps_true']:.2f} | {j['pos_rmse']:.3f} | {j['pos_max']:.3f} | {j['yaw_rmse']:.3f} | {j['mean_abs_d']:.3f} | {j['max_abs_d']:.3f} |")
    closed[impl] = rows
for impl, rows in closed.items():
    if rows:
        print(impl, "collided", sum(r["collided_at"] is not None for r in rows), "of", len(rows), "median pos rmse", np.median([r["pos_rmse"] for r in rows]),
              "median laps", np.median([r["laps_true"] for r in rows]), "median mean|d|", np.median([r["mean_abs_d"] for r in rows]))
json.dump({"open_loop": summary, "closed_loop": closed}, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results", "pf_eval_accuracy.json"), "w"), indent=1)
