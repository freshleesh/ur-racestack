#!/usr/bin/env python3
"""Update-time tables and particle capacity from the outputs of baseline/run_pf_timing.sh."""
import glob
import json
import os
import re
import sys

import numpy as np

W = sys.argv[1]
BUDGET_MS = 25.0  # scan_hz = 40 in gym_bridge
rows = {}
for f in glob.glob(os.path.join(W, "*.json")):
    b = os.path.basename(f)[:-5]
    m = re.match(r"python_n(\d+)_r(\d+)", b)
    if m:
        key, n, r = "original (Python + range_libc)", int(m[1]), int(m[2])
    else:
        m = re.match(r"rust_t(\d+)_(\w+)_n(\d+)_r(\d+)", b)
        key, n, r = f"Rust {m[1]} thread(s), {m[2]}", int(m[3]), int(m[4])
    t = np.array(json.load(open(f))["update_s"])[40:] * 1e3  # Skip the first second of convergence.
    rows.setdefault(key, {}).setdefault(n, []).append((t.mean(), np.percentile(t, 50), np.percentile(t, 99), t.max()))

print(f"Update time at max_particles = 2000 (ms): mean / p50 / p99 / max per run")
for key in sorted(rows):
    if 2000 in rows[key]:
        print(f"| {key} | " + "; ".join(f"{a:.2f} / {b:.2f} / {c:.2f} / {d:.1f}" for a, b, c, d in rows[key][2000]) + " |")
print(f"\nCapacity: largest N measured with p99 <= {BUDGET_MS} ms, with the p99 of that N and the next one")
out = {}
for key in sorted(rows):
    pts = sorted((n, min(x[2] for x in v), min(x[0] for x in v)) for n, v in rows[key].items())
    ok = [p for p in pts if p[1] <= BUDGET_MS]
    best = ok[-1] if ok else None
    nxt = next((p for p in pts if best and p[0] > best[0]), None)
    ms_per = np.median([p[2] / p[0] for p in pts]) * 1000
    print(f"| {key} | {best[0] if best else '-'} | {best[1] if best else float('nan'):.1f} | {nxt[0] if nxt else '-'} | {nxt[1] if nxt else float('nan'):.1f} | {ms_per:.2f} |")
    out[key] = {str(n): v for n, v in rows[key].items()}
print("\nAll points (N: mean, p99 ms)")
for key in sorted(rows):
    print(key, "; ".join(f"{n}: {min(x[0] for x in v):.1f}, {min(x[2] for x in v):.1f}" for n, v in sorted(rows[key].items())))
json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results", "pf_eval_timing.json"), "w"), indent=1)
