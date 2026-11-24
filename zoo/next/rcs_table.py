#!/usr/bin/env python3
"""Tables for the real-car stress suite (zoo/next/run_rcs.sh).

Usage: python3 -I zoo/next/rcs_table.py RCS_DIR
Per cell and driver: completed / n with a 95 % Wilson interval, wall and obstacle crashes,
timeouts, car contacts (caused/suffered/side), and median time-trial lap on f and map_test.
"""
import collections, json, math, pathlib, statistics, sys

CELLS = ["nominal", "pose_noise", "pose_jump", "pose_lag", "delay_jitter", "skew", "mu_m30", "mu_p30",
         "steer_off", "servo_rate", "motor_lag", "lidar", "det10hz", "combined"]
DRIVERS = ["next", "unicorn", "mppi"]


def wilson(k, n):
    if n == 0:
        return (0, 0)
    z = 1.96
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (c - h, c + h)


root = pathlib.Path(sys.argv[1])
scen = sys.argv[2] if len(sys.argv) > 2 else None
print("| cell | driver | completed (95 % CI) | wall | obstacle | timeout | contacts c/s/side | tt lap f | tt lap map_test |")
print("|---|---|---|---|---|---|---|---|---|")
tot = collections.defaultdict(lambda: [0, 0])
for cell in CELLS:
    p = root / cell / "records.jsonl"
    if not p.exists():
        continue
    rs = [json.loads(l) for l in p.open()]
    if scen:
        rs = [r for r in rs if r["scenario"] == scen]
    for d in DRIVERS:
        v = [r for r in rs if r["driver_label"] == d]
        if not v:
            continue
        n, k = len(v), sum(r["completed"] for r in v)
        lo, hi = wilson(k, n)
        c = collections.Counter(r["crash"]["kind"] for r in v if r["crash"])
        cont = collections.Counter((r.get("race") or {}).get("contact") for r in v)
        def lap(tr):
            x = [r["lap_times_s"][0] for r in v if r["completed"] and r["scenario"] == "time_trial" and r["track"] == tr]
            return f"{statistics.median(x):.2f}" if x else "–"
        if cell != "nominal":
            tot[d][0] += k
            tot[d][1] += n
        print(f"| {cell} | {d} | {k}/{n} ({lo:.2f}–{hi:.2f}) | {c['wall']} | {c['obstacle']} | {sum(r['timeout'] for r in v)} | "
              f"{cont['caused']}/{cont['suffered']}/{cont['side']} | {lap('f')} | {lap('map_test')} |")
print()
print("| driver | completed over all perturbed cells |")
print("|---|---|")
for d in DRIVERS:
    k, n = tot[d]
    if n:
        lo, hi = wilson(k, n)
        print(f"| {d} | {k}/{n} = {k / n:.2f} ({lo:.2f}–{hi:.2f}) |")
