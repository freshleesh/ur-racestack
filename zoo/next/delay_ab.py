#!/usr/bin/env python3
"""Delay-estimator A/B table: python3 -I zoo/next/delay_ab.py DIR (DIR/delay<ms>/records.jsonl)."""
import collections, json, math, pathlib, statistics, sys


def wilson(k, n):
    if n == 0:
        return (0.0, 0.0)
    z = 1.96
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


root = pathlib.Path(sys.argv[1])
print("| delay [ms] | scenario | estimator | n | completed (95 % CI) | wall | contacts | lap mean ± 95 % [s] |")
print("|---|---|---|---|---|---|---|---|")
for d in sorted(root.glob("delay*"), key=lambda p: int(p.name[5:])):
    rs = [json.loads(l) for l in (d / "records.jsonl").open()]
    by = collections.defaultdict(list)
    for r in rs:
        arm = "off" if "delay_id" in r["driver_label"] else "on"
        by[(r["scenario"], arm)].append(r)
    for (sc, arm), v in sorted(by.items()):
        n = len(v)
        k = sum(r["completed"] for r in v)
        lo, hi = wilson(k, n)
        wall = sum(1 for r in v if r["crash"] and r["crash"]["kind"] == "wall")
        car = sum(1 for r in v if r["crash"] and r["crash"]["kind"] == "car")
        laps = [statistics.mean(r["lap_times_s"]) for r in v if r["completed"]]
        lap = ""
        if len(laps) > 1:
            m, sd = statistics.mean(laps), statistics.stdev(laps)
            lap = f"{m:.2f} ± {1.96 * sd / math.sqrt(len(laps)):.2f}"
        print(f"| {d.name[5:]} | {sc} | {arm} | {n} | {k} ({lo:.2f}–{hi:.2f}) | {wall} | {car} | {lap} |")
