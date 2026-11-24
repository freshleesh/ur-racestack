"""Scores a tuning round: per driver label, completion over all (track, scenario, seed)
runs, and mean lap time / track estimate over completed laps. Reads summary.csv only.
Usage: python3 -I zoo/score_tuning.py results/zoo/stage2/tuning/<round>/summary.csv"""
import csv, sys
from collections import defaultdict
rows = list(csv.DictReader(open(sys.argv[1])))
agg = defaultdict(lambda: [0, 0, [], {}])
for r in rows:
    a = agg[r['driver']]
    n = int(r['runs']); done = round(float(r['completion_rate']) * n)
    a[0] += done; a[1] += n
    if r['lap_mean_s']:
        a[2].append(float(r['lap_mean_s']) / float(r['est_lap_time_s']))
    a[3][(r['track'], r['scenario'])] = f"{done}/{n}"
cells = sorted({k for a in agg.values() for k in a[3]})
print("| driver | done | lap/est | " + " | ".join(f"{t} {s}" for t, s in cells) + " |")
print("|---" * (3 + len(cells)) + "|")
for d, a in sorted(agg.items(), key=lambda kv: (-kv[1][0] / kv[1][1], sum(kv[1][2]) / max(len(kv[1][2]), 1))):
    ratio = sum(a[2]) / len(a[2]) if a[2] else float('nan')
    print(f"| {d} | {a[0]}/{a[1]} | {ratio:.3f} | " + " | ".join(a[3].get(c, '') for c in cells) + " |")
