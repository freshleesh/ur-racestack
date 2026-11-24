#!/usr/bin/env python3
"""Per-pass time loss of `next`, per bench output directory.

Usage: python3 -I zoo/next/pass_cost.py LABEL=DIR [LABEL=DIR ...]
Each DIR holds bench outputs (*/records.jsonl, or records.jsonl itself).
The pass cost of a race is the time of each lap containing a pass, minus the median clear
lap, divided by the passes in those laps. Lap 1, from rest, is left out. The script prints
the mean with a 95 % interval over races, plus completion, passes and the median clear lap.
"""
import json, math, pathlib, statistics, sys

sys.path.insert(0, str(pathlib.Path(__file__).parent))
from round_cmp import pass_cost  # noqa: E402


def load(d):
    d = pathlib.Path(d)
    files = [d / "records.jsonl"] if (d / "records.jsonl").exists() else list(d.glob("*/records.jsonl"))
    out = []
    for f in files:
        out += [json.loads(l) for l in f.open()]
    return [r for r in out if r["driver_label"] == "next"]


print("| build | races | completed | passes | pass cost mean [s] (95 % CI) | median clear lap [s] |")
print("|---|---|---|---|---|---|")
for arg in sys.argv[1:]:
    label, d = arg.split("=", 1)
    rs = load(d)
    costs = [c for c in map(pass_cost, rs) if c is not None]
    clear = []
    for r in rs:
        laps = r.get("lap_times_s") or []
        passes = [p["t"] for p in ((r.get("race") or {}).get("passes") or [])]
        t = 0.0
        for k, lt in enumerate(laps):
            if k > 0 and not any(t <= pt < t + lt for pt in passes):
                clear.append(lt)
            t += lt
    if costs:
        m = statistics.mean(costs)
        h = 1.96 * statistics.stdev(costs) / math.sqrt(len(costs)) if len(costs) > 1 else float("nan")
        cs = f"{m:.2f} ({m - h:.2f}–{m + h:.2f}), n {len(costs)}"
    else:
        cs = "–"
    passes = sum((r.get("race") or {}).get("overtakes_made", 0) for r in rs)
    print(f"| {label} | {len(rs)} | {sum(r['completed'] for r in rs)} | {passes} | {cs} | "
          f"{statistics.median(clear):.2f} |" if clear else f"| {label} | {len(rs)} | – | {passes} | {cs} | – |")
