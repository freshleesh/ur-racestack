#!/usr/bin/env python3
"""Before/after comparison of `next` for an improvement round.

Usage: python3 -I zoo/next/round_cmp.py BEFORE_DIR AFTER_DIR
Each dir holds bench outputs (*/records.jsonl). Only the `next` driver's records are compared.
Prints per-scenario counts and totals with 95 % Wilson intervals on completion.
"""
import collections, json, math, pathlib, statistics, sys


def wilson(k, n):
    if n == 0:
        return (0, 0)
    z = 1.96
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (c - h, c + h)


def load(d):
    out = []
    for f in pathlib.Path(d).glob("*/records.jsonl"):
        out += [json.loads(l) for l in f.open()]
    out = [r for r in out if r["driver_label"] == "next"]
    # Normalise versioned scenario ids so rounds line up (the versions are reported by the
    # caller): grid2_* -> grid_*, defv2_k* -> def_k*.
    for r in out:
        sc = r["scenario"]
        if sc.startswith("grid2_"):
            r["scenario"] = "grid_" + sc[6:]
        elif sc.startswith("defv2_"):
            r["scenario"] = "def_" + sc[6:]
    return out


def pass_cost(r):
    """Per-pass time loss of one race: for each lap with a pass (lap 1, from rest, is left
    out), its time minus the median clear lap, summed and divided by the passes in those
    laps. None without clear laps or passes."""
    laps = r.get("lap_times_s") or []
    passes = [p["t"] for p in ((r.get("race") or {}).get("passes") or [])]
    if len(laps) < 3 or not passes:
        return None
    t, spans = 0.0, []
    for lt in laps:
        spans.append((t, t + lt, lt))
        t += lt
    spans = spans[1:]
    with_p = [(lt, sum(a <= pt < b for pt in passes)) for a, b, lt in spans]
    clear = [lt for lt, n in with_p if n == 0]
    hit = [(lt, n) for lt, n in with_p if n > 0]
    if not clear or not hit:
        return None
    med = statistics.median(clear)
    return sum(lt - med for lt, _ in hit) / sum(n for _, n in hit)


def agg(rs):
    by = collections.defaultdict(list)
    for r in rs:
        by[r["scenario"]].append(r)
    by["TOTAL"] = rs
    res = {}
    for k, v in by.items():
        c = collections.Counter(r["crash"]["kind"] for r in v if r["crash"])
        cont = collections.Counter((r.get("race") or {}).get("contact") for r in v if (r.get("race") or {}).get("contact"))
        laps = [r["lap_times_s"][0] for r in v if r["completed"] and r["scenario"] == "time_trial"]
        wins = sum(1 for r in v if r.get("race") and r["race"]["final_position"] == 1 and r["scenario"].startswith(("h2h", "grid")))
        res[k] = dict(n=len(v), done=sum(r["completed"] for r in v), wall=c["wall"], obstacle=c["obstacle"],
                      caused=cont["caused"], suffered=cont["suffered"], side=cont["side"],
                      timeouts=sum(r["timeout"] for r in v),
                      passes=sum((r.get("race") or {}).get("overtakes_made", 0) for r in v),
                      wins=wins, lap=statistics.mean(laps) if laps else None,
                      pcost=[c for c in map(pass_cost, v) if c is not None])
    return res


a, b = agg(load(sys.argv[1])), agg(load(sys.argv[2]))
print("| scenario | n | completed before → after | wall | obstacle | contacts caused/suffered/side | timeouts | passes | h2h wins | tt lap | pass cost [s] |")
print("|---|---|---|---|---|---|---|---|---|---|---|")
for k in sorted(set(a) | set(b), key=lambda k: (k == "TOTAL", k)):
    x, y = a.get(k), b.get(k)
    if not x or not y:
        continue
    lo, hi = wilson(y["done"], y["n"])
    lap = f"{x['lap']:.2f} → {y['lap']:.2f}" if x["lap"] and y["lap"] else ""
    pc = (f"{statistics.mean(x['pcost']):.2f} (n {len(x['pcost'])}) → {statistics.mean(y['pcost']):.2f} (n {len(y['pcost'])})"
          if x["pcost"] and y["pcost"] else "")
    print(f"| {k} | {y['n']} | {x['done']} → **{y['done']}** ({lo:.2f}–{hi:.2f}) | {x['wall']} → {y['wall']} | {x['obstacle']} → {y['obstacle']} | "
          f"{x['caused']}/{x['suffered']}/{x['side']} → {y['caused']}/{y['suffered']}/{y['side']} | {x['timeouts']} → {y['timeouts']} | "
          f"{x['passes']} → {y['passes']} | {x['wins']} → {y['wins']} | {lap} | {pc} |")
