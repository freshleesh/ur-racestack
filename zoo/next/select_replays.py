#!/usr/bin/env python3
"""Pick episodes for the curated replay set from results/next/*/records.jsonl and print the
bench commands that re-run them with --pitwall-dir (episodes are deterministic per seed).

Usage: python3 -I zoo/next/select_replays.py > results/next/replays/make_replays.sh
"""
import json
import pathlib

import sys
R = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else "results/next")
OUT = "results/next/replays"
B = "nice -n 10 target/release/unicorn-bench --threads 4 --rollout-threads 2"


def recs(batch):
    p = R / batch / "records.jsonl"
    return [json.loads(l) for l in p.open()] if p.exists() else []


def first(rs, pred):
    for r in sorted(rs, key=lambda r: r["seed"]):
        if pred(r):
            return r
    return None


def lap(r):
    return r["lap_times_s"][0] if r["lap_times_s"] else None


cmds = []


def emit(name, why, args):
    cmds.append(f"# {name}: {why}\n{B} {args} --out {OUT}/{name}/bench --pitwall-dir {OUT}/{name}")


solo, rc, grid, mu5 = recs("solo_next"), recs("rc"), recs("grid"), recs("mu0.5_next")
base = recs("solo")

# 1. A pass at k = 0.7 on f, overlaid with the stack on the same seed.
r = first(solo, lambda r: r["driver_label"] == "next" and r["scenario"] == "opp_k0.7" and r["track"] == "f"
          and r["completed"] and r["race"]["overtakes_made"] > 0)
if r:
    emit("pass_k07_f", f"next passes the k=0.7 car (seed {r['seed']}); the stack trails it on the same seed",
         f"--drivers unicorn --driver next --scenarios opp0.7 --tracks f --seeds 1 --seed-base {r['seed']}")

# 2. Static obstacles avoided, with the stack on the same seed.
r = first(solo, lambda r: r["driver_label"] == "next" and r["scenario"] == "static_obs3" and r["track"] == "f" and r["completed"])
if r:
    emit("static_f", f"next clears three boxes (seed {r['seed']}), with the stack",
         f"--drivers unicorn --driver next --scenarios static --tracks f --seeds 1 --seed-base {r['seed']}")

# 3. Head-to-head from a grid, next starting behind the stack and winning.
r = first(grid, lambda r: r["driver_label"] == "next" and r["race"]["rival"] == "unicorn"
          and r["scenario"] in ("grid_chase", "grid2_chase") and r["race"]["final_position"] == 1 and r["track"] == "f")
if r:
    emit("h2h_grid_f", f"grid start, next behind the stack, passes and wins (seed {r['seed']}; both orders are written)",
         f"--drivers unicorn --driver next --scenarios '' --h2h 'next;unicorn' --h2h-start grid --h2h-gap 0.8 --tracks f --seeds 1 --seed-base {r['seed']}")

# 4. μ = 0.5 (drivers not told): next completes; the stack on the same seed.
r = first(mu5, lambda r: r["driver_label"] == "next" and r["completed"] and r["track"] == "f")
if r:
    emit("mu05_f", f"μ = 0.5, next completes (seed {r['seed']}); the stack and next without the filter on the same seed",
         f"--drivers unicorn --driver next --driver 'next:{{\"filter\":false}}' --scenarios tt --tracks f --seeds 1 --seed-base {r['seed']} --mu 0.5")

# 5. The safety filter saving a crash: a zoo driver crashes, the same driver behind the filter completes.
safe = recs("solo_safe") + recs("dl_safe")
basel = recs("solo") + recs("dl")
done = None
for inner in ["mpc_obs", "mppi", "unicorn", "map", "pp"]:
    lab = 'safe:{"inner":"%s"}' % inner
    for s in sorted([r for r in safe if r["driver_label"] == lab and r["completed"]], key=lambda r: r["seed"]):
        b = first(basel, lambda b: b["driver_label"] == inner and b["scenario"] == s["scenario"] and b["track"] == s["track"]
                  and b["seed"] == s["seed"] and b["crash"])
        if b:
            done = (inner, lab, s)
            break
    if done:
        break
if done:
    inner, lab, s = done
    sc = {"time_trial": "tt", "static_obs3": "static"}.get(s["scenario"], s["scenario"].replace("opp_k", "opp"))
    tr = s["track"] if s["track"] in ("f", "map_test") else "f1tenth:" + s["track"]
    emit("filter_save", f"{inner} crashes ({sc}, {s['track']}, seed {s['seed']}); behind the safety filter it completes",
         f"--drivers {inner} --driver '{lab}' --scenarios {sc} --tracks {tr} --seeds 1 --seed-base {s['seed']}")

# 6./7. Racecraft: an inside late-braking pass, and a pull-out-from-close-behind attack.
def find_pass(rs, pred):
    for r in sorted(rs, key=lambda r: r["seed"]):
        if not r["driver_label"].startswith("next") or not r.get("race") or not r["completed"]:
            continue
        for p in r["race"].get("passes", []):
            if pred(p):
                return r, p
    return None, None

# Racecraft scenarios first (a grid start from rest makes the braking-point delta meaningless).
r, p = find_pass(rc, lambda p: p["side"] == "inside" and p["location"] in ("entry", "apex")
                 and 0.3 < (p.get("braking_delta_m") or 0) < 3.0)
if r:
    sc = r["scenario"].replace("opp_k", "opp").replace("defv2_k", "def").replace("def_k", "defv1_")
    if r["scenario"].startswith(("grid", "grid2")):
        emit("inside_late_brake", f"inside pass at corner {p['location']}, braking {p['braking_delta_m']:.2f} m later than the reference (t={p['t']:.1f} s, seed {r['seed']}, vs {r['race']['rival']})",
             f"--drivers {r['race']['rival']} --driver next --scenarios '' --h2h 'next;{r['race']['rival']}' --h2h-start grid --h2h-gap 0.8 --tracks {r['track']} --seeds 1 --seed-base {r['seed']}")
    else:
        emit("inside_late_brake", f"inside pass at corner {p['location']}, braking {p['braking_delta_m']:.2f} m later than the reference (t={p['t']:.1f} s, {r['scenario']}, seed {r['seed']})",
             f"--drivers '' --driver next --scenarios {sc} --tracks {r['track']} --seeds 1 --seed-base {r['seed']}")

r, p = find_pass(rc, lambda p: (p.get("gap_median_m") or 9) < 1.4 and (p.get("gap_min_m") or 9) < 1.0)
if r:
    sc = r["scenario"].replace("opp_k", "opp").replace("defv2_k", "def").replace("def_k", "defv1_")
    emit("pullout_attack", f"follows {p['gap_median_m']:.2f} m behind (median) then pulls out and passes at {p['location']} (t={p['t']:.1f} s, {r['scenario']}, seed {r['seed']})",
         f"--drivers '' --driver next --scenarios {sc} --tracks {r['track']} --seeds 1 --seed-base {r['seed']}")

print("#!/bin/bash\n# Generated by zoo/next/select_replays.py\nset -e\ncd \"$(dirname \"$0\")/../../..\"")
print("\n".join(cmds))
