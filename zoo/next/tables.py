#!/usr/bin/env python3
"""Markdown tables for docs/next/RESULTS.md from results/next/<batch>/records.jsonl.

Usage: python3 -I zoo/next/tables.py results/next > results/next/tables.md
Reads only the bench's JSON records.
"""
import collections
import json
import pathlib
import statistics
import sys

ROOT = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else "results/next")


def _read(batch):
    p = ROOT / batch / "records.jsonl"
    if not p.exists():
        return []
    return [json.loads(l) for l in p.open()]


def is_next(label):
    return label is not None and label.startswith("next")


def load(batch):
    """Phase-1 records of `batch`; if `<batch>_next` exists, its `next` rows replace the
    phase-1 `next` rows (the final build), and baselines stay from phase 1."""
    base = _read(batch)
    new = _read(batch + "_next")
    if not new:
        return base
    rival = lambda r: (r.get("race") or {}).get("rival")
    keep = [r for r in base if not is_next(r["driver_label"]) and not is_next(rival(r))]
    add = [r for r in new if is_next(r["driver_label"]) or is_next(rival(r))]
    return keep + add


def load_all(batch):
    """`load`, then `<batch>_safe` replaces the `safe(...)` rows (final filter build)."""
    recs = load(batch)
    safe = _read(batch + "_safe")
    if safe:
        recs = [r for r in recs if not r["driver_label"].startswith("safe")] + safe
    return recs


def short(label):
    return label.replace('safe:{"inner":"', "safe(").replace('"}', ")").replace('next:{"filter":false}', "next (no filter)")


def cell(rs, opp=False):
    n = len(rs)
    done = [r for r in rs if r["completed"]]
    crash = collections.Counter(r["crash"]["kind"][0] for r in rs if r["crash"])
    to = sum(1 for r in rs if r["timeout"])
    s = f"{len(done)}/{n}"
    if done:
        laps = [statistics.mean(r["lap_times_s"]) for r in done]
        s += f" · {statistics.mean(laps):.2f}"
    bad = "/".join(f"{k}{v}" for k, v in sorted(crash.items()))
    if bad:
        s += f" · {bad}"
    if to:
        s += f" · t{to}"
    if opp:
        passes = [((r.get("race") or {}).get("overtakes_made") or 0) for r in rs]
        if any(passes):
            s += f" · P{statistics.mean(passes):.1f}"
    return s


def solo_table(recs, title):
    out = [f"### {title}\n",
           "Cells: completed/n · mean lap [s] (opponent runs: mean of the 3 laps) · crashes w(all)/c(ar)/o(bstacle) · t = timeouts · P = mean passes.\n"]
    scen = sorted({r["scenario"] for r in recs}, key=lambda s: ["time_trial", "static_obs3", "opp_k0.5", "opp_k0.6", "opp_k0.7"].index(s) if s in ["time_trial", "static_obs3", "opp_k0.5", "opp_k0.6", "opp_k0.7"] else 9)
    tracks = list(dict.fromkeys(r["track"] for r in recs))
    drivers = list(dict.fromkeys(r["driver_label"] for r in recs))
    cols = [(t, s) for t in tracks for s in scen]
    by = collections.defaultdict(list)
    for r in recs:
        by[(r["driver_label"], r["track"], r["scenario"])].append(r)
    out.append("| driver | " + " | ".join(f"{t} {s.replace('time_trial','tt').replace('static_obs3','static').replace('opp_k','k')}" for t, s in cols) + " |")
    out.append("|---" * (len(cols) + 1) + "|")
    for d in drivers:
        row = [cell(by[(d, t, s)], s.startswith("opp")) if by[(d, t, s)] else "—" for t, s in cols]
        out.append(f"| {short(d)} | " + " | ".join(row) + " |")
    return "\n".join(out) + "\n"


def totals(recs, title):
    out = [f"### {title}\n", "| driver | runs | completed | wall | car | obstacle | timeouts | filter override ticks / 1000 |", "|---|---|---|---|---|---|---|---|"]
    by = collections.defaultdict(list)
    for r in recs:
        by[r["driver_label"]].append(r)
    for d, rs in by.items():
        c = collections.Counter(r["crash"]["kind"] for r in rs if r["crash"])
        ticks = sum((r.get("driver_stats") or {}).get("ticks", 0) for r in rs)
        iv = sum((r.get("driver_stats") or {}).get("interventions", 0) for r in rs)
        rate = f"{1000 * iv / ticks:.1f}" if ticks else "—"
        out.append(f"| {short(d)} | {len(rs)} | {sum(r['completed'] for r in rs)} | {c['wall']} | {c['car']} | {c['obstacle']} | {sum(r['timeout'] for r in rs)} | {rate} |")
    return "\n".join(out) + "\n"


def opp_table(recs, title):
    out = [f"### {title}\n", "| driver | k | runs | completed | passed (≥1) | mean passes | median time-to-pass [s] | contacts caused / suffered / side | wall crashes |", "|---|---|---|---|---|---|---|---|---|"]
    by = collections.defaultdict(list)
    for r in recs:
        if r["scenario"].startswith("opp"):
            by[(r["driver_label"], r["scenario"])].append(r)
    for (d, s), rs in sorted(by.items(), key=lambda x: (x[0][0], x[0][1])):
        races = [r.get("race") or {} for r in rs]
        passed = sum(1 for x in races if (x.get("overtakes_made") or 0) > 0)
        ttp = [x["time_to_overtake_s"] for x in races if x.get("time_to_overtake_s") is not None]
        cont = collections.Counter(x.get("contact") for x in races if x.get("contact"))
        wall = sum(1 for r in rs if r["crash"] and r["crash"]["kind"] == "wall")
        out.append(f"| {short(d)} | {s[5:]} | {len(rs)} | {sum(r['completed'] for r in rs)} | {passed} | {statistics.mean([(x.get('overtakes_made') or 0) for x in races]):.1f} | {statistics.median(ttp):.1f} | {cont['caused']} / {cont['suffered']} / {cont['side']} | {wall} |" if ttp else
                   f"| {short(d)} | {s[5:]} | {len(rs)} | {sum(r['completed'] for r in rs)} | {passed} | {statistics.mean([(x.get('overtakes_made') or 0) for x in races]):.1f} | — | {cont['caused']} / {cont['suffered']} / {cont['side']} | {wall} |")
    return "\n".join(out) + "\n"


def h2h_table(recs):
    out = ["### Head-to-head (3 laps, 4 m start gap, each pairing from both orders)\n",
           "| A | B | races | A wins (from behind) | B wins (from behind) | passes A/B | contacts caused A/B/side | solo crashes A/B |", "|---|---|---|---|---|---|---|---|"]
    by = collections.defaultdict(list)
    for r in recs:
        rv = (r.get("race") or {}).get("rival")
        by[(r["driver_label"], rv)].append(r)
    for (a, b), rs in by.items():
        aw = sum(1 for r in rs if r["race"]["final_position"] == 1)
        awb = sum(1 for r in rs if r["race"]["final_position"] == 1 and not r["race"]["ego_started_ahead"])
        bw = len(rs) - aw
        bwb = sum(1 for r in rs if r["race"]["final_position"] == 2 and r["race"]["ego_started_ahead"])
        pa = sum(r["race"]["overtakes_made"] for r in rs)
        pb = sum(r["race"]["overtakes_suffered"] for r in rs)
        cc = collections.Counter(r["race"].get("contact") for r in rs if r["race"].get("contact"))
        sa = sum(1 for r in rs if r["crash"] and r["crash"]["kind"] != "car")
        sb = sum(1 for r in rs if r["race"].get("rival_crash") and r["race"]["rival_crash"] != "car")
        out.append(f"| {short(a)} | {short(b)} | {len(rs)} | {aw} ({awb}) | {bw} ({bwb}) | {pa}/{pb} | {cc['caused']}/{cc['suffered']}/{cc['side']} | {sa}/{sb} |")
    return "\n".join(out) + "\n"


def mu_table():
    rows = collections.defaultdict(dict)
    for mu in ["1.0", "0.7", "0.5"]:
        for r in load(f"mu{mu}"):
            rows[r["driver_label"]].setdefault(mu, []).append(r)
    out = ["### μ sweep (time trial, f + map_test + Oschersleben, seeds 3000–3009; drivers keep μ = 1.0489)\n",
           "| driver | μ 1.0 | μ 0.7 | μ 0.5 |", "|---|---|---|---|"]
    for d, m in rows.items():
        out.append(f"| {short(d)} | " + " | ".join(cell(m.get(mu, [])) if m.get(mu) else "—" for mu in ["1.0", "0.7", "0.5"]) + " |")
    return "\n".join(out) + "\n"


def racecraft_table(recs, title):
    out = [f"### {title}\n",
           "Per driver and scenario: runs · completed · passes (runs with ≥1) · where (entry/apex/exit/straight) · side (inside/outside) · "
           "median following gap before the pass [m] · median braking point vs the reference profile [m later, entry/apex passes] · "
           "median minimum lateral separation [m] · contacts caused/suffered/side.\n",
           "| driver | scenario | runs | done | passes (runs) | entry/apex/exit/straight | inside/outside | gap [m] | brake Δ [m] | min lat sep [m] | contacts c/s/side |",
           "|---|---|---|---|---|---|---|---|---|---|---|"]
    by = collections.defaultdict(list)
    for r in recs:
        if r.get("race"):
            by[(r["driver_label"], r["scenario"])].append(r)
    med = lambda v: f"{statistics.median(v):.2f}" if v else "—"
    for (d, sc), rs in sorted(by.items()):
        ps = [p for r in rs for p in r["race"].get("passes", [])]
        loc = collections.Counter(p["location"] for p in ps)
        side = collections.Counter(p["side"] for p in ps)
        gaps = [p["gap_median_m"] for p in ps if p.get("gap_median_m") is not None]
        brk = [p["braking_delta_m"] for p in ps if p.get("braking_delta_m") is not None]
        sep = [p["min_lateral_sep_m"] for p in ps if p.get("min_lateral_sep_m") is not None]
        cont = collections.Counter(r["race"].get("contact") for r in rs if r["race"].get("contact"))
        runs_p = sum(1 for r in rs if r["race"]["overtakes_made"] > 0)
        out.append(f"| {short(d)} | {sc} | {len(rs)} | {sum(r['completed'] for r in rs)} | {len(ps)} ({runs_p}) | "
                   f"{loc['entry']}/{loc['apex']}/{loc['exit']}/{loc['straight']} | {side['inside']}/{side['outside']} | "
                   f"{med(gaps)} | {med(brk)} | {med(sep)} | {cont['caused']}/{cont['suffered']}/{cont['side']} |")
    return "\n".join(out) + "\n"


if __name__ == "__main__":
    for b, title in [("solo", "Stack maps f and map_test (seeds 0–9)"),
                     ("dl", "Held-out downloaded tracks Oschersleben and Montreal (seeds 0–9)"),
                     ("gen", "Downloaded tracks with globalplan racelines, IMS and Hockenheim (seeds 0–9)")]:
        recs = load_all(b)
        if recs:
            print(solo_table(recs, title))
            print(totals(recs, title + ": totals"))
            print(opp_table(recs, title + ": slow opponent"))
    h = load("h2h")
    if h:
        print(h2h_table(h))
    print(mu_table())
    rc = load("rc")
    if rc:
        print(solo_table(rc, "Racecraft: near-equal-pace and defending opponents (seeds 0–9, 3 laps)"))
        print(racecraft_table(rc, "Racecraft: pass details"))
    g = load("grid")
    if g:
        print(h2h_table(g).replace("Head-to-head (3 laps, 4 m start gap", "Grid start (3 laps, 0.8 m stagger, ±0.3 m"))
        print(racecraft_table(g, "Grid start: pass details"))
    for b in ["solo", "dl"]:
        rr = [r for r in load(b) if r.get("race")]
        if rr:
            print(racecraft_table(rr, f"{b}: pass details (slow opponents)"))
