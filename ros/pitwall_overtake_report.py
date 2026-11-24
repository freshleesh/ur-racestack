#!/usr/bin/env python3
"""Overtake analysis of recorded UR Pitwall live streams (JSON lines from
`ur-pitwall record` / `view_race.sh --record`). Data only; standard library only.

For each file: when (if ever) the ego passes the opponent by Frenet s ordering, how long
from first being within 3 m behind to the pass, how much of the run had an avoidance
spline, the state-machine time split and OVERTAKE entries, and the lap times.

Usage: python3 -I ros/pitwall_overtake_report.py results/pitwall/live/*.jsonl
"""
import json, sys
from collections import Counter

def wrap(g, L):
    g = g % L
    return g - L if g > L / 2 else g

def analyse(path):
    L = None; ego = []; opp = {}; stack = []; laps = []; coll = []
    for line in open(path):
        line = line.strip()
        if not line:
            continue
        m = json.loads(line)
        t = m.get("type")
        if t == "track" and m.get("length"):
            L = m["length"]
        elif t == "car" and m["car"] == "ego":
            ego.append((m["t"], m["s"], m["vx"]))
        elif t == "car" and m["car"] == "opp":
            opp[round(m["t"], 2)] = m["s"]
        elif t == "stack":
            stack.append((m["t"], m["state"], len(m.get("avoid") or []) > 0))
        elif t == "event" and m["kind"] == "lap":
            laps.append((m["t"], m.get("value")))
        elif t == "event" and m["kind"] == "collision":
            coll.append((m["t"], m["text"]))
    if not ego or L is None:
        return {"file": path, "error": "no data"}
    t0 = ego[0][0]
    opp_t = sorted(opp.items())
    def opp_at(t):
        lo, hi = 0, len(opp_t)
        while lo < hi:
            mid = (lo + hi) // 2
            if opp_t[mid][0] <= t: lo = mid + 1
            else: hi = mid
        return opp_t[lo - 1][1] if lo else None
    gaps = []
    for t, s, v in ego:
        o = opp_at(t)
        if o is not None:
            gaps.append((t, wrap(o - s, L), v))
    # Pass: gap from > +0.3 (opponent ahead) to < -0.3 (ego ahead) while close, held 2 s.
    passes = []; side = None; first_close = None
    for i, (t, g, v) in enumerate(gaps):
        if abs(g) > 10: continue
        if 0 < g < 3 and first_close is None: first_close = t
        now = True if g < -0.3 else False if g > 0.3 else None
        if now is None: continue
        if side is False and now is True:
            held = all(gg < 0.3 for tt, gg, _ in gaps[i:] if tt - t < 2.0 and abs(gg) < 10)
            if held: passes.append(t)
        side = now
    states = Counter(); ot_entries = 0; prev = None; avoid_t = 0.0
    for k, (t, st, av) in enumerate(stack):
        dt = (stack[k + 1][0] - t) if k + 1 < len(stack) else 0.1
        states[st or "?"] += dt
        if av: avoid_t += dt
        if st == "OVERTAKE" and prev != "OVERTAKE": ot_entries += 1
        prev = st
    total = sum(states.values()) or 1
    return {
        "file": path,
        "duration_s": round(ego[-1][0] - t0, 1),
        "first_within_3m_behind_s": None if first_close is None else round(first_close - t0, 1),
        "passes_at_s": [round(p - t0, 1) for p in passes],
        "time_to_pass_s": None if not passes or first_close is None else round(passes[0] - first_close, 1),
        "overtake_entries": ot_entries,
        "state_share": {k: round(v / total, 3) for k, v in states.most_common()},
        "avoid_spline_share": round(avoid_t / total, 3),
        "laps": [round(v, 2) for _, v in laps if v],
        "collisions": [(round(t - t0, 1), x) for t, x in coll],
        "final_gap_m": round(gaps[-1][1], 2) if gaps else None,
    }

if __name__ == "__main__":
    for p in sys.argv[1:]:
        print(json.dumps(analyse(p), indent=1))


def episodes(path):
    """OVERTAKE episodes: start, duration, gap at entry/exit, mean ego and opponent speed."""
    L = None; ego = []; opp = []; stack = []
    for line in open(path):
        line = line.strip()
        if not line:
            continue
        m = json.loads(line)
        if m.get("type") == "track" and m.get("length"):
            L = m["length"]
        elif m.get("type") == "car":
            (ego if m["car"] == "ego" else opp).append((m["t"], m["s"], m["vx"]))
        elif m.get("type") == "stack":
            stack.append((m["t"], m["state"]))
    import bisect
    ot = [o[0] for o in opp]
    def at(t):
        i = bisect.bisect_right(ot, t) - 1
        return opp[i] if i >= 0 else None
    et = [e[0] for e in ego]
    def eat(t):
        i = bisect.bisect_right(et, t) - 1
        return ego[i] if i >= 0 else None
    out = []; k = 0
    while k < len(stack):
        if stack[k][1] != "OVERTAKE":
            k += 1; continue
        j = k
        while j < len(stack) and stack[j][1] == "OVERTAKE":
            j += 1
        a, b = stack[k][0], stack[j][0] if j < len(stack) else stack[-1][0]
        nxt = stack[j][1] if j < len(stack) else "end"
        e0, e1, o0, o1 = eat(a), eat(b), at(a), at(b)
        if e0 and e1 and o0 and o1:
            g0, g1 = wrap(o0[1] - e0[1], L), wrap(o1[1] - e1[1], L)
            ev = [e[2] for e in ego if a <= e[0] <= b]
            ov = [o[2] for o in opp if a <= o[0] <= b]
            out.append({"t": round(a - ego[0][0], 1), "dur": round(b - a, 2), "gap_in": round(g0, 2), "gap_out": round(g1, 2),
                        "ego_v": round(sum(ev) / max(len(ev), 1), 2), "opp_v": round(sum(ov) / max(len(ov), 1), 2), "exit_to": nxt})
        k = j
    return out
