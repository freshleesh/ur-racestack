"""Condenses a unicorn-bench summary.csv into per-scenario tables (done/runs · lap mean ·
crashes wall/car/obstacle · timeouts) with tracks as columns. Data only; no code is loaded
from the results directory. Usage: python3 -I zoo/condense.py <summary.csv> [scenario ...]"""
import csv, sys
rows = list(csv.DictReader(open(sys.argv[1])))
tracks = []
for r in rows:
    if r['track'] not in tracks:
        tracks.append(r['track'])
scen = sys.argv[2:] or sorted({r['scenario'] for r in rows})
drivers = []
for r in rows:
    if r['driver'] not in drivers:
        drivers.append(r['driver'])
for sc in scen:
    print(f"\n#### {sc}\n")
    print("| driver | " + " | ".join(tracks) + " |")
    print("|---" * (len(tracks) + 1) + "|")
    for d in drivers:
        cells = []
        for t in tracks:
            m = [x for x in rows if x['driver'] == d and x['scenario'] == sc and x['track'] == t]
            if not m:
                cells.append("n/a")
                continue
            r = m[0]
            n = round(float(r['completion_rate']) * int(r['runs']))
            lap = f"{float(r['lap_mean_s']):.2f}" if r['lap_mean_s'] else "—"
            cr = "/".join(r[k] for k in ('crash_wall', 'crash_car', 'crash_obstacle'))
            extra = f" t{r['timeouts']}" if r['timeouts'] != '0' else ""
            ot = f" P{float(r['overtakes_mean']):.1f}" if r.get('overtakes_mean') else ""
            cells.append(f"{n}/{r['runs']} · {lap} · {cr}{extra}{ot}")
        if any(c != "n/a" for c in cells):
            print(f"| {d} | " + " | ".join(cells) + " |")
