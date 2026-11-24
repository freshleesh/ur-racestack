"""Robustness table: per driver and condition, completed/runs over all tracks and the mean
lap-time ratio to the same driver's nominal lap on the same track (completed laps only).
Reads results/zoo/stage3/robust/<cond>/summary.csv. Usage: python3 -I zoo/robust_table.py"""
import csv, os
base = "results/zoo/stage3/robust"
conds = ["nominal", "mu1.0", "mu0.7", "mu0.5", "obsnoise0.05", "obsnoise0.10", "delay20", "delay40", "ctrl25", "noise0.05", "noise0.10"]
data = {}
for c in conds:
    p = f"{base}/{c}/summary.csv"
    if os.path.exists(p):
        data[c] = {(r["driver"], r["track"]): r for r in csv.DictReader(open(p))}
drivers = []
for k in data.get("nominal", {}):
    if k[0] not in drivers:
        drivers.append(k[0])
def short(d):
    return "tinylidarnet" if d.startswith("tinylidarnet") else "ppo" if d.startswith("ppo") else d
print("| driver | " + " | ".join(c for c in conds if c in data) + " |")
print("|---" * (1 + len(data)) + "|")
for d in drivers:
    cells = []
    for c in conds:
        if c not in data:
            continue
        done = n = 0; ratios = []
        for (dd, t), r in data[c].items():
            if dd != d:
                continue
            done += round(float(r["completion_rate"]) * int(r["runs"])); n += int(r["runs"])
            nom = data["nominal"].get((d, t))
            if r["lap_mean_s"] and nom and nom["lap_mean_s"]:
                ratios.append(float(r["lap_mean_s"]) / float(nom["lap_mean_s"]))
        rt = f" ×{sum(ratios)/len(ratios):.2f}" if ratios else ""
        cells.append(f"{done}/{n}{rt}")
    print(f"| {short(d)} | " + " | ".join(cells) + " |")
