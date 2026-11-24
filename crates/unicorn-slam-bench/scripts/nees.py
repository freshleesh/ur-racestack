#!/usr/bin/env python3
"""2D position NEES of localization runs: e^T Σ^-1 e per pose (truth from the .usds), split into
straights and corners by the true path curvature (|yaw rate| / speed < 0.1 1/m = straight,
i.e. radius > 10 m). Consistent covariance: mean NEES ≈ 2, ≈13.5 % of poses outside the 2σ
ellipse (NEES > 4). Usage: nees.py run1.usds:traj1.csv:scores1.csv [...]  (reads our own files)"""
import bisect, csv, json, math, struct, sys

def truth(usds):
    b = open(usds, 'rb').read(); n = struct.unpack_from('<I', b, 8)[0]; p = 12 + n
    c = struct.unpack_from('<Q', b, p)[0]; p += 8
    for _ in range(c):
        nb = struct.unpack_from('<dfffI', b, p)[4]; p += 24 + 4 * nb
    for sz in (32, 48):
        c = struct.unpack_from('<Q', b, p)[0]; p += 8 + sz * c
    c = struct.unpack_from('<Q', b, p)[0]; p += 8
    return [struct.unpack_from('<4d', b, p + 32 * i) for i in range(c)]

def interp(tr, ts, t):
    i = min(max(bisect.bisect_left(ts, t), 1), len(tr) - 1)
    a, b = tr[i - 1], tr[i]; u = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0
    return a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), i

out = {'straight': [], 'corner': []}; per_run = []
for arg in sys.argv[1:]:
    usds, traj, scores = arg.split(':')
    tr = truth(usds); ts = [x[0] for x in tr]
    est = {round(float(r['t']), 4): r for r in csv.DictReader(open(traj))}
    run = []
    for r in csv.DictReader(open(scores)):
        t = float(r['t']); e = est.get(round(t, 4))
        if e is None or t < ts[0] or t > ts[-1]:
            continue
        x, y, i = interp(tr, ts, t)
        a, b2, d = float(r['cxx']), float(r['cxy']), float(r['cyy'])
        det = a * d - b2 * b2
        if det <= 0:
            continue
        ex, ey = float(e['x']) - x, float(e['y']) - y
        nees = (d * ex * ex - 2 * b2 * ex * ey + a * ey * ey) / det
        j = min(i + 2, len(tr) - 1); k = max(i - 2, 0)
        dt = tr[j][0] - tr[k][0]; ds = math.hypot(tr[j][1] - tr[k][1], tr[j][2] - tr[k][2])
        dth = abs((tr[j][3] - tr[k][3] + math.pi) % (2 * math.pi) - math.pi)
        kappa = dth / ds if ds > 1e-3 else 0.0
        kind = 'straight' if kappa < 0.1 else 'corner'
        out[kind].append(nees); run.append(nees)
    per_run.append(sum(run) / max(1, len(run)))
T = [12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228, 2.201, 2.179, 2.160, 2.145]
def summ(v):
    v = sorted(v); n = len(v)
    return {'n': n, 'mean': sum(v) / n, 'median': v[n // 2], 'frac_outside_2sigma': sum(x > 4 for x in v) / n}
m = sum(per_run) / len(per_run); sd = (sum((x - m) ** 2 for x in per_run) / max(1, len(per_run) - 1)) ** .5
res = {k: summ(v) for k, v in out.items() if v}
res['runs'] = {'n': len(per_run), 'mean_of_run_means': m, 'ci95': T[len(per_run) - 2] * sd / len(per_run) ** .5 if len(per_run) > 1 else None}
print(json.dumps(res))
