#!/usr/bin/env python3
"""Live-run covariance check from ros/slam_live_monitor.py's live_stream.csv (slam rows carry the
published pose.covariance; truth rows are the simulator's /car_state/odom). Per run: 2D NEES
(mean, fraction > 4 = outside the 2σ ellipse; consistent: ≈2 and ≈13.5 %) split into straights and
corners by the raceline curvature at the nearest waypoint (|κ| < 0.1 1/m = straight), and where the
max position error occurs (s on the raceline, straight/corner, along/lateral split, the published
σ_along/σ_lat there and its NEES).
Usage: nees_live.py global_waypoints.json run_dir [run_dir ...]"""
import bisect, csv, json, math, sys

wp = json.load(open(sys.argv[1]))['global_traj_wpnts_iqp']['wpnts']
W = [(w['x_m'], w['y_m'], w['s_m'], w['kappa_radpm']) for w in wp]

def nearest(x, y):
    return min(W, key=lambda w: (w[0] - x) ** 2 + (w[1] - y) ** 2)

T = [12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262]
agg = {'straight': [], 'corner': []}; runs = []
for d in sys.argv[2:]:
    tr, sl = [], []
    for r in csv.DictReader(open(d + '/live_stream.csv')):
        (tr if r['kind'] == 'truth' else sl).append(r)
    tt = [float(r['stamp']) for r in tr]
    res = {'straight': [], 'corner': []}; worst = None; started = False
    for r in sl:
        t = float(r['stamp']); i = bisect.bisect_left(tt, t)
        j = min((k for k in (i - 1, i) if 0 <= k < len(tt)), key=lambda k: abs(tt[k] - t), default=None)
        if j is None or abs(tt[j] - t) > 0.01:
            continue
        q = tr[j]; tx, ty, th = float(q['x']), float(q['y']), float(q['yaw'])
        if float(q['vx']) > 0.5:
            started = True
        if not started:
            continue  # standstill before the race start: not the case being validated
        a, b, c = float(r['cxx']), float(r['cxy']), float(r['cyy']); det = a * c - b * b
        if det <= 0:
            continue
        ex, ey = float(r['x']) - tx, float(r['y']) - ty
        nees = (c * ex * ex - 2 * b * ex * ey + a * ey * ey) / det
        w = nearest(tx, ty); kind = 'straight' if abs(w[3]) < 0.1 else 'corner'
        res[kind].append(nees)
        e = math.hypot(ex, ey)
        if worst is None or e > worst['err_m']:
            ch, sh = math.cos(th), math.sin(th)
            worst = {'t': t, 'err_m': e, 's_m': w[2], 'kind': kind, 'kappa': w[3],
                     'along_m': ex * ch + ey * sh, 'lat_m': -ex * sh + ey * ch,
                     'sigma_along_m': (ch * ch * a + 2 * ch * sh * b + sh * sh * c) ** .5,
                     'sigma_lat_m': (sh * sh * a - 2 * ch * sh * b + ch * ch * c) ** .5, 'nees': nees}
    out = {'run': d}
    for k, v in res.items():
        if v:
            out[k] = {'n': len(v), 'mean': sum(v) / len(v), 'frac_gt4': sum(x > 4 for x in v) / len(v)}
            agg[k].append(out[k])
    allv = res['straight'] + res['corner']
    out['mean'] = sum(allv) / max(1, len(allv)); out['frac_gt4'] = sum(x > 4 for x in allv) / max(1, len(allv))
    out['max'] = worst; runs.append(out)
    print(json.dumps(out))
def ci(v):
    m = sum(v) / len(v)
    if len(v) < 2:
        return m, float('nan')
    sd = (sum((x - m) ** 2 for x in v) / (len(v) - 1)) ** .5
    return m, T[len(v) - 2] * sd / len(v) ** .5
summ = {k: {'mean_nees': ci([x['mean'] for x in v]), 'frac_gt4': ci([x['frac_gt4'] for x in v])} for k, v in agg.items() if v}
summ['all'] = {'mean_nees': ci([r['mean'] for r in runs]), 'frac_gt4': ci([r['frac_gt4'] for r in runs])}
print(json.dumps({'n_runs': len(runs), **summ}))
