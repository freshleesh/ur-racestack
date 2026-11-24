#!/usr/bin/env python3
"""SLAM mode (no prior map) on the real 1111 runs: trajectory error at V against the GT.

For each run two trajectories of examples/real_loc.rs --method slam-map:
- final: the optimized node poses after the last optimization (<run>.csv);
- online: the pose of each scan as known at that time (<run>.online.csv).
Two alignments, both rigid SE(2) (the map frame of a SLAM run is arbitrary):
- aligned: least squares over the whole run (the usual ATE);
- anchored: the first estimate placed on the GT at its time (drift from the start).
Writes per_run_slam_map.csv and prints a per-group summary.
"""
import argparse, csv, json, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import real1111_common as C  # noqa: E402


def align_se2(e, g):
    me, mg = e.mean(0), g.mean(0)
    a, b = e - me, g - mg
    sxx = (a * b).sum()
    sxy = (a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum()
    th = np.arctan2(sxy, sxx)
    c, s = np.cos(th), np.sin(th)
    t = mg - np.array([c * me[0] - s * me[1], s * me[0] + c * me[1]])
    return np.array([t[0], t[1], th])


def errors(path, run, idx):
    a = np.genfromtxt(path, delimiter=',', names=True)
    z = np.load(os.path.join(C.RAW, run + '.npz'))
    gt = C.GT(z)
    t = a['t'] + idx[run]['t_ref']
    ok = gt.valid(t) & np.isfinite(a['x'])
    est_v = C.compose(np.c_[a['x'], a['y'], a['theta']][ok], np.array(C.V_IN_BASE))
    g = gt.v_pose(t[ok])
    out = {}
    T = align_se2(est_v[:, :2], g[:, :2])
    for name, tr in (('aligned', T), ('anchored', C.compose(g[0], C.inverse(est_v[0])))):
        p = C.compose(np.broadcast_to(tr, est_v.shape), est_v)
        e = np.hypot(*(p[:, :2] - g[:, :2]).T)
        ey = np.abs(np.degrees(C.wrap(p[:, 2] - g[:, 2])))
        out[name] = dict(median_m=float(np.median(e)), p95_m=float(np.percentile(e, 95)), max_m=float(e.max()),
                         final_m=float(e[-1]), yaw_p95_deg=float(np.percentile(ey, 95)),
                         lost_pct=float(100 * (e > 0.3).mean()), n=int(len(e)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs-dir', default=os.path.join(C.DATA, 'runs'))
    ap.add_argument('--methods', nargs='+', default=['slam-map-noodom', 'slam-map'])
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        idx = json.load(f)['runs']
    rows = []
    for m in a.methods:
        for run in C.all_runs():
            base = os.path.join(a.runs_dir, m, run)
            if not os.path.exists(base + '.csv'):
                continue
            st = json.load(open(base + '.json'))
            for traj, path in (('final', base + '.csv'), ('online', base + '.online.csv')):
                if not os.path.exists(path):
                    continue
                for al, r in errors(path, run, idx).items():
                    rows.append(dict(method=m, run=run, group=C.group_of(run), tire=C.tire_of(run), traj=traj, align=al, **r,
                                     front_mean_ms=st['run']['latency']['mean_ms'], front_p99_ms=st['run']['latency']['p99_ms'],
                                     graph_mean_ms=st['run']['extra']['graph_latency']['mean_ms'],
                                     graph_max_ms=st['run']['extra']['graph_latency']['max_ms'],
                                     inter_constraints=st['run']['extra']['graph']['inter_constraints']))
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'per_run_slam_map.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow({k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items()})
    summ = []
    for m in a.methods:
        for traj in ('final', 'online'):
            for al in ('aligned', 'anchored'):
                for g in ['all'] + C.GROUPS:
                    rs = [r for r in rows if r['method'] == m and r['traj'] == traj and r['align'] == al and (g == 'all' or r['group'] == g)]
                    if not rs:
                        continue
                    srow = dict(method=m, traj=traj, align=al, set=g, n_runs=len(rs),
                                median_of_run_median_m=float(np.median([r['median_m'] for r in rs])),
                                median_of_run_p95_m=float(np.median([r['p95_m'] for r in rs])),
                                worst_run_p95_m=float(max(r['p95_m'] for r in rs)),
                                runs_p95_over_0_3=int(sum(r['p95_m'] > 0.3 for r in rs)),
                                front_mean_ms=float(np.mean([r['front_mean_ms'] for r in rs])),
                                graph_mean_ms=float(np.mean([r['graph_mean_ms'] for r in rs])))
                    summ.append(srow)
                    if traj == 'online' or al == 'aligned':
                        print('%-16s %-6s %-8s %-10s n=%2d med %.3f p95(med) %.3f worst p95 %.2f runs p95>0.3 %d' % (
                            m, traj, al, g, len(rs), srow['median_of_run_median_m'], srow['median_of_run_p95_m'],
                            srow['worst_run_p95_m'], srow['runs_p95_over_0_3']))
    with open(os.path.join(a.out, 'per_group_slam_map.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(summ[0].keys()))
        w.writeheader()
        for r in summ:
            w.writerow({k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items()})


if __name__ == '__main__':
    main()
