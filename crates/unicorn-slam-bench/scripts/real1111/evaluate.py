#!/usr/bin/env python3
"""Per-scan errors of localization runs (examples/real_loc.rs output) against the GT, and
per-run / per-group metrics.

Errors are taken at V (the IMU point the GT refers to): the estimate of the tracking frame
(base) is composed with base->V, the GT is the spline-interpolated GLIM pose of V at the
estimate's time (t + t_ref of the dataset). Two references:
- raw: the GT as recorded;
- off: the GT moved by the run's rigid offset onto this map (numbers.json, rigid_offset_per_run
  .to_map; rotation about the GT path centroid, since the ICP centroid is not stored).
Lost: position error > 0.3 m. An episode ends when the error stays below 0.3 m for 1 s; a run
"recovers" when its last episode ends before the run does.

Usage: evaluate.py --runs-dir <dir with <method>/<run>.csv> --methods slam-loc pf ...
Writes per_scan/<method>/<run>.npz (internal disk), per_run.csv, per_group.csv and metrics.json.
"""
import argparse, csv, json, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import real1111_common as C  # noqa: E402

LOST_M = 0.3
RECOVER_S = 1.0


def episodes(t, lost):
    """Lost episodes as (start, end) times; an episode ends after RECOVER_S below threshold."""
    eps, start, last_bad = [], None, None
    for ti, b in zip(t, lost):
        if b:
            if start is None:
                start = ti
            last_bad = ti
        elif start is not None and ti - last_bad >= RECOVER_S:
            eps.append((start, last_bad, True))
            start = None
    if start is not None:
        eps.append((start, last_bad, False))
    return eps


def per_scan(method_dir, run, offsets, idx):
    path = os.path.join(method_dir, run + '.csv')
    if not os.path.exists(path):
        return None
    a = np.genfromtxt(path, delimiter=',', names=True)
    z = np.load(os.path.join(C.RAW, run + '.npz'))
    gt = C.GT(z)
    t_ref = idx[run]['t_ref']
    t = a['t'] + t_ref
    est_b = np.c_[a['x'], a['y'], a['theta']]
    have = np.isfinite(est_b).all(axis=1) & gt.valid(t)
    est_v = C.compose(est_b, np.array(C.V_IN_BASE))
    g = gt.v_pose(np.clip(t, gt.t[0], gt.t[-1]))
    cen = g[have, :2].mean(axis=0)
    g_off = C.apply_offset(g, offsets[run], cen)
    out = dict(t=a['t'], have=have, ms=a['ms'], score=a['score'], reloc=a['reloc'])
    for k, ref in (('raw', g), ('off', g_off)):
        d = est_v[:, :2] - ref[:, :2]
        out['ex_' + k], out['ey_' + k] = d[:, 0], d[:, 1]
        out['e_' + k] = np.hypot(d[:, 0], d[:, 1])
        out['eyaw_' + k] = np.degrees(C.wrap(est_v[:, 2] - ref[:, 2]))
    vx, vy, w = gt.v_twist(np.clip(t, gt.t[0], gt.t[-1]))
    out['speed'] = np.hypot(vx, vy)
    out['yawrate'] = w
    out['gt_x'], out['gt_y'], out['gt_yaw'] = g[:, 0], g[:, 1], g[:, 2]
    out['est_x'], out['est_y'], out['est_yaw'] = est_v[:, 0], est_v[:, 1], est_v[:, 2]
    return out


def run_metrics(s, k):
    h = s['have']
    e = s['e_' + k][h]
    ey = np.abs(s['eyaw_' + k][h])
    t = s['t'][h]
    lost = e > LOST_M
    eps = episodes(t, lost)
    n_all = len(s['have'])
    return dict(n_scans=int(n_all), n_eval=int(h.sum()), missing=int(n_all - h.sum()),
                median_m=float(np.median(e)), p95_m=float(np.percentile(e, 95)), max_m=float(e.max()),
                mean_m=float(e.mean()), yaw_p95_deg=float(np.percentile(ey, 95)), yaw_max_deg=float(ey.max()),
                lost_pct=float(100 * lost.mean()), episodes=len(eps),
                recovered=bool(all(r for _, _, r in eps)) if eps else True,
                ended_lost=bool(eps and not eps[-1][2]),
                first_lost_s=float(eps[0][0] - t[0]) if eps else None,
                lost_time_s=float(sum(b - a for a, b, _ in eps)))


def pooled(scans, k):
    e = np.concatenate([s['e_' + k][s['have']] for s in scans])
    ey = np.abs(np.concatenate([s['eyaw_' + k][s['have']] for s in scans]))
    ms = np.concatenate([s['ms'] for s in scans])
    return dict(n_scans=int(len(e)), median_m=float(np.median(e)), p95_m=float(np.percentile(e, 95)),
                max_m=float(e.max()), yaw_p95_deg=float(np.percentile(ey, 95)),
                lost_pct=float(100 * (e > LOST_M).mean()),
                ms_mean=float(np.nanmean(ms)), ms_p99=float(np.nanpercentile(ms, 99)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs-dir', required=True)
    ap.add_argument('--methods', nargs='+', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--per-scan-dir', default='')
    a = ap.parse_args()
    offsets = C.map_offsets()
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        idx = json.load(f)['runs']
    runs = C.all_runs()
    os.makedirs(a.out, exist_ok=True)
    per_run, per_group, allm = [], [], {}
    for m in a.methods:
        md = os.path.join(a.runs_dir, m)
        scans = {}
        for run in runs:
            s = per_scan(md, run, offsets, idx)
            if s is None:
                continue
            scans[run] = s
            if a.per_scan_dir:
                os.makedirs(os.path.join(a.per_scan_dir, m), exist_ok=True)
                np.savez_compressed(os.path.join(a.per_scan_dir, m, run + '.npz'), **s)
            st = {}
            jp = os.path.join(md, run + '.json')
            if os.path.exists(jp):
                with open(jp) as f:
                    st = json.load(f)
            for k in ('raw', 'off'):
                r = run_metrics(s, k)
                row = dict(method=m, run=run, group=C.group_of(run), tire=C.tire_of(run),
                           map_run=run in C.MAP_RUNS, ref=k, **r,
                           ms_mean=float(np.nanmean(s['ms'])), ms_p99=float(np.nanpercentile(s['ms'], 99)),
                           ms_max=float(np.nanmax(s['ms'])),
                           odom_scale=st.get('odom_scale'), reloc_applied=(st.get('reloc') or {}).get('accepted'))
                per_run.append(row)
        sel = dict(all=list(scans), held_out=[r for r in scans if r not in C.MAP_RUNS],
                   map_runs=[r for r in scans if r in C.MAP_RUNS])
        for g in C.GROUPS:
            sel['group:' + g] = [r for r in scans if C.group_of(r) == g]
        for tire in ('tape', 'normal', 'slick'):
            sel['tire:' + tire] = [r for r in scans if C.tire_of(r) == tire]
        for name, rs in sel.items():
            if not rs:
                continue
            for k in ('raw', 'off'):
                pr = [x for x in per_run if x['method'] == m and x['ref'] == k and x['run'] in rs]
                row = dict(method=m, set=name, ref=k, n_runs=len(rs), **pooled([scans[r] for r in rs], k),
                           runs_lost=sum(1 for x in pr if x['episodes'] > 0),
                           runs_ended_lost=sum(1 for x in pr if x['ended_lost']),
                           median_of_run_p95=float(np.median([x['p95_m'] for x in pr])))
                per_group.append(row)
        allm[m] = len(scans)
    for name, rows in (('per_run.csv', per_run), ('per_group.csv', per_group)):
        with open(os.path.join(a.out, name), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            for r in rows:
                w.writerow({k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items()})
    with open(os.path.join(a.out, 'metrics.json'), 'w') as f:
        json.dump(dict(lost_threshold_m=LOST_M, recover_s=RECOVER_S, runs_per_method=allm,
                       per_group=per_group, per_run=per_run), f, indent=1)
    for r in per_group:
        if r['set'] in ('all', 'held_out', 'map_runs') or r['set'].startswith('group:'):
            print('%-9s %-16s %-3s n=%2d med %.3f p95 %.3f max %6.2f yaw95 %5.2f lost %5.2f%% runs_lost %d ms %.2f/%.1f' % (
                r['method'], r['set'], r['ref'], r['n_runs'], r['median_m'], r['p95_m'], r['max_m'], r['yaw_p95_deg'],
                r['lost_pct'], r['runs_lost'], r['ms_mean'], r['ms_p99']))


if __name__ == '__main__':
    main()
