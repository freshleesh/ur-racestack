#!/usr/bin/env python3
"""Compute time per scan of the stack localizers, and Cartographer's online diagnostics.

- PF (stack_pf.py): wall time of lidarCB per scan (motion + sensor model + publish), one process per core.
- Cartographer (carto_runner): foreground = wall time from handing a message to SensorBridge until local
  SLAM returned the scan's pose (scan matching, submap insertion, node hand-over to the pose graph);
  total CPU = process CPU time after the map was loaded (all threads: local SLAM + constraint search +
  optimization on MAP_BUILDER.num_background_threads) / scans. Online diagnostics per run: global
  optimizations, how far the last optimized node lags the newest data, local_to_map updates, and the
  pose-graph work queue (metrics, sampled every 0.5 s).

    compute_stats.py --pf stack-pf --carto carto ... --out DIR/compute.json
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'real1111'))
import real1111_common as C  # noqa: E402

P2 = os.path.join(C.DATA, 'phase2_stack')


def stats(v):
    v = np.asarray(v, float)
    v = v[np.isfinite(v)]
    return dict(n=int(len(v)), mean_ms=float(v.mean()), p50_ms=float(np.median(v)), p99_ms=float(np.percentile(v, 99)),
                max_ms=float(v.max()), over_25ms_pct=float(100 * (v > 25).mean()))


def pf_stats(name):
    v = [np.load(f)['cb_s'] * 1e3 for f in sorted(glob.glob(os.path.join(P2, 'pf', name, '*.npz')))]
    return stats(np.concatenate(v))


def carto_stats(name):
    d = os.path.join(P2, 'carto', 'loc', name)
    fg, cpu, scans, per_run = [], 0.0, 0, {}
    for sp in sorted(glob.glob(os.path.join(d, '*.stats.json'))):
        run = os.path.basename(sp)[:-len('.stats.json')]
        st = json.load(open(sp))
        p = np.genfromtxt(os.path.join(d, run + '.poses.csv'), delimiter=',', names=True)
        fg.append(p['fg_ms'])
        c = st['cpu_s'] - st['cpu_after_load_s']
        cpu += c
        scans += st['scans_fed']
        o = np.genfromtxt(os.path.join(d, run + '.opt.csv'), delimiter=',', names=True)
        o = np.atleast_1d(o)
        ins = p['t'][p['inserted'] > 0]          # node k = k-th inserted result
        lag = []
        for r in o:
            k = int(r['last_node'])
            if 0 <= k < len(ins):
                lag.append(r['fed_t'] - ins[k])
        m = np.genfromtxt(os.path.join(d, run + '.metrics.csv'), delimiter=',', names=True, deletechars='', comments=None)
        q = m['mapping_2d_pose_graph_work_queue_size#value'] if 'mapping_2d_pose_graph_work_queue_size#value' in m.dtype.names else np.array([np.nan])
        qd = m['mapping_2d_pose_graph_work_queue_delay#value'] if 'mapping_2d_pose_graph_work_queue_delay#value' in m.dtype.names else np.array([np.nan])
        l2m = np.c_[p['mx'], p['my'], p['myaw']]
        upd = int((np.abs(np.diff(l2m, axis=0)).sum(1) > 0).sum())
        dur = float(p['t'][-1] - p['t'][0])
        per_run[run] = dict(scans=st['scans_fed'], results=st['results'], optimizations=st['optimizations'],
                            optimizations_per_s=st['optimizations'] / max(dur, 1e-9),
                            l2m_updates_per_s=upd / max(dur, 1e-9),
                            opt_lag_median_s=float(np.median(lag)) if lag else None,
                            opt_lag_max_s=float(np.max(lag)) if lag else None,
                            work_queue_max=float(np.nanmax(q)), work_queue_delay_max_s=float(np.nanmax(qd)),
                            cpu_per_scan_ms=1e3 * c / max(st['scans_fed'], 1), fg_mean_ms=float(np.mean(p['fg_ms'])),
                            behind_realtime_at_end_s=st['behind_realtime_at_end_s'])
    s = stats(np.concatenate(fg))
    s['total_cpu_per_scan_ms'] = 1e3 * cpu / max(scans, 1)
    s['per_run'] = per_run
    lags = [v['opt_lag_median_s'] for v in per_run.values() if v['opt_lag_median_s'] is not None]
    s['opt_lag_median_of_runs_s'] = float(np.median(lags)) if lags else None
    s['opt_lag_max_s'] = float(np.max([v['opt_lag_max_s'] for v in per_run.values() if v['opt_lag_max_s'] is not None])) if lags else None
    s['work_queue_max'] = float(np.nanmax([v['work_queue_max'] for v in per_run.values()]))
    s['work_queue_delay_max_s'] = float(np.nanmax([v['work_queue_delay_max_s'] for v in per_run.values()]))
    s['behind_realtime_at_end_max_s'] = float(np.max([v['behind_realtime_at_end_s'] for v in per_run.values()]))
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pf', nargs='*', default=[])
    ap.add_argument('--carto', nargs='*', default=[])
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    out = {}
    for n in a.pf:
        out[n] = pf_stats(n)
    for n in a.carto:
        out[n] = carto_stats(n)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, 'w') as f:
        json.dump(out, f, indent=1)
    for n, s in out.items():
        print(n, {k: (round(v, 3) if isinstance(v, float) else v) for k, v in s.items() if k != 'per_run'})


if __name__ == '__main__':
    main()
