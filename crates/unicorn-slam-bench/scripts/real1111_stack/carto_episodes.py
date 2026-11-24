#!/usr/bin/env python3
"""Cartographer's own state around each of its lost episodes (episodes.csv from stack_analyze.py):
in the second before the onset and during the episode, from the runner's online records:
- constraint searches / matches found per second (metrics, sampled every 0.5 s),
- pose-graph backlog: data time of the newest node already in an optimization, against the newest data,
- time since the run started (Cartographer's background builds a scan matcher per frozen submap on first use).

    carto_episodes.py --variant carto --method carto --dir DIR   -> DIR/carto_episodes_<method>.csv
"""
import argparse
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'real1111'))
import real1111_common as C  # noqa: E402

P2 = os.path.join(C.DATA, 'phase2_stack')
K_SEARCH = 'mapping_constraints_constraint_builder_2d_constraints|matcher=searched|search_region=local#value'
K_FOUND = 'mapping_constraints_constraint_builder_2d_constraints|matcher=found|search_region=local#value'


def rate(m, k, t0, t1):
    """events per second of counter k in [t0, t1] (metrics time = bag clock)."""
    t = m['t']
    i0, i1 = np.searchsorted(t, t0), np.searchsorted(t, t1)
    i1 = min(max(i1, i0 + 1), len(t) - 1)
    i0 = min(i0, i1 - 1)
    return float((m[k][i1] - m[k][i0]) / max(t[i1] - t[i0], 1e-9))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--variant', required=True)
    ap.add_argument('--method', required=True)
    ap.add_argument('--dir', required=True)
    a = ap.parse_args()
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        idx = json.load(f)['runs']
    eps = [r for r in csv.DictReader(open(os.path.join(a.dir, 'episodes.csv'))) if r['method'] == a.method]
    d = os.path.join(P2, 'carto', 'loc', a.variant)
    rows = []
    cache = {}
    for e in eps:
        run = e['run']
        if run not in cache:
            p = np.genfromtxt(os.path.join(d, run + '.poses.csv'), delimiter=',', names=True)
            m = np.genfromtxt(os.path.join(d, run + '.metrics.csv'), delimiter=',', names=True, deletechars='', comments=None)
            o = np.atleast_1d(np.genfromtxt(os.path.join(d, run + '.opt.csv'), delimiter=',', names=True))
            cache[run] = (p, m, o)
        p, m, o = cache[run]
        ins = p['t'][p['inserted'] > 0]
        # evaluation time (s since the run's first scan, true clock) -> bag clock
        t_first = p['t'][0] + C.TAU_S
        on = t_first + float(e['onset_s']) - C.TAU_S
        end = t_first + float(e['end_s']) - C.TAU_S
        k = np.searchsorted(o['fed_t'], on)
        lag = float('nan')
        if 0 < k <= len(o):
            j = int(o['last_node'][k - 1])
            if 0 <= j < len(ins):
                lag = float(on - ins[j])
        rows.append(dict(run=run, group=e['group'], onset_s=e['onset_s'], end_s=e['end_s'], recovered=e['recovered'],
                         peak_err_m=e['peak_err_m'], causes=e['causes'], speed=e['speed'], yawrate_abs_max=e['yawrate_abs_max'],
                         beta_abs_max=e['beta_abs_max'], roll_abs_max=e['roll_abs_max'],
                         searched_per_s_before=round(rate(m, K_SEARCH, on - 1.0, on), 1),
                         found_per_s_before=round(rate(m, K_FOUND, on - 1.0, on), 1),
                         found_per_s_during=round(rate(m, K_FOUND, on, max(end, on + 1.0)), 1),
                         optimization_lag_at_onset_s=round(lag, 2)))
    out = os.path.join(a.dir, f'carto_episodes_{a.method}.csv')
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(r)


if __name__ == '__main__':
    main()
