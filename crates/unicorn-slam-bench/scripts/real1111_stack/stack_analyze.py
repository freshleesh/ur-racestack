#!/usr/bin/env python3
"""Failure analysis of the stack localizers with the phase-1 code (scripts/real1111/analyze.py,
conditions.py; unchanged, imported): every lost episode (> 0.3 m) with the driving conditions of the
second before its onset, and the hazard of becoming lost within 1 s per condition bin.

    stack_analyze.py --methods stack-pf carto-loc --out DIR
Writes DIR/episodes.csv, DIR/hazard.csv, DIR/episode_causes.json.
"""
import argparse
import csv
import json
import os
import sys
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'real1111'))
import real1111_common as C  # noqa: E402
import analyze as A  # noqa: E402

RUNS = os.path.join(C.DATA, 'phase2_stack', 'runs')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--methods', nargs='+', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        idx = json.load(f)['runs']
    offsets = C.map_offsets()
    data = {m: A.load(RUNS, m, idx, offsets) for m in a.methods}
    eps = A.episodes_table(data)
    hz = A.hazard_table(data)
    for name, rows in (('episodes.csv', eps), ('hazard.csv', hz)):
        with open(os.path.join(a.out, name), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    causes = {}
    for m in a.methods:
        e = [x for x in eps if x['method'] == m]
        c = Counter(fl for x in e for fl in x['causes'].split('+'))
        big = [x for x in e if x['peak_err_m'] > 1.0]
        cb = Counter(fl for x in big for fl in x['causes'].split('+'))
        causes[m] = dict(episodes=len(e), recovered=sum(bool(x['recovered']) for x in e), flags=dict(c),
                         episodes_peak_over_1m=len(big), flags_peak_over_1m=dict(cb))
    with open(os.path.join(a.out, 'episode_causes.json'), 'w') as f:
        json.dump(causes, f, indent=1)
    print(json.dumps(causes, indent=1))


if __name__ == '__main__':
    main()
