#!/usr/bin/env python3
"""Cartographer pure localization (the car's stack_master/config/localization_2d.lua) on the real 1111 runs,
with the stack's Cartographer (carto_runner in unicorn-slam-baseline:jazzy), one run after the other, each
in its own container on 4 cores, paced in real time.

Initial pose: the GT tracking-frame pose (car TF) at the moment Cartographer's local frame starts (see
init_poses.py), taken into the Cartographer map frame with the map's alignment (carto_map.py).
Every stamp is shifted by --time-offset (default one day) so that the map is older than the run, as on the car.

    carto_loc.py --map NAME --variant VAR [--rate 1] [--imu-yaw-deg 0] [--floor-mask 0] [--runs ...]
Out: data/real_1111/phase2_stack/carto/loc/VAR/<run>.{poses,opt,metrics,hist}.csv, .stats.json, .log
"""
import argparse
import json
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'real1111'))
sys.path.insert(0, HERE)
import real1111_common as C  # noqa: E402
from carto_map import P2, INPUTS, docker  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    ap.add_argument('--variant', required=True)
    ap.add_argument('--rate', type=float, default=1.0)
    ap.add_argument('--imu-yaw-deg', type=float, default=0.0)
    ap.add_argument('--floor-mask', type=int, default=0)
    ap.add_argument('--time-offset', type=float, default=86400.0,
                    help='added to every stamp so that the map (recorded up to 2 h later than some runs) is older '
                         'than the session, as on the car (see carto_runner.cpp)')
    ap.add_argument('--scan-time-offset', type=float, default=0.0,
                    help='diagnostic only: added to the scan stamps (-0.02818 undoes the late Hokuyo stamps)')
    ap.add_argument('--config', default='localization_2d.lua')
    ap.add_argument('--runs', nargs='*')
    ap.add_argument('--force', action='store_true')
    a = ap.parse_args()
    init = json.load(open(os.path.join(INPUTS, 'init.json')))['runs']
    al = json.load(open(os.path.join(P2, 'carto', 'maps', a.map + '.align.json')))
    T_inv = C.inverse(np.array(al['glim_from_carto']))
    out_dir = os.path.join(P2, 'carto', 'loc', a.variant)
    os.makedirs(out_dir, exist_ok=True)
    runs = a.runs or C.all_runs()
    with open(os.path.join(out_dir, 'variant.json'), 'w') as f:
        json.dump(dict(map=a.map, rate=a.rate, imu_yaw_deg=a.imu_yaw_deg, floor_mask=a.floor_mask, config=a.config,
                       time_offset=a.time_offset, scan_time_offset=a.scan_time_offset,
                       align=al['glim_from_carto']), f, indent=1)
    for r in runs:
        if not a.force and os.path.exists(os.path.join(out_dir, r + '.stats.json')):
            continue
        ci = init[r]['carto']
        p = C.compose(T_inv, np.array(ci['tracking']))
        args = ['loc', '--config_dir', '/cfg', '--config_basename', a.config,
                '--pbstream', f'/p2/carto/maps/{a.map}.pbstream', '--data', f'/p2/inputs/{r}.carto.bin',
                '--init', '%.9f,%.9f,%.9f' % tuple(p), '--out', f'/p2/carto/loc/{a.variant}/{r}',
                '--rate', str(a.rate), '--start_scan', str(ci['first_scan_index']),
                '--imu_yaw_deg', str(a.imu_yaw_deg), '--floor_mask', str(a.floor_mask), '--time_offset', str(a.time_offset),
                '--scan_time_offset', str(a.scan_time_offset)]
        t0 = time.time()
        rc = docker('p2-carto-loc', args, os.path.join(out_dir, r + '.log'))
        st = {}
        sp = os.path.join(out_dir, r + '.stats.json')
        if os.path.exists(sp):
            st = json.load(open(sp))
        print(r, 'exit', rc, 'wall %.0f s' % (time.time() - t0), 'results', st.get('results'), 'opt', st.get('optimizations'),
              'behind %.2f s' % (st.get('behind_realtime_at_end_s') or 0), flush=True)


if __name__ == '__main__':
    main()
