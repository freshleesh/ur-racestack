#!/usr/bin/env python3
"""Builds the Cartographer map (.pbstream) of the room with the car's stack_master/config/mapping_2d.lua
from the phase-1 map-building runs, with the stack's Cartographer (carto_runner in the
unicorn-slam-baseline:jazzy image), then aligns it once to the GT/PNG map frame.

The car builds a map from ONE drive (mapping.launch.xml -> finish_map.py). Six separate runs need six
trajectories; mapping_2d.lua has global_sampling_ratio = 0 (no initial-guess-free search), so trajectory k
is linked to trajectory 0 by an initial pose from the GT (as /start_trajectory with use_initial_pose
would do), after which Cartographer's own local constraint search ties them together. Runs in
chronological order (the collator needs time-sorted data across trajectories), paced in real time.

Alignment: SE(2) least squares of the optimized node positions, taken to V with the car TF and the
calibrated laser, against the GT V at the nodes' true time (header clock + TAU_S), all six runs pooled.

    carto_map.py --name NAME [--rate 1] [--imu-yaw-deg 0] [--floor-mask 0] [--runs ...]
Out: data/real_1111/phase2_stack/carto/maps/NAME.{pbstream,nodes.csv,...}, NAME.align.json
"""
import argparse
import json
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'real1111'))
import real1111_common as C  # noqa: E402

ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..'))
URS = os.path.abspath(os.path.join(ROOT, '..', 'unicorn-racing-stack'))
P2 = os.path.join(C.DATA, 'phase2_stack')
INPUTS = os.path.join(P2, 'inputs')
MAP_RUNS_CHRONO = ['slow_1', 'slow_normal_1', 'fast_normal_1', 'very_fast_normal_1', 'slow_slick_1', 'fast_slick_1']
CAR_LASER_IN_TRACKING = (0.27, 0.0, 0.0)
IMAGE = 'unicorn-slam-baseline:jazzy'


def docker(name, args, log):
    cmd = ['docker', 'run', '--rm', '--name', name, '--cpus', '4', '--cpuset-cpus', '28-31', '--network', 'none',
           '--user', f'{os.getuid()}:{os.getgid()}', '-e', 'HOME=/tmp',
           '-v', f'{P2}:/p2', '-v', f'{URS}/stack_master/config:/cfg:ro', IMAGE, 'bash', '-c',
           'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && nice -n 19 /p2/carto_build/carto_runner '
           + ' '.join(args)]
    with open(log, 'w') as f:
        return subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT).returncode


def se2_fit(src, dst):
    """T (x, y, yaw) minimizing |T*src - dst|^2 over 2D points."""
    ms, md = src.mean(0), dst.mean(0)
    a, b = src - ms, dst - md
    th = np.arctan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
    c, s = np.cos(th), np.sin(th)
    t = md - np.array([c * ms[0] - s * ms[1], s * ms[0] + c * ms[1]])
    return np.array([t[0], t[1], th])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--name', required=True)
    ap.add_argument('--rate', type=float, default=1.0)
    ap.add_argument('--imu-yaw-deg', type=float, default=0.0)
    ap.add_argument('--floor-mask', type=int, default=0)
    ap.add_argument('--runs', nargs='*', default=MAP_RUNS_CHRONO)
    ap.add_argument('--skip-build', action='store_true', help='only redo the alignment')
    a = ap.parse_args()
    init = json.load(open(os.path.join(INPUTS, 'init.json')))['runs']
    out_dir = os.path.join(P2, 'carto', 'maps')
    os.makedirs(out_dir, exist_ok=True)
    T0 = np.array(init[a.runs[0]]['carto']['tracking'])
    inv0 = C.inverse(T0)
    inits = []
    for r in a.runs:
        d = C.compose(inv0, np.array(init[r]['carto']['tracking']))
        inits.append('%.9f,%.9f,%.9f' % tuple(d))
    prefix = f'/p2/carto/maps/{a.name}'
    args = ['map', '--config_dir', '/cfg', '--config_basename', 'mapping_2d.lua',
            '--runs', ','.join(f'/p2/inputs/{r}.carto.bin' for r in a.runs), '--inits', '"' + ';'.join(inits) + '"',
            '--out', prefix, '--rate', str(a.rate), '--imu_yaw_deg', str(a.imu_yaw_deg), '--floor_mask', str(a.floor_mask)]
    if not a.skip_build:
        rc = docker('p2-carto-map', args, os.path.join(out_dir, a.name + '.log'))
        print('carto_runner map exit', rc)
        if rc != 0:
            sys.exit(rc)
    # alignment of the Cartographer map frame to the GT map frame
    nodes = np.genfromtxt(os.path.join(out_dir, a.name + '.nodes.csv'), delimiter=',', names=True)
    src, dst, run_of, yaw_d = [], [], [], []
    per_run = {}
    for k, r in enumerate(a.runs):
        sel = nodes['traj'] == k
        z = np.load(os.path.join(C.RAW, r + '.npz'))
        gt = C.GT(z)
        t_true = nodes['t'][sel] + C.TAU_S
        ok = gt.valid(t_true)
        track = np.c_[nodes['x'][sel], nodes['y'][sel], nodes['yaw'][sel]][ok]
        v_carto = C.compose(C.compose(track, np.array(CAR_LASER_IN_TRACKING)), C.inverse(np.array(C.LASER_IN_V)))
        v_gt = gt.v_pose(t_true[ok])
        src.append(v_carto)
        dst.append(v_gt)
        run_of += [r] * int(ok.sum())
        per_run[r] = int(ok.sum())
    src, dst = np.concatenate(src), np.concatenate(dst)
    run_of = np.array(run_of)
    T = se2_fit(src[:, :2], dst[:, :2])
    al = C.compose(np.broadcast_to(T, src.shape), src)
    e = np.hypot(*(al[:, :2] - dst[:, :2]).T)
    ey = np.degrees(C.wrap(al[:, 2] - dst[:, 2]))
    res = dict(name=a.name, runs=a.runs, glim_from_carto=T.tolist(), yaw_deg=float(np.degrees(T[2])),
               nodes=int(len(e)), residual_rms_m=float(np.sqrt((e ** 2).mean())), residual_median_m=float(np.median(e)),
               residual_p95_m=float(np.percentile(e, 95)), residual_max_m=float(e.max()),
               yaw_residual_mean_deg=float(ey.mean()), yaw_residual_sd_deg=float(ey.std()),
               per_run={r: dict(nodes=per_run[r], median_m=float(np.median(e[run_of == r])),
                                p95_m=float(np.percentile(e[run_of == r], 95)),
                                mean_dx_m=float((al[run_of == r, 0] - dst[run_of == r, 0]).mean()),
                                mean_dy_m=float((al[run_of == r, 1] - dst[run_of == r, 1]).mean()),
                                yaw_mean_deg=float(ey[run_of == r].mean())) for r in a.runs},
               inits_carto_frame=inits, rate=a.rate, imu_yaw_deg=a.imu_yaw_deg, floor_mask=a.floor_mask)
    with open(os.path.join(out_dir, a.name + '.align.json'), 'w') as f:
        json.dump(res, f, indent=1)
    print(json.dumps({k: v for k, v in res.items() if k != 'per_run'}, indent=1))
    for r, v in res['per_run'].items():
        print(r, v)


if __name__ == '__main__':
    main()
