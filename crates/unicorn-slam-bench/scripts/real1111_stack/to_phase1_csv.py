#!/usr/bin/env python3
"""Converts the stack localizers' outputs into the phase-1 per-scan CSV (t,x,y,theta,ms,score,reloc; pose of
phase 1's tracking frame "base", t relative to the run's t_ref), so that scripts/real1111/evaluate.py
evaluates them unchanged (errors at V, raw / offset-removed GT, lost > 0.3 m).

Two time references per method:
- <method>: the time the estimate refers to, on the true clock (the scan header is 28.18 ms late):
  PF: middle of the scan (it does not unwarp), as phase 1 did for unicorn-pf;
  Cartographer: its scan time (last valid beam, header clock) + TAU_S.
- <method>-stamp: the header-clock time the car would stamp the estimate with (PF: the scan header;
  Cartographer: its scan time), i.e. including the 28 ms stamp latency.

PF:    to_phase1_csv.py pf --src DIR --method NAME [--align ALIGN.json]  (DIR/<run>.npz from stack_pf.py;
       --align when the PF ran on a map in the Cartographer frame)
Carto: to_phase1_csv.py carto --src DIR --method NAME --align ALIGN.json   (DIR/<run>.poses.csv from carto_runner)
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'real1111'))
import real1111_common as C  # noqa: E402

INPUTS = os.path.join(C.DATA, 'phase2_stack', 'inputs')
RUNS = os.path.join(C.DATA, 'phase2_stack', 'runs')
CAR_LASER_IN_TRACKING = (0.27, 0.0, 0.0)
INV_LASER_IN_BASE = C.inverse(np.array(C.LASER_IN_BASE))


def write_csv(path, t, pose_b, ms, score, reloc):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        f.write('t,x,y,theta,ms,score,reloc\n')
        for i in range(len(t)):
            x, y, th = pose_b[i]
            f.write('%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%d\n' % (t[i], x, y, th, ms[i], score[i], reloc[i]))


def se2_apply(T, p):
    return C.compose(np.broadcast_to(np.asarray(T, float), p.shape), p)


def do_pf(a, idx):
    for f in sorted(os.listdir(a.src)):
        if not f.endswith('.npz'):
            continue
        run = f[:-4]
        d = np.load(os.path.join(a.src, f))
        inp = np.load(os.path.join(INPUTS, run + '.npz'))
        tinc = float(inp['scan_meta'][5])
        nb = inp['ranges'].shape[1]
        t_ref = idx[run]['t_ref']
        laser = d['laser']
        if a.align:
            T = np.array(json.load(open(a.align))['glim_from_carto'])
            laser = se2_apply(T, laser)
        pose_b = C.compose(laser, INV_LASER_IN_BASE)
        n = len(d['scan_th'])
        ms, score, reloc = d['cb_s'] * 1e3, np.full(n, 61.0), np.zeros(n, int)
        t_mid = d['scan_th'] + C.TAU_S + 0.5 * (nb - 1) * tinc - t_ref
        write_csv(os.path.join(RUNS, a.method, run + '.csv'), t_mid, pose_b, ms, score, reloc)
        write_csv(os.path.join(RUNS, a.method + '-stamp', run + '.csv'), d['scan_th'] - t_ref, pose_b, ms, score, reloc)
        print(run, n)


def do_carto(a, idx):
    al = json.load(open(a.align))
    T = np.array(al['glim_from_carto'])          # (x, y, yaw): GLIM pose = T * carto pose
    for f in sorted(os.listdir(a.src)):
        if not f.endswith('.poses.csv'):
            continue
        run = f[:-len('.poses.csv')]
        r = np.genfromtxt(os.path.join(a.src, f), delimiter=',', names=True)
        inp = np.load(os.path.join(INPUTS, run + '.npz'))
        th = inp['scan_th']
        t_ref = idx[run]['t_ref']
        n = len(th)
        # match every local-SLAM result to its scan: header <= t_result < header + scan period
        tr = r['t'] + (a.tau - C.TAU_S)          # back on the header clock when the runner shifted the scan stamps
        k = np.searchsorted(th, tr, side='right') - 1
        ok = (k >= 0) & (tr - th[np.clip(k, 0, n - 1)] < 0.025)
        track = np.c_[r['x'], r['y'], r['yaw']]
        laser = C.compose(se2_apply(T, track), np.array(CAR_LASER_IN_TRACKING))
        pose = C.compose(laser, INV_LASER_IN_BASE)
        out_pose = np.full((n, 3), np.nan)
        out_t = th + 0.0                       # scans without a result keep their header time (NaN pose)
        ms, score, reloc = np.full(n, np.nan), np.full(n, np.nan), np.zeros(n, int)
        dup = 0
        for j in np.flatnonzero(ok):
            if np.isfinite(out_pose[k[j], 0]):
                dup += 1
            out_pose[k[j]] = pose[j]
            out_t[k[j]] = r['t'][j]
            ms[k[j]] = r['fg_ms'][j]
            score[k[j]] = r['inserted'][j]
        write_csv(os.path.join(RUNS, a.method, run + '.csv'), out_t + a.tau - t_ref, out_pose, ms, score, reloc)
        write_csv(os.path.join(RUNS, a.method + '-stamp', run + '.csv'), out_t - t_ref, out_pose, ms, score, reloc)
        print(run, n, 'results', len(r), 'matched', int(ok.sum()), 'dup', dup, 'scans without pose', int(np.isnan(out_pose[:, 0]).sum()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('kind', choices=['pf', 'carto'])
    ap.add_argument('--src', required=True)
    ap.add_argument('--method', required=True)
    ap.add_argument('--align')
    ap.add_argument('--tau', type=float, default=C.TAU_S,
                    help='carto: true time = result time + tau (0 when the runner already corrected the scan stamps)')
    a = ap.parse_args()
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        idx = json.load(f)['runs']
    (do_pf if a.kind == 'pf' else do_carto)(a, idx)


if __name__ == '__main__':
    main()
