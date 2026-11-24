#!/usr/bin/env python3
"""Initial poses (GT at the first scan) for the stack localizers, in the GT (GLIM) map frame.

Frames (phase 1, real1111_common.py): V = vehicle frame at the IMU; laser = V * LASER_IN_V (calibrated).
The stack's TF (stack_master/config/CAR/static_transforms.yaml) puts the laser 0.27 m ahead of base_link
with no rotation, and Cartographer's tracking frame vesc_imu_rot at base_link, so
  tracking (car TF) = laser * (-0.27, 0, 0).
Times: the scan header is 28.18 ms late (TAU_S); the true time of beam i is t_header + TAU_S + i * tinc.

- pf: the stack PF estimates the LASER pose (it never unwarps); initial laser pose = GT at the middle of
  the first scan (true time), as phase 1 initialised unicorn-pf.
- carto: Cartographer's local frame starts at the first IMU sample it dispatches, the last one at or
  before the end of the first scan subdivision (header + time of the last valid beam of the first tenth,
  on the header clock; the IMU clock is the true clock). Initial pose = GT tracking-frame pose then.
  first_node: GT tracking pose at the true time of the first scan's last valid beam (the first node).

    init_poses.py   -> <inputs>/init.json
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'real1111'))
import real1111_common as C  # noqa: E402

INPUTS = os.path.join(C.DATA, 'phase2_stack', 'inputs')
LASER_TO_TRACKING_CAR = (-0.27, 0.0, 0.0)   # tracking (= base_link) in the laser frame, stack TF


def laser_from_v(v):
    return C.compose(v, np.array(C.LASER_IN_V))


def tracking_from_v(v):
    return C.compose(laser_from_v(v), np.array(LASER_TO_TRACKING_CAR))


def main():
    out = {}
    for run in C.all_runs():
        z = np.load(os.path.join(C.RAW, run + '.npz'))
        gt = C.GT(z)
        d = np.load(os.path.join(INPUTS, run + '.npz'))
        amin, amax, ainc, rmin, rmax, tinc, tscan = [float(x) for x in d['scan_meta']]
        nb = d['ranges'].shape[1]
        imu_th = d['imu_th']
        # Cartographer starts at the first scan that has an IMU sample before the end of its first
        # subdivision (otherwise that subdivision is dropped before the extrapolator exists and every
        # later accumulation of 10 subdivisions straddles two scans). k = 0 except spin_slick_1.
        for k in range(len(d['scan_th'])):
            thk = float(d['scan_th'][k])
            rk = d['ranges'][k]
            valid = np.flatnonzero((rk >= rmin) & (rk <= rmax))
            last_sub0 = valid[len(valid) // 10 - 1]          # SensorBridge: points[0 : n/10] is subdivision 0
            t_sub0_hdr = thk + last_sub0 * tinc
            if (imu_th <= t_sub0_hdr).any():
                break
        t_imu0 = float(imu_th[imu_th <= t_sub0_hdr][-1])
        th0 = float(d['scan_th'][0])
        t_mid = th0 + C.TAU_S + 0.5 * (nb - 1) * tinc
        t_node0 = thk + C.TAU_S + valid[-1] * tinc
        v_mid, v_imu0, v_node0 = gt.v_pose(np.array([t_mid, t_imu0, t_node0]))
        out[run] = dict(
            pf=dict(t=t_mid, laser=laser_from_v(v_mid).tolist()),
            carto=dict(first_scan_index=k, t_imu0=t_imu0, tracking=tracking_from_v(v_imu0).tolist(),
                       t_first_node_true=t_node0, tracking_first_node=tracking_from_v(v_node0).tolist(),
                       first_scan_header=thk, subdivision0_end_header=t_sub0_hdr),
            speed_at_start=float(np.hypot(*gt.v_twist(np.array([t_mid]))[:2])[0]))
        print(run, json.dumps(out[run]))
    with open(os.path.join(INPUTS, 'init.json'), 'w') as f:
        json.dump(dict(laser_in_v=C.LASER_IN_V, laser_to_tracking_car=LASER_TO_TRACKING_CAR, tau_s=C.TAU_S,
                       runs=out), f, indent=1)


if __name__ == '__main__':
    main()
