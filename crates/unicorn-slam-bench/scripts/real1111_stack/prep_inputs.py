#!/usr/bin/env python3
"""Inputs for running the ORIGINAL stack localizers on the real 1111 runs (phase 2).

Same runs, same scans as phase 1 (scripts/real1111/convert_usds.py: every scan whose beams lie in the
GT span), but the scans are left exactly as recorded (no floor mask, no time correction): header stamp
as the car stamped it, ranges as recorded (the npz keeps them as float16), no-return = 65.53 m.

Per run, written to <out>/<run>.npz (for the particle-filter harness) and <out>/<run>.carto.bin (for the
Cartographer runner, little endian):
  'P2CB0001', u32 n_beams, f64 angle_min, angle_max, angle_increment, time_increment, scan_time,
  range_min, range_max, u64 n_scans, n_scans x (f64 t_header, f64 t_bag, f32[n_beams] ranges),
  u64 n_imu, n_imu x (f64 t_header, f64 t_bag, f64 ax ay az gx gy gz qx qy qz qw)   VESC IMU (/vesc/sensors/imu/raw)
  u64 n_odom, n_odom x (f64 t_header, f64 t_bag, f64 x y yaw vx wz)                 /vesc/odom
IMU and odometry cover [first scan - 1 s, last scan + 0.5 s]. Times are epoch seconds (header clock).

    prep_inputs.py [--runs a b] [--out DIR]
"""
import argparse
import json
import os
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'real1111'))
import real1111_common as C  # noqa: E402

OUT = os.path.join(C.DATA, 'phase2_stack', 'inputs')


def prep(run, out, idx):
    z = np.load(os.path.join(C.RAW, run + '.npz'))
    gt = C.GT(z)
    amin, amax, ainc, rmin, rmax, tinc, tscan = [float(x) for x in z['scan_meta']]
    sc = z['scan']
    nb = sc.shape[1]
    th, tb = z['scan_th'], z['scan_tb']
    # the phase-1 selection (convert_usds.py), on the corrected beam times
    t_first = th + C.TAU_S
    t_last = t_first + (nb - 1) * tinc
    keep = (t_first >= gt.t[0] + 0.05) & (t_last <= gt.t[-1] - 0.05)
    assert int(keep.sum()) == idx[run]['scans'], (run, int(keep.sum()), idx[run]['scans'])
    r = sc[keep].astype(np.float32)
    sth, stb = th[keep], tb[keep]
    t0, t1 = sth[0] - 1.0, sth[-1] + 0.5
    vi, vth, vtb = z['vimu'], z['vimu_th'], z['vimu_tb']
    mi = (vth >= t0) & (vth <= t1)
    vo, oth, otb = z['vodom'], z['vodom_th'], z['vodom_tb']
    oi = (oth >= t0) & (oth <= t1)
    q = vo[oi, 3:7]
    yaw = np.arctan2(2 * (q[:, 3] * q[:, 2] + q[:, 0] * q[:, 1]), 1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2))
    odom = np.stack([vo[oi, 0], vo[oi, 1], yaw, vo[oi, 7], vo[oi, 12]], axis=1)
    os.makedirs(out, exist_ok=True)
    np.savez(os.path.join(out, run + '.npz'), t_ref=idx[run]['t_ref'], scan_th=sth, scan_tb=stb, ranges=r,
             scan_meta=z['scan_meta'], imu_th=vth[mi], imu_tb=vtb[mi], imu=vi[mi], odom_th=oth[oi], odom_tb=otb[oi],
             odom=odom)
    with open(os.path.join(out, run + '.carto.bin'), 'wb') as f:
        f.write(b'P2CB0001')
        f.write(struct.pack('<I', nb))
        f.write(struct.pack('<7d', amin, amax, ainc, tinc, tscan, rmin, rmax))
        rec = np.zeros(len(sth), dtype=[('th', '<f8'), ('tb', '<f8'), ('r', '<f4', (nb,))])
        rec['th'], rec['tb'], rec['r'] = sth, stb, r
        f.write(struct.pack('<Q', len(rec)))
        f.write(rec.tobytes())
        for t_h, t_b, arr in ((vth[mi], vtb[mi], vi[mi]), (oth[oi], otb[oi], odom)):
            a = np.column_stack([t_h, t_b, arr]).astype('<f8')
            f.write(struct.pack('<Q', len(a)))
            f.write(a.tobytes())
    finite = np.isfinite(r)
    return dict(run=run, scans=int(len(sth)), imu=int(mi.sum()), odom=int(oi.sum()),
                t_first_header=float(sth[0]), t_last_header=float(sth[-1]),
                no_return_frac=float((r >= rmax).mean()), below_0_05_frac=float((finite & (r < 0.05)).mean()),
                nonfinite_frac=float((~finite).mean()), min_range=float(np.nanmin(r)),
                header_minus_bag_ms=float(np.median(sth - stb) * 1e3),
                imu_dt_ms=float(np.median(np.diff(vth[mi])) * 1e3), odom_dt_ms=float(np.median(np.diff(oth[oi])) * 1e3))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs', nargs='*')
    ap.add_argument('--out', default=OUT)
    a = ap.parse_args()
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        idx = json.load(f)['runs']
    runs = a.runs or C.all_runs()
    info = {}
    for run in runs:
        info[run] = prep(run, a.out, idx)
        print(json.dumps(info[run]), flush=True)
    with open(os.path.join(a.out, 'index.json'), 'w') as f:
        json.dump(dict(source=C.RAW, tau_s=C.TAU_S, runs=info), f, indent=1)


if __name__ == '__main__':
    main()
