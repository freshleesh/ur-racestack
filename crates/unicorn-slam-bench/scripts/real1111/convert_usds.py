#!/usr/bin/env python3
"""Converts the real 1111 runs (npz, read only) to the bench's .usds format.

Per run:
- scans: every scan whose beams all lie inside the GT time span (0.05 s margin). Time = time of
  the LAST beam (unicorn-slam convention): t_header + tau + 1080 * time_increment, tau = -28.18 ms.
  time_increment from scan_meta (17.36 us). Ranges: no return (>= range_max, stored 65.56) -> +inf;
  below 0.05 m (error codes) -> NaN. The floor band is NOT masked here (the Rust runner masks it
  with --floor-mask, so masked and unmasked runs share one file).
- imu: MicroStrain header time, gyro z (V z = IMU z), ax, ay in V (= -ax, -ay of the IMU).
- odom: /vesc/odom header time, pose (x, y, yaw) of base_link in its odom frame, vx, wz.
- truth: base pose (V * V_to_base) from the GT splines at 100 Hz over the scan span (+-0.5 s,
  clipped to the GT span).
Writes <out>/<run>.usds and <out>/index.json.
"""
import argparse, json, os, struct, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import real1111_common as C  # noqa: E402


def write_usds(path, meta, scans, angle_min, angle_inc, time_inc, ranges, imu, odom, truth):
    mj = json.dumps(meta).encode()
    with open(path, 'wb') as f:
        f.write(b'USDS0001')
        f.write(struct.pack('<I', len(mj)))
        f.write(mj)
        n, nb = ranges.shape
        f.write(struct.pack('<Q', n))
        rec = np.zeros(n, dtype=[('t', '<f8'), ('amin', '<f4'), ('ainc', '<f4'), ('tinc', '<f4'),
                                 ('n', '<u4'), ('r', '<f4', (nb,))])
        rec['t'] = scans
        rec['amin'] = angle_min
        rec['ainc'] = angle_inc
        rec['tinc'] = time_inc
        rec['n'] = nb
        rec['r'] = ranges
        f.write(rec.tobytes())
        for arr in (imu, odom, truth):
            arr = np.ascontiguousarray(arr, dtype='<f8')
            f.write(struct.pack('<Q', arr.shape[0]))
            f.write(arr.tobytes())


def convert(run, out_dir):
    z = np.load(os.path.join(C.RAW, run + '.npz'))
    gt = C.GT(z)
    amin, amax, ainc, rmin, rmax, tinc, tscan = [float(x) for x in z['scan_meta']]
    sc = z['scan'].astype(np.float32)
    nb = sc.shape[1]
    th = z['scan_th']
    t_first = th + C.TAU_S
    t_last = t_first + (nb - 1) * tinc
    keep = (t_first >= gt.t[0] + 0.05) & (t_last <= gt.t[-1] - 0.05)
    r = sc[keep].copy()
    r[r >= rmax] = np.inf
    r[r < 0.05] = np.nan
    ts = t_last[keep]
    t0, t1 = ts[0] - 0.5, ts[-1] + 0.5
    ms, tm = z['ms'], z['ms_th']
    mi = (tm >= t0) & (tm <= t1)
    imu = np.stack([tm[mi], ms[mi, 5], -ms[mi, 0], -ms[mi, 1]], axis=1)
    vo, tv = z['vodom'], z['vodom_th']
    oi = (tv >= t0) & (tv <= t1)
    q = vo[oi, 3:7]
    yaw = np.arctan2(2 * (q[:, 3] * q[:, 2] + q[:, 0] * q[:, 1]), 1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2))
    odom = np.stack([tv[oi], vo[oi, 0], vo[oi, 1], yaw, vo[oi, 7], vo[oi, 12]], axis=1)
    tt = np.arange(max(t0, gt.t[0]), min(t1, gt.t[-1]), 0.01)
    base = C.compose(gt.v_pose(tt), np.array(C.BASE_IN_V))
    truth = np.column_stack([tt, base])
    # Times relative to a whole second before the first scan (t_ref in the meta), so no consumer
    # ever sees epoch times.
    t_ref = float(np.floor(ts[0]))
    ts = ts - t_ref
    for arr in (imu, odom, truth):
        arr[:, 0] -= t_ref
    meta = dict(name=run, version='real1111-1', source=f'{C.RAW}/{run}.npz',
                laser_to_base=list(C.LASER_IN_BASE), scan_hz=40.0, range_max=rmax,
                map_yaml=C.MAP_YAML,
                notes=dict(t_ref=t_ref, frame='tracking = base_link (rear axle), x along the laser x axis; truth = base pose from GLIM GT splines',
                           laser_in_v=list(C.LASER_IN_V), base_in_v=list(C.BASE_IN_V), tau_s=C.TAU_S,
                           scan_time='last beam', no_return='inf', invalid_below_m=0.05,
                           odom='/vesc/odom header time, pose of base_link', imu='MicroStrain header time, V frame'))
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, run + '.usds')
    write_usds(path, meta, ts, amin, ainc, tinc, r, imu, odom, truth)
    return dict(run=run, t_ref=t_ref, scans=int(keep.sum()), scans_total=int(len(th)), t_first_scan=float(ts[0]),
                t_last_scan=float(ts[-1]), imu=int(len(imu)), odom=int(len(odom)), truth=int(len(truth)),
                no_return_frac=float(np.isinf(r).mean()), invalid_frac=float(np.isnan(r).mean()),
                angle_min=amin, angle_inc=ainc, time_inc=tinc, beams=nb, bytes=os.path.getsize(path))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(C.DATA, 'usds'))
    ap.add_argument('--runs', nargs='*')
    a = ap.parse_args()
    runs = a.runs or C.all_runs()
    idx = {}
    for run in runs:
        idx[run] = convert(run, a.out)
        print(json.dumps(idx[run]))
    with open(os.path.join(a.out, 'index.json'), 'w') as f:
        json.dump(dict(laser_in_base=C.LASER_IN_BASE, laser_in_v=C.LASER_IN_V, base_in_v=C.BASE_IN_V,
                       tau_s=C.TAU_S, runs=idx), f, indent=1)


if __name__ == '__main__':
    main()
