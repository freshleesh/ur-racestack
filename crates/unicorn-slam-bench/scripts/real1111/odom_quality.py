#!/usr/bin/env python3
"""Quality of the wheel-odometry variants against the GT (phase 2, 2026-11-14-real-car-config).

Per run and per odometry variant (make_odom.py outputs):
- dist_ratio: odometry distance / GT distance of the rear axle (base_link) while |v_x| > 1 m/s
  (as check_inputs.py);
- speed error: odometry v - GT forward speed of base_link, median and p95 of |.|, while |v_x| > 1 m/s;
- yaw-rate ratio: median of w_odo / w_gt where |w_gt| > 0.3 rad/s and |v_x| > 1 m/s (as check_inputs.py);
- dead reckoning: from the GT base pose at t0 (every 0.25 s), integrate T = 0.5 / 1 s of odometry and
  compare with the GT base pose at t0 + T: position error median / p95 per group. Variants:
  `pose`: the odometry's own pose increments (what the extrapolator gets from a full /vesc/odom);
  `gyro`: the odometry's forward distance along the gyro heading (wheel speed only, yaw from the
  MicroStrain gyro, bias not removed: what the speed-only mode gets).
Writes <out>/odom_quality_per_run.csv, odom_quality_per_group.csv and odom_quality.json.
"""
import argparse, csv, json, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import real1111_common as C  # noqa: E402

PHI = C.BASE_IN_V[2]  # yaw of base_link in V


def gt_base(gt, t):
    """GT base_link pose (x, y, yaw) and forward speed / yaw rate at t."""
    pv = gt.v_pose(t)
    pb = C.compose(pv, np.array(C.BASE_IN_V))
    vx, vy, w = gt.v_twist(t)
    rx, ry = C.BASE_IN_V[0], C.BASE_IN_V[1]
    vbx, vby = vx - w * ry, vy + w * rx  # velocity of the base point, V axes
    c, s = np.cos(PHI), np.sin(PHI)
    return pb, c * vbx + s * vby, -s * vbx + c * vby, w


def load_odom(path):
    a = np.loadtxt(path, delimiter=',', skiprows=1)
    return a  # t, x, y, yaw, v, w (dataset time)


def dead_reckon(odom, imu_t, imu_w, gt, t_ref, horizons, step=0.25, mode='pose'):
    t = odom[:, 0] + t_ref
    out = {h: [] for h in horizons}
    lo, hi = max(t[0], gt.t[0]) + 0.2, min(t[-1], gt.t[-1]) - max(horizons) - 0.2
    if hi <= lo:
        return {h: np.array([]) for h in horizons}
    # odometry chain (base pose in the odometry frame), and gyro-heading chain
    if mode == 'gyro':
        yaw_g = np.concatenate([[0.0], np.cumsum(imu_w[:-1] * np.diff(imu_t))])
        hd = np.interp(t, imu_t, yaw_g)
        dx = np.diff(np.c_[odom[:, 1], odom[:, 2]], axis=0)
        # forward distance of each odometry step in the odometry's own heading
        fwd = np.cos(odom[:-1, 3]) * dx[:, 0] + np.sin(odom[:-1, 3]) * dx[:, 1]
        hm = 0.5 * (hd[:-1] + hd[1:])
        cx = np.concatenate([[0.0], np.cumsum(fwd * np.cos(hm))])
        cy = np.concatenate([[0.0], np.cumsum(fwd * np.sin(hm))])
        chain = np.c_[cx, cy, hd]
    else:
        chain = odom[:, 1:4]
    for t0 in np.arange(lo, hi, step):
        def at(tt):
            k = np.clip(np.searchsorted(t, tt), 1, len(t) - 1)
            u = (tt - t[k - 1]) / max(t[k] - t[k - 1], 1e-9)
            a, b = chain[k - 1], chain[k]
            return np.array([a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2])])
        o0 = at(t0)
        g0 = gt_base(gt, np.array([t0]))[0][0]
        for h in horizons:
            o1 = at(t0 + h)
            rel = C.compose(C.inverse(o0), o1)
            pred = C.compose(g0, rel)
            g1 = gt_base(gt, np.array([t0 + h]))[0][0]
            out[h].append(np.hypot(pred[0] - g1[0], pred[1] - g1[1]))
    return {h: np.array(v) for h, v in out.items()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--odom-dir', required=True, help='folder with <variant>/<run>.csv')
    ap.add_argument('--variants', nargs='+', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        idx = json.load(f)['runs']
    horizons = (0.5, 1.0)
    rows, pooled = [], {}
    for run in C.all_runs():
        z = np.load(os.path.join(C.RAW, run + '.npz'))
        gt = C.GT(z)
        t_ref = idx[run]['t_ref']
        ms, tm = z['ms'], z['ms_th']
        for var in a.variants:
            od = load_odom(os.path.join(a.odom_dir, var, run + '.csv'))
            t = od[:, 0] + t_ref
            m = (t > gt.t[0] + 0.2) & (t < gt.t[-1] - 0.2)
            pb, vx, vy, w = gt_base(gt, t[m])
            v_o, w_o = od[m, 4], od[m, 5]
            sel = np.abs(vx) > 1.0
            tt = t[m]
            d_o = np.trapezoid(np.abs(v_o[sel]), tt[sel]) if sel.sum() > 2 else np.nan
            d_g = np.trapezoid(np.abs(vx[sel]), tt[sel]) if sel.sum() > 2 else np.nan
            ev = np.abs(v_o - vx)[sel]
            sw = sel & (np.abs(w) > 0.3)
            wr = float(np.median(w_o[sw] / w[sw])) if sw.sum() > 20 else float('nan')
            r = dict(run=run, group=C.group_of(run), tire=C.tire_of(run), variant=var,
                     dist_ratio=float(d_o / d_g), speed_err_med=float(np.median(ev)) if len(ev) else np.nan,
                     speed_err_p95=float(np.percentile(ev, 95)) if len(ev) else np.nan, yawrate_ratio=wr)
            for mode in ('pose', 'gyro'):
                dr = dead_reckon(od, tm, ms[:, 5], gt, t_ref, horizons, mode=mode)
                for h in horizons:
                    e = dr[h]
                    r[f'dr_{mode}_{h:g}s_med'] = float(np.median(e)) if len(e) else np.nan
                    r[f'dr_{mode}_{h:g}s_p95'] = float(np.percentile(e, 95)) if len(e) else np.nan
                    for key in ('all', 'group:' + C.group_of(run), 'tire:' + C.tire_of(run)):
                        pooled.setdefault((var, mode, h, key), []).append(e)
            rows.append(r)
            print(' '.join(f'{k}={v:.3f}' if isinstance(v, float) else f'{k}={v}' for k, v in r.items()))
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'odom_quality_per_run.csv'), 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        wr.writeheader()
        for r in rows:
            wr.writerow({k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items()})
    grows = []
    for (var, mode, h, key), es in sorted(pooled.items()):
        e = np.concatenate(es)
        grows.append(dict(variant=var, mode=mode, horizon_s=h, set=key, n=int(len(e)),
                          median_m=float(np.median(e)), p95_m=float(np.percentile(e, 95))))
    with open(os.path.join(a.out, 'odom_quality_per_group.csv'), 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=list(grows[0].keys()))
        wr.writeheader()
        for r in grows:
            wr.writerow({k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items()})
    with open(os.path.join(a.out, 'odom_quality.json'), 'w') as f:
        json.dump(dict(per_run=rows, per_group=grows), f, indent=1)


if __name__ == '__main__':
    main()
