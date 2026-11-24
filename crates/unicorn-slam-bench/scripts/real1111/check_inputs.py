#!/usr/bin/env python3
"""Input checks for the real 1111 runs before localization: wheel-odometry scale and yaw rate
against the GT, gyro scale and bias, slip angle on straights at the rear axle.

Read only. Prints one line per run and writes a JSON summary when --out is given.
GT = GLIM pose of the MicroStrain IMU (10 Hz, header times), V = IMU frame rotated 180 deg
about z. Rear axle (base_link) at V + (-0.266, +0.033) m (nominal).
"""
import argparse, glob, json, os
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation as R
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import ur_paths  # noqa: E402

RAW = ur_paths.REAL1111_RAW
BASE_IN_V = (-0.266, 0.033)


def yaw_of(q):
    m = R.from_quat(q).as_matrix()
    return np.arctan2(m[:, 1, 0], m[:, 0, 0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    rows = {}
    print('%-20s %6s %5s %7s %7s %6s %6s %8s' % ('run', 'odo/gt', 'nst', 'betaB', 'betaV', 'w_o/g', 'gz/g', 'gzbias'))
    for f in sorted(glob.glob(RAW + '/*.npz')):
        n = os.path.basename(f)[:-4]
        z = np.load(f)
        gt, t = z['gt'], z['gt_th']
        yaw_v = np.unwrap(yaw_of(gt[:, 3:7])) + np.pi
        px, py, pyaw = CubicSpline(t, gt[:, 0]), CubicSpline(t, gt[:, 1]), CubicSpline(t, yaw_v)
        vo, tv = z['vodom'], z['vodom_th']
        m = (tv > t[0] + 0.2) & (tv < t[-1] - 0.2)
        tv, vx_odo, wz_odo = tv[m], vo[m, 7], vo[m, 12]
        th, w = pyaw(tv), pyaw(tv, 1)
        c, s = np.cos(th), np.sin(th)
        vxw, vyw = px(tv, 1), py(tv, 1)
        vxV, vyV = c * vxw + s * vyw, -s * vxw + c * vyw
        # velocity of the rear axle: v_V + w x r, r = base - V
        vxB = vxV - w * BASE_IN_V[1]
        vyB = vyV + w * BASE_IN_V[0]
        sel = np.abs(vxB) > 1.0
        straight = sel & (np.abs(w) < 0.15)
        d_odo = np.trapezoid(np.abs(vx_odo[sel]), tv[sel]) if sel.any() else np.nan
        d_gt = np.trapezoid(np.abs(vxB[sel]), tv[sel]) if sel.any() else np.nan
        med = lambda v: float(np.degrees(np.median(v))) if len(v) > 20 else float('nan')
        beta_b = med(np.arctan2(vyB[straight], np.abs(vxB[straight])))
        beta_v = med(np.arctan2(vyV[straight], np.abs(vxV[straight])))
        sw = sel & (np.abs(w) > 0.3)
        wr = float(np.median(wz_odo[sw] / w[sw])) if sw.sum() > 20 else float('nan')
        ms, tm = z['ms'], z['ms_th']
        mm = (tm > t[0] + 0.2) & (tm < t[-1] - 0.2)
        wg, gz = pyaw(tm[mm], 1), ms[mm, 5]
        big = np.abs(wg) > 0.3
        gr = float(np.median(gz[big] / wg[big])) if big.sum() > 20 else float('nan')
        still = np.abs(wg) < 0.02
        bias = float(np.median(gz[still] - wg[still])) if still.sum() > 50 else float('nan')
        rows[n] = dict(odo_over_gt_dist=float(d_odo / d_gt), n_straight=int(straight.sum()),
                       beta_rear_straight_deg=beta_b, beta_V_straight_deg=beta_v,
                       odom_w_over_gt=wr, gyro_over_gt=gr, gyro_bias_still=bias)
        print('%-20s %6.3f %5d %7.2f %7.2f %6.2f %6.3f %8.4f' % (n, d_odo / d_gt, straight.sum(), beta_b, beta_v, wr, gr, bias))
    if a.out:
        with open(a.out, 'w') as fo:
            json.dump(rows, fo, indent=1)


if __name__ == '__main__':
    main()
