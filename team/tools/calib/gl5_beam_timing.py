"""GL-5 within-scan beam timing from a floor-spin bag (car rotated in place on the floor).

    python3 gl5_beam_timing.py <floorspin_bag>

Reference = median of the scans while the car is still (first seconds, same viewpoint).
Each spinning scan is deskewed with the MicroStrain gyro under a hypothesis (beam order, first-beam
time c relative to header.stamp), registered to the reference, and the first/last 30 % of its beams
are rotation-fitted separately with the full-scan translation held. Correct timing -> their yaw
difference ~ 0. No deskew -> ~ |wz| * 13 ms. Wrong order -> about twice that.
"""
import math
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, '.')
import deskew_check as D  # noqa: E402


def rot2(y):
    return np.array([[math.cos(y), -math.sin(y)], [math.sin(y), math.cos(y)]])


def icp(src, tree, dst, yaw0, t0, t_fixed=None, iters=30):
    R, t = rot2(yaw0), (t0 if t_fixed is None else t_fixed)
    for _ in range(iters):
        d, i = tree.query(src @ R.T + t)
        k = d < max(0.03, np.quantile(d, 0.8))
        A, B = src[k], dst[i[k]]
        if t_fixed is None:
            ca, cb = A.mean(0), B.mean(0)
        else:
            ca, cb, B = np.zeros(2), np.zeros(2), B - t_fixed
        U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
        R = Vt.T @ np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
        if t_fixed is None:
            t = cb - ca @ R.T
    d, _ = tree.query(src @ R.T + t)
    return math.atan2(R[1, 0], R[0, 0]), t, np.median(d)


def main(bag):
    B = D.read(bag, ['/microstrain/imu/data_raw', '/scan'])
    imus, scans = B['/microstrain/imu/data_raw'], B['/scan']
    t_imu = np.array([D.stamp(m) for m in imus])
    w = np.array([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for m in imus])
    still = np.linalg.norm(w, axis=1) < 0.03
    first_move = t_imu[np.argmax(~still & (t_imu > t_imu[0] + 0.5))]
    bias = w[still & (t_imu < first_move)].mean(0)
    tg, slerp, wb = D.gyro_orientation(imus, bias)
    R_ms_s = D.R_BASE_MS.T @ D.R_BASE_GL5

    n = len(scans[0].ranges)
    a_all = scans[0].angle_min + np.arange(n) * scans[0].angle_increment
    dt_beam = 0.025 / (n * 2 * math.pi / (scans[0].angle_max - scans[0].angle_min))

    still_scans = [s for s in scans if D.stamp(s) < first_move - 0.1]
    Rs = np.array([list(s.ranges) for s in still_scans], float)
    Rs[~np.isfinite(Rs)] = np.nan
    with np.errstate(all='ignore'):
        rs = np.nanmedian(Rs, axis=0)
    ok = np.isfinite(rs) & (rs > 0.15) & (rs < 8)
    ref = np.c_[rs[ok] * np.cos(a_all[ok]), rs[ok] * np.sin(a_all[ok])]
    tree = cKDTree(ref)
    t_ref0 = D.stamp(still_scans[-1])
    print(f'{len(scans)} scans, still until {first_move - D.stamp(scans[0]):.1f} s '
          f'({len(still_scans)} reference scans), gyro bias {np.round(bias, 4)}')

    def gyro_yaw(t):
        t = float(np.clip(t, tg[0], tg[-1]))
        Rr = R_ms_s.T @ slerp([t_ref0]).as_matrix()[0].T @ slerp([t]).as_matrix()[0] @ R_ms_s
        return math.atan2(Rr[1, 0], Rr[0, 0])

    sel = []
    for s in scans:
        t = D.stamp(s)
        wz = abs(np.interp(t, tg, wb[:, 2]))
        if t > first_move and wz > 0.8:
            r = np.array(s.ranges)
            g = np.isfinite(r) & (r > 0.15) & (r < 8)
            if g.sum() > 600:
                idx = np.nonzero(g)[0]
                sel.append((t, wz, np.sign(np.interp(t, tg, wb[:, 2])), idx,
                            np.c_[r[g] * np.cos(a_all[g]), r[g] * np.sin(a_all[g]), np.zeros(g.sum())]))
    print(f'{len(sel)} spinning scans with |wz| > 0.8 rad/s (median |wz| '
          f'{np.median([x[1] for x in sel]):.2f} rad/s), dt_beam {dt_beam*1e6:.2f} us')

    def test(order, c, skew=True):
        errs, res = [], []
        for t, wz, sg, idx, p in sel:
            k = idx if order > 0 else (n - 1 - idx)
            tref = t + c
            q = D.deskew(p, t + c + k * dt_beam, tref, slerp, R_ms_s)[:, :2] if skew else p[:, :2]
            y0 = gyro_yaw(tref)
            yf, tf, rf = icp(q, tree, ref, y0, np.zeros(2))
            if rf > 0.05:                                  # registration failed
                continue
            lo, hi = idx < np.quantile(idx, 0.3), idx > np.quantile(idx, 0.7)
            d = icp(q[hi], tree, ref, yf, tf, t_fixed=tf)[0] - icp(q[lo], tree, ref, yf, tf, t_fixed=tf)[0]
            d = (d + math.pi) % (2 * math.pi) - math.pi
            errs.append(math.degrees(d) * sg)
            res.append(rf)
        e = np.array(errs)
        return np.median(e), np.median(np.abs(e)), len(e), np.median(res) * 100

    exp = np.median([x[1] for x in sel]) * 0.4 * n * dt_beam
    print(f'expected raw distortion between segment centres: ~{math.degrees(exp):.2f} deg')
    v = test(+1, 0.0, skew=False)
    print(f'no deskew     : signed {v[0]:+.3f} deg | |err| {v[1]:.3f} | n {v[2]} | reg res {v[3]:.1f} cm')
    for order in (+1, -1):
        for c in np.arange(-0.030, 0.0101, 0.005):
            v = test(order, c)
            print(f'order {"+" if order > 0 else "-"} c {c*1000:+5.1f} ms: signed {v[0]:+.3f} deg | '
                  f'|err| {v[1]:.3f} | n {v[2]} | reg res {v[3]:.1f} cm')


if __name__ == '__main__':
    main(sys.argv[1])
