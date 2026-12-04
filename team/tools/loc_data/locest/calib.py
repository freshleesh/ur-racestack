"""Free scan-to-map registration at GT poses -> pose offset of the scan in the base frame (laser extrinsic / map check).
    python3 -m locest.calib <bag> [n_scans]   prints median d_lon, d_lat [cm], d_yaw [deg] of the best-fit pose vs GT."""
import math, os, sys
import numpy as np
from locest import run as R
from locest.estimator import Estimator, Params
from locest.field import DistanceField
from locest.data import load

def register(F, px, py, X, iters=30, h=0.1):
    X = np.array(X, float)
    for _ in range(iters):
        c, s = math.cos(X[2]), math.sin(X[2])
        d, gx, gy = F.query(X[0] + c * px - s * py, X[1] + s * px + c * py)
        w = np.where(d <= h, 1.0, h / np.maximum(d, 1e-9)) * (d < 0.9 * F.max_dist)
        J = np.c_[gx, gy, gx * (-s * px - c * py) + gy * (c * px - s * py)]
        H = (J * w[:, None]).T @ J + np.diag([1e-6, 1e-6, 1e-6]) * len(px)
        X -= np.linalg.solve(H, (J * w[:, None]).T @ d)
    ev = np.linalg.eigvalsh(H[:2, :2] / len(px))
    return X, float(np.mean(d < 0.1)), ev

if __name__ == '__main__':
    bag = sys.argv[1]; n = int(sys.argv[2]) if len(sys.argv) > 2 else 300
    D = load(bag); F = DistanceField(os.path.join(R.MAPD, 'map_1121_1425.yaml')); T = R.map_tf()
    g = np.load(os.path.join(R.L, 'gt', bag + '_gt.npz'))
    est = Estimator(F, D['laser'], (0, 0, 0), params=Params(deskew=False, beam_step=2))
    od = D['odom']; rows = []
    for s in D['scans'][::max(1, len(D['scans']) // n)]:
        tm = s[0] + s[1] * len(s[4]) / 2
        j = np.searchsorted(g['t'], tm)
        if j <= 0 or j >= len(g['t']) or not g['valid'][j] or abs(np.interp(tm, od[:, 0], od[:, 1])) > 1.0:
            continue                                            # slow scans only (no deskew / timing effects)
        G = np.array(R.to_carto(np.interp(tm, g['t'], g['x']), np.interp(tm, g['t'], g['y']),
                                np.interp(tm, g['t'], np.unwrap(g['yaw'])), T))
        _, px, py = est.scan_points(*s)
        X, inl, ev = register(F, px, py, G)
        if inl < 0.8 or ev[0] < 0.05:                            # only well-constrained fits
            continue
        dxy = X[:2] - G[:2]; a = G[2]
        rows.append((math.cos(a) * dxy[0] + math.sin(a) * dxy[1], -math.sin(a) * dxy[0] + math.cos(a) * dxy[1],
                     math.degrees(R.Estimator and ((X[2] - a + math.pi) % (2 * math.pi) - math.pi)), inl))
    A = np.array(rows)
    if len(A) == 0:
        print(bag, 'no usable scans'); sys.exit()
    q = np.percentile(A, [25, 50, 75], 0)
    print(f'{bag[9:]} n={len(A)} lon {q[1,0]*100:+.1f} [{q[0,0]*100:+.0f},{q[2,0]*100:+.0f}] cm  lat {q[1,1]*100:+.1f} [{q[0,1]*100:+.0f},{q[2,1]*100:+.0f}] cm  yaw {q[1,2]:+.2f} [{q[0,2]:+.1f},{q[2,2]:+.1f}] deg  inl {q[1,3]:.2f}')
