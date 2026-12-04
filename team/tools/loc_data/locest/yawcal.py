"""Heading consistency per bag on straight, fast driving (|w| < 0.15 rad/s, v > 1.5 m/s), carto frame [deg]:
    gt_yaw - travel_dir   (livox->base extrinsic + map alignment, from the GT itself)
    scan_yaw - travel_dir (GL-5 extrinsic: yaw of a free scan registration started at GT, vs the direction of motion)
travel_dir = direction of the GT velocity (non-holonomic car on straights => true base heading)."""
import math, os, sys
import numpy as np
from locest import run as R
from locest.calib import register
from locest.estimator import Estimator, Params
from locest.field import DistanceField
from locest.data import load

def wrapd(a): return math.degrees((a + math.pi) % (2 * math.pi) - math.pi)

def main(bag):
    D = load(bag); F = DistanceField(os.path.join(R.MAPD, 'map_1121_1425.yaml')); T = R.map_tf()
    g = np.load(os.path.join(R.L, 'gt', bag + '_gt.npz')); m = g['valid']; t = g['t'][m]
    x, y, yw = g['x'][m], g['y'][m], np.unwrap(g['yaw'][m])
    vx, vy = np.gradient(x, t), np.gradient(y, t)
    imu = D['imu']; est = Estimator(F, D['laser'], (0, 0, 0), params=Params(deskew=True, beam_step=2))
    A = []
    for s in D['scans'][::2]:
        tm = s[0] + s[1] * len(s[4]) / 2
        if not t[0] + 1 < tm < t[-1] - 1: continue
        w = np.interp(tm, imu[:, 0], imu[:, 1]); v = math.hypot(np.interp(tm, t, vx), np.interp(tm, t, vy))
        if abs(w) > 0.15 or v < 1.5: continue
        G = np.array(R.to_carto(np.interp(tm, t, x), np.interp(tm, t, y), np.interp(tm, t, yw), T))
        trav = math.atan2(np.interp(tm, t, vy), np.interp(tm, t, vx)) - T[2]
        th = np.linspace(s[0], s[0] + s[1] * len(s[4]), 5)   # deskew with the GT motion
        est.hist = [(tq, *R.to_carto(np.interp(tq, t, x), np.interp(tq, t, y), np.interp(tq, t, yw), T)) for tq in th]
        _, px, py = est.scan_points(*s)
        X, inl, _ = register(F, px, py, G, iters=20)
        if inl < 0.8: continue
        A.append((wrapd(G[2] - trav), wrapd(X[2] - trav)))
    A = np.array(A)
    q = lambda c: f'{np.median(A[:, c]):+.2f} [{np.percentile(A[:, c], 25):+.1f},{np.percentile(A[:, c], 75):+.1f}]'
    print(f'{bag[9:]} n={len(A):4d}  gt_yaw-travel {q(0)}  scan_yaw-travel {q(1)}', flush=True)

if __name__ == '__main__':
    main(sys.argv[1])
