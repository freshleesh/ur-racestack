"""2D lidar odometry: scan-to-local-map point-to-line ICP with a wheel + gyro prior (2026-12-01, used by the factor graph in fg.py).

Map independent: the local map is built only from the car's own recent scans, so moved walls are stacked where they
really are. Poses live in an odometry frame O (starts at the first scan).
  - initial guess: previous pose + wheel/gyro motion since the previous scan
  - residual: n_q . (T p - q), q = nearest local-map point, n_q its normal (PCA of its neighbours)
  - Cauchy weight, gate shrinking 0.20 -> 0.05 m, plus the wheel/gyro motion as a prior (keeps the along-wall direction
    on straights, where the walls give no information)
  - the scan is added to the local map; points older than `T` seconds are dropped; one point per `vox` cell
"""
import math

import numpy as np
from scipy.spatial import cKDTree

from locest_ros.estimator import se2, wrap


def pose_of(T):
    return np.array([T[0, 2], T[1, 2], math.atan2(T[1, 0], T[0, 0])])


class LidarOdom:
    def __init__(self, T=3.0, vox=0.04, npts=400, iters=10, cauchy=0.03, knn=6, sig_pt=0.03, neff=40.0, prior_scale=1.0):
        self.T, self.vox, self.npts, self.iters, self.c, self.knn, self.sig_pt = T, vox, npts, iters, cauchy, knn, sig_pt
        self.neff, self.prior_scale = neff, prior_scale
        self.frames = []        # (t, pose_O (3,), px, py) base-frame points
        self.pose = None
        self.tree = None

    def _rebuild(self, t_now):
        self.frames = [f for f in self.frames if t_now - f[0] <= self.T]
        P = []
        for t, X, px, py in reversed(self.frames):
            c, s = math.cos(X[2]), math.sin(X[2])
            P.append(np.c_[X[0] + c * px - s * py, X[1] + s * px + c * py])
        P = np.vstack(P)
        key = np.floor(P / self.vox).astype(np.int64); key = key[:, 0] * 1000003 + key[:, 1]
        _, first = np.unique(key, return_index=True)
        self.M = P[np.sort(first)]
        self.tree = cKDTree(self.M)
        _, nb = self.tree.query(self.M, k=min(self.knn, len(self.M)))
        Q = self.M[nb] - self.M[nb].mean(axis=1, keepdims=True)
        sxx = (Q[:, :, 0] ** 2).mean(1); syy = (Q[:, :, 1] ** 2).mean(1); sxy = (Q[:, :, 0] * Q[:, :, 1]).mean(1)
        ang = 0.5 * np.arctan2(2 * sxy, sxx - syy)                 # major axis = line direction
        self.N = np.c_[-np.sin(ang), np.cos(ang)]
        lam_small = 0.5 * (sxx + syy) - np.sqrt((0.5 * (sxx - syy)) ** 2 + sxy ** 2)
        self.flat = lam_small < 0.01 ** 2                          # neighbours lie on a line within 1 cm

    def add(self, t, px, py, d_odo, W_odo):
        """d_odo: wheel/gyro motion since the previous scan (in the previous base frame), W_odo its information"""
        if self.pose is None:
            self.pose = np.zeros(3); self.frames.append((t, self.pose.copy(), px, py)); self._rebuild(t)
            return self.pose.copy(), True
        Xp = pose_of(se2(*self.pose) @ se2(*d_odo)); X = Xp.copy()
        sel = np.linspace(0, len(px) - 1, min(self.npts, len(px))).astype(int); qx, qy = px[sel], py[sel]
        ok = False
        for it in range(self.iters):
            gate = max(0.05, 0.20 * 0.7 ** it)
            c, s = math.cos(X[2]), math.sin(X[2])
            mx = X[0] + c * qx - s * qy; my = X[1] + s * qx + c * qy
            dist, j = self.tree.query(np.c_[mx, my])
            n = self.N[j]; q = self.M[j]
            d = n[:, 0] * (mx - q[:, 0]) + n[:, 1] * (my - q[:, 1])
            use = (dist < gate) & self.flat[j]
            if use.sum() < 30:
                break
            w = use / (1.0 + (d / self.c) ** 2) / self.sig_pt ** 2 * (self.neff / max(use.sum(), 1))
            J = np.c_[n[:, 0], n[:, 1], n[:, 0] * (-s * qx - c * qy) + n[:, 1] * (c * qx - s * qy)]
            H = (J * w[:, None]).T @ J; g = (J * w[:, None]).T @ d
            # odometry prior in the previous-pose frame (approximated in the world frame by rotating W_odo)
            c0, s0 = math.cos(self.pose[2]), math.sin(self.pose[2]); Rb = np.array([[c0, -s0, 0], [s0, c0, 0], [0, 0, 1]])
            Wp = self.prior_scale * (Rb @ W_odo @ Rb.T); r = X - Xp; r[2] = wrap(r[2])
            step = -np.linalg.solve(H + Wp + 1e-9 * np.eye(3), g + Wp @ r)
            X = X + step; X[2] = wrap(X[2]); ok = True
            if gate <= 0.05 and np.abs(step[:2]).max() < 1e-4 and abs(step[2]) < 1e-4:
                break
        self.pose = X
        self.frames.append((t, X.copy(), px, py)); self._rebuild(t)
        return X.copy(), ok
