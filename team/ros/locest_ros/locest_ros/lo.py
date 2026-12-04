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


def keep_window(frames, t_now, T, L=None, keep_min=3):
    """frames (t, pose, ...) oldest first: those of the last L metres driven (L > 0), else of the last T seconds."""
    if not L:
        return [f for f in frames if t_now - f[0] <= T]
    n, acc = len(frames), 0.0
    k = n - 1
    while k > 0:
        a, b = frames[k - 1][1], frames[k][1]
        acc += math.hypot(b[0] - a[0], b[1] - a[1])
        if acc > L and n - k >= keep_min:
            break
        k -= 1
    return frames[k:]


class LidarOdom:
    def __init__(self, T=3.0, vox=0.04, npts=400, iters=10, cauchy=0.03, knn=6, sig_pt=0.03, neff=40.0, prior_scale=1.0, prior_scale_yaw=None, cap=False, flat=0.01, gate_end=0.05, minage=0.0, quad=False, sided=False, lx=0.13, soft=False):
        self.T, self.vox, self.npts, self.iters, self.c, self.knn, self.sig_pt = T, vox, npts, iters, cauchy, knn, sig_pt
        self.neff, self.prior_scale = neff, prior_scale
        self.prior_scale_yaw = prior_scale if prior_scale_yaw is None else prior_scale_yaw
        self.flat_tol, self.gate_end, self.minage = flat, gate_end, minage
        self.sided, self.lx = sided, lx   # sided: neighbourhoods and matches only among points seen from the same side (thin walls)
        self.quad = quad   # True: local surface w = c + b u + a u^2 around each map point (curved walls) instead of its tangent line
        self.soft = soft   # True: no flatness cut; each map point weighted by sig_pt^2 / (sig_pt^2 + thickness^2 of its neighbourhood)
        self.cap = cap   # True: per-point info 1/sig^2 * min(1, neff / used) (fewer points -> less info); False: always neff points
        self.rec = None         # list -> per-scan record (t, prev pose, predicted pose, result, used points) for offline tests
        self.frames = []        # (t, pose_O (3,), px, py) base-frame points
        self.L = None           # [m] window by distance driven instead of time T (frames only when the car moved)
        self.kf_d, self.kf_a = 0.02, math.radians(1.0)
        self.pose = None
        self.tree = None

    def _rebuild(self, t_now):
        self.frames = keep_window(self.frames, t_now, self.T, self.L)
        P = []; O = []
        for t, X, px, py in reversed(self.frames):
            if t_now - t < self.minage and len(self.frames) > 5:
                continue
            c, s = math.cos(X[2]), math.sin(X[2])
            P.append(np.c_[X[0] + c * px - s * py, X[1] + s * px + c * py]); O.append(np.repeat([[X[0] + c * self.lx, X[1] + s * self.lx]], len(px), 0))
        if not P:
            for t, X, px, py in reversed(self.frames):
                c, s = math.cos(X[2]), math.sin(X[2]); P.append(np.c_[X[0] + c * px - s * py, X[1] + s * px + c * py]); O.append(np.repeat([[X[0] + c * self.lx, X[1] + s * self.lx]], len(px), 0))
        P = np.vstack(P); O = np.vstack(O)
        key = np.floor(P / self.vox).astype(np.int64); key = key[:, 0] * 1000003 + key[:, 1]
        _, first = np.unique(key, return_index=True)
        first = np.sort(first)
        self.M = P[first]; V = O[first] - self.M; self.V = V / np.maximum(np.linalg.norm(V, axis=1, keepdims=True), 1e-6)
        self.tree = cKDTree(self.M)
        K = min(self.knn * (2 if self.sided else 1), len(self.M))
        _, nb = self.tree.query(self.M, k=K)
        if self.sided:                                                   # keep neighbours seen from the same side
            wm = (np.einsum('nkd,nd->nk', self.V[nb], self.V) > 0.0).astype(float)
            wm[:, 0] = 1.0
            # use the knn nearest same-side neighbours
            cs = np.cumsum(wm, axis=1); wm = wm * (cs <= self.knn)
        else:
            wm = np.ones(nb.shape)
        ws = np.maximum(wm.sum(1, keepdims=True), 1.0)
        mu = np.einsum('nk,nkd->nd', wm, self.M[nb]) / ws
        Q = (self.M[nb] - mu[:, None, :]) * np.sqrt(wm)[:, :, None]
        sxx = (Q[:, :, 0] ** 2).sum(1) / ws[:, 0]; syy = (Q[:, :, 1] ** 2).sum(1) / ws[:, 0]; sxy = (Q[:, :, 0] * Q[:, :, 1]).sum(1) / ws[:, 0]
        ang = 0.5 * np.arctan2(2 * sxy, sxx - syy)                 # major axis = line direction
        self.N = np.c_[-np.sin(ang), np.cos(ang)]
        lam_small = 0.5 * (sxx + syy) - np.sqrt((0.5 * (sxx - syy)) ** 2 + sxy ** 2)
        self.flat = lam_small < self.flat_tol ** 2                          # neighbours lie on a line within 1 cm
        if self.sided:
            flip = np.einsum('nd,nd->n', self.N, self.V) < 0; self.N[flip] *= -1     # normal towards the side it was seen from
            self.flat &= wm.sum(1) >= 4
        if self.quad:
            self.Tg = np.c_[np.cos(ang), np.sin(ang)]
            R = self.M[nb] - self.M[:, None, :]                            # neighbours relative to the point itself
            u = R[:, :, 0] * self.Tg[:, None, 0] + R[:, :, 1] * self.Tg[:, None, 1]
            w = R[:, :, 0] * self.N[:, None, 0] + R[:, :, 1] * self.N[:, None, 1]
            A = np.stack([np.ones_like(u), u, u * u], axis=2)              # (N, k, 3)
            AtA = np.einsum('nki,nkj->nij', A, A) + 1e-8 * np.eye(3); Atw = np.einsum('nki,nk->ni', A, w)
            self.Q = np.linalg.solve(AtA, Atw[:, :, None])[:, :, 0]      # c, b, a
            res = w - np.einsum('nki,ni->nk', A, self.Q)
            self.flat = np.sqrt((res ** 2).mean(1)) < self.flat_tol       # neighbours lie on the fitted curve
            lam_small = (res ** 2).mean(1)
        self.Wq = np.ones(len(self.M))
        if self.soft:
            self.Wq = self.sig_pt ** 2 / (self.sig_pt ** 2 + np.maximum(lam_small, 0.0))
            self.flat = wm.sum(1) >= 3

    def add(self, t, px, py, d_odo, W_odo):
        """d_odo: wheel/gyro motion since the previous scan (in the previous base frame), W_odo its information"""
        if self.pose is None:
            self.pose = np.zeros(3); self.frames.append((t, self.pose.copy(), px, py)); self._rebuild(t)
            return self.pose.copy(), True
        Xp = pose_of(se2(*self.pose) @ se2(*d_odo)); X = Xp.copy()
        sel = np.linspace(0, len(px) - 1, min(self.npts, len(px))).astype(int); qx, qy = px[sel], py[sel]
        ok = False; nuse = 0
        for it in range(self.iters):
            gate = max(self.gate_end, 0.20 * 0.7 ** it)
            c, s = math.cos(X[2]), math.sin(X[2])
            mx = X[0] + c * qx - s * qy; my = X[1] + s * qx + c * qy
            if self.sided:                                               # nearest map point seen from the same side as this beam
                ox, oy = X[0] + c * self.lx, X[1] + s * self.lx
                dk, jk = self.tree.query(np.c_[mx, my], k=4)
                vb = np.c_[ox - mx, oy - my]; vb /= np.maximum(np.linalg.norm(vb, axis=1, keepdims=True), 1e-6)
                same = np.einsum('nkd,nd->nk', self.V[jk], vb) > 0.0
                pick = np.argmax(same, axis=1); okp = same[np.arange(len(mx)), pick]
                j = jk[np.arange(len(mx)), pick]; dist = np.where(okp, dk[np.arange(len(mx)), pick], 9.0)
            else:
                dist, j = self.tree.query(np.c_[mx, my])
            n = self.N[j]; q = self.M[j]
            if self.quad:
                tg = self.Tg[j]; cq = self.Q[j]
                ux = tg[:, 0] * (mx - q[:, 0]) + tg[:, 1] * (my - q[:, 1]); wn = n[:, 0] * (mx - q[:, 0]) + n[:, 1] * (my - q[:, 1])
                d = wn - (cq[:, 0] + cq[:, 1] * ux + cq[:, 2] * ux * ux)
                slope = cq[:, 1] + 2 * cq[:, 2] * ux
                n = np.c_[n[:, 0] - slope * tg[:, 0], n[:, 1] - slope * tg[:, 1]]   # gradient of the residual
            else:
                d = n[:, 0] * (mx - q[:, 0]) + n[:, 1] * (my - q[:, 1])
            use = (dist < gate) & self.flat[j]
            if use.sum() < 30:
                break
            nuse = int(use.sum())
            w = use * self.Wq[j] / (1.0 + (d / self.c) ** 2) / self.sig_pt ** 2 * (min(1.0, self.neff / max(use.sum(), 1)) if self.cap else self.neff / max(use.sum(), 1))
            J = np.c_[n[:, 0], n[:, 1], n[:, 0] * (-s * qx - c * qy) + n[:, 1] * (c * qx - s * qy)]
            H = (J * w[:, None]).T @ J; g = (J * w[:, None]).T @ d
            # odometry prior in the previous-pose frame (approximated in the world frame by rotating W_odo)
            c0, s0 = math.cos(self.pose[2]), math.sin(self.pose[2]); Rb = np.array([[c0, -s0, 0], [s0, c0, 0], [0, 0, 1]])
            Sc = np.diag([math.sqrt(self.prior_scale)] * 2 + [math.sqrt(self.prior_scale_yaw)]); Wp = Sc @ (Rb @ W_odo @ Rb.T) @ Sc; r = X - Xp; r[2] = wrap(r[2])
            step = -np.linalg.solve(H + Wp + 1e-9 * np.eye(3), g + Wp @ r)
            X = X + step; X[2] = wrap(X[2]); ok = True
            if gate <= self.gate_end and np.abs(step[:2]).max() < 1e-4 and abs(step[2]) < 1e-4:
                break
        if self.rec is not None:
            self.rec.append((t, *self.pose, *Xp, *X, nuse))
        self.pose = X
        if self.L and self.frames:                                   # by distance: a frame only once the car moved
            Xl = self.frames[-1][1]
            if math.hypot(X[0] - Xl[0], X[1] - Xl[1]) < self.kf_d and abs(wrap(X[2] - Xl[2])) < self.kf_a:
                return X.copy(), ok
        self.frames.append((t, X.copy(), px, py)); self._rebuild(t)
        return X.copy(), ok
