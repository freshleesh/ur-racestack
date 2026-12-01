"""Sliding-window factor graph for the curve map (2026-12-01; est.fg = true switches CurveEstimator.update to it).

Why: on a changed track (walls moved on purpose) one scan can favour a heading 2-3 deg off, and the filter walks there
in steps no single-scan test can see (U-turn exit, bags rec_1201_1137 / 1224). Stacking scans as independent
measurements made it worse: the same moved wall was counted once per scan. Here a wall counts once per window.

Variables: the base pose at every scan of the last fg_T seconds.
Factors:
  - gyro + wheel between consecutive scans (measured gyro noise fg_sw0 / fg_swk, not the filter's inflated sig_w*)
  - lidar odometry between consecutive scans (lo.py: scan-to-local-map ICP, map independent)
  - ONE map factor for the window: the points of all scans in it, thinned to one point per fg_vox cell in the map frame,
    each kept point attached to its own scan pose (same residual model as CurveEstimator: Cauchy, gate, incidence,
    range weight); total information fg_neff points
  - prior on the oldest pose: Schur complement of the relative factors of the pose that left the window
Gauss-Newton, warm started from the previous solution (fg_iters iterations). The newest pose replaces the filter pose.
Offline (laptop, bags of 11-28 .. 12-01, curve map map_1127_1959), fg_T 0.5, fg_iters 2, fg_npts 80:
  U-turn exit heading off by > 1.5 deg (vs gyro), 5 changed-track bags: 3.2 s -> 0.5 s; recovery from a start 13 cm /
  1.5 deg off (rec_1201_1242) 1 s sooner; normal track fit and jitter unchanged; ~10 ms solve + ~6 ms lidar odometry.
"""
import math
import time

import numpy as np

from locest_ros.estimator import se2, wrap
from locest_ros.lo import LidarOdom


def between(a, b):
    c, s = math.cos(a[2]), math.sin(a[2]); dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])])


def compose(a, d):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * d[0] - s * d[1], a[1] + s * d[0] + c * d[1], wrap(a[2] + d[2])])


def jac_between(Xa, Xb, d):
    r0 = between(Xa, Xb) - d; r0[2] = wrap(r0[2]); JA = np.zeros((3, 3)); JB = np.zeros((3, 3)); h = 1e-6
    for q in range(3):
        e = np.zeros(3); e[q] = h
        ra = between(Xa + e, Xb) - d; ra[2] = wrap(ra[2]); JA[:, q] = (ra - r0) / h
        rb = between(Xa, Xb + e) - d; rb[2] = wrap(rb[2]); JB[:, q] = (rb - r0) / h
    return r0, JA, JB


class FG:
    def __init__(self, est):
        p = est.p
        self.e = est
        self.lo = LidarOdom(T=3.0, neff=40.0, prior_scale=0.1); self.lo_last = None
        self.kf = []; self.prior = None
        self.W_lo = np.diag([1 / p.fg_lo_xy ** 2, 1 / p.fg_lo_xy ** 2, 1 / math.radians(p.fg_lo_yaw) ** 2])
        self.ms = 0.0

    # ---------------------------------------------------------------- wheel + gyro between two times (raw buffer)
    def odo(self, ta, tb):
        p = self.e.p; R = np.array(self.e.raw)
        m = (R[:, 0] > ta) & (R[:, 0] < tb)
        ts = np.r_[ta, R[m, 0], tb]
        ws = np.interp(ts, R[:, 0], R[:, 1]) - self.e.b; vs = np.interp(ts, R[:, 0], R[:, 2])
        d = np.zeros(3); C = np.zeros((3, 3))
        for k in range(len(ts) - 1):
            dt = ts[k + 1] - ts[k]
            if dt <= 0: continue
            v, w = vs[k], ws[k]; am = d[2] + 0.5 * w * dt; c, s = math.cos(am), math.sin(am)
            F = np.array([[1, 0, -v * s * dt], [0, 1, v * c * dt], [0, 0, 1]]); G = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            S = np.diag([(p.sig_v0 + p.sig_vk * abs(v)) ** 2, (p.sig_lat0 + p.sig_latk * abs(v)) ** 2, (p.fg_sw0 + p.fg_swk * abs(w)) ** 2])
            d = np.array([d[0] + v * c * dt, d[1] + v * s * dt, d[2] + w * dt])
            C = F @ C @ F.T + G @ S @ G.T * dt
        return d, C + 1e-10 * np.eye(3)

    # ---------------------------------------------------------------- one scan
    def scan(self, t, px, py, Xf, Pf):
        p = self.e.p; c0 = time.perf_counter()
        if self.lo_last is None:
            d, C = np.zeros(3), np.eye(3) * 1e-6
        else:
            d, C = self.odo(self.lo_last, t)
        Xlo, _ = self.lo.add(t, px, py, d, np.linalg.inv(C)); self.lo_last = t
        sel = np.linspace(0, len(px) - 1, min(int(p.fg_npts), len(px))).astype(int)
        kf = dict(t=t, px=px[sel], py=py[sel], lo=Xlo.copy())
        if not self.kf:
            kf['X'] = Xf.copy(); self.kf.append(kf); self.prior = (Xf.copy(), np.linalg.inv(Pf))
            return Xf, Pf
        last = self.kf[-1]
        do, Co = self.odo(last['t'], t); last['odo'] = (do, np.linalg.inv(Co)); last['lod'] = between(last['lo'], Xlo)
        kf['X'] = compose(last['X'], do)
        self.kf.append(kf)
        self.solve(int(p.fg_iters))
        while self.kf[-1]['t'] - self.kf[0]['t'] > p.fg_T:
            self.marginalise()
        H = self.solve(1, build_only=True)
        P = np.linalg.inv(H + 1e-9 * np.eye(len(H)))[-3:, -3:]
        self.ms = (time.perf_counter() - c0) * 1000
        return self.kf[-1]['X'].copy(), P

    # ---------------------------------------------------------------- factors
    def map_points(self):
        keys, owner, idx = [], [], []
        vox = self.e.p.fg_vox
        for j in range(len(self.kf) - 1, -1, -1):              # newest scan first: it keeps a shared cell
            k = self.kf[j]; X = k['X']; c, s = math.cos(X[2]), math.sin(X[2])
            mx = X[0] + c * k['px'] - s * k['py']; my = X[1] + s * k['px'] + c * k['py']
            kk = np.floor(np.c_[mx, my] / vox).astype(np.int64); keys.append(kk[:, 0] * 1000003 + kk[:, 1])
            owner.append(np.full(len(mx), j)); idx.append(np.arange(len(mx)))
        keys = np.concatenate(keys); owner = np.concatenate(owner); idx = np.concatenate(idx)
        _, first = np.unique(keys, return_index=True)
        return owner[first], idx[first]

    def map_terms(self, owner, idx, gate):
        p = self.e.p; e = self.e; out = []
        k_info = p.fg_neff / max(len(owner), 1) / p.sig_scan ** 2
        for j in range(len(self.kf)):
            m = owner == j
            if not m.any():
                continue
            kf = self.kf[j]; X = kf['X']; px = kf['px'][idx[m]]; py = kf['py'][idx[m]]
            c, s = math.cos(X[2]), math.sin(X[2])
            mx = X[0] + c * px - s * py; my = X[1] + s * px + c * py
            ox = X[0] + c * e.lx - s * e.ly; oy = X[1] + s * e.lx + c * e.ly
            d, nx, ny = e.f.query(mx, my)
            ux, uy = ox - mx, oy - my; un = np.maximum(np.hypot(ux, uy), 1e-6); cs = (nx * ux + ny * uy) / un
            use = (np.abs(d) < gate) & (cs > p.cos_min)
            w = use / (1.0 + (d / p.cauchy) ** 2) * np.clip((cs - p.cos_min) / (p.cos_full - p.cos_min), 0, 1)
            if p.range_weight:
                w = w * (np.hypot(px - e.lx, py - e.ly) / 2.0) ** p.range_weight
            J = np.c_[nx, ny, nx * (-s * px - c * py) + ny * (c * px - s * py)]
            out.append((j, (J * (w * k_info)[:, None]).T @ J, (J * (w * k_info)[:, None]).T @ d))
        return out

    def rel_terms(self, j):
        a, b = self.kf[j], self.kf[j + 1]; terms = []
        d, W = a['odo']; r, JA, JB = jac_between(a['X'], b['X'], d); J = np.c_[JA, JB]; terms.append((J.T @ W @ J, J.T @ W @ r))
        r, JA, JB = jac_between(a['X'], b['X'], a['lod']); J = np.c_[JA, JB]; terms.append((J.T @ self.W_lo @ J, J.T @ self.W_lo @ r))
        return terms

    def solve(self, iters, build_only=False):
        p = self.e.p; N = len(self.kf)
        for it in range(iters):
            gate = p.gate_end if build_only else max(p.gate_end, p.gate0 * p.gate_shrink ** it)
            H = np.zeros((3 * N, 3 * N)); g = np.zeros(3 * N)
            X0p, Pinv0 = self.prior; r = self.kf[0]['X'] - X0p; r[2] = wrap(r[2]); H[:3, :3] += Pinv0; g[:3] += Pinv0 @ r
            owner, idx = self.map_points()
            for j, Hm, gm in self.map_terms(owner, idx, gate):
                H[3 * j:3 * j + 3, 3 * j:3 * j + 3] += Hm; g[3 * j:3 * j + 3] += gm
            for j in range(N - 1):
                ia = slice(3 * j, 3 * j + 6)
                for Ht, gt in self.rel_terms(j):
                    H[ia, ia] += Ht; g[ia] += gt
            if build_only:
                return H
            dx = -np.linalg.solve(H + 1e-9 * np.eye(3 * N), g)
            for j, kf in enumerate(self.kf):
                kf['X'] = kf['X'] + dx[3 * j:3 * j + 3]; kf['X'][2] = wrap(kf['X'][2])
        return H

    def marginalise(self):
        """drop the oldest pose: Schur complement of its prior and its relative factors (its map points are not
        carried: they would be counted again by the next windows, which see the same walls)"""
        Hl = np.zeros((6, 6)); Hl[:3, :3] += self.prior[1]
        for Ht, gt in self.rel_terms(0):
            Hl += Ht
        H00, H01, H11 = Hl[:3, :3], Hl[:3, 3:], Hl[3:, 3:]
        Hp = H11 - H01.T @ np.linalg.solve(H00 + 1e-9 * np.eye(3), H01)
        self.kf.pop(0); self.prior = (self.kf[0]['X'].copy(), Hp + 1e-9 * np.eye(3))
