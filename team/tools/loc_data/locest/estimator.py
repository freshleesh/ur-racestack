"""2D localization: IMU yaw rate + wheel speed prediction, deskewed GL-5 scan matched to a distance field.

State X = (x, y, yaw) of base_link in the map frame, covariance P.
Prediction (every IMU sample): yaw += (w - b) dt; position += v (cos, sin)(yaw_mid) dt.
    Process noise in the body frame: longitudinal (wheel speed), lateral (slip, non-holonomic violation), yaw.
    The wheel odometry's own rotation is NOT used (it is computed from the servo command: 0 in RC drives,
    21 % off in ff drives).
Scan update (every GL-5 scan):
    1. deskew: every beam has its own time (time_increment); its point is moved into the base frame at the
       last-beam time t_ref with the relative motion from the propagated pose history.
    2. MAP Gauss-Newton on   sum_i rho(d(T p_i)) / s^2  +  (X - X_pred)^T P^-1 (X - X_pred)
       with the distance field d. The prior term keeps every direction the scan cannot see (e.g. along a
       corridor) at the prediction; the Hessian decides that by itself, no degeneracy heuristics.
    3. posterior covariance = (H_scan + P^-1)^-1; the correction at t_ref is carried to the current state.
Parameters: see Params.
"""
import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Params:
    sig_v0: float = 0.03          # longitudinal speed noise [m/s] + k * |v|
    sig_vk: float = 0.02          # tuned 11-23 (GLIM map, 8 bags)
    sig_lat0: float = 0.05        # lateral slip noise [m/s] + k * |v|
    sig_latk: float = 0.03
    sig_w0: float = 0.03          # yaw rate noise [rad/s] + k * |w|
    sig_wk: float = 0.03
    sig_scan: float = 0.05        # per-point distance noise [m]
    n_eff: float = 80.0           # effective independent points per scan (correlation inflation)
    huber: float = 0.10           # [m] robust scale
    cauchy: float = 0.03          # > 0: Cauchy weight 1/(1+(d/c)^2) with this scale [m] instead of Huber
    max_range: float = 12.0
    min_range: float = 0.15
    beam_step: int = 4            # use every n-th beam
    gn_iters: int = 8
    min_inlier: float = 0.35      # reject the scan when fewer points are within 10 cm of a wall
    deskew: bool = True
    use_scan: bool = True
    bias_init_s: float = 1.0
    scan_dt: float = 0.0           # added to the GL-5 scan stamp (time offset vs IMU / wheel clock) [s]
    gyro_bias: float = -1.0       # >= 0: fixed gyro bias [deg/s] instead of the still-start median
    init_reg: bool = False        # align the start pose to the map with the first scans (yaw grid + free GN)
    p0_pos: float = 0.05          # initial sigma [m] / [deg] after the start alignment
    p0_yaw: float = 1.0
    # viewpoint-aware matching: ray-cast the map from the predicted laser pose, match only walls it can see.
    #   0 off | 1 drop points whose nearest wall is not visible (distance field kept) | 2 match each point to the
    #   nearest VISIBLE wall cell (point-to-cell, KD-tree)
    vis: int = 0
    vis_rays: int = 720
    vis_dilate: int = 1
    vis_margin_deg: float = 10.0  # rays beyond the scan's angular range (pose uncertainty)
    vis_depth: float = 0.15       # visible wall band behind the first hit of each ray [m] (wall thickness in the map)
    vis_keep: float = 0.0         # vis=1: keep points closer than this to ANY wall even if that wall is not visible [m]


def se2(x, y, a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, x], [s, c, y], [0, 0, 1.0]])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Estimator:
    def __init__(self, field, laser, X0, P0=None, params=None):
        self.f = field
        self.p = params or Params()
        self.lx, self.ly, self.lyaw = laser
        self.X = np.array(X0, float)
        self.P = np.diag([self.p.p0_pos ** 2, self.p.p0_pos ** 2, math.radians(self.p.p0_yaw) ** 2]) if P0 is None else P0
        self.t = None
        self.b = 0.0
        self.hist = []            # (t, x, y, yaw) after each prediction
        self.stats = {'scans': 0, 'rejected': 0}
        self.log = []             # per scan: t_ref, inlier, |correction|, sqrt(P diag) before

    # ------------------------------------------------------------------ prediction
    def predict(self, t, w, v):
        if self.t is None:
            self.t = t
            self.hist.append((t, *self.X))
            return
        dt = t - self.t
        if dt <= 0:
            return
        dt = min(dt, 0.1)
        p = self.p
        w = w - self.b
        x, y, a = self.X
        am = a + 0.5 * w * dt
        c, s = math.cos(am), math.sin(am)
        self.X = np.array([x + v * c * dt, y + v * s * dt, wrap(a + w * dt)])
        F = np.array([[1, 0, -v * s * dt], [0, 1, v * c * dt], [0, 0, 1]])
        G = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        S = np.diag([(p.sig_v0 + p.sig_vk * abs(v)) ** 2, (p.sig_lat0 + p.sig_latk * abs(v)) ** 2,
                     (p.sig_w0 + p.sig_wk * abs(w)) ** 2])
        self.P = F @ self.P @ F.T + G @ S @ G.T * dt
        self.t = t
        self.hist.append((t, *self.X))
        if len(self.hist) > 400:
            self.hist = self.hist[-300:]

    def pose_at(self, t):
        H = np.array(self.hist)
        if t <= H[0, 0]:
            return H[0, 1:4].copy()
        if t >= H[-1, 0]:
            return H[-1, 1:4].copy()
        j = np.searchsorted(H[:, 0], t)
        f = (t - H[j - 1, 0]) / (H[j, 0] - H[j - 1, 0])
        a0, a1 = H[j - 1, 3], H[j, 3]
        return np.array([H[j - 1, 1] + f * (H[j, 1] - H[j - 1, 1]), H[j - 1, 2] + f * (H[j, 2] - H[j - 1, 2]),
                         wrap(a0 + f * wrap(a1 - a0))])

    # ------------------------------------------------------------------ scan update
    def scan_points(self, t0, dti, amin, ainc, rng):
        p = self.p
        idx = np.arange(0, len(rng), p.beam_step)
        r = rng[idx]
        ok = np.isfinite(r) & (r > p.min_range) & (r < p.max_range)
        idx, r = idx[ok], r[ok]
        ang = amin + ainc * idx + self.lyaw
        px = self.lx + r * np.cos(ang); py = self.ly + r * np.sin(ang)       # base frame at beam time
        tb = t0 + dti * idx
        t_ref = t0 + dti * (len(rng) - 1)
        if p.deskew and dti > 0:
            Xr = self.pose_at(t_ref)
            Ti_inv = np.linalg.inv(se2(*Xr))
            # relative poses at a few knots, interpolated per beam (cheap and smooth enough over 19 ms)
            knots = np.linspace(tb.min(), tb.max(), 6)
            rel = np.array([(lambda T: (T[0, 2], T[1, 2], math.atan2(T[1, 0], T[0, 0])))(Ti_inv @ se2(*self.pose_at(k)))
                            for k in knots])
            rx = np.interp(tb, knots, rel[:, 0]); ry = np.interp(tb, knots, rel[:, 1]); ra = np.interp(tb, knots, rel[:, 2])
            cr, sr = np.cos(ra), np.sin(ra)
            px, py = rx + cr * px - sr * py, ry + sr * px + cr * py
        return t_ref, px, py

    def update(self, scan):
        if not self.p.use_scan or not self.hist:
            return False
        t0, dti, amin, ainc, rng = scan
        t0 = t0 + self.p.scan_dt
        t_ref, px, py = self.scan_points(t0, dti, amin, ainc, rng)
        if len(px) < 30:
            return False
        p = self.p
        X0 = self.pose_at(t_ref)
        Pinv = np.linalg.inv(self.P)
        X = X0.copy()
        k = p.n_eff / len(px) / p.sig_scan ** 2
        if p.vis:
            c0, s0 = math.cos(X0[2]), math.sin(X0[2])
            xo, yo = X0[0] + c0 * self.lx - s0 * self.ly, X0[1] + s0 * self.lx + c0 * self.ly
            mg = math.radians(p.vis_margin_deg)
            a_lo = X0[2] + self.lyaw + amin - mg; a_hi = X0[2] + self.lyaw + amin + ainc * (len(rng) - 1) + mg
            vmask, vctr = self.f.visible(xo, yo, a_lo, a_hi, p.vis_rays, p.max_range, p.vis_dilate, p.vis_depth)
            if p.vis == 1:
                nidx = self.f.nearest_index()
            elif len(vctr) >= 10:
                from scipy.spatial import cKDTree
                vtree = cKDTree(vctr)
            self.last_vis = vctr
        for _ in range(p.gn_iters):
            c, s = math.cos(X[2]), math.sin(X[2])
            mx = X[0] + c * px - s * py; my = X[1] + s * px + c * py
            if p.vis == 2 and len(vctr) >= 10:
                dd, ii = vtree.query(np.c_[mx, my], distance_upper_bound=self.f.max_dist)
                ok = np.isfinite(dd)
                q = vctr[np.where(ok, ii, 0)]
                d = np.where(ok, dd, self.f.max_dist)
                nrm = np.maximum(d, 1e-6)
                gx = np.where(ok, (mx - q[:, 0]) / nrm, 0.0); gy = np.where(ok, (my - q[:, 1]) / nrm, 0.0)
            else:
                d, gx, gy = self.f.query(mx, my)
            use = d < 0.9 * self.f.max_dist
            if p.vis == 1:
                rr = np.clip(np.floor((my - self.f.oy) / self.f.res).astype(int), 0, self.f.H - 1)
                cc = np.clip(np.floor((mx - self.f.ox) / self.f.res).astype(int), 0, self.f.W - 1)
                use = use & (vmask[nidx[0, rr, cc], nidx[1, rr, cc]] | (d < p.vis_keep))
            if p.cauchy > 0:
                w = use / (1.0 + (d / p.cauchy) ** 2)
            else:
                w = np.where(np.abs(d) <= p.huber, 1.0, p.huber / np.maximum(np.abs(d), 1e-9)) * use
            J = np.c_[gx, gy, gx * (-s * px - c * py) + gy * (c * px - s * py)]
            Hs = (J * (w * k)[:, None]).T @ J
            gs = (J * (w * k)[:, None]).T @ d
            dX = X - X0; dX[2] = wrap(dX[2])
            Ht = Hs + Pinv
            step = -np.linalg.solve(Ht, gs + Pinv @ dX)
            X = X + step; X[2] = wrap(X[2])
            if np.abs(step[:2]).max() < 1e-4 and abs(step[2]) < 1e-4:
                break
        inl = float(np.mean(d[use] < 0.10)) if use.any() else 0.0
        self.stats['scans'] += 1
        dXf = X - X0
        self.log.append((t_ref, inl, float(np.hypot(dXf[0], dXf[1])), float(wrap(dXf[2])), *np.sqrt(np.diag(self.P)), float(use.mean())))
        if inl < p.min_inlier:
            self.stats['rejected'] += 1
            return False
        P_ref = np.linalg.inv(Hs + Pinv)
        T_corr = se2(*X) @ np.linalg.inv(se2(*X0))
        def apply(Xs):
            T = T_corr @ se2(*Xs)
            return np.array([T[0, 2], T[1, 2], math.atan2(T[1, 0], T[0, 0])])
        self.X = apply(self.X)
        R = T_corr[:2, :2]
        Rf = np.eye(3); Rf[:2, :2] = R
        # covariance: posterior at t_ref plus the prediction growth since t_ref (kept from the old P)
        grow = self.P - np.linalg.inv(Pinv)       # zero here (P is already at t_now); kept for clarity
        self.P = P_ref + Rf @ grow @ Rf.T
        self.hist = [(h[0], *apply(np.array(h[1:4]))) if h[0] >= t_ref - 0.05 else h for h in self.hist]
        self.last = {'t_ref': t_ref, 'inlier': inl, 'H': Hs}
        return True
