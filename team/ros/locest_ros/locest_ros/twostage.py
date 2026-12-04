"""Two-stage localization (2026-12-01; est.two = true): local frame from lidar odometry, map alignment kept slow.

Stage 1 (local, map independent): lidar odometry (lo.py, scan-to-local-map ICP with a wheel + gyro prior) gives the
base pose X_O in its own odometry frame O at every scan. Moved walls cannot bend it.
Stage 2 (map alignment): one transform T = map <- O (x, y, yaw), a random walk that may only move as fast as the lidar
odometry drifts (q_xy, q_yaw per sqrt(s)). Every `every` scans the scans of the last `sub_T` seconds, placed by their
X_O, thinned to one point per `vox` cell, are matched to the curve map as one rigid piece -> a measurement of T. Its
covariance is the scan part (from the match Hessian) plus the map's own error (map_xy, map_yaw): a wall that is off in
the map is off for every submap that sees it, so that error is correlated over ~map_tau seconds and each of the
map_tau / dt updates inside that time gets map_tau / dt times the variance.
Output pose = T o X_O.
Scale (two_scale): the lidar odometry's path length reads ~1 % long (a matching bias, 2026-12-01). With it on, every LO
step's translation is multiplied by a scale s before it is chained into X_O, and s is a 4th state next to T: a wrong s
moves the later X_O along the path, which T then has to absorb, so the T-s cross covariance grown by every step lets the
submap matches estimate s.
Submap refinement (two_refine): before the map match, the keyframes of the submap (every two_ref_kf-th scan) are
adjusted to each other: point-to-line matches between keyframes + the LO relative motion between neighbours, the newest
keyframe held fixed. The map is not used, so the submap still shows the walls where they really are; only the LO drift
inside the window (~5 cm in 2 s) is removed.
One window (two_from_lo): the map is matched with the lidar odometry's own local map (the scans the new scan is matched
to), so the picture that is placed on the map is exactly the one the car localises in. Its length is two_sub_T.
Segment weights (two_piece): the submap is cut into cells (two_piece_size); per cell the mean signed distance to the map
is compared with the median over all cells. Cells that sit off the map unlike the rest (a moved or bent wall) get a Cauchy
weight whose scale is the spread of the cells themselves (1.4826 * MAD), so there is no fixed distance threshold.
Why: the sliding-window graph (fg.py) let one moved wall (the island, rotated ~4 deg against the map) turn the output
3.4 deg against the gyro in 0.2 s while the lidar odometry stayed within 1 deg of the gyro (rec_1201_1447, 61.7-61.9 s).
"""
import math

import numpy as np
from scipy.spatial import cKDTree

from locest_ros.estimator import se2, wrap
from locest_ros.lo import LidarOdom, keep_window, pose_of


class TwoStage:
    def __init__(self, est, X0_map):
        self.e = est; p = est.p
        self.lo = LidarOdom(T=p.two_sub_T if p.two_from_lo else 3.0, neff=40.0, prior_scale=p.two_lo_ps, prior_scale_yaw=p.two_lo_yaw_prior, soft=bool(p.two_lo_soft)); self.lo_last = None
        self.scans = []                       # (t, X_O, px, py)
        self.T = None; self.PT = None; self.n = 0; self.t_upd = None
        self.vhist = []                        # (t, raw LO pose) for the LO's own speed (prediction modes 1 / 2)
        self.wsc = []                          # (LO distance, wheel distance) per scan in curves (mode 3)
        self.ba = None                         # accelerometer bias (mode 2), from the first still second
        self.s = 1.0; self.XO_raw = None; self.XO = None          # LO scale, previous raw LO pose, scaled odom pose
        self.X0_map = np.array(X0_map, float)
        self.diag = []                         # per map match: (inlier fraction < 3 cm, refine ms)

    def lo_speed(self):
        if len(self.vhist) < 2:
            return 0.0
        (t0, X0), (t1, X1) = self.vhist[0], self.vhist[-1]
        if t1 - t0 < 1e-3:
            return 0.0
        c, s = math.cos(X0[2]), math.sin(X0[2])
        return (c * (X1[0] - X0[0]) + s * (X1[1] - X0[1])) / (t1 - t0)

    def odo(self, ta, tb):
        p = self.e.p; R = np.array(self.e.raw)
        m = (R[:, 0] > ta) & (R[:, 0] < tb)
        ts = np.r_[ta, R[m, 0], tb]
        ws = np.interp(ts, R[:, 0], R[:, 1]) - self.e.b; vs = np.interp(ts, R[:, 0], R[:, 2])
        mode = int(p.two_odo); vw = vs.copy()
        if mode == 1:                                          # no wheel: the LO's own speed, held
            vs = np.full_like(vs, self.lo_speed())
        elif mode == 2 and self.e.acc:                         # LO speed + integrated acceleration
            A = np.array(self.e.acc)
            if self.ba is None:
                still = A[(A[:, 0] > A[-1, 0] - 1.0)]
                if abs(vw).max() < 0.02 and len(still) > 50: self.ba = float(np.median(still[:, 1]))
            ax = np.interp(ts, A[:, 0], A[:, 1]) - (self.ba or 0.0)
            vs = self.lo_speed() + np.r_[0, np.cumsum(0.5 * (ax[1:] + ax[:-1]) * np.diff(ts))]
        elif mode == 3 and len(self.wsc) > 20:                 # wheel x scale learnt from the LO in curves
            W = np.array(self.wsc); sc = float(np.clip(W[:, 0].sum() / max(W[:, 1].sum(), 1e-6), 0.8, 1.25))
            vs = vs * sc; self.scale = sc
        d = np.zeros(3); C = np.zeros((3, 3))
        for k in range(len(ts) - 1):
            dt = ts[k + 1] - ts[k]
            if dt <= 0: continue
            v, w = vs[k], ws[k]; am = d[2] + 0.5 * w * dt; c, s = math.cos(am), math.sin(am)
            F = np.array([[1, 0, -v * s * dt], [0, 1, v * c * dt], [0, 0, 1]]); G = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            sv = p.two_pred_sig if mode in (1, 2) else p.sig_v0 + p.sig_vk * abs(v)
            S = np.diag([sv ** 2, (p.sig_lat0 + p.sig_latk * abs(v)) ** 2, (0.012 + 0.005 * abs(w)) ** 2])
            d = np.array([d[0] + v * c * dt, d[1] + v * s * dt, d[2] + w * dt])
            C = F @ C @ F.T + G @ S @ G.T * dt
        return d, C + 1e-10 * np.eye(3)

    def scan(self, t, px, py):
        """-> (pose in the map, its covariance)"""
        p = self.e.p
        if self.lo_last is None:
            d, C = np.zeros(3), np.eye(3) * 1e-6
        else:
            d, C = self.odo(self.lo_last, t)
        if p.two_from_lo:
            self.lo.T = p.two_sub_T                             # live (RViz slider): the local map keeps this many seconds
            self.lo.L = p.two_sub_L if p.two_sub_L > 0 else None   # ... or this many metres driven (default, 2026-12-05)
        XO_raw, _ = self.lo.add(t, px, py, d, np.linalg.inv(C))
        if self.lo_last is not None and int(p.two_odo) == 3 and abs(d[2]) > 0.3 * (t - self.lo_last):   # curve: walls fix the distance
            dl = pose_of(np.linalg.inv(se2(*self.vhist[-1][1])) @ se2(*XO_raw)) if self.vhist else d
            Rw = np.array(self.e.raw); m = (Rw[:, 0] > self.lo_last) & (Rw[:, 0] <= t)
            dw = float(np.sum(Rw[m, 2]) * (t - self.lo_last) / max(m.sum(), 1))
            self.wsc.append((math.hypot(dl[0], dl[1]), abs(dw))); self.wsc = self.wsc[-400:]   # ~10 s of curves
        self.lo_last = t
        self.vhist.append((t, XO_raw.copy())); self.vhist = [h for h in self.vhist if t - h[0] <= 0.1]
        b = np.zeros(2)
        if not p.two_scale or self.XO is None:
            XO = XO_raw.copy() if self.XO is None else pose_of(se2(*self.XO) @ np.linalg.inv(se2(*self.XO_raw)) @ se2(*XO_raw))
        else:
            dl = pose_of(np.linalg.inv(se2(*self.XO_raw)) @ se2(*XO_raw))            # LO step in the previous LO body frame
            XO = pose_of(se2(*self.XO) @ se2(self.s * dl[0], self.s * dl[1], dl[2]))
            a = self.T[2] + self.XO[2]; b = np.array([math.cos(a) * dl[0] - math.sin(a) * dl[1], math.sin(a) * dl[0] + math.cos(a) * dl[1]])
        self.XO_raw = XO_raw; self.XO = XO
        sel = np.linspace(0, len(px) - 1, min(150, len(px))).astype(int)
        self.scans.append((t, XO.copy(), px[sel], py[sel]))
        self.scans = keep_window(self.scans, t, p.two_sub_T, p.two_sub_L if p.two_sub_L > 0 else None)
        if self.T is None:                                     # T from the start pose
            self.T = pose_of(se2(*self.X0_map) @ np.linalg.inv(se2(*XO)))
            self.PT = np.diag([p.p0_pos ** 2, p.p0_pos ** 2, math.radians(p.p0_yaw) ** 2] + ([p.two_scale_p0 ** 2] if p.two_scale else [])); self.t_upd = t
        elif p.two_scale:                                       # a scale error dS moves this step by -b dS in the map -> T absorbs +b dS
            F = np.eye(4); F[0, 3], F[1, 3] = b[0], b[1]
            self.PT = F @ self.PT @ F.T
        self.n += 1
        if self.n % int(p.two_every) == 0:
            self.update_T(t, XO)
        X = pose_of(se2(*self.T) @ se2(*XO))
        return X, self.PT[:3, :3].copy()

    def refine(self):
        """-> list of corrected O-frame poses for self.scans (same order), or None"""
        p = self.e.p; sc = self.scans; n = len(sc); kf = max(1, int(p.two_ref_kf))
        if n < 3 * kf:
            return None
        idx = list(range(n - 1, -1, -kf))[::-1]
        K = len(idx); Y0 = np.array([sc[i][1] for i in idx], float); Y = Y0.copy()
        pts = [(sc[i][2], sc[i][3]) for i in idx]
        sig_pt = 0.03; neff = 40.0
        for it in range(int(p.two_ref_iters)):
            gate = max(0.05, 0.25 * 0.6 ** it)        # wide first: a wall seen one lap earlier can be ~20 cm off
            W = []; lab = []
            for k, (px, py) in enumerate(pts):
                c, s = math.cos(Y[k, 2]), math.sin(Y[k, 2])
                W.append(np.c_[Y[k, 0] + c * px - s * py, Y[k, 1] + s * px + c * py]); lab.append(np.full(len(px), k))
            Wa = np.vstack(W); La = np.concatenate(lab); tree = cKDTree(Wa)
            _, nb = tree.query(Wa, k=min(8, len(Wa)))
            Q = Wa[nb] - Wa[nb].mean(1, keepdims=True)
            sxx = (Q[:, :, 0] ** 2).mean(1); syy = (Q[:, :, 1] ** 2).mean(1); sxy = (Q[:, :, 0] * Q[:, :, 1]).mean(1)
            ang = 0.5 * np.arctan2(2 * sxy, sxx - syy); N = np.c_[-np.sin(ang), np.cos(ang)]
            lam = 0.5 * (sxx + syy) - np.sqrt((0.5 * (sxx - syy)) ** 2 + sxy ** 2); wq = sig_pt ** 2 / (sig_pt ** 2 + np.maximum(lam, 0))
            dk, jk = tree.query(Wa, k=min(6, len(Wa)))
            oth = La[jk] != La[:, None]; first = np.argmax(oth, axis=1); ok = oth[np.arange(len(Wa)), first]
            j = jk[np.arange(len(Wa)), first]; dist = dk[np.arange(len(Wa)), first]
            m = ok & (dist < gate)
            i_s = np.where(m)[0]; j_t = j[m]
            # revisits: the nearest point of a keyframe at least loop_gap seconds away
            G = int(round(p.two_ref_loop_gap / (kf * 0.025)))
            if K > G:
                dk2, jk2 = tree.query(Wa, k=min(48, len(Wa)))
                far = np.abs(La[jk2] - La[:, None]) >= G; f1 = np.argmax(far, axis=1); okf = far[np.arange(len(Wa)), f1]
                j2 = jk2[np.arange(len(Wa)), f1]; d2 = dk2[np.arange(len(Wa)), f1]; m2 = okf & (d2 < gate)
                i_s = np.r_[i_s, np.where(m2)[0]]; j_t = np.r_[j_t, j2[m2]]; self._nloop = int(m2.sum())
            ks = La[i_s]; kt = La[j_t]
            nn = N[j_t]; ps_ = Wa[i_s]; qt = Wa[j_t]
            d = np.einsum('nd,nd->n', nn, ps_ - qt)
            cnt = np.bincount(ks, minlength=K).astype(float)
            w = wq[j_t] / (1 + (d / 0.03) ** 2) / sig_pt ** 2 * neff / np.maximum(cnt[ks], 1.0)
            Jk = np.c_[nn, nn[:, 0] * -(ps_[:, 1] - Y[ks, 1]) + nn[:, 1] * (ps_[:, 0] - Y[ks, 0])]
            Jl = -np.c_[nn, nn[:, 0] * -(qt[:, 1] - Y[kt, 1]) + nn[:, 1] * (qt[:, 0] - Y[kt, 0])]
            J = np.c_[Jk, Jl]; cols = np.c_[3 * ks[:, None] + np.arange(3), 3 * kt[:, None] + np.arange(3)]
            H = np.zeros((3 * K, 3 * K)); g = np.zeros(3 * K)
            np.add.at(H, (cols[:, :, None], cols[:, None, :]), w[:, None, None] * J[:, :, None] * J[:, None, :])
            np.add.at(g, cols, (w * d)[:, None] * J)
            # LO relative motion between neighbouring keyframes
            Wr = np.diag([1 / p.two_ref_sig_xy ** 2] * 2 + [1 / p.two_ref_sig_yaw ** 2])
            for k in range(K - 1):
                c, s = math.cos(Y[k, 2]), math.sin(Y[k, 2]); RT = np.array([[c, s], [-s, c]]); dRT = np.array([[-s, c], [-c, -s]])
                dt = Y[k + 1, :2] - Y[k, :2]; c0, s0 = math.cos(Y0[k, 2]), math.sin(Y0[k, 2]); dt0 = Y0[k + 1, :2] - Y0[k, :2]
                r = np.r_[RT @ dt - np.array([[c0, s0], [-s0, c0]]) @ dt0, wrap((Y[k + 1, 2] - Y[k, 2]) - (Y0[k + 1, 2] - Y0[k, 2]))]
                Jr = np.zeros((3, 6)); Jr[:2, :2] = -RT; Jr[:2, 2] = dRT @ dt; Jr[:2, 3:5] = RT; Jr[2, 2] = -1; Jr[2, 5] = 1
                cc = np.r_[3 * k:3 * k + 6]; H[np.ix_(cc, cc)] += Jr.T @ Wr @ Jr; g[cc] += Jr.T @ Wr @ r
            cc = np.r_[3 * (K - 1):3 * K]; H[np.ix_(cc, cc)] += np.eye(3) * 1e8      # newest keyframe fixed
            dx = -np.linalg.solve(H + 1e-6 * np.eye(3 * K), g)
            Y = Y + dx.reshape(K, 3); Y[:, 2] = np.array([wrap(a) for a in Y[:, 2]])
        # every scan takes the correction of its nearest keyframe
        C = [se2(*Y[k]) @ np.linalg.inv(se2(*Y0[k])) for k in range(K)]; ia = np.array(idx)
        out = []
        for i, (t, X, px, py) in enumerate(sc):
            k = int(np.argmin(np.abs(ia - i))); out.append(pose_of(C[k] @ se2(*X)))
        return out

    def submap(self, XO_now):
        P, O = [], []
        lx, ly = self.e.lx, self.e.ly
        if self.e.p.two_from_lo:                               # the lidar odometry's local map (raw LO poses; the scale option does not apply)
            for t, X, px, py in reversed(self.lo.frames):
                sel = np.linspace(0, len(px) - 1, min(150, len(px))).astype(int); qx, qy = px[sel], py[sel]
                c, s = math.cos(X[2]), math.sin(X[2])
                P.append(np.c_[X[0] + c * qx - s * qy, X[1] + s * qx + c * qy])
                O.append(np.repeat([[X[0] + c * lx - s * ly, X[1] + s * lx + c * ly]], len(qx), axis=0))
            P = np.vstack(P); O = np.vstack(O)
            k = np.floor(P / self.e.p.two_vox).astype(np.int64); k = k[:, 0] * 1000003 + k[:, 1]
            _, first = np.unique(k, return_index=True); first = np.sort(first)
            return P[first], O[first]
        poses = None
        if self.e.p.two_refine:
            import time as _t; c0 = _t.perf_counter(); poses = self.refine(); self._ref_ms = 1000 * (_t.perf_counter() - c0)
        for i in range(len(self.scans) - 1, -1, -1):              # in the O frame; newest first wins a shared cell
            t, X, px, py = self.scans[i]
            if poses is not None:
                X = poses[i]
            c, s = math.cos(X[2]), math.sin(X[2])
            P.append(np.c_[X[0] + c * px - s * py, X[1] + s * px + c * py])
            O.append(np.repeat([[X[0] + c * lx - s * ly, X[1] + s * lx + c * ly]], len(px), axis=0))
        P = np.vstack(P); O = np.vstack(O)
        k = np.floor(P / self.e.p.two_vox).astype(np.int64); k = k[:, 0] * 1000003 + k[:, 1]
        _, first = np.unique(k, return_index=True)
        first = np.sort(first)
        return P[first], O[first]

    def update_T(self, t, XO):
        p = self.e.p
        dt = max(t - self.t_upd, 1e-3); self.t_upd = t
        Q = np.diag([p.two_q_xy ** 2, p.two_q_xy ** 2, math.radians(p.two_q_yaw) ** 2] + ([p.two_q_scale ** 2] if p.two_scale else [])) * dt
        self.PT = self.PT + Q
        P, O = self.submap(XO)
        self.last_P = P                                        # for the /locest/submap topic
        px, py = P[:, 0], P[:, 1]; sx, sy = O[:, 0], O[:, 1]
        k = p.n_eff / len(px) / p.sig_scan ** 2
        rng = np.hypot(px - sx, py - sy)
        T = self.T.copy(); Hs = None
        if p.two_piece:
            ck = np.floor(P / p.two_piece_size).astype(np.int64); _, cell = np.unique(ck[:, 0] * 1000003 + ck[:, 1], return_inverse=True); ncell = cell.max() + 1
        self.piece_w = None
        for it in range(max(p.gn_iters, 1)):
            gate = max(p.gate_end, p.gate0 * p.gate_shrink ** it)
            c, s = math.cos(T[2]), math.sin(T[2])
            mx = T[0] + c * px - s * py; my = T[1] + s * px + c * py
            ox = T[0] + c * sx - s * sy; oy = T[1] + s * sx + c * sy
            d, nx, ny = self.e.f.query(mx, my)
            ux, uy = ox - mx, oy - my; un = np.maximum(np.hypot(ux, uy), 1e-6); cs = (nx * ux + ny * uy) / un
            use = (np.abs(d) < gate) & (cs > p.cos_min)
            w = use / (1.0 + (d / p.cauchy) ** 2) * np.clip((cs - p.cos_min) / (p.cos_full - p.cos_min), 0, 1)
            if p.range_weight:
                w = w * (rng / 2.0) ** p.range_weight
            if p.two_piece:
                sw = np.bincount(cell, w, ncell); nu = np.bincount(cell, use.astype(float), ncell)
                mk = np.bincount(cell, w * d, ncell) / np.maximum(sw, 1e-12); ok = nu >= 5
                if ok.sum() >= 5:
                    med = np.median(mk[ok]); sc = max(1.4826 * np.median(np.abs(mk[ok] - med)), 0.005)
                    pw = np.where(ok, 1.0 / (1.0 + ((mk - med) / sc) ** 2), 1.0); w = w * pw[cell]
                    self.piece_w = (P, pw[cell])
            J = np.c_[nx, ny, nx * (-s * px - c * py) + ny * (c * px - s * py)]
            Hs = (J * (w * k)[:, None]).T @ J; gs = (J * (w * k)[:, None]).T @ d
            step = -np.linalg.solve(Hs + 1e-6 * np.eye(3), gs)          # the match alone: a measurement of T
            step = np.clip(step, [-0.1, -0.1, -0.05], [0.1, 0.1, 0.05])
            T = T + step; T[2] = wrap(T[2])
        if Hs is None or use.sum() < 30:
            return
        # measurement covariance: the match itself + the map's own (correlated) error
        n_corr = max(1.0, p.two_map_tau / dt)
        Rmap = np.diag([p.two_map_xy ** 2, p.two_map_xy ** 2, math.radians(p.two_map_yaw) ** 2]) * n_corr
        Rs = np.linalg.inv(Hs + 1e-9 * np.eye(3))
        Rm = Rs + Rmap
        cq, sq = math.cos(T[2]), math.sin(T[2]); dq, _, _ = self.e.f.query(T[0] + cq * px - sq * py, T[1] + sq * px + cq * py)
        self.diag.append((float(np.mean(np.abs(dq) < 0.03)), getattr(self, '_ref_ms', 0.0)))
        r = T - self.T; r[2] = wrap(r[2])
        nx_ = len(self.PT); H = np.eye(3, nx_)
        K = self.PT @ H.T @ np.linalg.inv(H @ self.PT @ H.T + Rm)
        dx = K @ r
        self.T = self.T + dx[:3]; self.T[2] = wrap(self.T[2])
        if nx_ == 4:
            self.s = float(np.clip(self.s + dx[3], 0.9, 1.1))
        self.PT = (np.eye(nx_) - K @ H) @ self.PT
