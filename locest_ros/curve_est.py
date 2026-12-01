"""locest Estimator with the curve map: signed residual, normal (back-face) check, incidence weight, annealed gate.
Prediction / deskew / covariance handling are the base Estimator's; only the scan matching differs."""
import math
from dataclasses import dataclass

import numpy as np

from locest_ros.estimator import Estimator, Params, se2, wrap


@dataclass
class CurveParams(Params):
    gate0: float = 0.30          # [m] |d| gate in the first GN iteration (measured pred error p99.9 6 cm, max 11 cm)
    gate_end: float = 0.10       # [m] final gate
    gate_shrink: float = 0.6     # gate_i = max(gate_end, gate0 * shrink^i)
    cos_min: float = -0.10       # normal check: keep beams with n . (to sensor) > cos_min (half plane + ~6 deg margin)
    cos_full: float = 0.30       # incidence weight ramps 0 -> 1 between cos_min and cos_full (grazing beams down-weighted)
    # point weight *= (range / 2 m) ^ range_weight. 1 = equal weight per metre of wall: a near wall gets many beams per
    # metre and otherwise outvotes the far ones (2026-12-01, changed track, U-turn exit: the close island tip had moved and
    # turned the heading 3-4 deg; far-wall fit there 0.17 -> 0.69, normal bags unchanged). 0 = old behaviour.
    range_weight: float = 1.0
    # factor graph (fg.py), 2026-12-01: true = every scan goes through the sliding-window graph instead of the single-scan
    # update. Offline on the changed track it cut the U-turn-exit heading twists 3.2 s -> 0.5 s, normal track unchanged.
    # Default on since the first drive with it (rec_1201_1444, up to 5.8 m/s): 4 U-turn exits off by > 1.5 deg vs the
    # gyro for 0.25 / 0.04 / 0 / 0.14 s (the old update on the same bag: 1.1-1.3 s each, up to 3.5 deg), jitter the same,
    # update 14-17 ms on the car. false = the old single-scan update.
    fg: bool = True
    fg_T: float = 0.5            # [s] window
    fg_neff: float = 1500.0      # effective points of the one map factor of the window
    fg_iters: int = 2            # GN iterations per scan (warm start)
    fg_npts: int = 80            # points kept per scan
    fg_vox: float = 0.05         # [m] map-factor thinning: one point per cell
    fg_lo_xy: float = 0.008      # [m] lidar-odometry factor sigma per scan step
    fg_lo_yaw: float = 0.15      # [deg]
    fg_sw0: float = 0.012        # [rad/s / sqrt(s)] gyro noise in the graph (measured: ~0.7 deg in 1 s on the normal track)
    fg_swk: float = 0.005        # + k * |w| (gyro scale ~0.8 %)


class CurveEstimator(Estimator):
    fgraph = None

    def update_fg(self, scan):
        from locest_ros.fg import FG
        p = self.p
        t0, dti, amin, ainc, rng = scan
        t_ref, px, py = self.scan_points(t0 + p.scan_dt, dti, amin, ainc, rng)
        if len(px) < 30:
            return False
        if self.fgraph is None or (self.fgraph.kf and t_ref - self.fgraph.kf[-1]['t'] > 0.5):
            self.fgraph = FG(self)                                  # (re)start after a switch or a gap
        Xf = self.pose_at(t_ref)
        X, P = self.fgraph.scan(t_ref, px, py, Xf, self.P)
        T_corr = se2(*X) @ np.linalg.inv(se2(*Xf))
        def apply(Xs):
            T = T_corr @ se2(*Xs)
            return np.array([T[0, 2], T[1, 2], math.atan2(T[1, 0], T[0, 0])])
        self.X = apply(self.X); self.P = P
        self.hist = [(h[0], *apply(np.array(h[1:4]))) if h[0] >= t_ref - 0.05 else h for h in self.hist]
        # inlier of this scan at the new pose (status / log only)
        c, s = math.cos(X[2]), math.sin(X[2]); sel = slice(None, None, 4)
        d = self.f.query(X[0] + c * px[sel] - s * py[sel], X[1] + s * px[sel] + c * py[sel])[0]
        dXf = X - Xf
        self.stats['scans'] += 1
        self.log.append((t_ref, float(np.mean(np.abs(d) < 0.10)), float(np.hypot(dXf[0], dXf[1])), float(wrap(dXf[2])), *np.sqrt(np.diag(self.P)), 1.0))
        return True

    def update(self, scan):
        if not self.p.use_scan or not self.hist:
            return False
        p = self.p
        if p.fg:
            return self.update_fg(scan)
        self.fgraph = None
        t0, dti, amin, ainc, rng = scan
        t_ref, px, py = self.scan_points(t0 + p.scan_dt, dti, amin, ainc, rng)
        if len(px) < 30:
            return False
        X0 = self.pose_at(t_ref); Pinv = np.linalg.inv(self.P); X = X0.copy()
        k = p.n_eff / len(px) / p.sig_scan ** 2
        for it in range(max(p.gn_iters, 1)):
            gate = max(p.gate_end, p.gate0 * p.gate_shrink ** it)
            c, s = math.cos(X[2]), math.sin(X[2])
            mx = X[0] + c * px - s * py; my = X[1] + s * px + c * py
            ox = X[0] + c * self.lx - s * self.ly; oy = X[1] + s * self.lx + c * self.ly
            d, nx, ny = self.f.query(mx, my)
            ux, uy = ox - mx, oy - my; un = np.maximum(np.hypot(ux, uy), 1e-6)
            cs = (nx * ux + ny * uy) / un
            use = (np.abs(d) < gate) & (cs > p.cos_min)
            w = use / (1.0 + (d / p.cauchy) ** 2) * np.clip((cs - p.cos_min) / (p.cos_full - p.cos_min), 0, 1)
            if p.range_weight:
                w = w * (np.hypot(px - self.lx, py - self.ly) / 2.0) ** p.range_weight
            J = np.c_[nx, ny, nx * (-s * px - c * py) + ny * (c * px - s * py)]
            Hs = (J * (w * k)[:, None]).T @ J
            gs = (J * (w * k)[:, None]).T @ d
            dX = X - X0; dX[2] = wrap(dX[2])
            step = -np.linalg.solve(Hs + Pinv, gs + Pinv @ dX)
            X = X + step; X[2] = wrap(X[2])
            if gate <= p.gate_end and np.abs(step[:2]).max() < 1e-4 and abs(step[2]) < 1e-4:
                break
        inl = float(np.mean((np.abs(d) < 0.10) & (cs > p.cos_min)))
        self.stats['scans'] += 1
        dXf = X - X0
        self.log.append((t_ref, inl, float(np.hypot(dXf[0], dXf[1])), float(wrap(dXf[2])), *np.sqrt(np.diag(self.P)), float(use.mean())))
        self.last_use = use
        if inl < p.min_inlier:
            self.stats['rejected'] += 1
            return False
        P_ref = np.linalg.inv(Hs + Pinv)
        T_corr = se2(*X) @ np.linalg.inv(se2(*X0))
        def apply(Xs):
            T = T_corr @ se2(*Xs)
            return np.array([T[0, 2], T[1, 2], math.atan2(T[1, 0], T[0, 0])])
        self.X = apply(self.X)
        self.P = P_ref
        self.hist = [(h[0], *apply(np.array(h[1:4]))) if h[0] >= t_ref - 0.05 else h for h in self.hist]
        self.last = {'t_ref': t_ref, 'inlier': inl, 'H': Hs}
        return True
