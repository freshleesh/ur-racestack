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
    # update 14-17 ms on the car. false = the old single-scan update. Off since 2026-12-02 (two-stage is the default).
    fg: bool = False
    # two-stage (twostage.py), 2026-12-01: lidar-odometry local frame + a slowly moving map <- odom transform matched with
    # a 2 s submap. Takes precedence over fg when true.
    # Default 2026-12-02 (offline, 1350/1657/1444/1447/1454): the LO local map (3 s) matched to the map at every scan.
    # Normal-track fit 0.76/0.83 (fg 0.90), steps <= 3-7 cm, U-turn exit on the changed track steadier than fg
    # (rec_1201_1454 -0.9..+2.2 deg per lap vs fg -2.4..+3.1); lap-to-lap at the same place 1.4 cm (map-free check).
    two: bool = True             # 2026-12-02 default: two-stage, the LO local map (3 s) matched to the map every scan
    two_every: int = 1           # map alignment every n scans (1 = every scan, 40 Hz)
    # [s] submap length. 5 s since the evening of 2026-12-02: with the wheel-free LO and the slow map alignment the car
    # drove its steadiest laps at ~5.5 s (8.5-8.6 s laps); earlier (wheel LO, fast alignment) 1 s was needed because
    two_sub_T: float = 5.0       # (history:) at 3 s the local map spans 15 m at 5 m/s and
                                 # smeared; rec_1202_1844 fit 0.55 at 3 s vs 0.68 at 1 s, 0.78 vs 0.62 above 3.5 m/s) (with two_from_lo: the LO local map length; live from the RViz System panel)
    # [m] submap by distance driven instead of time (2026-12-05, the user's choice): the local map holds the scans of
    # the last two_sub_L metres of the path, whatever the speed. Standing still adds no frames (no growth, nothing ages
    # out). 0 = by time (two_sub_T). Offline scan fit (<5 cm, moving) rec_1202_2013 / rec_1202_2102: 5 s 0.411 / 0.474,
    # 7 m 0.474 / 0.483, 10 m 0.447 / 0.521, 15 m 0.439 / 0.485; above 3.5 m/s 10 and 15 m fell to 0.25 on 2013, 7 m was
    # never below 5 s in any speed band.
    two_sub_L: float = 7.0
    two_vox: float = 0.05        # [m]
    # how fast map <- odom may move. 2026-12-02 (1 s submap, LO without wheel): 0.02 m/sqrt(s), 0.5 deg/sqrt(s) cut the
    # largest output step over 6 bags 21 -> 8.5 cm (p99.9 10.3 -> 4.5 cm) at the same fit (1350/1657 0.879/0.882 vs
    # 0.886/0.888, today's bags slightly better) and lap-to-lap consistency; before it was 1 m / 20 deg (match taken as is)
    two_q_xy: float = 0.02       # [m/sqrt(s)]
    two_q_yaw: float = 0.5       # [deg/sqrt(s)]
    two_map_xy: float = 0.01     # [m] map error seen by a submap match
    two_map_yaw: float = 0.2     # [deg]
    two_map_tau: float = 0.0     # [s] that map error stays the same for this long (correlated between updates)
    two_lo_yaw_prior: float = 1.0  # lidar odometry: weight of the gyro yaw prior (translation prior 0.1)
    # lidar odometry: weight of the wheel translation prior. 0.1 since 2026-12-02: at 1 the full-throttle launch in
    # rec_1202_1826 (40 A, 0 -> 4 m/s in 1 s, wheel spin) pulled the LO 40-50 cm ahead and smeared the local map;
    # at 0.1 it stays on the walls. Normal driving at 0.1: fit 0.73/0.83 (1: 0.76/0.83), max step 10 cm (1: 7 cm).
    two_lo_ps: float = 0.1
    two_lo_soft: bool = True     # lidar odometry: thickness weighting instead of the 1 cm flatness cut (lo.py soft)
    two_scale: bool = False      # estimate the lidar-odometry scale with map <- odom (LO path length reads ~1 % long)
    two_scale_p0: float = 0.02   # initial std of the scale
    two_q_scale: float = 0.002   # [1/sqrt(s)] how fast the scale may change
    two_refine: bool = False     # submap internal optimization: keyframe poses adjusted to each other (scan-to-scan, no map) before the map match
    two_ref_kf: int = 4          # keyframe every n scans
    two_ref_iters: int = 3
    two_ref_sig_xy: float = 0.005  # [m] LO relative motion between keyframes (1 sigma)
    two_ref_sig_yaw: float = 0.003  # [rad]
    two_ref_loop_gap: float = 4.0  # [s] also match every keyframe to keyframes at least this far apart in time (the same place one lap earlier)
    # LO motion prediction (2026-12-02 test): 0 wheel speed (+ current correction), 1 none (constant velocity from the LO
    # itself), 2 IMU (LO velocity + integrated longitudinal acceleration), 3 wheel x scale learnt from the LO in curves.
    # 1 since 2026-12-02: the wheel read 4-15 % long that day (tyre slip, gain unchanged) and the simple filter lost the
    # left straight; with the 1 s submap all four modes gave the same fit (1832/1839/1844 0.66-0.69, 1350/1657 0.89),
    # so the position no longer depends on the tyres. The node then also predicts and publishes the LO speed.
    two_odo: int = 1
    two_pred_sig: float = 0.5    # [m/s] speed uncertainty of the prediction in modes 1 / 2 (per sqrt(s))
    two_from_lo: bool = True     # the map is matched with the lidar odometry's own local map (one window, two_sub_T long) instead of a separate submap
    two_piece: bool = False      # wall-segment weights in the map match: a segment that sits off the map unlike the others (a moved wall) counts less
    two_piece_size: float = 0.5  # [m] segment = cell of this size in the submap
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

    twost = None

    def update_two(self, scan):
        from locest_ros.twostage import TwoStage
        p = self.p
        t0, dti, amin, ainc, rng = scan
        t_ref, px, py = self.scan_points(t0 + p.scan_dt, dti, amin, ainc, rng)
        if len(px) < 30:
            return False
        Xf = self.pose_at(t_ref)
        if self.twost is None or (self.twost.scans and t_ref - self.twost.scans[-1][0] > 0.5):
            self.twost = TwoStage(self, Xf)
        X, P = self.twost.scan(t_ref, px, py)
        T_corr = se2(*X) @ np.linalg.inv(se2(*Xf))
        def apply(Xs):
            T = T_corr @ se2(*Xs)
            return np.array([T[0, 2], T[1, 2], math.atan2(T[1, 0], T[0, 0])])
        self.X = apply(self.X); self.P = P
        self.hist = [(h[0], *apply(np.array(h[1:4]))) if h[0] >= t_ref - 0.05 else h for h in self.hist]
        self.stats['scans'] += 1
        self.log.append((t_ref, 1.0, 0.0, 0.0, *np.sqrt(np.diag(self.P)), 1.0))
        return True

    def update(self, scan):
        if not self.p.use_scan or not self.hist:
            return False
        p = self.p
        if p.two:
            return self.update_two(scan)
        self.twost = None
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
