"""Offline 2D mapper: GL-5 + IMU yaw rate + wheel speed, pose graph over keyframes, many laps.

Same sensor model as the localizer (locest.estimator):
  * dead reckoning: IMU yaw rate (gyro bias from the still start) + wheel speed; wheel odometry's rotation unused
  * every scan deskewed per beam with the dead-reckoned motion (18.75 ms sweep)
  * scan matching against a distance field with a Cauchy weight (ignores points that do not fit)
  * the information of a scan match is its Hessian => along a corridor the scan says almost nothing and the
    odometry (wheel speed, accurate scale) decides; no degeneracy heuristics, no fixed scan covariance
Graph: keyframe every 0.3 m / 8 deg
  * odometry edge k-1 -> k (dead reckoning, covariance from the prediction noise model; wheel scale s is a variable)
  * sequential scan edge k-1 -> k (scan k vs submap of the previous keyframes)
  * loop edges j -> k (scan k vs submap around an earlier keyframe j of another lap), robust loss
Optimized incrementally (every 10 keyframes when there are new loops) and once more at the end.
Map = all scans placed with the corrected trajectory, cells hit >= min_hits times (like build_gl5map).

    python3 -m locest.mapper <name> [--bag rec_1121_1425] [--set key=value ...]
Output: cache/map_<name>.npz (cells, res, traj in the GLIM frame after a rigid alignment to the GT keyframes,
        wheel scale, stats). Use with LOCEST_MAP=cells:<name>, evaluate with locest.mapeval <name>.
"""
import argparse, math, os, time
from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import coo_matrix

from locest.data import load
from locest.field import DistanceField

L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BBW = float(os.environ.get('MAPPER_BB_W', '2000'))   # prior on the residual gyro bias: 1/BBW rad/s = 0.03 deg/s (was 50 = 1.1 deg/s: 12-07 map bent, see maps/map_1207_1629/README.md); 1e5 = keep the still-start bias


@dataclass
class MParams:
    kf_dist: float = 0.3
    kf_yaw: float = 8.0           # deg
    submap_n: int = 20            # previous keyframes in the sequential submap
    loop_n: int = 12              # keyframes on each side of the loop candidate
    loop_dist: float = 2.0        # candidate radius [m]
    loop_dt: float = 5.0          # min time between the two visits [s]
    loop_min_inl: float = 0.85
    loop_w: float = 1.0           # information scale of loop edges
    loop_every: int = 10          # keyframes between loop searches
    n_eff: float = 80.0           # scan information = n_eff / N / sig^2 * J^T W J  (as in the localizer)
    sig_scan: float = 0.05
    cauchy: float = 0.03
    beam_step: int = 2
    max_range: float = 8.0
    res: float = 0.025
    min_hits: int = 3
    sig_v0: float = 0.03; sig_vk: float = 0.02; sig_lat0: float = 0.05; sig_latk: float = 0.03
    sig_w0: float = 0.03; sig_wk: float = 0.03
    iso_scan: bool = False        # ablation: fixed isotropic scan covariance (Cartographer-like) instead of the Hessian
    use_loops: bool = True
    bias_init_s: float = 1.0


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def oplus(X, z):
    c, s = math.cos(X[2]), math.sin(X[2])
    return np.array([X[0] + c * z[0] - s * z[1], X[1] + s * z[0] + c * z[1], wrap(X[2] + z[2])])


def rel(Xi, Xj):
    c, s = math.cos(Xi[2]), math.sin(Xi[2]); dx, dy = Xj[0] - Xi[0], Xj[1] - Xi[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(Xj[2] - Xi[2])])


def Brot(th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, s, 0], [-s, c, 0], [0, 0, 1.0]])     # global perturbation -> frame of node i


class DR:
    """dead reckoning at IMU rate, start pose = origin"""
    def __init__(self, imu, odom, t0, t1, bias):
        sel = (imu[:, 0] >= t0) & (imu[:, 0] <= t1)
        t = imu[sel, 0]; w = imu[sel, 1] - bias; v = np.interp(t, odom[:, 0], odom[:, 1])
        dt = np.minimum(np.diff(t, prepend=t[0]), 0.1)
        yaw = np.cumsum(w * dt); ym = yaw - 0.5 * w * dt
        self.t, self.w, self.v, self.dt = t, w, v, dt
        self.x = np.cumsum(v * np.cos(ym) * dt); self.y = np.cumsum(v * np.sin(ym) * dt); self.yaw = yaw

    def at(self, tq):
        return np.interp(tq, self.t, self.x), np.interp(tq, self.t, self.y), np.interp(tq, self.t, self.yaw)

    def pose(self, tq):
        return np.array(self.at(tq), float)

    def cov(self, ta, tb, p):
        """covariance of the relative motion ta -> tb in the frame at ta (same noise model as Estimator.predict)"""
        i0, i1 = np.searchsorted(self.t, [ta, tb])
        P = np.zeros((3, 3)); X = np.zeros(3)
        for i in range(i0 + 1, i1 + 1):
            dt, v, w = self.dt[i], self.v[i], self.w[i]
            am = X[2] + 0.5 * w * dt; c, s = math.cos(am), math.sin(am)
            F = np.array([[1, 0, -v * s * dt], [0, 1, v * c * dt], [0, 0, 1]])
            G = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            S = np.diag([(p.sig_v0 + p.sig_vk * abs(v)) ** 2, (p.sig_lat0 + p.sig_latk * abs(v)) ** 2, (p.sig_w0 + p.sig_wk * abs(w)) ** 2])
            P = F @ P @ F.T + G @ S @ G.T * dt
            X = np.array([X[0] + v * c * dt, X[1] + v * s * dt, X[2] + w * dt])
        return P + np.diag([1e-6, 1e-6, 1e-8])


def scan_points(s, laser, dr, p):
    """deskewed beam endpoints in the base frame at the last-beam time"""
    t0, dti, amin, ainc, rng = s
    idx = np.arange(0, len(rng), p.beam_step); r = rng[idx].astype(float)
    ok = np.isfinite(r) & (r > 0.15) & (r < p.max_range); idx, r = idx[ok], r[ok]
    lx, ly, lyaw = laser; a = amin + ainc * idx + lyaw
    px, py = lx + r * np.cos(a), ly + r * np.sin(a)
    tb = t0 + dti * idx; tr = t0 + dti * (len(rng) - 1)
    bx, by, ba = dr.at(tb); rx0, ry0, ra0 = dr.at(tr)
    c, s_ = math.cos(ra0), math.sin(ra0); dx, dy = bx - rx0, by - ry0
    rx, ry, ra = c * dx + s_ * dy, -s_ * dx + c * dy, ba - ra0
    return tr, rx + np.cos(ra) * px - np.sin(ra) * py, ry + np.sin(ra) * px + np.cos(ra) * py


def to_global(X, px, py):
    c, s = math.cos(X[2]), math.sin(X[2])
    return X[0] + c * px - s * py, X[1] + s * px + c * py


def submap(nodes, pts, ids, res):
    P = np.concatenate([np.c_[to_global(nodes[i], *pts[i])] for i in ids])
    cells = (np.unique(np.floor(P / res).astype(int), axis=0) + 0.5) * res
    return DistanceField.from_cells(cells, res)


def match(F, px, py, X0, p, Pinv=None, iters=20):
    X = X0.copy(); N = len(px); k = p.n_eff / N / p.sig_scan ** 2
    Pw = np.diag([1.0, 1.0, 1.0]) if Pinv is None else Pinv
    for _ in range(iters):
        c, s = math.cos(X[2]), math.sin(X[2])
        d, gx, gy = F.query(X[0] + c * px - s * py, X[1] + s * px + c * py)
        use = d < 0.9 * F.max_dist; w = use / (1 + (d / p.cauchy) ** 2)
        J = np.c_[gx, gy, gx * (-s * px - c * py) + gy * (c * px - s * py)]
        Hs = (J * (w * k)[:, None]).T @ J; gs = (J * (w * k)[:, None]).T @ d
        dX = X - X0; dX[2] = wrap(dX[2])
        st = -np.linalg.solve(Hs + Pw, gs + Pw @ dX)
        X = X + st; X[2] = wrap(X[2])
        if np.abs(st).max() < 1e-5:
            break
    return X, Hs, (float(np.mean(d[use] < 0.03)) if use.any() else 0.0)


def chol_info(Om):
    Om = 0.5 * (Om + Om.T) + np.eye(3) * 1e-9
    ev, V = np.linalg.eigh(Om); ev = np.maximum(ev, 1e-9)
    return (V * np.sqrt(ev)).T            # L with L^T L = Om


class Graph:
    def __init__(self):
        self.edges = []                    # (i, j, z, L, kind, dt)  kind 'odo': uses the wheel scale and gyro bias

    def add(self, i, j, z, Om, kind, dt=0.0):
        self.edges.append((i, j, np.asarray(z, float), chol_info(Om), kind, dt))

    def optimize(self, nodes, s0, anchor, b0=0.0, loss='soft_l1'):
        N = len(nodes); E = self.edges

        def unpack(v):
            return v[:3 * N].reshape(N, 3), v[3 * N], v[3 * N + 1]

        def fun(v):
            X, sc, bb = unpack(v); r = [1e3 * (X[0] - anchor)]
            for i, j, z, Lm, kind, dt in E:
                c, s = math.cos(X[i, 2]), math.sin(X[i, 2]); dx, dy = X[j, 0] - X[i, 0], X[j, 1] - X[i, 1]
                zs = z[:2] * (sc if kind == 'odo' else 1.0)
                zt = z[2] - (bb * dt if kind == 'odo' else 0.0)       # residual gyro bias [rad/s] on top of the DR one
                e = np.array([c * dx + s * dy - zs[0], -s * dx + c * dy - zs[1], wrap(X[j, 2] - X[i, 2] - zt)])
                r.append(Lm @ e)
            r.append([10.0 * (sc - 1.0), BBW * bb])  # priors: wheel scale +-10 %, residual gyro bias +-1/BBW rad/s
            return np.concatenate(r)

        def jac(v):
            X, sc, bb = unpack(v); rows, cols, vals = [], [], []
            for a in range(3):
                rows.append(a); cols.append(a); vals.append(1e3)
            ro = 3
            for i, j, z, Lm, kind, dt in E:
                c, s = math.cos(X[i, 2]), math.sin(X[i, 2]); dx, dy = X[j, 0] - X[i, 0], X[j, 1] - X[i, 1]
                Je = np.zeros((3, 8))
                Je[0, 0:3] = [-c, -s, -s * dx + c * dy]; Je[1, 0:3] = [s, -c, -c * dx - s * dy]; Je[2, 2] = -1
                Je[0, 3:6] = [c, s, 0]; Je[1, 3:6] = [-s, c, 0]; Je[2, 5] = 1
                if kind == 'odo':
                    Je[0, 6] = -z[0]; Je[1, 6] = -z[1]; Je[2, 7] = dt
                Jr = Lm @ Je
                cidx = [3 * i, 3 * i + 1, 3 * i + 2, 3 * j, 3 * j + 1, 3 * j + 2, 3 * N, 3 * N + 1]
                for a in range(3):
                    for b in range(8):
                        if Jr[a, b] != 0:
                            rows.append(ro + a); cols.append(cidx[b]); vals.append(Jr[a, b])
                ro += 3
            rows += [ro, ro + 1]; cols += [3 * N, 3 * N + 1]; vals += [10.0, BBW]
            return coo_matrix((vals, (rows, cols)), shape=(ro + 2, 3 * N + 2)).tocsr()

        v0 = np.r_[np.array(nodes).ravel(), s0, b0]
        res = least_squares(fun, v0, jac=jac, method='trf', tr_solver='lsmr', loss=loss, f_scale=3.0, max_nfev=50, x_scale='jac')
        X, sc, bb = unpack(res.x)
        return [x.copy() for x in X], float(sc), float(bb), float(res.cost)


def build(bag, p, t_range=None, anchor=None, log=print):
    D = load(bag); imu, odom, scans, laser = D['imu'], D['odom'], D['scans'], D['laser']
    t0, t1 = t_range if t_range else (scans[0][0], scans[-1][0])
    still = (imu[:, 0] >= t0) & (imu[:, 0] < t0 + p.bias_init_s)
    vs = np.interp(imu[still, 0], odom[:, 0], odom[:, 1])
    bias = float(np.median(imu[still, 1])) if still.any() and np.all(np.abs(vs) < 0.05) else 0.0
    if os.environ.get('MAPPER_BIAS'):            # [deg/s] gyro bias given instead of the still-start median (debug)
        bias = math.radians(float(os.environ['MAPPER_BIAS']))
    dr = DR(imu, odom, t0 - 0.2, t1 + 0.2, bias)
    A0 = np.zeros(3) if anchor is None else np.asarray(anchor, float)
    # keyframes on the dead reckoning
    kf, kpts, last = [], [], None
    for s in scans:
        tr = s[0] + s[1] * (len(s[4]) - 1)
        if not (t0 <= s[0] and tr <= t1):
            continue
        Xd = dr.pose(tr)
        if last is not None:
            z = rel(last[1], Xd)
            if math.hypot(z[0], z[1]) < p.kf_dist and abs(math.degrees(z[2])) < p.kf_yaw:
                continue
        tr, px, py = scan_points(s, laser, dr, p)
        kf.append((tr, Xd)); kpts.append((px, py)); last = (tr, Xd)
    log(f'keyframes {len(kf)}  bias {math.degrees(bias):+.3f} deg/s  span {t1 - t0:.0f} s')
    G = Graph(); nodes = [oplus(A0, np.zeros(3))]; sc = 1.0; bb = 0.0; loops = 0; new_loops = 0; tw = time.time()
    for k in range(1, len(kf)):
        z = rel(kf[k - 1][1], kf[k][1]); Q = dr.cov(kf[k - 1][0], kf[k][0], p)
        G.add(k - 1, k, z, np.linalg.inv(Q), 'odo', kf[k][0] - kf[k - 1][0])
        Xp = oplus(nodes[k - 1], np.r_[z[0] * sc, z[1] * sc, z[2] - bb * (kf[k][0] - kf[k - 1][0])])
        F = submap(nodes, kpts, range(max(0, k - p.submap_n), k), p.res)
        Bq = Brot(nodes[k - 1][2]); Pinv = Bq.T @ np.linalg.inv(Q) @ Bq * 1e-3     # weak prior: scan-only measurement
        X, Hs, inl = match(F, *kpts[k], Xp, p, Pinv)
        Om = (np.diag([4e4, 4e4, 4e4 / 0.25]) if p.iso_scan else Hs)
        Bi = Brot(nodes[k - 1][2]); G.add(k - 1, k, rel(nodes[k - 1], X), Bi @ Om @ Bi.T, 'scan')
        nodes.append(X)
        # loop closures
        if p.use_loops and k % p.loop_every == 0:
            for kk in range(max(1, k - p.loop_every + 1), k + 1):
                tk = kf[kk][0]; Xk = nodes[kk]
                cand = [j for j in range(kk) if tk - kf[j][0] > p.loop_dt and math.hypot(*(nodes[j][:2] - Xk[:2])) < p.loop_dist]
                if not cand:
                    continue
                runs = np.split(np.array(cand), np.where(np.diff(cand) > 3)[0] + 1)   # one candidate per earlier visit
                for run in runs:
                    j = int(run[np.argmin([math.hypot(*(nodes[q][:2] - Xk[:2])) for q in run])])
                    ids = range(max(0, j - p.loop_n), min(kk - 1, j + p.loop_n + 1))
                    if len(ids) == 0:      # kk = 1 after a long still start (> loop_dt): j = 0 is not another visit
                        continue
                    Fj = submap(nodes, kpts, ids, p.res)
                    best = None
                    for off in (-0.4, -0.2, 0.0, 0.2, 0.4):                      # along-heading starts
                        Xs = oplus(Xk, np.array([off, 0.0, 0.0]))
                        Xm, Hm, im = match(Fj, *kpts[kk], Xs, p, np.diag([1.0, 1.0, 1.0]))
                        if best is None or im > best[2]:
                            best = (Xm, Hm, im)
                    if best[2] >= p.loop_min_inl:
                        Bj = Brot(nodes[j][2])
                        G.add(j, kk, rel(nodes[j], best[0]), Bj @ best[1] @ Bj.T * p.loop_w, 'loop'); loops += 1; new_loops += 1
            if new_loops:
                nodes, sc, bb, cost = G.optimize(nodes, sc, nodes[0], bb); new_loops = 0
    nodes, sc, bb, cost = G.optimize(nodes, sc, nodes[0], bb)
    log(f'loops {loops}  wheel scale {sc:.4f}  gyro bias {math.degrees(bias + bb):+.3f} deg/s  cost {cost:.0f}  graph time {time.time() - tw:.0f} s')
    return dict(kf=kf, nodes=np.array(nodes), dr=dr, scale=sc, loops=loops, laser=laser, scans=scans, t_range=(t0, t1), p=p)


def render(M):
    """all scans placed with the corrected trajectory -> occupied cells"""
    p, dr, kf, nodes = M['p'], M['dr'], M['kf'], M['nodes']
    tk = np.array([k[0] for k in kf])
    # correction C_k with X_k = C_k (+) DR_k  =>  C_k = X_k (-) DR_k  (pose composition)
    C = []
    for (t, Xd), Xn in zip(kf, nodes):
        c, s = math.cos(Xn[2] - Xd[2]), math.sin(Xn[2] - Xd[2]); th = wrap(Xn[2] - Xd[2])
        C.append((Xn[0] - (c * Xd[0] - s * Xd[1]), Xn[1] - (s * Xd[0] + c * Xd[1]), th))
    C = np.array(C); C[:, 2] = np.unwrap(C[:, 2])
    pts = []
    t0, t1 = M['t_range']
    for s in M['scans']:
        tr = s[0] + s[1] * (len(s[4]) - 1)
        if not (max(t0, tk[0]) <= s[0] and tr <= min(t1, tk[-1])):
            continue
        cx, cy, ct = (np.interp(tr, tk, C[:, a]) for a in range(3))
        Xd = dr.pose(tr); c, sn = math.cos(ct), math.sin(ct)
        X = np.array([cx + c * Xd[0] - sn * Xd[1], cy + sn * Xd[0] + c * Xd[1], Xd[2] + ct])
        _, px, py = scan_points(s, M['laser'], dr, p)
        pts.append(np.c_[to_global(X, px, py)])
    P = np.concatenate(pts); res = p.res
    key, cnt = np.unique(np.floor(P / res).astype(int), axis=0, return_counts=True)
    return (key[cnt >= p.min_hits] + 0.5) * res


def gt_file(bag, ref=None):
    return ref if ref else os.path.join(L, 'gt', bag + '_gt.npz')


def align_to_gt(M, bag, ref=None):
    """rigid 2D fit of the keyframe positions to the GT (defines the map frame only) + trajectory error after it"""
    g = np.load(gt_file(bag, ref)); m = g['valid']
    t = np.array([k[0] for k in M['kf']]); ok = (t > g['t'][m][0]) & (t < g['t'][m][-1])
    G = np.c_[np.interp(t, g['t'][m], g['x'][m]), np.interp(t, g['t'][m], g['y'][m])][ok]
    Pn = M['nodes'][ok, :2]; mp, mg = Pn.mean(0), G.mean(0)
    U, _, Vt = np.linalg.svd((Pn - mp).T @ (G - mg)); Rm = (U @ Vt).T
    if np.linalg.det(Rm) < 0:
        Vt[-1] *= -1; Rm = (U @ Vt).T
    th = math.atan2(Rm[1, 0], Rm[0, 0]); tvec = mg - Rm @ mp
    E = (Pn @ Rm.T + tvec) - G
    gy = np.interp(t, g['t'][m], np.unwrap(g['yaw'][m]))[ok]
    lon = np.cos(gy) * E[:, 0] + np.sin(gy) * E[:, 1]; lat = -np.sin(gy) * E[:, 0] + np.cos(gy) * E[:, 1]
    return th, tvec, dict(ate_med=float(np.median(np.hypot(*E.T))), ate_p95=float(np.percentile(np.hypot(*E.T), 95)),
                          ate_max=float(np.hypot(*E.T).max()), lon_p95=float(np.percentile(abs(lon), 95)), lat_p95=float(np.percentile(abs(lat), 95)))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('name'); ap.add_argument('--bag', default='rec_1121_1425')
    ap.add_argument('--set', nargs='*', default=[])
    ap.add_argument('--ref', default=None, help='reference trajectory npz (t, x, y, yaw, valid) instead of gt/<bag>_gt.npz, or none (map frame = start pose), '
                    'e.g. a localization on an older map: it only gives the start pose and the rigid map frame')
    a = ap.parse_args()
    ov = {}
    for kv in a.set:
        k, v = kv.split('='); cur = getattr(MParams(), k)
        ov[k] = (v.lower() in ('1', 'true')) if isinstance(cur, bool) else type(cur)(v)
    p = MParams(**ov)
    if a.ref == 'none':                                              # new track, no reference: map frame = start pose
        M = build(a.bag, p, t_range=None, anchor=(0.0, 0.0, 0.0))
        th, tv = 0.0, np.zeros(2)
        st = dict(ate_med=float('nan'), ate_p95=float('nan'), ate_max=float('nan'), lon_p95=float('nan'), lat_p95=float('nan'))
    else:
        g = np.load(gt_file(a.bag, a.ref)); i0 = int(np.argmax(g['valid'])); m = g['valid']
        anchor = (g['x'][i0], g['y'][i0], g['yaw'][i0])             # start pose only (the user would give it)
        M = build(a.bag, p, t_range=(g['t'][i0], g['t'][m][-1]), anchor=anchor)
        th, tv, st = align_to_gt(M, a.bag, a.ref)
    cells = render(M); c, s = math.cos(th), math.sin(th)
    cells = cells @ np.array([[c, s], [-s, c]]) + tv
    np.savez(os.path.join(L, 'cache', f'map_{a.name}.npz'), cells=cells, res=p.res, nodes=M['nodes'], scale=M['scale'], align=np.r_[th, tv])
    print(f'MAP_DONE {a.name}: cells {len(cells)}  traj vs ref after rigid fit: med {st["ate_med"]*100:.1f} p95 {st["ate_p95"]*100:.1f} '
          f'max {st["ate_max"]*100:.1f} cm (lon p95 {st["lon_p95"]*100:.1f}, lat p95 {st["lat_p95"]*100:.1f})  align yaw {math.degrees(th):+.2f} deg', flush=True)


if __name__ == '__main__':
    main()
