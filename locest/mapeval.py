"""Map quality vs the GT (GLIM frame) without needing a reference map.

Slide test: GL-5 scans at GT poses (deskewed with the GT motion) are registered freely (Cauchy, no prior) against the
map. A correct map leaves them where they are; a distorted map pulls them along / across the track. Reports the
longitudinal / lateral slide, the fraction of scans sliding > 20 cm, and the worst track region.

    python3 -m locest.mapeval <map> [<map> ...] [--bags 1425 1943]
    map: carto | glim | gl5gt | <name>  (<name> = cache/map_<name>.npz written by locest.mapper)
"""
import argparse, math, os
import numpy as np

from locest import run as R
from locest.data import load
from locest.estimator import Estimator, Params
from locest.field import DistanceField

L = R.L


def get_map(name):
    """-> (field, T) with T = pose of the field frame in the GLIM frame (to_carto(x, y, yaw, T) maps GLIM -> field)"""
    mn = os.path.basename(os.path.normpath(R.MAPD))          # LOCEST_MAPD selects the map folder (default map_1121_1425)
    if name == 'carto':
        return DistanceField(os.path.join(R.MAPD, mn + '.yaml')), R.map_tf_carto()
    if name == 'glim':
        return DistanceField.from_pcd(os.path.join(R.MAPD, 'glim', mn + '.pcd')), (0.0, 0.0, 0.0)
    f = 'gl5map_1425.npz' if name == 'gl5gt' else f'map_{name}.npz'
    Z = np.load(os.path.join(L, 'cache', f))
    return DistanceField.from_cells(Z['cells'], float(Z['res'])), (0.0, 0.0, 0.0)


def register(F, px, py, X, iters=30, c=0.03):
    X = np.array(X, float)
    for _ in range(iters):
        cs, sn = math.cos(X[2]), math.sin(X[2])
        d, gx, gy = F.query(X[0] + cs * px - sn * py, X[1] + sn * px + cs * py)
        w = (d < 0.9 * F.max_dist) / (1 + (d / c) ** 2)
        J = np.c_[gx, gy, gx * (-sn * px - cs * py) + gy * (cs * px - sn * py)]
        H = (J * w[:, None]).T @ J + np.diag([1e-4, 1e-4, 1e-4])
        st = -np.linalg.solve(H, (J * w[:, None]).T @ d)
        X += st
        if np.abs(st).max() < 1e-5:
            break
    return X, float(np.mean(d < 0.03))


def slide(name, bags, step=8, prefix='rec_1121_'):
    F, T = get_map(name)
    rows = []
    for b in bags:
        bag = prefix + b
        D = load(bag); g = np.load(os.path.join(L, 'gt', bag + '_gt.npz')); m = g['valid']
        t, x, y, yw = g['t'][m], g['x'][m], g['y'][m], np.unwrap(g['yaw'][m])
        gp = lambda tq: R.to_carto(np.interp(tq, t, x), np.interp(tq, t, y), np.interp(tq, t, yw), T)
        est = Estimator(F, D['laser'], (0, 0, 0), params=Params(beam_step=2, max_range=8.0))
        for s in D['scans'][::step]:
            t1 = s[0] + s[1] * (len(s[4]) - 1)
            if not (t[0] < s[0] and t1 < t[-1]):
                continue
            est.hist = [(tq, *gp(tq)) for tq in np.linspace(s[0] - 0.01, t1 + 0.01, 6)]
            _, px, py = est.scan_points(*s)
            G = np.array(gp(t1)); X, inl = register(F, px, py, G)
            dd = X[:2] - G[:2]; u = np.array([math.cos(G[2]), math.sin(G[2])])
            gx, gy = np.interp(t1, t, x), np.interp(t1, t, y)
            rows.append((u @ dd, -u[1] * dd[0] + u[0] * dd[1], inl, gx, gy))
    A = np.array(rows); lon, lat = np.abs(A[:, 0]), np.abs(A[:, 1])
    # worst 1 m x 1 m region (GLIM frame) by median |lon|
    key = np.floor(A[:, 3:5]).astype(int); worst = (0, None)
    for k in np.unique(key, axis=0):
        sel = np.all(key == k, 1)
        if sel.sum() >= 5 and np.median(lon[sel]) > worst[0]:
            worst = (np.median(lon[sel]), k)
    print(f'{name:10s} n={len(A):4d}  lon med {np.median(lon)*100:5.1f} p95 {np.percentile(lon,95)*100:5.1f} >20cm {np.mean(lon>0.2)*100:4.1f}%  '
          f'lat med {np.median(lat)*100:4.1f} p95 {np.percentile(lat,95)*100:4.1f}  inl {np.median(A[:,2]):.2f}  '
          f'worst cell {worst[1]} lon {worst[0]*100:.0f} cm', flush=True)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('maps', nargs='+'); ap.add_argument('--bags', nargs='*', default=['1425', '1943'])
    ap.add_argument('--prefix', default='rec_1121_')
    a = ap.parse_args()
    for mname in a.maps:
        slide(mname, a.bags, prefix=a.prefix)
