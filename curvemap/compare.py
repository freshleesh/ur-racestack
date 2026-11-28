"""Compare localization runs on one bag without ground truth.
  sharp : accumulated-scan wall sharpness = robust spread (MAD*1.48) of point offsets around the LOCAL median along a fixed
          reference curve, per 2 cm curve bin -> how consistent the poses are over time (map-definition independent:
          only the spread is measured, not where the wall is)
  corr  : per-scan correction pred -> final (lateral cm, yaw deg)
  jitter: lateral position minus its 0.25 s moving average (cm), on driving parts
  diff  : pose difference between the runs
    python3 curvemap/compare.py <bag> <run_a> <run_b> ... [--ref ref3]
"""
import argparse, math, os, sys
import numpy as np
from scipy.spatial import cKDTree
from scipy.ndimage import uniform_filter1d
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from curvemap.curvefield import curve_normals
from curvemap.refine import load_curves
L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def sharp(M, curves):
    P = np.vstack(curves); N = np.vstack([curve_normals(c) for c in curves])
    d, j = cKDTree(P).query(M[:, :2], workers=-1)
    off = np.einsum('ij,ij->i', M[:, :2] - P[j], N[j])
    u = M[:, 2:4] - M[:, :2]; cs = np.einsum('ij,ij->i', u, N[j]) / np.maximum(np.linalg.norm(u, axis=1), 1e-6)
    ok = (np.abs(off) < 0.15) & (cs > 0.2)
    b = j[ok] // 2; o = off[ok]
    order = np.lexsort((o, b)); b, o = b[order], o[order]
    ub, st, cnt = np.unique(b, return_index=True, return_counts=True)
    spreads = []
    for s0, c in zip(st, cnt):
        if c >= 20:
            x = o[s0:s0 + c]; med = x[c // 2]
            spreads.append(1.4826 * np.median(np.abs(x - med)))
    return np.array(spreads), ok.mean()


def body(r):
    dx = r[:, 4] - r[:, 1]; dy = r[:, 5] - r[:, 2]
    lat = -np.sin(r[:, 3]) * dx + np.cos(r[:, 3]) * dy
    da = np.array([math.remainder(a, 2 * math.pi) for a in r[:, 6] - r[:, 3]])
    return lat, da


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('runs', nargs='+'); ap.add_argument('--ref', default='ref3')
    a = ap.parse_args()
    curves = load_curves(os.path.join(L, 'curvemap', 'out', a.ref + '.npz'))
    R = {n: np.load(os.path.join(L, 'curvemap', 'runs', f'{n}_{a.bag}.npz')) for n in a.runs}
    base = R[a.runs[0]]['poses']
    print(f'{a.bag}  (sharpness reference curve: {a.ref})')
    print(f'{"run":28s} {"wall spread cm p50/p90":>24s} {"on-wall%":>8s} {"corr lat cm p50/p95":>20s} {"corr yaw deg p95":>16s} '
          f'{"jitter cm p95":>13s} {"inlier p5":>9s} {"vs first p95/max cm":>20s}')
    for n, Z in R.items():
        sp, onw = sharp(Z['mpts'], curves)
        lat, da = body(Z['rec'])
        P = Z['poses']; v = np.hypot(np.gradient(P[:, 1]), np.gradient(P[:, 2])) / np.maximum(np.gradient(P[:, 0]), 1e-6)
        dt = np.median(np.diff(P[:, 0])); w = max(int(0.25 / dt), 3)
        hd = np.unwrap(P[:, 3])
        lx = -np.sin(hd) * (P[:, 1] - uniform_filter1d(P[:, 1], w)) + np.cos(hd) * (P[:, 2] - uniform_filter1d(P[:, 2], w))
        mv = v > 1.0
        xi = np.interp(base[:, 0], P[:, 0], P[:, 1]); yi = np.interp(base[:, 0], P[:, 0], P[:, 2])
        dd = np.hypot(xi - base[:, 1], yi - base[:, 2]) * 100
        print(f'{n:28s} {100 * np.median(sp):11.2f} / {100 * np.percentile(sp, 90):5.2f}      {100 * onw:7.1f} '
              f'{100 * np.median(np.abs(lat)):9.2f} / {100 * np.percentile(np.abs(lat), 95):5.2f} {np.percentile(np.abs(np.degrees(da)), 95):16.3f} '
              f'{100 * np.percentile(np.abs(lx[mv]), 95):13.2f} {np.percentile(Z["rec"][:, 7], 5):9.2f} '
              f'{np.percentile(dd, 95):10.1f} / {dd.max():5.1f}')
