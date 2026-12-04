"""Step 2: move each curve onto the wall faces the scans actually hit.
For every curve sample: median signed normal offset of the scan points that project onto it (within +-band, beam
hitting the face from the track side), smoothed along the curve; samples without enough hits stay put.
    python3 curvemap/refine.py <in_curves> <run.npz> <out_curves> [--band 0.15] [--sigma 0.08] [--iters 3]
"""
import argparse, os, sys
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from curvemap.curvefield import curve_normals
from curvemap.extract import smooth_closed

L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def refine_once(curves, M, band, sigma, min_hits, smooth_s):
    P = np.vstack(curves); N = np.vstack([curve_normals(c) for c in curves])
    owner = np.concatenate([np.full(len(c), i) for i, c in enumerate(curves)])
    tree = cKDTree(P)
    dist, j = tree.query(M[:, :2], workers=-1)
    q = P[j]; n = N[j]
    off = np.einsum('ij,ij->i', M[:, :2] - q, n)                 # signed: + towards the track
    u = M[:, 2:4] - M[:, :2]; cs = np.einsum('ij,ij->i', u, n) / np.maximum(np.linalg.norm(u, axis=1), 1e-6)
    lat = np.abs(np.einsum('ij,ij->i', M[:, :2] - q, np.c_[n[:, 1], -n[:, 0]]))   # along-curve gap (beyond curve ends)
    ok = (np.abs(off) < band) & (cs > 0.2) & (lat < 0.02)
    new, stats = [], []
    base = 0
    for i, c in enumerate(curves):
        m = ok & (owner[j] == i)
        jj = j[m] - base
        cnt = np.bincount(jj, minlength=len(c)).astype(float)
        # per-sample median via sorting
        order = np.lexsort((off[m], jj)); js, os_ = jj[order], off[m][order]
        med = np.zeros(len(c)); starts = np.searchsorted(js, np.arange(len(c))); ends = np.searchsorted(js, np.arange(len(c)), 'right')
        for k in np.nonzero(ends > starts)[0]:
            med[k] = os_[(starts[k] + ends[k]) // 2]
        # pool neighbouring samples (1 cm spacing) with a gaussian, weight = hit count (saturated)
        sg = sigma / 0.01
        wgt = np.minimum(cnt, 20.0)
        num = gaussian_filter1d(med * wgt, sg, mode='wrap'); den = gaussian_filter1d(wgt, sg, mode='wrap')
        sup = den * np.sqrt(2 * np.pi) * sg          # ~ total weight in the window
        shift = np.where(sup >= min_hits, num / np.maximum(den, 1e-9), 0.0)
        shift = gaussian_filter1d(shift, sg / 2, mode='wrap')
        moved = c + shift[:, None] * curve_normals(c)
        D, _ = smooth_closed(moved, smooth=len(moved) / 2 * smooth_s ** 2)
        # keep orientation (track on the left)
        a0 = 0.5 * np.sum(c[:, 0] * np.roll(c[:, 1], -1) - np.roll(c[:, 0], -1) * c[:, 1])
        a1 = 0.5 * np.sum(D[:, 0] * np.roll(D[:, 1], -1) - np.roll(D[:, 0], -1) * D[:, 1])
        if np.sign(a0) != np.sign(a1):
            D = D[::-1]
        new.append(D)
        hit = sup >= min_hits
        stats.append(dict(cover=hit.mean(), shift_med=np.median(np.abs(shift[hit])) if hit.any() else 0,
                          shift_p95=np.percentile(np.abs(shift[hit]), 95) if hit.any() else 0,
                          resid_med=np.median(np.abs(off[m] - shift[jj])) if m.any() else 0, n=int(m.sum())))
        base += len(c)
    return new, stats


def load_curves(fn):
    Z = np.load(fn); return [Z[f'c{i}'] for i in range(int(Z['n']))]


def save_curves(fn, curves):
    np.savez(fn, n=len(curves), **{f'c{i}': c for i, c in enumerate(curves)})


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('cin'); ap.add_argument('run'); ap.add_argument('cout')
    ap.add_argument('--band', type=float, default=0.15); ap.add_argument('--sigma', type=float, default=0.08)
    ap.add_argument('--min-hits', type=float, default=30); ap.add_argument('--iters', type=int, default=3)
    ap.add_argument('--smooth', type=float, default=0.004)
    a = ap.parse_args()
    O = os.path.join(L, 'curvemap', 'out')
    curves = load_curves(os.path.join(O, a.cin + '.npz'))
    M = np.load(os.path.join(L, 'curvemap', 'runs', a.run + '.npz'))['mpts']
    print('scan points', len(M))
    for it in range(a.iters):
        band = a.band if it == 0 else min(a.band, 0.08)
        curves, st = refine_once(curves, M, band, a.sigma, a.min_hits, a.smooth)
        for i, s in enumerate(st):
            print(f'iter {it} c{i}: cover {100 * s["cover"]:.0f} %  |shift| med {100 * s["shift_med"]:.1f} p95 {100 * s["shift_p95"]:.1f} cm'
                  f'  residual med {100 * s["resid_med"]:.2f} cm  pts {s["n"]}')
    save_curves(os.path.join(O, a.cout + '.npz'), curves)
