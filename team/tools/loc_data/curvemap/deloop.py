"""remove small self-intersection loops from closed curves: two samples closer than `tol` but more than `min_sep` apart
along the curve -> cut the shorter piece between them (loops shorter than max_loop only)"""
import os, sys
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from curvemap.refine import load_curves, save_curves
from curvemap.extract import smooth_closed


def deloop(C, tol=0.012, min_sep=20, max_loop=1.5, ds=0.01):
    removed = 0
    while True:
        n = len(C); pairs = cKDTree(C).query_pairs(tol, output_type='ndarray')
        if len(pairs) == 0:
            return C, removed
        i, j = pairs[:, 0], pairs[:, 1]
        sep = np.minimum(j - i, n - (j - i))
        m = (sep > min_sep) & (sep * ds < max_loop)
        if not m.any():
            return C, removed
        k = np.argmax(sep * m)           # largest loop first
        a, b = i[k], j[k]
        if b - a <= n - (b - a):
            keep = np.r_[0:a + 1, b:n]
        else:
            keep = np.arange(a, b + 1)
        removed += n - len(keep); C = C[keep]


if __name__ == '__main__':
    cin, cout = sys.argv[1], sys.argv[2]
    O = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'curvemap', 'out')
    out = []
    for i, C in enumerate(load_curves(os.path.join(O, cin + '.npz'))):
        D, r = deloop(C)
        if r:
            D2, _ = smooth_closed(D, smooth=len(D) / 2 * 0.004 ** 2)
            a0 = np.sum(D[:, 0] * np.roll(D[:, 1], -1) - np.roll(D[:, 0], -1) * D[:, 1])
            a1 = np.sum(D2[:, 0] * np.roll(D2[:, 1], -1) - np.roll(D2[:, 0], -1) * D2[:, 1])
            D = D2 if np.sign(a0) == np.sign(a1) else D2[::-1]
            D, r2 = deloop(D); r += r2
        print(f'c{i}: removed {r} samples ({r / 100:.2f} m of loops)')
        out.append(D)
    save_curves(os.path.join(O, cout + '.npz'), out)
