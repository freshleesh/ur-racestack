"""Rigid (x, y, yaw) alignment of a new cell map onto a reference map using the fixed walls only (the island is left
out because it moves between sessions). Writes cache/map_<name>_s.npz and reports how far the island moved.

    python3 -m locest.mapalign_static <new_name> [--ref n1123_lv_h_r]
"""
import argparse, math, os
import numpy as np
from scipy.spatial import cKDTree
from locest.field import DistanceField

L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def island_mask(P):
    """cells of the inner island (vertical part and the top arm) in the map_1123_1442 frame"""
    x, y = P[:, 0], P[:, 1]
    vert = (x > 1.8) & (x < 4.0) & (y > 1.5) & (y < 11.5)
    arm = (x > -1.0) & (x < 4.0) & (y > 10.0) & (y < 11.5)
    return vert | arm


def rigid(Pm, F, iters=60, c=0.05):
    c0 = Pm.mean(0); Q = Pm - c0; X = np.zeros(3)
    for _ in range(iters):
        cs, sn = math.cos(X[2]), math.sin(X[2])
        mx = c0[0] + X[0] + cs * Q[:, 0] - sn * Q[:, 1]; my = c0[1] + X[1] + sn * Q[:, 0] + cs * Q[:, 1]
        d, gx, gy = F.query(mx, my); w = (d < 0.5) / (1 + (d / c) ** 2)
        J = np.c_[gx, gy, gx * (-sn * Q[:, 0] - cs * Q[:, 1]) + gy * (cs * Q[:, 0] - sn * Q[:, 1])]
        st = -np.linalg.solve((J * w[:, None]).T @ J + 1e-6 * np.eye(3), (J * w[:, None]).T @ d); X += st
        if np.abs(st).max() < 1e-7:
            break
    return X, c0


def apply(P, X, c0):
    cs, sn = math.cos(X[2]), math.sin(X[2]); Q = P - c0
    return np.c_[c0[0] + X[0] + cs * Q[:, 0] - sn * Q[:, 1], c0[1] + X[1] + sn * Q[:, 0] + cs * Q[:, 1]]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('name'); ap.add_argument('--ref', default='n1123_lv_h_r'); a = ap.parse_args()
    R = np.load(os.path.join(L, 'cache', f'map_{a.ref}.npz')); Rc = R['cells']
    Z = np.load(os.path.join(L, 'cache', f'map_{a.name}.npz')); P = Z['cells']
    Fs = DistanceField.from_cells(Rc[~island_mask(Rc)], float(R['res']))
    X, c0 = rigid(P[~island_mask(P)], Fs)
    X2, c02 = rigid(apply(P, X, c0)[~island_mask(apply(P, X, c0))], Fs)      # second pass with the mask in the new frame
    out = apply(apply(P, X, c0), X2, c02)
    np.savez(os.path.join(L, 'cache', f'map_{a.name}_s.npz'), cells=out, res=Z['res'])
    st = ~island_mask(out); d, _, _ = Fs.query(out[st, 0], out[st, 1])
    print(f'{a.name} -> {a.name}_s: rigid {X[0]*100+X2[0]*100:+.1f} {X[1]*100+X2[1]*100:+.1f} cm {math.degrees(X[2]+X2[2]):+.2f} deg; '
          f'fixed walls vs {a.ref}: median {np.median(d)*100:.1f} cm, within 5 cm {np.mean(d < 0.05)*100:.0f}%')
    # island: per 1 m slice, shift of the new island cells against the old island cells
    Ri = Rc[island_mask(Rc)]; Ni = out[island_mask(out)]; tr = cKDTree(Ri)
    print('island, new vs old (nearest old island cell, median per slice):')
    for nm, m in [(f'vertical y {y:.0f}-{y+1:.0f}', lambda P, y=y: (P[:, 1] >= y) & (P[:, 1] < y + 1) & (P[:, 0] > 1.8)) for y in range(2, 10)] + \
                 [(f'top arm x {x:.0f}-{x+1:.0f}', lambda P, x=x: (P[:, 0] >= x) & (P[:, 0] < x + 1) & (P[:, 1] > 10.0)) for x in range(-1, 3)]:
        q = m(Ni)
        if q.sum() < 10:
            continue
        dd, j = tr.query(Ni[q]); v = Ni[q] - Ri[j]
        print(f'  {nm:18s} n={q.sum():4d}  dist med {np.median(dd)*100:5.1f} cm  dx {np.median(v[:, 0])*100:+5.1f}  dy {np.median(v[:, 1])*100:+5.1f}')


if __name__ == '__main__':
    main()
