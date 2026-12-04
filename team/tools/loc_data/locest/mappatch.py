"""Patch the movable island of a cell map from a newer bag; the fixed walls of the base map stay as they are.

    python3 -m locest.mappatch <out_name> <bag> <poses.npy> [--base n1123_lv_h_r] [--max-range 4] [--min-hits 8]

The bag's GL-5 scans are placed with <poses.npy> (a locest run on the base map or on an earlier patch; every beam at
its own time from the pose track = deskew), counted per 2.5 cm cell, and the cells inside the island region replace
the base map's island cells. Run it 2-3 times (locate on the patch -> patch again): the fixed walls hold the pose,
so the island converges to where it really was. Writes cache/map_<out_name>.npz.
"""
import argparse, os
import numpy as np
from locest.mapalign_static import island_mask

L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def render(bag, P, max_range, res, step=1):
    Z = np.load(os.path.join(L, 'cache', f'{bag}.npz')); meta = Z['sc_meta']; Ln = Z['sc_len']; R = Z['sc_ranges']
    off = np.r_[0, np.cumsum(Ln)]; lx, ly, lyaw = Z['laser']; yw = np.unwrap(P[:, 4]); keys = []
    for k in range(0, len(meta), step):
        t0, dti, amin, ainc = meta[k]
        if t0 < P[0, 0] or t0 + dti * Ln[k] > P[-1, 0]:
            continue
        r = R[off[k]:off[k + 1]].astype(float); i = np.arange(Ln[k])
        ok = np.isfinite(r) & (r > 0.15) & (r < max_range); i = i[ok]; r = r[ok]
        tb = t0 + dti * i; x = np.interp(tb, P[:, 0], P[:, 1]); y = np.interp(tb, P[:, 0], P[:, 2]); a = np.interp(tb, P[:, 0], yw)
        ang = amin + ainc * i + lyaw; bx = lx + r * np.cos(ang); by = ly + r * np.sin(ang)
        keys.append(np.floor(np.c_[x + np.cos(a) * bx - np.sin(a) * by, y + np.sin(a) * bx + np.cos(a) * by] / res).astype(np.int64))
    key, cnt = np.unique(np.concatenate(keys), axis=0, return_counts=True)
    return key, cnt


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('bag'); ap.add_argument('poses')
    ap.add_argument('--base', default='n1123_lv_h_r'); ap.add_argument('--max-range', type=float, default=4.0)
    ap.add_argument('--min-hits', type=int, default=8); a = ap.parse_args()
    B = np.load(os.path.join(L, 'cache', f'map_{a.base}.npz')); res = float(B['res']); Bc = B['cells']
    key, cnt = render(a.bag, np.load(a.poses), a.max_range, res)
    C = (key[cnt >= a.min_hits] + 0.5) * res
    isl = C[island_mask(C)]
    cells = np.r_[Bc[~island_mask(Bc)], isl]
    np.savez(os.path.join(L, 'cache', f'map_{a.out}.npz'), cells=cells, res=res, base=a.base, bag=a.bag)
    print(f'{a.out}: fixed cells {np.sum(~island_mask(Bc))} from {a.base} + island cells {len(isl)} from {a.bag} '
          f'(old island {np.sum(island_mask(Bc))}, min_hits {a.min_hits}, range < {a.max_range} m)')


if __name__ == '__main__':
    main()
