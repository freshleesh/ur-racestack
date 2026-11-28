"""BEV overlay of the locest cell map on the GLIM 3D map (ceiling removed), with the local misalignment per tile.

    python3 -m locest.mapbev <cells.npz> <glim.pcd> <out_prefix> [--zmax 1.0] [--tile 1.5]

Writes <out_prefix>_overlay.png (GLIM below zmax in gray, wall band in black, cells in red),
<out_prefix>_resid.png (each cell colored by its distance to the GLIM wall band; GLIM walls without any cell in blue;
arrows = the rigid shift that best aligns the cells of each tile to GLIM) and prints the numbers.
"""
import argparse
import numpy as np
from scipy.spatial import cKDTree
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def load_pcd(p):
    raw = open(p, 'rb').read(); i0 = raw.index(b'DATA binary\n') + 12
    n = int([l.split()[1] for l in raw[:i0].decode().splitlines() if l.startswith('POINTS')][0])
    return np.frombuffer(raw[i0:i0 + n * 16], dtype='<f4').reshape(-1, 4)[:, :3].astype(float)


def tile_shift(C, W, tw, it=15, c=0.05):
    """2D translation+rotation aligning cells C to wall points (tree tw), Cauchy-weighted point-to-point"""
    x = np.zeros(3); m = C.mean(0)
    for _ in range(it):
        cs, sn = np.cos(x[2]), np.sin(x[2]); P = (C - m) @ np.array([[cs, sn], [-sn, cs]]) + m + x[:2]
        d, j = tw.query(P); Q = W[j]; w = 1 / (1 + (d / c) ** 2) * (d < 0.4)
        if w.sum() < 5: break
        r = Q - P; J = np.zeros((len(P), 2, 3)); J[:, 0, 0] = 1; J[:, 1, 1] = 1
        J[:, 0, 2] = -(P[:, 1] - m[1]); J[:, 1, 2] = P[:, 0] - m[0]
        H = np.einsum('n,nij,nik->jk', w, J, J) + 1e-6 * np.eye(3); g = np.einsum('n,nij,ni->j', w, J, r)
        x += np.linalg.solve(H, g)
    return x


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('cells'); ap.add_argument('pcd'); ap.add_argument('out')
    ap.add_argument('--zmax', type=float, default=1.0, help='keep points up to this height above the floor')
    ap.add_argument('--band', type=float, nargs=2, default=(0.05, 0.30), help='wall band above the floor')
    ap.add_argument('--tile', type=float, default=1.5)
    a = ap.parse_args()

    X = load_pcd(a.pcd)
    h, e = np.histogram(X[:, 2], bins=np.arange(X[:, 2].min(), X[:, 2].max() + 0.02, 0.02))
    fl = e[np.argmax(h)] + 0.01
    keep = (X[:, 2] > fl + 0.03) & (X[:, 2] < fl + a.zmax)
    A = X[keep]
    W = X[(X[:, 2] > fl + a.band[0]) & (X[:, 2] < fl + a.band[1])][:, :2]
    Z = np.load(a.cells); C = Z['cells'].astype(float); res = float(Z['res'])
    print(f'floor z={fl:.2f}  GLIM total {len(X)}  kept (floor+3cm..+{a.zmax}m) {len(A)}  wall band {len(W)}  cells {len(C)}')

    tw = cKDTree(W); tc = cKDTree(C)
    dc, _ = tw.query(C)                      # cell -> GLIM wall band
    dw, _ = tc.query(W)                      # GLIM wall -> cells
    print('cell->GLIM  med %.3f  p90 %.3f  p99 %.3f  <5cm %.1f%%  >10cm %.1f%%' % (
        np.median(dc), np.percentile(dc, 90), np.percentile(dc, 99), 100 * (dc < .05).mean(), 100 * (dc > .10).mean()))
    print('GLIM->cell  med %.3f  p90 %.3f  >10cm %.1f%% (GLIM wall points with no cell nearby)' % (
        np.median(dw), np.percentile(dw, 90), 100 * (dw > .10).mean()))

    lo = np.minimum(C.min(0), W.min(0)) - 0.5; hi = np.maximum(C.max(0), W.max(0)) + 0.5
    ext = (lo[0], hi[0], lo[1], hi[1]); fs = (11, 11 * (hi[1] - lo[1]) / (hi[0] - lo[0]) + 0.6)

    # --- overlay
    r = 0.02
    def img(P):
        H, _, _ = np.histogram2d(P[:, 1], P[:, 0], bins=[np.arange(lo[1], hi[1] + r, r), np.arange(lo[0], hi[0] + r, r)])
        return H
    fig, ax = plt.subplots(figsize=fs)
    ax.imshow(np.log1p(img(A[:, :2])), origin='lower', extent=ext, cmap='Greys', vmax=4, alpha=0.6, interpolation='nearest')
    ax.scatter(W[:, 0], W[:, 1], s=0.3, c='k', lw=0, label=f'GLIM wall band (floor+{a.band[0]:.2f}..{a.band[1]:.2f} m)')
    ax.scatter(C[:, 0], C[:, 1], s=0.8, c='r', lw=0, alpha=0.7, label=f'locest cells ({res*100:.1f} cm)')
    ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.set_xticks(np.arange(np.ceil(lo[0]), hi[0], 1)); ax.set_yticks(np.arange(np.ceil(lo[1]), hi[1], 1))
    ax.legend(loc='upper right', markerscale=15); ax.set_title(f'GLIM (no ceiling, < floor+{a.zmax} m, gray) / wall band (black) / cells (red)')
    fig.tight_layout(); fig.savefig(a.out + '_overlay.png', dpi=130); plt.close(fig)

    # --- residual + per-tile shift
    fig, ax = plt.subplots(figsize=fs)
    ax.scatter(W[:, 0], W[:, 1], s=0.3, c='0.75', lw=0)
    miss = W[dw > 0.10]; ax.scatter(miss[:, 0], miss[:, 1], s=1.5, c='b', lw=0, label='GLIM wall, no cell within 10 cm')
    sc = ax.scatter(C[:, 0], C[:, 1], s=1.5, c=np.minimum(dc, 0.2), cmap='turbo', vmin=0, vmax=0.2, lw=0)
    plt.colorbar(sc, ax=ax, fraction=0.03, label='cell -> GLIM wall [m]')
    t = a.tile; rows = []
    for x0 in np.arange(lo[0], hi[0], t):
        for y0 in np.arange(lo[1], hi[1], t):
            m = (C[:, 0] >= x0) & (C[:, 0] < x0 + t) & (C[:, 1] >= y0) & (C[:, 1] < y0 + t)
            if m.sum() < 60: continue
            s = tile_shift(C[m], W, tw); n = np.hypot(*s[:2])
            rows.append((x0 + t / 2, y0 + t / 2, s[0], s[1], np.degrees(s[2]), int(m.sum()), np.median(dc[m])))
            if n > 0.02:
                ax.annotate('', xy=(x0 + t / 2 + s[0] * 5, y0 + t / 2 + s[1] * 5), xytext=(x0 + t / 2, y0 + t / 2),
                            arrowprops=dict(arrowstyle='->', color='m', lw=1.5))
                ax.text(x0 + t / 2, y0 + t / 2, f'{n*100:.0f}', color='m', fontsize=8)
    ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.set_xticks(np.arange(np.ceil(lo[0]), hi[0], 1)); ax.set_yticks(np.arange(np.ceil(lo[1]), hi[1], 1))
    ax.legend(loc='upper right', markerscale=8)
    ax.set_title(f'cell misalignment; magenta = per {t} m tile shift cells->GLIM (arrow x5, cm)')
    fig.tight_layout(); fig.savefig(a.out + '_resid.png', dpi=130); plt.close(fig)

    R = np.array(rows); big = R[np.hypot(R[:, 2], R[:, 3]) > 0.03]
    print(f'tiles {len(R)}: shift med {np.median(np.hypot(R[:,2],R[:,3]))*100:.1f} cm, >3 cm: {len(big)}')
    for x, y, dx, dy, dth, n, md in sorted(big, key=lambda r: -np.hypot(r[2], r[3])):
        print(f'  tile ({x:5.1f},{y:5.1f})  shift ({dx*100:+5.1f},{dy*100:+5.1f}) cm  rot {dth:+5.2f} deg  n={int(n)}  med d={md*100:.1f} cm')
    np.save(a.out + '_tiles.npy', R)


if __name__ == '__main__':
    main()
