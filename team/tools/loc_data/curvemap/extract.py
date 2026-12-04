"""Step 1: track boundary curves from the cell map = boundary of the free region the car drives in.
The face seen from the track (first wall surface), not the middle of a thick wall, nothing outside the track.
    python3 curvemap/extract.py [cells_name] [bag_for_trajectory]
-> curvemap/out/init_<cells>.npz : curves (list of Nx2 closed polylines, 1 cm spacing, CCW = track on the left),
   plus a preview png.
"""
import math, os, sys
import cv2
import numpy as np
from scipy.interpolate import splprep, splev
from scipy.ndimage import binary_closing, label

L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(L, 'curvemap', 'out')


def resample_closed(P, ds):
    Q = np.vstack([P, P[:1]])
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(Q, axis=0).T))]
    n = max(int(s[-1] / ds), 8)
    u = np.linspace(0, s[-1], n, endpoint=False)
    return np.c_[np.interp(u, s, Q[:, 0]), np.interp(u, s, Q[:, 1])]


def smooth_closed(P, knot_ds=0.10, ds=0.01, smooth=None):
    """periodic cubic smoothing spline through a closed polyline; returns (dense Nx2 at ds, tck)"""
    R = resample_closed(P, 0.02)
    m = len(R)
    s = m * 0.01 ** 2 if smooth is None else smooth           # ~1 cm rms allowed (removes the 2.5 cm staircase)
    tck, _ = splprep([R[:, 0], R[:, 1]], s=s, per=1, k=3)
    u = np.linspace(0, 1, 20000, endpoint=False)
    x, y = splev(u, tck)
    D = resample_closed(np.c_[x, y], ds)
    return D, tck


def signed_area(P):
    x, y = P[:, 0], P[:, 1]
    return 0.5 * np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)


def extract(cells, res, traj, close_cells=2, min_len=0.5):
    ox, oy = cells.min(0) - 0.5
    c = np.floor((cells[:, 0] - ox) / res).astype(int); r = np.floor((cells[:, 1] - oy) / res).astype(int)
    occ = np.zeros((r.max() + 40, c.max() + 40), bool); occ[r, c] = True
    if close_cells:
        occ = binary_closing(occ, np.ones((2 * close_cells + 1,) * 2)) | occ   # seal 1-cell holes in walls
    lab, n = label(~occ)
    tr = np.floor((traj[:, 1] - oy) / res).astype(int); tc = np.floor((traj[:, 0] - ox) / res).astype(int)
    ids, cnt = np.unique(lab[tr, tc], return_counts=True)
    tid = ids[np.argmax(cnt * (ids > 0))]
    track = (lab == tid).astype(np.uint8)
    print(f'track region: {track.sum() * res * res:.1f} m^2, {100 * cnt.max() / len(tr):.1f} % of trajectory inside')
    # contours of the free region at sub-cell level: upsample 4x so the boundary sits on the free/occupied edge
    up = 4
    big = cv2.resize(track, None, fx=up, fy=up, interpolation=cv2.INTER_NEAREST)
    cs, hier = cv2.findContours(big, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    curves = []
    for k, C in enumerate(cs):
        C = C[:, 0, :].astype(float)
        P = np.c_[ox + (C[:, 0] + 0.5) / up * res, oy + (C[:, 1] + 0.5) / up * res]
        per = np.sum(np.hypot(*np.diff(np.vstack([P, P[:1]]), axis=0).T))
        if per < min_len:
            continue
        D, tck = smooth_closed(P)
        # orientation: track (free) on the LEFT of the direction of travel along the curve
        outer = hier[0][k][3] < 0
        if (signed_area(D) > 0) != outer:
            D = D[::-1]
        curves.append(dict(pts=D, outer=outer, raw=P, length=per))
        print(f'curve {len(curves) - 1}: {"outer" if outer else "hole "} length {per:.2f} m, {len(D)} pts, '
              f'area {abs(signed_area(D)):.2f} m^2')
    return curves, track, (ox, oy)


if __name__ == '__main__':
    name = sys.argv[1] if len(sys.argv) > 1 else 'n1127m_e2'
    run = sys.argv[2] if len(sys.argv) > 2 else 'cells_n1127m_e2_rec_1127_2207'
    Z = np.load(os.path.join(L, 'cache', f'map_{name}.npz'))
    traj = np.load(os.path.join(L, 'curvemap', 'runs', run + '.npz'))['poses'][::20, 1:3]
    curves, track, org = extract(Z['cells'], float(Z['res']), traj)
    os.makedirs(OUT, exist_ok=True)
    np.savez(os.path.join(OUT, f'init_{name}.npz'), n=len(curves), outer=np.array([c['outer'] for c in curves]),
             **{f'c{i}': c['pts'] for i, c in enumerate(curves)})
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 14))
    ax.plot(*Z['cells'].T, ',', color='0.6')
    for i, c in enumerate(curves):
        ax.plot(*np.vstack([c['pts'], c['pts'][:1]]).T, '-', lw=1, label=f'c{i} {c["length"]:.1f} m')
    ax.plot(*traj.T, '-', color='g', lw=0.3, alpha=0.5)
    ax.set_aspect('equal'); ax.legend(); ax.grid(alpha=0.3)
    fig.savefig(os.path.join(OUT, f'init_{name}.png'), dpi=110, bbox_inches='tight')
