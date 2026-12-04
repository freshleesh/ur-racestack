"""side-by-side video: cell map vs curve map localization on one bag (runs saved with --keep 1)
    python3 curvemap/video.py <bag> [--every 2] [--t0 s] [--t1 s]"""
import argparse, math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from curvemap.refine import load_curves
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

ap = argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('--every', type=int, default=2)
ap.add_argument('--t0', type=float, default=None); ap.add_argument('--t1', type=float, default=None)
ap.add_argument('--win', type=float, default=1.6)
a = ap.parse_args()
A = np.load(os.path.join(L, 'curvemap', 'runs', f'vid_cells_{a.bag}.npz')); B = np.load(os.path.join(L, 'curvemap', 'runs', f'vid_curve_{a.bag}.npz'))
cells = np.load(os.path.join(L, 'cache', 'map_n1127m_e2.npz'))['cells']; curves = load_curves(os.path.join(L, 'curvemap', 'out', 'ref3b.npz'))
rA, rB = A['rec'], B['rec']
n = min(len(rA), len(rB)); assert np.allclose(rA[:n, 0], rB[:n, 0])
t = rA[:n, 0]; tb = t - t[0]
v = np.r_[0, np.hypot(np.diff(rA[:n, 4]), np.diff(rA[:n, 5])) / np.maximum(np.diff(t), 1e-3)]
vs = np.convolve(v, np.ones(9) / 9, 'same')
mv = np.nonzero(vs > 0.3)[0]
i0 = mv[0] if a.t0 is None else int(np.searchsorted(tb, a.t0)); i1 = mv[-1] if a.t1 is None else int(np.searchsorted(tb, a.t1))
def split(Z):
    M = Z['mpts']; P = Z['pts']; idx = M[:, 4].astype(int)
    st = np.searchsorted(idx, np.arange(n + 1))
    return M, P, st
MA, PA, sA = split(A); MB, PB, sB = split(B)
assert len(MA) == len(PA) and len(MB) == len(PB)

def car(X):
    x, y, h = X; c, s = math.cos(h), math.sin(h)
    pts = np.array([[0.40, 0], [-0.12, 0.15], [-0.12, -0.15], [0.40, 0]])
    return np.c_[x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]]

fig = plt.figure(figsize=(16, 9), dpi=100)
gs = fig.add_gridspec(1, 3, width_ratios=[0.8, 1, 1])
ax0 = fig.add_subplot(gs[0]); ax1 = fig.add_subplot(gs[1]); ax2 = fig.add_subplot(gs[2])
ax0.plot(*cells.T, ',', color='0.7')
for C in curves:
    ax0.plot(*np.vstack([C, C[:1]]).T, '-', color='0.5', lw=0.6)
ax0.set_aspect('equal'); ax0.set_xlim(-3.8, 3.9); ax0.set_ylim(-1.2, 12); ax0.set_title('overview  (blue = cell map, red = curve map)')
trA, = ax0.plot([], [], '-', color='tab:blue', lw=1); trB, = ax0.plot([], [], '-', color='tab:red', lw=1)
cA0, = ax0.plot([], [], '-', color='tab:blue', lw=1.5); cB0, = ax0.plot([], [], '-', color='tab:red', lw=1.5)
box, = ax0.plot([], [], '-', color='k', lw=0.6)
for ax, ttl in ((ax1, 'CELL map (current car)'), (ax2, 'CURVE map (new)')):
    ax.set_aspect('equal'); ax.set_title(ttl, fontsize=13); ax.grid(alpha=0.25)
ax1.plot(cells[:, 0], cells[:, 1], 's', ms=3.2, mfc='0.82', mec='none')
for C in curves:
    ax2.plot(*np.vstack([C, C[:1]]).T, '-', color='0.35', lw=1.6)
spA_in, = ax1.plot([], [], '.', ms=2.5, color='tab:green'); spA_out, = ax1.plot([], [], '.', ms=2.5, color='tab:orange')
spB_in, = ax2.plot([], [], '.', ms=2.5, color='tab:green'); spB_out, = ax2.plot([], [], '.', ms=2.5, color='tab:orange')
cA, = ax1.plot([], [], '-', color='tab:blue', lw=2); cAg, = ax1.plot([], [], '--', color='tab:red', lw=1)
cB, = ax2.plot([], [], '-', color='tab:red', lw=2); cBg, = ax2.plot([], [], '--', color='tab:blue', lw=1)
txt = fig.text(0.5, 0.02, '', ha='center', fontsize=13, family='monospace')
fig.text(0.70, 0.94, 'scan points: green = on wall (<5 cm), orange = off wall.  dashed car = the other method', ha='center', fontsize=10)
fig.subplots_adjust(left=0.03, right=0.99, top=0.9, bottom=0.08, wspace=0.08)

frames = range(i0, i1, a.every)
out = os.path.join(L, 'curvemap', 'out', f'compare_{a.bag}.mp4')
w = FFMpegWriter(fps=40 / a.every, bitrate=4000)
with w.saving(fig, out, dpi=100):
    for k in frames:
        XA = rA[k, 4:7]; XB = rB[k, 4:7]
        j = max(0, k - 120)
        trA.set_data(rA[j:k + 1, 4], rA[j:k + 1, 5]); trB.set_data(rB[j:k + 1, 4], rB[j:k + 1, 5])
        cA0.set_data(*car(XA).T); cB0.set_data(*car(XB).T)
        cx, cy = 0.5 * (XA[:2] + XB[:2]); W = a.win
        box.set_data([cx - W, cx + W, cx + W, cx - W, cx - W], [cy - W, cy - W, cy + W, cy + W, cy - W])
        for ax in (ax1, ax2):
            ax.set_xlim(cx - W, cx + W); ax.set_ylim(cy - W, cy + W)
        for (M, P, s_, sin, sout) in ((MA, PA, sA, spA_in, spA_out), (MB, PB, sB, spB_in, spB_out)):
            m = M[s_[k]:s_[k + 1]]; d = np.abs(P[s_[k]:s_[k + 1], 2]); g = d < 0.05
            sin.set_data(m[g, 0], m[g, 1]); sout.set_data(m[~g, 0], m[~g, 1])
        cA.set_data(*car(XA).T); cAg.set_data(*car(XB).T); cB.set_data(*car(XB).T); cBg.set_data(*car(XA).T)
        dx, dy = XB[:2] - XA[:2]; h = XA[2]
        lon = math.cos(h) * dx + math.sin(h) * dy; lat = -math.sin(h) * dx + math.cos(h) * dy
        dyaw = math.degrees(math.remainder(XB[2] - XA[2], 2 * math.pi))
        txt.set_text(f't {tb[k]:6.2f} s   v {vs[k]:4.1f} m/s   curve - cell:  along {100 * lon:+6.1f} cm   side {100 * lat:+5.1f} cm   yaw {dyaw:+5.2f} deg')
        w.grab_frame()
print(out, len(frames), 'frames')
