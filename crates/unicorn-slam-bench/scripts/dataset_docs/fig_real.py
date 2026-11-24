#!/usr/bin/env python3
"""Figures for the f.pbstream lap (data-index/f-pbstream-lap.md).
Input: the export of `examples/dataset_docs pbstream` (nodes.csv, points.csv, odom.csv).
Usage: fig_real.py <export_dir> <assets_dir> <work_dir>"""
import os, sys, subprocess, json, glob
import numpy as np
import common as c
from common import plt

exp, assets, work = sys.argv[1:4]
os.makedirs(work, exist_ok=True)
n = c.csv(f'{exp}/nodes.csv')
o = c.csv(f'{exp}/odom.csv')
p = c.csv(f'{exp}/points.csv')
t0 = n['t'][0]
# Node 2D pose for placing its gravity-aligned cloud: yaw = global yaw - gravity-alignment yaw.
idx = {int(k): i for i, k in enumerate(n['node'])}
ii = np.array([idx[int(k)] for k in p['node']])
th = n['gyaw'][ii] - n['ga_yaw'][ii]
wx = n['gx'][ii] + np.cos(th) * p['x'] - np.sin(th) * p['y']
wy = n['gy'][ii] + np.sin(th) * p['x'] + np.cos(th) * p['y']
pt_t = n['t'][ii] - t0

# --- raceline s by rigid ICP of the node path onto the stack raceline (sim-map frame) ---
rl = c.raceline('f')
total = rl['s_m'][-1]
P = np.c_[n['gx'], n['gy']]
# start: the rigid transform node path -> wheel-odometry frame (odometry starts at the sim spawn pose)
ox = np.interp(n['t'], o['t'], o['x']); oy = np.interp(n['t'], o['t'], o['y'])
def fit(A, B):
    ma, mb = A.mean(0), B.mean(0)
    U, S, Vt = np.linalg.svd((A - ma).T @ (B - mb))
    R = (U @ Vt).T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1; R = (U @ Vt).T
    return R, mb - R @ ma
R, tr = fit(P, np.c_[ox, oy])
odom_res = np.hypot(*(np.c_[ox, oy] - (P @ R.T + tr)).T)
RL = np.c_[rl['x_m'], rl['y_m']]
for _ in range(50):
    Q = P @ R.T + tr
    d2 = ((Q[:, None] - RL[None]) ** 2).sum(-1)
    R, tr = fit(P, RL[d2.argmin(1)])
Q = P @ R.T + tr
s_near, off = c.nearest_s(Q[:, 0], Q[:, 1], rl)
# monotone s along the lap: start s from the projection, then path distance scaled to the raceline length
cum = np.r_[0, np.cumsum(np.hypot(np.diff(n['gx']), np.diff(n['gy'])))]
s0 = np.median((s_near[5:40] - cum[5:40] * total / cum[-1]) % total)
s_node = (s0 + cum * total / cum[-1]) % total
info = dict(s_start=float(s0), odom_vs_carto_rigid_residual_m=dict(mean=float(odom_res.mean()), p95=float(np.percentile(odom_res, 95)), max=float(odom_res.max())),
            icp_to_raceline_offset_m=dict(median=float(np.median(off)), p95=float(np.percentile(off, 95))),
            icp_rot_deg=float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))), icp_t=tr.tolist())

# --- speed (Cartographer nodes, and wheel odometry) ---
tv, v, xv, yv = c.speed(n['t'] - t0, n['gx'], n['gy'])
tvo, vo, _, _ = c.speed(o['t'] - t0, o['x'], o['y'])
s_v = np.interp(tv, n['t'] - t0, s_node)
moving = v > 0.2
d = np.hypot(np.diff(n['gx']), np.diff(n['gy'])).sum()
acc = np.gradient(v, tv)
info.update(duration_s=float(n['t'][-1] - t0), distance_m=float(d), v_max=float(v.max()),
            v_mean_moving=float(v[moving].mean()), v_mean_all=float(d / (n['t'][-1] - t0)),
            standstill_start_s=float(n['t'][1] - t0), acc_p99=float(np.percentile(acc, 99)), acc_p1=float(np.percentile(acc, 1)),
            odom_rate_hz=float(len(o) / (o['t'][-1] - o['t'][0])), odom_duration_s=float(o['t'][-1] - o['t'][0]),
            odom_first_pose=[float(o['x'][0]), float(o['y'][0]), float(o['yaw'][0])],
            odom_distance_m=float(np.hypot(np.diff(o['x']), np.diff(o['y'])).sum()),
            points_per_node=dict(min=int(n['npts'].min()), median=float(np.median(n['npts'])), max=int(n['npts'].max())),
            v_max_odom=float(vo.max()))
str_ = c.straights(rl)
info['straights_s'] = [list(map(float, x)) for x in str_]
json.dump(info, open(f'{work}/real_info.json', 'w'), indent=1)
print(json.dumps(info, indent=1))

# --- static figure: path coloured by speed + speed vs time ---
H, xe, ye = np.histogram2d(wx, wy, bins=[np.arange(wx.min() - .5, wx.max() + .5, .05), np.arange(wy.min() - .5, wy.max() + .5, .05)])
fig = plt.figure(figsize=(10, 4.6))
ax = fig.add_axes([0.03, 0.08, 0.46, 0.86])
ax.imshow(np.log1p(H.T), origin='lower', extent=[xe[0], xe[-1], ye[0], ye[-1]], cmap='Greys', vmax=2.5)
mss = c.in_range(s_v, c.SELFSIM_S, total)
mst = c.in_range(s_v, str_, total)
ax.scatter(xv[mst], yv[mst], s=60, c='#9ecae1', alpha=0.25, lw=0, label='긴 직선 (|κ|<0.1, ≥4 m)')
ax.scatter(xv[mss], yv[mss], s=26, facecolors='none', edgecolors='#d62728', lw=0.6, alpha=0.5, label='자기유사 구간 s 40–52, 60–68 m')
sc = ax.scatter(xv, yv, c=v, s=4, cmap='viridis', vmin=0, vmax=max(1.6, v.max()))
ax.plot(n['gx'][0], n['gy'][0], 'k^', ms=7, label='출발 (노드 0)')
for s_lab in (0, 20, 40, 60):
    j = np.argmin(np.abs(s_v - s_lab))
    ax.annotate(f's={s_lab}', (xv[j], yv[j]), fontsize=7, xytext=(4, 4), textcoords='offset points')
ax.set_aspect('equal'); ax.set_xticks([]); ax.set_yticks([])
ax.set_title('f.pbstream 한 바퀴: 최적화된 노드 경로, 속도 색 (배경: 노드 점군)')
cb = fig.colorbar(sc, ax=ax, fraction=0.035, pad=0.01); cb.set_label('속도 m/s')
ax.legend(loc='lower left', fontsize=7, framealpha=0.85)
ax.plot([xe[-1] - 6, xe[-1] - 1], [ye[0] + 0.6] * 2, 'k-', lw=2); ax.text(xe[-1] - 3.5, ye[0] + 0.9, '5 m', ha='center', fontsize=7)
b = fig.add_axes([0.63, 0.14, 0.35, 0.78])
for a_, b_ in [(t, t2) for t, t2 in []]:
    pass
# shade selfsim / straight spans in time
def spans(mask, color, alpha, label):
    on, first = False, True
    for i in range(len(mask)):
        if mask[i] and not on:
            st, on = tv[i], True
        if on and (not mask[i] or i == len(mask) - 1):
            b.axvspan(st, tv[i], color=color, alpha=alpha, lw=0, label=label if first else None)
            on, first = False, False
spans(mst, '#9ecae1', 0.35, '긴 직선')
spans(mss, '#d62728', 0.15, '자기유사 구간')
b.plot(tvo, vo, color='0.6', lw=0.7, label='휠 오도메트리에서 미분')
b.plot(tv, v, color='C0', lw=1.3, label='Cartographer 노드 경로에서 미분')
b.set_xlabel('시간 s (노드 0 기준)'); b.set_ylabel('속도 m/s'); b.set_ylim(0, max(1.8, v.max() * 1.15))
b.set_title(f"속도: 최고 {v.max():.2f}, 주행 중 평균 {v[moving].mean():.2f} m/s")
b.legend(fontsize=7, loc='upper left'); b.grid(alpha=0.3)
out = f'{assets}/dataset-f-pbstream-lap-speed.png'
fig.savefig(out, dpi=110); print(out)

# --- GIF: node clouds accumulated at their optimized poses, fast-forwarded ---
frames = 100
T = n['t'][-1] - t0
fdir = f'{work}/real_frames'; os.makedirs(fdir, exist_ok=True)
for f in glob.glob(f'{fdir}/*.png'):
    os.remove(f)
ext = [xe[0], xe[-1], ye[0], ye[-1]]
for k in range(frames):
    tk = T * (k + 1) / frames
    m = pt_t <= tk
    Hk, _, _ = np.histogram2d(wx[m], wy[m], bins=[xe, ye])
    fg = plt.figure(figsize=(6.0, 5.2), dpi=100)
    a = fg.add_axes([0.01, 0.01, 0.98, 0.9])
    a.imshow(np.log1p(Hk.T), origin='lower', extent=ext, cmap='Greys', vmin=0, vmax=2.5)
    mn = (n['t'] - t0) <= tk
    a.plot(n['gx'][mn], n['gy'][mn], '-', color='C0', lw=1)
    j = np.where(mn)[0][-1]
    a.plot(n['gx'][j], n['gy'][j], 'o', color='C3', ms=5)
    a.set_xlim(ext[0], ext[1]); a.set_ylim(ext[2], ext[3]); a.set_aspect('equal'); a.axis('off')
    a.set_title(f'f.pbstream: 노드 점군 누적 (최적화 포즈)  t = {tk:4.1f} s / {T:.1f} s  (약 7배속)', fontsize=9)
    fg.savefig(f'{fdir}/{k:03d}.png'); plt.close(fg)
gif = f'{assets}/dataset-f-pbstream-lap-mapping.gif'
subprocess.run(['convert', '-delay', '10', '-loop', '0', f'{fdir}/*.png', '-delay', '200', f'{fdir}/{frames-1:03d}.png',
                '-resize', '600x', '-colors', '64', '-layers', 'Optimize', gif], check=True)
print(gif, os.path.getsize(gif))
