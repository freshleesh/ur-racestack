#!/usr/bin/env python3
"""Figure for the live ROS sim recordings (data-index/slam-live-ros.md): truth vs /slam/odom of one
run with the wall-hit location. Reads <run>/live_stream.csv (written by ros/slam_live_monitor.py).
Usage: fig_live.py <run_dir> <assets_dir> <title>"""
import sys
import numpy as np
import common as c
from common import plt

run, assets, title = sys.argv[1:4]
a = np.genfromtxt(f'{run}/live_stream.csv', delimiter=',', names=True, dtype=None, encoding=None)
tr, sl = a[a['kind'] == 'truth'], a[a['kind'] == 'slam']
v = np.hypot(tr['vx'], tr['vy'])
t0 = tr['stamp'][np.argmax(v > 0.1)]  # time origin: the car starts moving
hits = np.where((v[:-1] > 2.0) & (v[1:] < 0.05))[0] + 1
tx, ty = np.interp(sl['stamp'], tr['stamp'], tr['x']), np.interp(sl['stamp'], tr['stamp'], tr['y'])
err = np.hypot(sl['x'] - tx, sl['y'] - ty)
img, ext = c.load_map('f')
rl = c.raceline('f')
fig = plt.figure(figsize=(11, 4.8))
ax = fig.add_axes([0.02, 0.06, 0.45, 0.86])
ax.imshow(img, extent=ext, cmap='gray', vmin=0, vmax=1, origin='upper')
end = tr['stamp'][hits[0]] if len(hits) else tr['stamp'][-1]
LAST = 16.0  # seconds before the hit shown on the map (about one lap)
mt = (tr['stamp'] <= end) & (tr['stamp'] >= end - LAST)
ms = (sl['stamp'] <= end) & (sl['stamp'] >= end - LAST)
mall = (sl['stamp'] <= end) & (sl['stamp'] >= t0)
ax.plot(tr['x'][mt], tr['y'][mt], '-', color='C0', lw=0.8, label='참값 (/car_state/odom)')
sc = ax.scatter(sl['x'][ms], sl['y'][ms], c=err[ms], s=2, cmap='magma_r', vmin=0, vmax=0.35, label='SLAM (/slam/odom), 오차 색')
ax.text(0.02, 0.98, f'충돌 전 {LAST:.0f} s (약 한 바퀴)만 표시', transform=ax.transAxes, va='top', fontsize=7.5, color='k', bbox=dict(fc='w', ec='none', alpha=0.8))
for h in hits:
    ax.plot(tr['x'][h], tr['y'][h], 'X', color='red', ms=12, mec='k', label=f'벽 충돌 ({tr["stamp"][h]-t0:.1f} s)')
pad = 1.5
ax.set_xlim(rl['x_m'].min() - pad, rl['x_m'].max() + pad); ax.set_ylim(rl['y_m'].min() - pad, rl['y_m'].max() + pad)
ax.set_aspect('equal'); ax.set_xticks([]); ax.set_yticks([]); ax.legend(fontsize=7, loc='center', bbox_to_anchor=(0.42, 0.62))
ax.set_title(title, fontsize=9)
cb = fig.colorbar(sc, ax=ax, fraction=0.04, pad=0.01); cb.set_label('위치 오차 m')
b = fig.add_axes([0.57, 0.56, 0.41, 0.36])
b.plot(sl['stamp'] - t0, err, lw=0.6, color='C3')
b.set_ylabel('SLAM 위치 오차 m'); b.grid(alpha=0.3); b.set_xlim(-5, (tr['stamp'][-1] - t0))
b2 = fig.add_axes([0.57, 0.1, 0.41, 0.36], sharex=b)
b2.plot(tr['stamp'] - t0, v, lw=0.7, color='C0')
b2.set_ylabel('참값 속도 m/s'); b2.set_xlabel('시간 s (차가 움직이기 시작한 때 기준)'); b2.grid(alpha=0.3)
for h in hits:
    for x in (b, b2):
        x.axvline(tr['stamp'][h] - t0, color='red', ls='--', lw=1)
b.set_title(f'출발부터 충돌까지 오차 평균 {err[mall].mean():.3f} m, 최대 {err[mall].max():.2f} m', fontsize=9)
out = f'{assets}/dataset-slam-live-ros-v10-run2.png'
fig.savefig(out, dpi=100); print(out, 'hits', [(tr['stamp'][h] - t0) for h in hits])
