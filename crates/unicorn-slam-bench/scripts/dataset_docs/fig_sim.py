#!/usr/bin/env python3
"""Figures for the simgen datasets (data-index/slam-simgen.md).
Input: `examples/dataset_docs usds` exports under <usds_root>/<set>/<name>/ and
<gif_root>/f_v1.0_s1 (exported with scan_every 2).
Usage: fig_sim.py <usds_root> <gif_root> <maps_rough_dir> <assets_dir> <work_dir>"""
import os, sys, glob, json, subprocess
import numpy as np
import common as c
from common import plt

U, G, MR, assets, work = sys.argv[1:6]
os.makedirs(work, exist_ok=True)


def truth(set_, name):
    return c.csv(f'{U}/{set_}/{name}/truth.csv')


def pgm(path):
    b = open(path, 'rb').read()
    parts = b.split(maxsplit=4)
    w, h = int(parts[1]), int(parts[2])
    return np.frombuffer(parts[4][-w * h:], np.uint8).reshape(h, w) / 255.0


def path_panel(ax, track, run, title, mark_selfsim):
    img, ext = c.load_map(track)
    rl = c.raceline(track); total = rl['s_m'][-1]
    tr = truth('sim', run)
    tv, v, xv, yv = c.speed(tr['t'], tr['x'], tr['y'], dt=0.05, smooth=0.2)
    sv, _ = c.nearest_s(xv[::2], yv[::2], rl); sv = np.repeat(sv, 2)[:len(xv)]
    ax.imshow(img, extent=ext, cmap='gray', vmin=0, vmax=1, origin='upper')
    st = c.straights(rl)
    m = c.in_range(sv, st, total)
    ax.scatter(xv[m], yv[m], s=55, c='#9ecae1', alpha=0.25, lw=0, label='긴 직선 (|κ|<0.1, ≥4 m)')
    if mark_selfsim:
        m2 = c.in_range(sv, c.SELFSIM_S, total)
        ax.scatter(xv[m2], yv[m2], s=24, facecolors='none', edgecolors='#d62728', lw=0.5, alpha=0.4,
                   label='자기유사 구간 s 40–52, 60–68 m')
    sc = ax.scatter(xv, yv, c=v, s=3, cmap='viridis', vmin=0, vmax=8.5)
    ax.plot(tr['x'][0], tr['y'][0], 'k^', ms=7, label='출발 (무작위)')
    pad = 1.5
    ax.set_xlim(rl['x_m'].min() - pad, rl['x_m'].max() + pad); ax.set_ylim(rl['y_m'].min() - pad, rl['y_m'].max() + pad)
    ax.set_aspect('equal'); ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(title)
    ax.legend(loc='lower left', fontsize=6.5, framealpha=0.85)
    return sc, st


fig = plt.figure(figsize=(11, 8.2))
a1 = fig.add_axes([0.02, 0.43, 0.44, 0.53]); a2 = fig.add_axes([0.50, 0.43, 0.44, 0.53])
sc, st_f = path_panel(a1, 'f', 'f_v1.0_s1', 'f (한 바퀴 77.7 m), v1.0 시드 1: 참값 경로, 속도 색', True)
_, st_m = path_panel(a2, 'map_test', 'map_test_v1.0_s1', 'map_test (한 바퀴 86.5 m), v1.0 시드 1', False)
cax = fig.add_axes([0.955, 0.48, 0.012, 0.42]); cb = fig.colorbar(sc, cax=cax); cb.set_label('속도 m/s')
for k, (track, setname) in enumerate([('f', 'f'), ('map_test', 'map_test')]):
    b = fig.add_axes([0.06 + 0.48 * k, 0.07, 0.40, 0.30])
    for sp, col in [('0.5', 'C0'), ('0.8', 'C1'), ('1.0', 'C2')]:
        tr = truth('sim', f'{track}_v{sp}_s1')
        tv, v, _, _ = c.speed(tr['t'], tr['x'], tr['y'], dt=0.05, smooth=0.2)
        b.plot(tv, v, color=col, lw=0.9, label=f'simgen-2 v{sp} 시드 1')
    tr = truth('sim_val', f'{track}_v0.8_s6')
    tv, v, _, _ = c.speed(tr['t'], tr['x'], tr['y'], dt=0.05, smooth=0.2)
    b.plot(tv, v, color='k', lw=0.8, ls='--', label='simgen-3 v0.8 시드 6 (3 s 정지 후 출발)')
    b.set_xlabel('시간 s'); b.set_ylabel('속도 m/s'); b.set_ylim(0, 9); b.grid(alpha=0.3)
    b.set_title(f'{track}: 시간에 따른 속도 (2바퀴)'); b.legend(fontsize=6.5, loc='lower right', ncol=2)
out = f'{assets}/dataset-slam-simgen-speed.png'
fig.savefig(out, dpi=100); print(out)
json.dump({'straights_f': st_f, 'straights_map_test': st_m}, open(f'{work}/sim_straights.json', 'w'))

# --- textured-wall variant and where the map_test textured runs stop ---
fig = plt.figure(figsize=(11, 4.6))
img, ext = c.load_map('f')
rough = pgm(f'{MR}/f/f_rough.pgm')
win = (6.0, 12.0, 16.0, 22.0)  # x0,x1,y0,y1 crop on f
for k, (im, lab) in enumerate([(img, 'f 원래 지도 (매끈한 벽)'), (rough, 'f 거친 벽 변형 (texture-map)')]):
    a = fig.add_axes([0.02 + 0.25 * k, 0.1, 0.23, 0.8])
    a.imshow(im, extent=ext, cmap='gray', vmin=0, vmax=1, origin='upper', interpolation='nearest')
    a.set_xlim(win[0], win[1]); a.set_ylim(win[2], win[3]); a.set_xticks([]); a.set_yticks([])
    a.set_title(lab + '\n(6 m × 6 m 확대)', fontsize=8.5)
img_m, ext_m = c.load_map('map_test')
rough_m = pgm(f'{MR}/map_test/map_test_rough.pgm')
a = fig.add_axes([0.52, 0.06, 0.46, 0.86])
a.imshow(rough_m, extent=ext_m, cmap='gray', vmin=0, vmax=1, origin='upper')
rl = c.raceline('map_test')
for name in sorted(glob.glob(f'{U}/sim_rough/map_test_*')):
    tr = c.csv(f'{name}/truth.csv'); meta = json.load(open(f'{name}/meta.json'))
    crash = meta['meta']['notes'].get('crashed_at')
    ln, = a.plot(tr['x'], tr['y'], lw=1.4,
                 label=f"시드 {os.path.basename(name).split('_s')[-1]}: {crash:.1f} s, {np.hypot(np.diff(tr['x']), np.diff(tr['y'])).sum():.1f} m에서 충돌")
    a.plot(tr['x'][-1], tr['y'][-1], 'x', color=ln.get_color(), ms=9, mew=2.2)
a.set_xlim(rl['x_m'].min() - 1.5, rl['x_m'].max() + 1.5); a.set_ylim(rl['y_m'].min() - 1.5, rl['y_m'].max() + 1.5)
a.set_aspect('equal'); a.set_xticks([]); a.set_yticks([]); a.legend(fontsize=7, loc='lower left')
a.set_title('map_test 거친 벽 변형: 5개 시퀀스(sim_rough, 시드 6–10) 모두 벽 충돌로 끊김 (×)', fontsize=8.5)
out = f'{assets}/dataset-slam-simgen-textured-walls.png'
fig.savefig(out, dpi=100); print(out)

# --- GIF: scans accumulated at the true pose, f v1.0 seed 1 ---
d = f'{G}/f_v1.0_s1'
sp = c.csv(f'{d}/scanpts.csv'); tr = c.csv(f'{d}/truth.csv')
T = tr['t'][-1]
xe = np.arange(ext[0], ext[1], 0.05); ye = np.arange(ext[2], ext[3], 0.05)
rlf = c.raceline('f')
lim = [rlf['x_m'].min() - 2.5, rlf['x_m'].max() + 2.5, rlf['y_m'].min() - 2.5, rlf['y_m'].max() + 2.5]
fdir = f'{work}/sim_frames'; os.makedirs(fdir, exist_ok=True)
for f in glob.glob(f'{fdir}/*.png'):
    os.remove(f)
frames = 100
tv, v, _, _ = c.speed(tr['t'], tr['x'], tr['y'], dt=0.05, smooth=0.2)
for k in range(frames):
    tk = T * (k + 1) / frames
    m = sp['t'] <= tk
    H, _, _ = np.histogram2d(sp['x'][m], sp['y'][m], bins=[xe, ye])
    fg = plt.figure(figsize=(6.0, 5.4), dpi=100)
    a = fg.add_axes([0.01, 0.01, 0.98, 0.9])
    a.imshow(np.log1p(H.T), origin='lower', extent=[xe[0], xe[-1], ye[0], ye[-1]], cmap='Greys', vmin=0, vmax=3)
    mt = tr['t'] <= tk
    a.plot(tr['x'][mt][-400:], tr['y'][mt][-400:], '-', color='C0', lw=1)
    a.plot(tr['x'][mt][-1], tr['y'][mt][-1], 'o', color='C3', ms=5)
    a.set_xlim(lim[0], lim[1]); a.set_ylim(lim[2], lim[3]); a.set_aspect('equal'); a.axis('off')
    vk = v[np.searchsorted(tv, tk) - 1] if tk > tv[0] else 0.0
    a.set_title(f'simgen-2 f v1.0 시드 1: 스캔 끝점 누적 (참값 포즈)\n t = {tk:4.1f} / {T:.1f} s (약 3.7배속), 속도 {vk:3.1f} m/s', fontsize=9)
    fg.savefig(f'{fdir}/{k:03d}.png'); plt.close(fg)
gif = f'{assets}/dataset-slam-simgen-mapping.gif'
subprocess.run(['convert', '-delay', '10', '-loop', '0', f'{fdir}/*.png', '-delay', '200', f'{fdir}/{frames-1:03d}.png',
                '-resize', '600x', '-colors', '64', '-layers', 'Optimize', gif], check=True)
print(gif, os.path.getsize(gif))
