"""render obstacle-map simulation frames (sim_scenarios jsonl) to an animated GIF, or 6 frames to a PNG. Run from the repo root.
usage: team/tools/sim_render.py frames.jsonl "<scenario prefix>" out.gif|out.png [step] [t0 t1] [global_waypoints.json]"""
import json, math, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

src, prefix, out = sys.argv[1], sys.argv[2], sys.argv[3]
step = int(sys.argv[4]) if len(sys.argv) > 4 else 2
t0, t1 = (float(sys.argv[5]), float(sys.argv[6])) if len(sys.argv) > 6 else (-1, 1e9)
GW = sys.argv[7] if len(sys.argv) > 7 else 'cars/nuc14/maps/map_1127_1959/global_waypoints.json'
W = json.load(open(GW))['global_traj_wpnts_iqp']['wpnts']
X = np.array([w['x_m'] for w in W]); Y = np.array([w['y_m'] for w in W])
F = [r for r in map(json.loads, open(src)) if r['sc'].startswith(prefix) and t0 <= r['t'] <= t1][::step]
# the map next to the waypoints file: <dir>/<dir name>.pgm / .yaml
import os
M = os.path.dirname(os.path.abspath(GW)); NAME = os.path.basename(M)
Y_ = {l.split(':', 1)[0].strip(): l.split(':', 1)[1].strip() for l in open(os.path.join(M, NAME + '.yaml')) if ':' in l}
b = open(os.path.join(M, NAME + '.pgm'), 'rb').read(); parts = []; i = 2
while len(parts) < 3:
    while chr(b[i]).isspace(): i += 1
    if b[i] == ord('#'):
        while b[i] != ord('\n'): i += 1
        continue
    st = i
    while not chr(b[i]).isspace(): i += 1
    parts.append(int(b[st:i]))
w, h = parts[0], parts[1]
img = np.frombuffer(b[i + 1:i + 1 + w * h], dtype=np.uint8).reshape(h, w)
ox, oy = (float(v) for v in Y_['origin'].strip('[]').split(',')[:2]); res = float(Y_['resolution'])


def body(c):
    cx, cy = c[0] + 0.1475 * math.cos(c[2]), c[1] + 0.1475 * math.sin(c[2])   # body -0.125..0.42 m from the rear axle
    co, si = math.cos(c[2]), math.sin(c[2])
    return np.array([(cx + co * u - si * v, cy + si * u + co * v) for u, v in [(0.2725, 0.143), (-0.2725, 0.143), (-0.2725, -0.143), (0.2725, -0.143), (0.2725, 0.143)]])


fig, ax = plt.subplots(figsize=(7.5, 7.5))


def draw(r):
    ax.clear()
    ax.imshow(img, cmap='gray', origin='upper', extent=[ox, ox + w * res, oy, oy + h * res], alpha=0.35, vmin=0, vmax=255)
    ax.plot(X, Y, '-', color='0.6', lw=1.5)
    if r.get('scan'):
        S = np.array(r['scan']); ax.plot(S[:, 0], S[:, 1], '.', color='0.3', ms=1)
    for o in r['obs']:
        c = np.array(o['c'] + [o['c'][0]]); ax.fill(c[:, 0], c[:, 1], color='purple' if o['moving'] else 'green', alpha=0.35)
    for key, col, lab in [('static', 'red', 'map: static'), ('dynamic', 'blue', 'map: dynamic')]:
        if r[key]:
            P = np.array(r[key]); ax.plot(P[:, 0], P[:, 1], 's', color=col, ms=3, label=lab)
    if r.get('path'):
        P = np.array(r['path']); ax.plot(P[:, 0], P[:, 1], '-', color='orange', lw=2, label='A* path')
    B = body(r['car']); ax.fill(B[:, 0], B[:, 1], color='magenta', alpha=0.7)
    x, y = r['car'][0], r['car'][1]
    ax.set_xlim(x - 3.5, x + 3.5); ax.set_ylim(y - 3.5, y + 3.5); ax.set_aspect('equal')
    ax.set_title('%s  t %.2f s  %.1f m/s' % (r['sc'][:38], r['t'], r.get('v', 0)), fontsize=9)
    ax.legend(loc='lower left', fontsize=7)


if out.endswith('.gif'):
    anim = FuncAnimation(fig, lambda k: draw(F[k]), frames=len(F))
    anim.save(out, writer=PillowWriter(fps=int(40 / step)), dpi=70)
else:
    idx = np.linspace(0, len(F) - 1, 6).astype(int)
    fig2, axs = plt.subplots(2, 3, figsize=(18, 12))
    for A, k in zip(axs.flat, idx):
        ax = A; draw(F[k])
    plt.tight_layout(); fig2.savefig(out, dpi=60)
print(out, len(F), 'frames')
