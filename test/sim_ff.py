"""Offline check of ff_core on a raceline: kinematic bicycle with steering delay and gain.

    python3 sim_ff.py <raceline.csv> [--g-true 1.0] [--tau-true 0.08] [--scale 0.3] [--laps 3]
Prints lateral error stats per lap, steering saturation, learned g. Writes sim_ff.png next to the csv.
"""
import argparse
import math
import os
import sys
from collections import deque

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from unicorn_control.ff_core import FFController, GainLearner, Raceline  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('csv')
ap.add_argument('--g-true', type=float, default=1.0)
ap.add_argument('--tau-true', type=float, default=0.08, help='pure delay')
ap.add_argument('--lag-true', type=float, default=0.0, help='first-order steering lag [s]')
ap.add_argument('--tau', type=float, default=0.08)
ap.add_argument('--scale', type=float, default=0.3)
ap.add_argument('--v-max', type=float, default=3.0)
ap.add_argument('--g0', type=float, default=1.0)
ap.add_argument('--accel', type=float, default=4.0)
ap.add_argument('--ff-preview', type=float, default=None)
ap.add_argument('--decel', type=float, default=6.0)
ap.add_argument('--wall-inflation', type=float, default=0.10)
ap.add_argument('--steer-max', type=float, default=0.31)
ap.add_argument('--laps', type=int, default=3)
ap.add_argument('--offset', type=float, default=0.15, help='initial lateral offset [m]')
ap.add_argument('--learn', action='store_true')
a = ap.parse_args()

line = Raceline(a.csv)
L, dt = 0.33, 0.02
c = FFController(line, tau=a.tau, g=a.g0, speed_scale=a.scale, v_max=a.v_max, accel=a.accel, decel=a.decel, ff_preview=a.ff_preview,
                 steer_max_left=a.steer_max, steer_max_right=a.steer_max)
gl = GainLearner(tau=a.tau)
x = line.x[0] - math.sin(line.psi[0]) * a.offset
y = line.y[0] + math.cos(line.psi[0]) * a.offset
yaw, v, t = line.psi[0], 0.0, 0.0
pipe = deque([0.0] * max(1, int(round(a.tau_true / dt))))
log, s_prev, lap = [], 0.0, 0
d_lag = 0.0
while lap < a.laps and t < 600:
    out = c.step(x, y, yaw, v, dt)
    if out['s'] < s_prev - line.length / 2:
        lap += 1
    s_prev = out['s']
    pipe.append(out['delta'])
    d_del = pipe.popleft()
    d_lag = d_lag + (d_del - d_lag) * (min(1.0, dt / a.lag_true) if a.lag_true > 0 else 1.0)
    d_act = d_lag
    v += (out['v_cmd'] - v) * min(1.0, dt / 0.3)          # speed lag 0.3 s
    r = a.g_true * v * math.tan(d_act) / L
    x += v * math.cos(yaw) * dt
    y += v * math.sin(yaw) * dt
    yaw += r * dt
    if a.learn:
        gl.push_cmd(t, out['delta'])
        c.g = gl.update(t, v, r, dt, frozen=out['saturated'])
    log.append((t, lap, out['e'], out['e_psi'], out['delta'], out['saturated'], v, c.g, x, y, out['s']))
    t += dt

A = np.array(log)
import csv as _csv
_r = list(_csv.DictReader(open(a.csv)))
_s = np.array([float(r['s_m']) for r in _r]); _dl = np.array([float(r['d_left']) for r in _r]); _dr = np.array([float(r['d_right']) for r in _r])
def clearance(s, e):  # wall clearance of the car body: e>0 = left
    dl = np.interp(s, _s, _dl) + a.wall_inflation; dr = np.interp(s, _s, _dr) + a.wall_inflation
    return np.minimum(dl - e, dr + e) - 0.15
print(f"g_true {a.g_true} tau_true {a.tau_true} | ctrl tau {a.tau} scale {a.scale} learn {a.learn}")
for k in range(a.laps):
    m = A[:, 1] == k
    if m.sum() == 0:
        continue
    e = np.abs(A[m, 2])
    print(f"  lap {k}: {A[m, 0][-1] - A[m, 0][0]:.2f} s, |e| median {np.median(e) * 100:.1f} cm, "
          f"p99 {np.percentile(e, 99) * 100:.1f} cm, max {e.max() * 100:.1f} cm, "
          f"steer sat {A[m, 5].mean() * 100:.0f}%, v max {A[m, 6].max():.2f}, g {A[m, 7][-1]:.3f}, "
          f"min wall clearance {clearance(A[m, 10], A[m, 2]).min() * 100:.1f} cm")
try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(14, 6))
    ax[0].plot(line.x, line.y, 'k-', lw=1, label='raceline')
    ax[0].plot(A[:, 8], A[:, 9], 'r-', lw=1, label='sim')
    ax[0].set_aspect('equal')
    ax[0].legend()
    ax[1].plot(A[:, 0], A[:, 2] * 100, label='e [cm]')
    ax[1].plot(A[:, 0], A[:, 4] * 100, label='delta [crad]')
    ax[1].legend()
    fig.savefig(os.path.join(os.path.dirname(os.path.abspath(a.csv)), 'sim_ff.png'), dpi=90)
except Exception as ex:  # plotting is optional
    print('plot skipped:', ex)
