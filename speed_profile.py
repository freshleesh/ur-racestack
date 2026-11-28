#!/usr/bin/env python3
"""Speed profile for a raceline: friction ellipse + track-width cap + braking/accel limits.

    python3 ~/unicorn_ws/tools/raceline/speed_profile.py <map> [options]

Rewrites vx_mps / ax_mps2 in maps/<map>/raceline/raceline.csv (gb_optimizer's own profile is kept in
raceline_gb.csv on the first run) and writes speed_profile.png + speed_profile.yaml (the settings).

Limits, per raceline point:
  1. curvature:  v <= sqrt(a_y / |kappa|)
  2. track width, OFF by default (--width-cap 1). The min-curvature line runs 5-20 cm from the walls almost
     everywhere, so this cap held most straights at v_proven (2026-11-21: "no speed on the straights").
     (2026-11-21, crash at the narrow duct lane at ~5.7 m/s): the lateral tracking error grows
     with speed, e(v) ~= err_per_mps * v (rec_1121_1943 at 2 m/s: p95 9 cm; sim with the measured
     steering response: p99 ~ 0.05 m per m/s up to 6 m/s). Clearance to the wall
       margin(s) = min(d_left, d_right) + wall_inflation - half_width
     (d_* are to the GLIM grid walls, which are dilated ~wall_inflation). Cap v <= margin / err_per_mps,
     but never below v_proven (a speed already driven cleanly there).
  2b. narrow sections (default ON): where the TRACK itself is narrow (d_left + d_right < narrow_width,
     e.g. the duct lanes, 0.4-0.6 m), v <= v_narrow, extended narrow_pad metres before/after.
     rec_1121_2043: out of the hairpin at 4-6 m/s the car drifted 16 cm right then 41 cm left into the
     duct wall (feedback too weak at that speed for a 10-20 cm margin); at 2 m/s it was clean.
     Wide straights are not affected (unlike 2., which looks at the raceline's distance to the wall).
  3. v_max
  4. backward pass with braking a_dec, forward pass with a_acc, both inside the friction ellipse
     (a_x available = a_x_max * sqrt(1 - (v^2 kappa / a_y)^2)). Closed loop: passes repeated.
The ff controller follows vx with its own accel/decel ramps, which must be >= a_acc / a_dec here.
"""
import argparse
import csv
import math
import os
import shutil

import numpy as np
import yaml

WS = os.environ.get('UNICORN_WS', os.path.expanduser('~/unicorn_ws'))
COLS = ['s_m', 'x_m', 'y_m', 'psi_rad', 'kappa_radpm', 'vx_mps', 'ax_mps2', 'd_left', 'd_right']


def profile(kappa, ds, margin, a_y, a_acc, a_dec, v_max, err_per_mps, v_proven, v_min=0.5, width_cap=False,
            narrow=None, v_narrow=None, tight_kappa=0.0, v_tight=None):
    """Closed-loop speed profile. Returns v, ax, and the binding limit per point."""
    n = len(kappa)
    k = np.maximum(np.abs(kappa), 1e-6)
    v_lat = np.sqrt(a_y / k)
    v_w = np.where(margin > 0, margin / err_per_mps, 0.0)
    v_w = np.maximum(v_w, v_proven)
    if not width_cap:
        v_w = np.full(n, np.inf)
    cap = np.minimum(np.minimum(v_lat, v_w), v_max)
    cap = np.maximum(cap, v_min)
    why = np.where(cap == v_max, 'v_max', np.where(v_w <= v_lat, 'width', 'curvature'))
    if narrow is not None and v_narrow:
        m = narrow & (cap > v_narrow)
        cap = np.where(m, v_narrow, cap)
        why = np.where(m, 'narrow', why)
    if tight_kappa > 0 and v_tight:                      # steering-lock limited corners: fixed speed cap
        m = (np.abs(kappa) >= tight_kappa) & (cap > v_tight)
        cap = np.where(m, v_tight, cap)
        why = np.where(m, 'tight', why)
    v = cap.copy()

    def ax_avail(vv, kk, a):
        r = (vv * vv * abs(kk) / a_y)
        return a * math.sqrt(max(0.0, 1.0 - r * r))

    for _ in range(3):                                   # closed loop: wrap around a few times
        for j in range(2 * n, -1, -1):                   # backward: braking
            i, i1 = j % n, (j + 1) % n
            vb = math.sqrt(v[i1] ** 2 + 2 * ax_avail(v[i1], kappa[i1], a_dec) * ds[i])
            if vb < v[i]:
                v[i] = vb
        for j in range(0, 2 * n + 1):                    # forward: acceleration
            i, i0 = j % n, (j - 1) % n
            vf = math.sqrt(v[i0] ** 2 + 2 * ax_avail(v[i0], kappa[i0], a_acc) * ds[i0])
            if vf < v[i]:
                v[i] = vf
    ax = (np.roll(v, -1) ** 2 - v ** 2) / (2 * ds)
    return v, ax, cap, why


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map')
    # rec_1121_2002: achieved |a_y| plateaus at 4.47 m/s^2 however much is asked (tire limit), and the
    # steering gain drops 1.15 -> 0.78 above 4.5. 4.0 = ~0.9 of the plateau.
    ap.add_argument('--a-y', type=float, default=4.0, help='[m/s^2] lateral limit (measured plateau 4.47)')
    ap.add_argument('--a-acc', type=float, default=3.0, help='[m/s^2] acceleration (ff accel ramp must be >=)')
    ap.add_argument('--a-dec', type=float, default=3.0, help='[m/s^2] braking (ff decel ramp must be >=)')
    ap.add_argument('--v-max', type=float, default=8.0)
    ap.add_argument('--width-cap', type=int, default=0, help='1 = cap speed by track width (see above)')
    ap.add_argument('--narrow-width', type=float, default=0.7, help='[m] track narrower than this = narrow (0 = off)')
    ap.add_argument('--v-narrow', type=float, default=2.5, help='[m/s] speed cap in narrow sections')
    ap.add_argument('--narrow-pad', type=float, default=0.5, help='[m] extend narrow sections before/after')
    ap.add_argument('--half-width', type=float, default=0.15, help='[m] half car width')
    ap.add_argument('--wall-inflation', type=float, default=0.10, help='[m] GLIM grid wall dilation')
    ap.add_argument('--err-per-mps', type=float, default=0.05, help='[m per m/s] lateral error growth')
    ap.add_argument('--v-proven', type=float, default=2.0,
                    help='[m/s] width cap floor: driven cleanly everywhere (rec_1121_1943, 4+ laps at 2.0)')
    ap.add_argument('--tight-kappa', type=float, default=0.0,
                    help='[1/m] |kappa| >= this = tight corner (steering near its lock), capped at --v-tight (0 = off)')
    ap.add_argument('--v-tight', type=float, default=0.0, help='[m/s] speed cap in tight corners')
    a = ap.parse_args()

    d = os.path.join(WS, 'maps', a.map, 'raceline')
    f = os.path.join(d, 'raceline.csv')
    gb = os.path.join(d, 'raceline_gb.csv')
    if not os.path.exists(gb):
        shutil.copy(f, gb)                              # keep gb_optimizer's original profile once
    rows = list(csv.DictReader(open(gb)))
    A = {c: np.array([float(r[c]) for r in rows]) for c in COLS}
    xy = np.c_[A['x_m'], A['y_m']]
    ds = np.maximum(np.hypot(*(np.roll(xy, -1, axis=0) - xy).T), 1e-3)   # last point may repeat the first
    margin = np.minimum(A['d_left'], A['d_right']) + a.wall_inflation - a.half_width
    width = A['d_left'] + A['d_right']
    narrow = width < a.narrow_width if a.narrow_width > 0 else np.zeros(len(width), bool)
    if narrow.any() and a.narrow_pad > 0:                     # pad along s (closed loop)
        s_ = A['s_m']; L_ = s_[-1] + ds[-1]
        idx = np.nonzero(narrow)[0]
        dd = np.abs(s_[:, None] - s_[idx][None, :])
        narrow = np.min(np.minimum(dd, L_ - dd), axis=1) <= a.narrow_pad
    v, ax, cap, why = profile(A['kappa_radpm'], ds, margin, a.a_y, a.a_acc, a.a_dec, a.v_max,
                              a.err_per_mps, a.v_proven, width_cap=bool(a.width_cap), narrow=narrow,
                              v_narrow=a.v_narrow, tight_kappa=a.tight_kappa, v_tight=a.v_tight)
    t_lap = float(np.sum(ds / np.maximum(0.5 * (v + np.roll(v, -1)), 0.1)))
    A['vx_mps'], A['ax_mps2'] = v, ax
    with open(f, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(COLS)
        for i in range(len(v)):
            w.writerow([f'{A[c][i]:.4f}' for c in COLS])
    settings = {k: getattr(a, k) for k in ('a_y', 'a_acc', 'a_dec', 'v_max', 'width_cap', 'narrow_width',
                                            'v_narrow', 'narrow_pad', 'half_width', 'wall_inflation',
                                            'err_per_mps', 'v_proven', 'tight_kappa', 'v_tight')}
    settings['est_lap_time'] = round(t_lap, 2)
    with open(os.path.join(d, 'speed_profile.yaml'), 'w') as fh:
        fh.write('# settings used by tools/raceline/speed_profile.py for raceline.csv vx/ax\n')
        yaml.safe_dump(settings, fh)
    v_gb = A_gb = np.array([float(r['vx_mps']) for r in rows])
    print(f'{f}: v {v.min():.2f}..{v.max():.2f} m/s, est lap {t_lap:.2f} s '
          f'(gb_optimizer profile: {v_gb.min():.2f}..{v_gb.max():.2f})')
    s = A['s_m']
    if narrow.any():
        edges = np.flatnonzero(np.diff(np.r_[0, narrow.astype(int), 0]))
        segs = [(A['s_m'][a0], A['s_m'][min(b0, len(narrow)) - 1]) for a0, b0 in zip(edges[::2], edges[1::2])]
        print('  narrow sections (s m): ' + ', '.join(f'{x:.1f}-{y:.1f}' for x, y in segs))
    for name in ('width', 'narrow', 'curvature', 'v_max'):
        m = why == name
        print(f'  limit {name:9s}: {m.mean() * 100:4.0f}% of points')
    lo = margin < a.v_proven * a.err_per_mps
    print(f'  margin < {a.v_proven * a.err_per_mps:.2f} m (held at v_proven {a.v_proven}): '
          f'{lo.mean() * 100:.0f}% of points, min margin {margin.min():.3f} m at s {s[np.argmin(margin)]:.1f}')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax1 = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
        ax1[0].plot(s, A_gb, '--', color='0.5', label='gb_optimizer (ggv only)')
        ax1[0].plot(s, np.minimum(cap, 9), ':', color='tab:red', label='caps (curvature / width / v_max)')
        ax1[0].plot(s, v, 'k-', label='profile')
        ax1[0].set_ylabel('v [m/s]')
        ax1[0].legend()
        ax1[1].plot(s, margin * 100, label='margin to wall [cm]')
        ax1[1].plot(s, np.abs(A['kappa_radpm']) * 100, label='|kappa| x100')
        ax1[1].axhline(a.v_proven * a.err_per_mps * 100, color='tab:red', lw=0.8)
        ax1[1].set_xlabel('s [m]')
        ax1[1].legend()
        fig.savefig(os.path.join(d, 'speed_profile.png'), dpi=90, bbox_inches='tight')
    except Exception as ex:
        print('plot skipped:', ex)


if __name__ == '__main__':
    main()
