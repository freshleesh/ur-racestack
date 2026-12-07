#!/usr/bin/env python3
"""Speed profile for a raceline: friction ellipse + track-width cap + braking/accel limits.

    python3 team/tools/raceline/speed_profile.py <map> [options]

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
     (d_* are to the 2D grid walls, which are dilated ~wall_inflation). Cap v <= margin / err_per_mps,
     but never below v_proven (a speed already driven cleanly there).
  2b. narrow sections (default ON): where the TRACK itself is narrow (d_left + d_right < narrow_width,
     e.g. the duct lanes, 0.4-0.6 m), v <= v_narrow, extended narrow_pad metres before/after.
     rec_1121_2043: out of the hairpin at 4-6 m/s the car drifted 16 cm right then 41 cm left into the
     duct wall (feedback too weak at that speed for a 10-20 cm margin); at 2 m/s it was clean.
     Wide straights are not affected (unlike 2., which looks at the raceline's distance to the wall).
  2c. steering limit (2026-11-30, laptop/ctrl_id): the servo command the tyre model needs for kappa at speed v,
       wheel = atan(L kappa) + D a_y / (1 - (a_y / a_max)^2),  command = wheel / c_side,
     must stay <= steer_margin * steer limit of that side. Replaces the hand cap --tight-kappa / --v-tight.
     (5 runs: feed-forward demand 94 % of the left limit -> servo at the limit 3-9 % of the time in the U-turns,
     97-99 % -> 30 %; so steer_margin 0.94 is what the car drove cleanly.)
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

WS = os.environ.get('UNICORN_TEAM', os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')))   # team/ of ur-racestack (was ~/unicorn_ws)
COLS = ['s_m', 'x_m', 'y_m', 'psi_rad', 'kappa_radpm', 'vx_mps', 'ax_mps2', 'd_left', 'd_right']


def profile(kappa, ds, margin, a_y, a_acc, a_dec, v_max, err_per_mps, v_proven, v_min=0.5, width_cap=False,
            narrow=None, v_narrow=None, tight_kappa=0.0, v_tight=None, v_steer=None):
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
    if v_steer is not None:                              # steering-limit cap (model based)
        m = cap > v_steer
        cap = np.where(m, np.maximum(v_steer, v_min), cap)
        why = np.where(m, 'steer', why)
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


def steer_cap(kappa, L, D, a_max, c_right, lim_left, lim_right, margin, v_hi=20.0):
    """Highest speed at which the needed servo command stays within margin x limit (inf = never binding,
    0 = the geometry alone needs more than the limit)."""
    k = np.asarray(kappa, float)
    lim = np.where(k >= 0, lim_left, lim_right) * margin
    c = np.where(k >= 0, 1.0, c_right)

    def need(v):
        ay = v * v * k
        wheel = np.arctan(L * k) + D * ay / np.maximum(1.0 - (ay / a_max) ** 2, 0.15)
        return np.abs(wheel) / c

    lo = np.zeros_like(k); hi = np.full_like(k, v_hi)
    ok_hi = need(hi) <= lim
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        good = need(mid) <= lim
        lo = np.where(good, mid, lo); hi = np.where(good, hi, mid)
    v = np.where(ok_hi, np.inf, lo)
    return np.where(need(np.zeros_like(k)) > lim, 0.0, v)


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
    ap.add_argument('--wall-inflation', type=float, default=0.10, help='[m] 2D grid wall dilation')
    ap.add_argument('--err-per-mps', type=float, default=0.05, help='[m per m/s] lateral error growth')
    ap.add_argument('--v-proven', type=float, default=2.0,
                    help='[m/s] width cap floor: driven cleanly everywhere (rec_1121_1943, 4+ laps at 2.0)')
    ap.add_argument('--tight-kappa', type=float, default=0.0,
                    help='[1/m] |kappa| >= this = tight corner (steering near its lock), capped at --v-tight (0 = off)')
    ap.add_argument('--v-tight', type=float, default=0.0, help='[m/s] speed cap in tight corners')
    ap.add_argument('--steer-margin', type=float, default=0.0,
                    help='> 0: steering-limit cap at this share of the servo limit (0.94 = driven cleanly; 0 = off)')
    ap.add_argument('--steer-left', type=float, default=0.275, help='[rad] servo command limit, left')
    ap.add_argument('--steer-right', type=float, default=0.31, help='[rad] servo command limit, right')
    ap.add_argument('--understeer-d', type=float, default=0.0065, help='[rad per m/s^2] D = D_f - D_r (ctrl_id)')
    ap.add_argument('--a-max', type=float, default=6.2, help='[m/s^2] tyre limit in the understeer term (ctrl_id)')
    ap.add_argument('--c-right', type=float, default=0.778, help='right-turn wheel angle per command (ctrl_id)')
    ap.add_argument('--wheelbase', type=float, default=0.33)
    ap.add_argument('--out', default='', help='write raceline.csv / yaml / png into this directory instead (dry run)')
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
    vs = None
    if a.steer_margin > 0:
        vs = steer_cap(A['kappa_radpm'], a.wheelbase, a.understeer_d, a.a_max, a.c_right, a.steer_left, a.steer_right,
                       a.steer_margin)
        if (vs == 0).any():
            print(f'  WARNING: {int((vs == 0).sum())} points need more than {a.steer_margin:.2f} x the steering limit '
                  f'even standing still (raceline too tight): held at v_min')
    v, ax, cap, why = profile(A['kappa_radpm'], ds, margin, a.a_y, a.a_acc, a.a_dec, a.v_max,
                              a.err_per_mps, a.v_proven, width_cap=bool(a.width_cap), narrow=narrow,
                              v_narrow=a.v_narrow, tight_kappa=a.tight_kappa, v_tight=a.v_tight, v_steer=vs)
    t_lap = float(np.sum(ds / np.maximum(0.5 * (v + np.roll(v, -1)), 0.1)))
    A['vx_mps'], A['ax_mps2'] = v, ax
    if a.out:
        d = a.out; os.makedirs(d, exist_ok=True); f = os.path.join(d, 'raceline.csv')
    with open(f, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(COLS)
        for i in range(len(v)):
            w.writerow([f'{A[c][i]:.4f}' for c in COLS])
    settings = {k: getattr(a, k) for k in ('a_y', 'a_acc', 'a_dec', 'v_max', 'width_cap', 'narrow_width',
                                            'v_narrow', 'narrow_pad', 'half_width', 'wall_inflation',
                                            'err_per_mps', 'v_proven', 'tight_kappa', 'v_tight', 'steer_margin',
                                            'steer_left', 'steer_right', 'understeer_d', 'a_max', 'c_right')}
    settings['est_lap_time'] = round(t_lap, 2)
    with open(os.path.join(d, 'speed_profile.yaml'), 'w') as fh:
        fh.write('# settings used by tools/raceline/speed_profile.py for raceline.csv vx/ax\n')
        yaml.safe_dump(settings, fh)
    # global_waypoints.json follows raceline.csv (the one raceline; the A* planner reads the json, 2026-12-07)
    src_gw = os.path.join(WS, 'maps', a.map, 'raceline', 'global_waypoints.json')
    if os.path.exists(src_gw):
        import shutil
        from wpnts_from_csv import sync
        if a.out:
            shutil.copy(src_gw, os.path.join(d, 'global_waypoints.json')); gw = os.path.join(d, 'global_waypoints.json')
        else:
            gw = src_gw
        sync(d, gw)
    v_gb = A_gb = np.array([float(r['vx_mps']) for r in rows])
    print(f'{f}: v {v.min():.2f}..{v.max():.2f} m/s, est lap {t_lap:.2f} s '
          f'(gb_optimizer profile: {v_gb.min():.2f}..{v_gb.max():.2f})')
    s = A['s_m']
    if narrow.any():
        edges = np.flatnonzero(np.diff(np.r_[0, narrow.astype(int), 0]))
        segs = [(A['s_m'][a0], A['s_m'][min(b0, len(narrow)) - 1]) for a0, b0 in zip(edges[::2], edges[1::2])]
        print('  narrow sections (s m): ' + ', '.join(f'{x:.1f}-{y:.1f}' for x, y in segs))
    for name in ('width', 'narrow', 'tight', 'steer', 'curvature', 'v_max'):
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
