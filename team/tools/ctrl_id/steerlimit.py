"""Does the tyre model predict where the steering runs out? For every ff run: in the tight corners (|kappa| >= 0.6 on the
raceline), the wheel angle the model needs for the raceline curvature at the speed the car actually had, vs the servo
limits, compared with how often the servo really sat at its limit.
Model (tiremodel.py D_sat, ground speed): wheel = atan(L k) + D a_y / (1 - (a_y/a_max)^2), command = wheel / c_side.
"""
import csv, os, sys
import numpy as np
sys.path.insert(0, os.path.expanduser('~/.config/Claude/scratch-workspaces/df18d750-4ce8-49b3-b148-0bb2c5797ee4/'
                '480dd2d3-03fb-44fc-ab9d-1461bd38f507/scratch-2026-11-06-7370a4/laptop/loc_data/curvemap'))
from ffstats import read  # noqa: E402
from plantdata import load  # noqa: E402

L = 0.33
D, A_MAX, C_RIGHT = 0.0065, 6.2, 0.778
LIM_L, LIM_R = 0.275, 0.31          # servo command limits [rad] (servo 0.01 / 0.595 with offset 0.285, gain -1)
RL = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'maps', 'map_1127_1959', 'raceline', 'raceline.csv')


def raceline():
    rows = list(csv.DictReader(open(RL)))
    return np.array([float(r['s_m']) for r in rows]), np.array([float(r['kappa_radpm']) for r in rows])


def need_cmd(k, v):
    ay = v * v * k
    wheel = np.arctan(L * k) + D * ay / np.maximum(1 - (ay / A_MAX) ** 2, 0.15)
    return np.where(k < 0, wheel / C_RIGHT, wheel)


if __name__ == '__main__':
    S, K = raceline()
    bags = sys.argv[1:] or ['rec_1127_2150', 'rec_1127_2203', 'rec_1127_2207', 'rec_1127_2216', 'rec_1128_1350']
    print('tight corners (|kappa| >= 0.6): speed there, command the model needs (median / p90), limit, '
          'predicted vs actual share of time at the limit')
    for b in bags:
        Dg, _ = read(b); td, s, v = Dg[:, 0], Dg[:, 8], Dg[:, 9]
        P = load(b)
        servo = np.interp(td, P['t'], P['servo'])
        k = np.interp(s, S, K)
        tight = (np.abs(k) >= 0.6) & (v > 1.0)
        for side, sel, lim, at_lim in (('left ', k > 0, LIM_L, servo <= 0.0105), ('right', k < 0, LIM_R, servo >= 0.594)):
            m = tight & sel
            if m.sum() < 20:
                continue
            nc = np.abs(need_cmd(k[m], v[m]))
            print(f'{b} {side}: v {np.median(v[m]):.2f} m/s, need {np.median(nc):.3f}/{np.percentile(nc, 90):.3f} rad '
                  f'(limit {lim}), predicted at limit {np.mean(nc >= lim) * 100:4.0f}%, actual {np.mean(at_lim[m]) * 100:4.0f}%')
