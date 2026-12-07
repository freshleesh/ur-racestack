#!/usr/bin/env python3
"""raceline.csv is THE raceline: write global_waypoints.json's iqp waypoints from it (2026-12-07).

    python3 team/tools/raceline/wpnts_from_csv.py <map folder>/raceline [...]

ff_controller reads raceline/raceline.csv; the A* planner and racestack's nodes read global_waypoints.json
(iqp = the raceline). speed_profile.py used to rewrite only the csv, so the two disagreed on speed (map_1127_1959:
up to 0.89 m/s). Now every iqp waypoint (x, y, s, psi, kappa, vx, ax, d_left, d_right) and est_lap_time come
from the csv; the centerline and shortest-path entries are kept. speed_profile.py and to_racestack_map.py call
sync(), so the json is never edited by hand. Only standard Python (runs in the car image).

The json is also brought to racestack's schema (unicorn-globalplan GlobalWaypointsFile, no optional fields): every
WpntArray header gets a stamp and the marker arrays exist. make_raceline.py's json had neither, so the track module
could not load it ("missing field `stamp`"); map_1127_1959 had been fixed by hand on the car.
"""
import csv
import json
import os
import sys

COLS = ('s_m', 'x_m', 'y_m', 'psi_rad', 'kappa_radpm', 'vx_mps', 'ax_mps2', 'd_left', 'd_right')


def read_csv(path):
    with open(path, newline='') as f:
        return [{k: float(r[k]) for k in COLS} for r in csv.DictReader(f)]


def lap_time(rows):
    t = 0.0
    for i, r in enumerate(rows):
        n = rows[(i + 1) % len(rows)]
        ds = n['s_m'] - r['s_m'] if i + 1 < len(rows) else 0.0
        t += max(ds, 0.0) / max(0.5 * (r['vx_mps'] + n['vx_mps']), 0.1)
    return t


MARKERS = ('centerline_markers', 'global_traj_markers_iqp', 'global_traj_markers_sp', 'trackbounds_markers')
ARRAYS = ('centerline_waypoints', 'global_traj_wpnts_iqp', 'global_traj_wpnts_sp')


def racestack_schema(J):
    for k in ARRAYS:
        h = J.setdefault(k, {'wpnts': []}).setdefault('header', {})
        h.setdefault('frame_id', 'map')
        h.setdefault('stamp', {'sec': 0, 'nanosec': 0})
    for k in MARKERS:
        J.setdefault(k, {'markers': []})
    J.setdefault('map_info_str', {'data': ''})
    return J


def sync(raceline_dir, gw_path=None, quiet=False):
    """global_waypoints.json (default: next to raceline.csv) <- raceline.csv. Returns the number of points."""
    rows = read_csv(os.path.join(raceline_dir, 'raceline.csv'))
    gw_path = gw_path or os.path.join(raceline_dir, 'global_waypoints.json')
    J = json.load(open(gw_path))
    old = J['global_traj_wpnts_iqp']['wpnts']
    J['global_traj_wpnts_iqp']['wpnts'] = [dict(id=i, d_m=0.0, **r) for i, r in enumerate(rows)]
    J['est_lap_time'] = {'data': round(lap_time(rows), 3)}
    racestack_schema(J)
    with open(gw_path, 'w') as f:
        json.dump(J, f, indent=1)
    if not quiet:
        dv = max((abs(a['vx_mps'] - b['vx_mps']) for a, b in zip(old, rows)), default=0.0) if len(old) == len(rows) else None
        print(f'{gw_path}: iqp <- raceline.csv, {len(rows)} points (was {len(old)}'
              + (f', speed changed up to {dv:.2f} m/s)' if dv is not None else ')'))
    return len(rows)


if __name__ == '__main__':
    for d in sys.argv[1:] or sys.exit(__doc__):
        sync(d.rstrip('/'))
