#!/usr/bin/env python3
"""Make a racestack map folder from one of our map folders (2026-12-04).

    python3 team/tools/raceline/to_racestack_map.py team/maps/map_1127_1959 cars/nuc14/maps

One folder then serves both stacks (ur-racestack docs/MAPS.md layout + ours):
  <map>.yaml, <map>.pgm          our grid/<map>.* (racestack: track, perception, planning, control read <map>.yaml)
  global_waypoints.json          our raceline/global_waypoints.json (same keys and Wpnt fields as racestack's); its iqp
                                 waypoints are rewritten from raceline/raceline.csv first (wpnts_from_csv.py)
  speed_scaling.yaml, ot_sectors.yaml   two default sectors over the raceline points (as unicorn-maketrack writes them),
                                 only written when missing so tuned sectors are kept
  grid/, locest/, raceline/      copied as they are: locest (maps_root = the output folder) and ff_controller read these
Only standard Python (runs in the car image).
"""
import json
import os
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from wpnts_from_csv import sync  # noqa: E402


def main(src, out_root):
    src = os.path.abspath(src.rstrip('/'))
    name = os.path.basename(src)
    dst = os.path.join(out_root, name)
    os.makedirs(dst, exist_ok=True)
    sync(os.path.join(src, 'raceline'))      # raceline.csv is the raceline: global_waypoints.json follows it
    for sub in ('grid', 'locest', 'raceline'):
        if os.path.isdir(os.path.join(src, sub)):
            shutil.copytree(os.path.join(src, sub), os.path.join(dst, sub), dirs_exist_ok=True)
    gy = os.path.join(src, 'grid', name + '.yaml')
    lines = open(gy).read().splitlines()
    img = next(l.split(':', 1)[1].strip() for l in lines if l.startswith('image:'))
    shutil.copy(os.path.join(src, 'grid', img), os.path.join(dst, name + '.pgm'))
    with open(os.path.join(dst, name + '.yaml'), 'w') as f:
        f.write('\n'.join(f'image: {name}.pgm' if l.startswith('image:') else l for l in lines) + '\n')
    gw = os.path.join(src, 'raceline', 'global_waypoints.json')
    shutil.copy(gw, os.path.join(dst, 'global_waypoints.json'))
    n = len(json.load(open(gw))['global_traj_wpnts_iqp']['wpnts'])
    h = n // 2
    sp = os.path.join(dst, 'speed_scaling.yaml')
    if not os.path.exists(sp):
        open(sp, 'w').write(f"""speed_sector_tuner:
  ros__parameters:
    save_params: false
    global_limit: 1.0
    n_sectors: 2
    Sector0: {{start: 0, end: {h - 1}, scaling: 1.0, only_FTG: false, no_FTG: false}}
    Sector1: {{start: {h}, end: {n - 1}, scaling: 1.0, only_FTG: false, no_FTG: false}}
""")
    ot = os.path.join(dst, 'ot_sectors.yaml')
    if not os.path.exists(ot):
        open(ot, 'w').write(f"""ot_sector_tuner:
  ros__parameters:
    save_params: false
    n_sectors: 2
    yeet_factor: 1.25
    spline_len: 30
    ot_sector_begin: 0.5
    Overtaking_sector0: {{start: 0, end: {h - 1}, ot_flag: false}}
    Overtaking_sector1: {{start: {h}, end: {n - 1}, ot_flag: false}}
""")
    print(f'{dst}: {n} raceline points, files {sorted(os.listdir(dst))}')


if __name__ == '__main__':
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])
