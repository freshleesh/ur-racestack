#!/usr/bin/env python3
"""Global raceline for a map folder with the old stack's gb_optimizer (offline, no ROS graph).

    python3 ~/unicorn_ws/tools/raceline/make_raceline.py <map> --prepare    # 1. mask to paint
    (paint maps/<map>/raceline/track_mask.png: white = drivable track, black = everything else)
    python3 ~/unicorn_ws/tools/raceline/make_raceline.py <map>              # 2. raceline from the mask
        [--safety-width 0.8] [--reverse] [--plot]

Input : maps/<map>/glim/<map>.pgm/.yaml (GLIM 2D grid, map frame = KISS map frame) and the GLIM
        mapping trajectory maps/<map>/glim/.work/dump/traj_lidar.txt (start pose + driving direction).
Output: maps/<map>/raceline/
          track_mask.png/.yaml   drivable region given to gb_optimizer. --prepare writes it (flood fill
                                 from the driven path inside the dilated walls, or just the walls if that
                                 leaks); edit it by hand, it is used as-is afterwards. Same size and
                                 origin as the GLIM grid. track_mask_base.png = untouched copy.
          global_waypoints.json  same layout as the old stack (centerline, iqp = min curvature,
                                 sp = shortest path, track bounds)
          raceline.csv           min-curvature line for the controller:
                                 s_m,x_m,y_m,psi_rad,kappa_radpm,vx_mps,ax_mps2,d_left,d_right
          raceline.png           preview (gb_optimizer speed)
          raceline_gb.csv        gb_optimizer profile; raceline.csv vx/ax then come from speed_profile.py

Vehicle limits (ggv: a_x 5.0, a_y 4.5 m/s^2; v_max 15) are in tools/raceline/config/ (copied from
unicorn_ws_backup stack_master/config/CAR, 2026-11-21). The controller scales speed on top.
gb_optimizer itself is vendored unchanged in tools/raceline/gb_optimizer.
"""
import argparse
import csv
import json
import math
import os
import sys
import types
from collections import deque

import matplotlib
matplotlib.use('Agg')          # gb_optimizer calls plt.show() unconditionally in places
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from PIL import Image  # noqa: E402
from scipy.ndimage import binary_dilation  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.environ.get('UNICORN_WS', os.path.expanduser('~/unicorn_ws'))


# ---------------------------------------------------------------- f110_msgs stand-ins
class _Bag:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class Wpnt(_Bag):
    def __init__(self):
        super().__init__(id=0, s_m=0.0, d_m=0.0, x_m=0.0, y_m=0.0, d_right=0.0, d_left=0.0,
                         psi_rad=0.0, kappa_radpm=0.0, vx_mps=0.0, ax_mps2=0.0)


class WpntArray(_Bag):
    def __init__(self):
        super().__init__(header=_Bag(frame_id='map'), wpnts=[])


def _import_gb():
    m = types.ModuleType('f110_msgs')
    m.msg = types.ModuleType('f110_msgs.msg')
    m.msg.Wpnt, m.msg.WpntArray = Wpnt, WpntArray
    sys.modules['f110_msgs'], sys.modules['f110_msgs.msg'] = m, m.msg
    sys.path.insert(0, HERE)                 # vel_planner
    sys.path.insert(0, os.path.join(HERE, 'gb_optimizer'))
    import gb_optimizer._tph_compat  # noqa: F401  (scipy/numpy shims for tph)
    from gb_optimizer import global_planner_node as gpn
    return gpn


# ---------------------------------------------------------------- track mask
def track_mask(occ, seeds_rc, dilate_cells):
    """Free = flood fill from the driven path, walls dilated to close small gaps."""
    wall = binary_dilation(occ, iterations=dilate_cells) if dilate_cells > 0 else occ.copy()
    H, W = wall.shape
    free = np.zeros_like(wall)
    q = deque()
    for r, c in seeds_rc:
        if 0 <= r < H and 0 <= c < W and not wall[r, c] and not free[r, c]:
            free[r, c] = True
            q.append((r, c))
    while q:
        r, c = q.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = r + dr, c + dc
            if 0 <= rr < H and 0 <= cc < W and not wall[rr, cc] and not free[rr, cc]:
                free[rr, cc] = True
                q.append((rr, cc))
    leaked = free[0, :].any() or free[-1, :].any() or free[:, 0].any() or free[:, -1].any()
    return free, leaked


def raw_walls(pcd, shape, res, org, band_min, band_max, min_pts):
    """Wall cells from the GLIM .pcd (binary x y z intensity float32): points band_min..band_max above
    the floor (floor = densest z level), >= min_pts per cell. Row 0 = y origin."""
    raw = open(pcd, 'rb').read()
    tag = b'DATA binary\n'
    i0 = raw.index(tag) + len(tag)
    hdr = raw[:i0].decode('ascii', 'replace')
    if 'FIELDS x y z intensity' not in hdr:
        sys.exit(f'{pcd}: expected FIELDS x y z intensity')
    n = int([ln.split()[1] for ln in hdr.splitlines() if ln.startswith('POINTS')][0])
    xyz = np.frombuffer(raw[i0:i0 + n * 16], dtype='<f4').reshape(-1, 4)[:, :3]
    h, edges = np.histogram(xyz[:, 2], bins=np.arange(xyz[:, 2].min(), xyz[:, 2].max() + 0.02, 0.02))
    floor = float(edges[np.argmax(h)] + 0.01)
    b = xyz[(xyz[:, 2] > floor + band_min) & (xyz[:, 2] < floor + band_max)]
    c = ((b[:, 0] - org[0]) / res).astype(int)
    r = ((b[:, 1] - org[1]) / res).astype(int)
    ok = (r >= 0) & (r < shape[0]) & (c >= 0) & (c < shape[1])
    cnt = np.zeros(shape, np.int32)
    np.add.at(cnt, (r[ok], c[ok]), 1)
    print(f'  pcd floor z {floor:.3f}, {len(b)} wall-band points')
    return cnt >= min_pts


def wpnts_rows(arr):
    return [{k: float(getattr(w, k)) if k != 'id' else int(w.id) for k in vars(Wpnt())} for w in arr.wpnts]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map')
    # GLIM grid walls are already dilated ~0.1 m per side (glim_map_pipeline barrier), so this is on top
    # of that margin. Old stack used 0.8; our duct lanes are only ~0.3-0.45 m wide in the grid.
    ap.add_argument('--safety-width', type=float, default=0.30, help='[m] car width + margin (car 0.30)')
    ap.add_argument('--safety-width-sp', type=float, default=0.30)
    ap.add_argument('--opening', type=int, default=0,
                    help='gb_optimizer morphological opening kernel [cells] (its default 9 = 0.45 m deletes '
                         'narrow lanes; 0 = off, fine for a hand-painted mask)')
    ap.add_argument('--dilate', type=float, default=0.10, help='[m] wall dilation before the flood fill')
    ap.add_argument('--reverse', action='store_true', help='raceline against the mapping direction')
    ap.add_argument('--plot', action='store_true', help='save gb_optimizer debug plots (no window)')
    ap.add_argument('--prepare', action='store_true', help='only write the mask to paint, then stop')
    ap.add_argument('--base', choices=['raw', 'grid'], default='raw',
                    help='--prepare base: raw = wall points of the GLIM .pcd, undilated (true widths); '
                         'grid = GLIM 2D grid (walls dilated ~0.1 m) + flood fill')
    ap.add_argument('--band-min', type=float, default=0.05, help='[m] wall band above the floor (raw)')
    ap.add_argument('--band-max', type=float, default=0.30)
    ap.add_argument('--raw-min-pts', type=int, default=2, help='pcd points per cell to call it a wall (raw)')
    ap.add_argument('--curvlim', type=float, default=1.1,
                    help='[1/m] max raceline curvature (car: g 1.21 * tan(0.31) / 0.33 = 1.17, rec_1121_1943); '
                         'gb_optimizer config had 1.5')
    a = ap.parse_args()

    mdir = os.path.join(WS, 'maps', a.map)
    gdir = os.path.join(mdir, 'glim')
    meta = yaml.safe_load(open(os.path.join(gdir, a.map + '.yaml')))
    res, org = float(meta['resolution']), meta['origin']
    img = np.array(Image.open(os.path.join(gdir, meta['image'])).convert('L'))
    occ_img = (img < 128) if not meta.get('negate', 0) else (img >= 128)
    occ = np.flipud(occ_img)                          # row 0 = y origin (gb_optimizer convention)

    traj = np.loadtxt(os.path.join(gdir, '.work', 'dump', 'traj_lidar.txt'))
    xy = traj[:, 1:3]
    rc = np.c_[((xy[:, 1] - org[1]) / res).astype(int), ((xy[:, 0] - org[0]) / res).astype(int)]
    # start pose = first point at least 0.3 m into the run (heading from motion)
    k = int(np.argmax(np.hypot(*(xy - xy[0]).T) > 0.3))
    start = [float(xy[0, 0]), float(xy[0, 1]), math.atan2(xy[k, 1] - xy[0, 1], xy[k, 0] - xy[0, 0])]

    out = os.path.join(mdir, 'raceline')
    os.makedirs(out, exist_ok=True)
    mask_name = 'track_mask'
    mask_png = os.path.join(out, mask_name + '.png')
    if a.prepare:
        if os.path.exists(mask_png):
            sys.exit(f'{mask_png} exists (maybe already painted) - move it away first to re-prepare')
        if a.base == 'raw':
            # walls straight from the GLIM 3D map (wall band, no dilation / closing): true lane widths,
            # gaps are closed by hand when painting. Same size / origin as the GLIM grid.
            walls = raw_walls(os.path.join(gdir, a.map + '.pcd'), occ.shape, res, org, a.band_min, a.band_max,
                              a.raw_min_pts)
            im = Image.fromarray(np.flipud(~walls).astype(np.uint8) * 255)
            im.save(mask_png)
            im.save(os.path.join(out, mask_name + '_base.png'))
            with open(os.path.join(out, mask_name + '.yaml'), 'w') as f:
                yaml.safe_dump({'image': mask_name + '.png', 'resolution': res, 'origin': [org[0], org[1], 0.0],
                                'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}, f)
            print(f'raw walls (band {a.band_min}-{a.band_max} m above the floor, >= {a.raw_min_pts} pts/cell, '
                  f'no dilation): paint {mask_png} ({im.size[0]}x{im.size[1]} px, {res} m/px)')
            return
        dil = max(0, int(round(a.dilate / res)))
        free, leaked = track_mask(occ, rc, dil)
        while leaked and dil < int(0.3 / res):
            dil += 1
            free, leaked = track_mask(occ, rc, dil)
        if leaked:
            print('flood fill leaks out of the track: writing walls only (track white, paint the outside black)')
            free = ~occ
        else:
            print(f'flood fill: {free.sum() * res * res:.1f} m^2 track, walls dilated {dil * res:.2f} m')
        im = Image.fromarray(np.flipud(free).astype(np.uint8) * 255)
        im.save(mask_png)
        im.save(os.path.join(out, mask_name + '_base.png'))
        with open(os.path.join(out, mask_name + '.yaml'), 'w') as f:
            yaml.safe_dump({'image': mask_name + '.png', 'resolution': res, 'origin': [org[0], org[1], 0.0],
                            'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}, f)
        print(f'paint {mask_png} ({im.size[0]}x{im.size[1]} px, {res} m/px): white = track, black = rest')
        return
    if not os.path.exists(mask_png):
        sys.exit(f'no {mask_png}: run with --prepare first and paint it')
    m = np.array(Image.open(mask_png).convert('L'))
    if m.shape != occ.shape:
        sys.exit(f'mask size {m.shape[::-1]} != GLIM grid {occ.shape[::-1]} (do not crop/resize it)')
    free = np.flipud(m >= 128)
    print(f'track mask: {free.sum() * res * res:.1f} m^2 track, '
          f'start ({start[0]:.2f}, {start[1]:.2f}, {math.degrees(start[2]):.0f} deg)')

    # ---------------------------------------------------------------- run gb_optimizer
    gpn = _import_gb()
    saved = {}

    def _write(map_name, map_info_str, est_lap_time, centerline_markers, centerline_waypoints,
               global_traj_markers_iqp, global_traj_wpnts_iqp, global_traj_markers_sp, global_traj_wpnts_sp,
               trackbounds_markers, map_editor_bool=False):
        saved.update(info=map_info_str, est_lap_time=float(est_lap_time), center=centerline_waypoints,
                     iqp=global_traj_wpnts_iqp, sp=global_traj_wpnts_sp, bounds=trackbounds_markers)
    gpn.write_global_waypoints = _write

    class _Cv2:  # gb_optimizer hardcodes a 9x9 opening on the map image; make its size an option
        def __getattr__(self, n):
            return getattr(gpn_cv2, n)

        def morphologyEx(self, img, op, kernel, *args, **kw):
            if op == gpn_cv2.MORPH_OPEN and kernel.shape == (9, 9):
                if a.opening <= 0:
                    return img.copy()
                kernel = np.ones((a.opening, a.opening), np.uint8)
            return gpn_cv2.morphologyEx(img, op, kernel, *args, **kw)
    gpn_cv2 = gpn.cv2
    gpn.cv2 = _Cv2()

    class _Log:
        def info(self, s): print(s)
        warn = warning = error = info

    class _Pub:
        def publish(self, _): pass

    gp = object.__new__(gpn.GlobalPlanner)            # no rclpy Node init: only the computing methods
    log = _Log()
    gp.get_logger = lambda: log
    for n in ('wpnt_global_iqp_pub', 'wpnt_center_pub', 'vis_wpnt_cent_pub', 'vis_wpnt_global_iqp_pub',
              'vis_track_bnds', 'wpnt_global_sp_pub', 'vis_wpnt_global_sp_pub', 'map_info_pub',
              'map_ready_pub', 'est_lap_time_pub'):
        setattr(gp, n, _Pub())
    # vehicle config with our curvature limit (veh_params curvlim -> opt_min_curv kappa_bound)
    import re
    import shutil
    cfg = os.path.join(out, '_gb_config')
    if os.path.isdir(cfg):
        shutil.rmtree(cfg)
    shutil.copytree(os.path.join(HERE, 'config'), cfg)
    ini = os.path.join(cfg, 'racecar_f110.ini')
    txt, nsub = re.subn(r'"curvlim":\s*[0-9.]+', f'"curvlim": {a.curvlim}', open(ini).read())
    if nsub != 1:
        sys.exit('curvlim not found in racecar_f110.ini')
    open(ini, 'w').write(txt)
    gp.input_path = cfg
    gp.test_on_car, gp.map_editor, gp.map_editor_mapping = False, False, False
    gp.create_map, gp.show_plots, gp.watershed = False, a.plot, True
    gp.safety_width, gp.safety_width_sp = a.safety_width, a.safety_width_sp
    gp.map_name, gp.map_dir, gp.reverse_mapping = mask_name, out, a.reverse
    gp.map_resolution = res
    gp.map_origin = gpn.Pose()
    gp.map_origin.position.x, gp.map_origin.position.y = float(org[0]), float(org[1])
    gp.initial_position = start
    gp.current_position = start
    gp.map_info_str = ''
    gp.est_lap_time = 0.0
    gp.cent_driven, gp.cent_length_done, gp.lap_count, gp.just_once = None, False, 0, True
    cent_len = float(np.sum(np.hypot(*np.diff(xy, axis=0).T)))
    cwd = os.getcwd()
    os.chdir(out)                                    # anything gb_optimizer drops lands here
    try:
        ok = gp.compute_global_trajectory(cent_length=cent_len, save_map=False, save_pf_copy=False)
    finally:
        os.chdir(cwd)
    if not ok or 'iqp' not in saved:
        sys.exit('gb_optimizer failed (see messages above)')

    # ---------------------------------------------------------------- outputs
    js = {'map_info_str': {'data': saved['info']}, 'est_lap_time': {'data': saved['est_lap_time']}}
    for key, name in (('center', 'centerline_waypoints'), ('iqp', 'global_traj_wpnts_iqp'),
                      ('sp', 'global_traj_wpnts_sp')):
        js[name] = {'header': {'frame_id': 'map'}, 'wpnts': wpnts_rows(saved[key])}
    js['start_pose'] = start
    with open(os.path.join(out, 'global_waypoints.json'), 'w') as f:
        json.dump(js, f, indent=1)
    rows = js['global_traj_wpnts_iqp']['wpnts']
    with open(os.path.join(out, 'raceline.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['s_m', 'x_m', 'y_m', 'psi_rad', 'kappa_radpm', 'vx_mps', 'ax_mps2', 'd_left', 'd_right'])
        for r in rows:
            w.writerow([f"{r[k]:.4f}" for k in ('s_m', 'x_m', 'y_m', 'psi_rad', 'kappa_radpm', 'vx_mps',
                                                 'ax_mps2', 'd_left', 'd_right')])

    # gb_optimizer's own profile -> raceline_gb.csv; the controller profile (width cap + braking) is
    # made by speed_profile.py with the settings last used for this map (speed_profile.yaml).
    import shutil
    import subprocess
    shutil.copy(os.path.join(out, 'raceline.csv'), os.path.join(out, 'raceline_gb.csv'))
    sp_args = []
    spy = os.path.join(out, 'speed_profile.yaml')
    if os.path.exists(spy):
        for k, v in yaml.safe_load(open(spy)).items():
            if k != 'est_lap_time':
                sp_args += ['--' + k.replace('_', '-'), str(v)]
    subprocess.run([sys.executable, os.path.join(HERE, 'speed_profile.py'), a.map] + sp_args, check=True)

    R = np.array([[r['x_m'], r['y_m'], r['vx_mps']] for r in rows])
    C = np.array([[r['x_m'], r['y_m']] for r in js['centerline_waypoints']['wpnts']])
    ext = [org[0], org[0] + free.shape[1] * res, org[1], org[1] + free.shape[0] * res]
    fig, ax = plt.subplots(figsize=(9, 9))
    ax.imshow(np.where(free, 1.0, np.where(occ, 0.0, 0.6)), cmap='gray', origin='lower', extent=ext)
    ax.plot(C[:, 0], C[:, 1], '--', color='0.4', lw=1, label='centerline')
    sc = ax.scatter(R[:, 0], R[:, 1], c=R[:, 2], s=6, cmap='turbo', label='raceline (min curvature)')
    ax.plot(start[0], start[1], 'r^', ms=10, label='start')
    plt.colorbar(sc, ax=ax, shrink=0.7, label='v [m/s]')
    ax.set_aspect('equal')
    ax.legend(loc='upper right')
    ax.set_title(f"{a.map}: {saved['info']}", fontsize=8)
    fig.savefig(os.path.join(out, 'raceline.png'), dpi=110, bbox_inches='tight')
    print(f"\n{out}/raceline.csv: {len(rows)} points, length {rows[-1]['s_m']:.1f} m, "
          f"v {R[:, 2].min():.2f}..{R[:, 2].max():.2f} m/s, est lap {saved['est_lap_time']:.2f} s")


if __name__ == '__main__':
    main()
