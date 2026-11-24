#!/usr/bin/env python3
"""Geometric check of the Cartographer map alignment: the occupied cells of the Cartographer-rendered grid
(cartographer_pbstream_to_ros_map, as finish_map.py makes the car's map image), moved into the GT/PNG frame
with the alignment from carto_map.py, against the occupied cells of the phase-1 PNG map: distance from
each Cartographer occupied cell to the nearest PNG occupied cell, and the best residual rigid correction
(ICP on cells within 0.3 m) that would remain.

    check_alignment.py --map NAME   -> data/real_1111/phase2_stack/carto/maps/NAME.grid_check.json
"""
import argparse
import json
import os
import sys

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'real1111'))
import real1111_common as C  # noqa: E402

MAPS = os.path.join(C.DATA, 'phase2_stack', 'carto', 'maps')


def occupied_points(yaml_path, image_path):
    import yaml
    y = yaml.safe_load(open(yaml_path))
    img = np.array(Image.open(image_path).convert('L')).astype(float)
    occ = 1.0 - img / 255.0
    rows, cols = np.nonzero(occ > float(y['occupied_thresh']))
    h = img.shape[0]
    res = float(y['resolution'])
    x = y['origin'][0] + (cols + 0.5) * res
    yy = y['origin'][1] + (h - 1 - rows + 0.5) * res
    return np.c_[x, yy]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    a = ap.parse_args()
    T = np.array(json.load(open(os.path.join(MAPS, a.map + '.align.json')))['glim_from_carto'])
    pc = occupied_points(os.path.join(MAPS, a.map + '_grid.yaml'), os.path.join(MAPS, a.map + '_grid.pgm'))
    c, s = np.cos(T[2]), np.sin(T[2])
    pg = np.c_[T[0] + c * pc[:, 0] - s * pc[:, 1], T[1] + s * pc[:, 0] + c * pc[:, 1]]
    st, org, res = C.load_map()
    dist = distance_transform_edt(st != 1) * res
    h, w = st.shape
    ix = np.floor((pg[:, 0] - org[0]) / res).astype(int)
    iy = h - 1 - np.floor((pg[:, 1] - org[1]) / res).astype(int)
    inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    d = np.full(len(pg), np.inf)
    d[inside] = dist[iy[inside], ix[inside]]
    rows, cols = np.nonzero(st == 1)
    png = np.c_[org[0] + (cols + 0.5) * res, org[1] + (h - 1 - rows + 0.5) * res]
    tree = cKDTree(png)
    # residual rigid correction: point-to-point ICP on the close cells
    q = pg[d < 0.3].copy()
    q0 = q.copy()
    tot = np.array([0.0, 0.0, 0.0])
    for _ in range(30):
        dd, j = tree.query(q)
        sel = dd < 0.3
        src, dst = q[sel], png[j[sel]]
        ms, md = src.mean(0), dst.mean(0)
        A, B = src - ms, dst - md
        th = np.arctan2((A[:, 0] * B[:, 1] - A[:, 1] * B[:, 0]).sum(), (A * B).sum())
        cc, ss = np.cos(th), np.sin(th)
        t = md - np.array([cc * ms[0] - ss * ms[1], ss * ms[0] + cc * ms[1]])
        q = np.c_[t[0] + cc * q[:, 0] - ss * q[:, 1], t[1] + ss * q[:, 0] + cc * q[:, 1]]
        tot = C.compose(np.array([t[0], t[1], th]), tot)
    dd, _ = tree.query(q)
    out = dict(map=a.map, carto_occupied_cells=int(len(pc)), png_occupied_cells=int(len(png)),
               inside_png=int(inside.sum()),
               dist_to_png_occupied_m=dict(median=float(np.median(d[inside])), p75=float(np.percentile(d[inside], 75)),
                                           share_within_0_10=float(np.mean(d[inside] <= 0.10)),
                                           share_within_0_25=float(np.mean(d[inside] <= 0.25))),
               residual_icp_correction=dict(shift_at_centroid_m=(q.mean(0) - q0.mean(0)).tolist(),
                                            dyaw_deg=float(np.degrees(tot[2])),
                                            median_before_m=float(np.median(d[d < 0.3])),
                                            median_after_m=float(np.median(dd[dd < 0.3]))))
    with open(os.path.join(MAPS, a.map + '.grid_check.json'), 'w') as f:
        json.dump(out, f, indent=1)
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
