#!/usr/bin/env python3
"""Checks a converted .usds end to end: every beam is placed with the file's own truth (base pose,
linear interpolation of the 100 Hz truth at the beam time) and laser_to_base, and its distance
to the nearest occupied map cell is measured. Expect a median of about 2 cm outside the floor
band (map README: held-out runs 2.1-2.4 cm). Also reports the share of beams in the floor band."""
import argparse, os, sys
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import real1111_common as C  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('usds', nargs='+')
ap.add_argument('--every', type=int, default=10)
a = ap.parse_args()
st, org, res = C.load_map()
iy, ix = np.nonzero(st == 1)
h = st.shape[0]
occ = np.c_[org[0] + (ix + 0.5) * res, org[1] + (h - 1 - iy + 0.5) * res]
tree = cKDTree(occ)
for p in a.usds:
    d = C.read_usds(p)
    sc = d['scans'][:: a.every]
    tr = d['truth']
    l2b = np.array(d['meta']['laser_to_base'])
    nb = sc['r'].shape[1]
    ang = sc['amin'][0] + np.arange(nb) * sc['ainc'][0]
    tinc = float(sc['tinc'][0])
    dists, band_all = [], []
    for s in sc:
        tb = s['t'] - (nb - 1 - np.arange(nb)) * tinc
        ok = np.isfinite(s['r']) & (s['r'] < 30)
        th = np.unwrap(tr[:, 3])
        bx = np.interp(tb, tr[:, 0], tr[:, 1]); by = np.interp(tb, tr[:, 0], tr[:, 2]); bt = np.interp(tb, tr[:, 0], th)
        lp = C.compose(np.c_[bx, by, bt], l2b)
        r = s['r']
        px = lp[:, 0] + r * np.cos(lp[:, 2] + ang)
        py = lp[:, 1] + r * np.sin(lp[:, 2] + ang)
        band = (np.degrees(ang) >= C.FLOOR_BEARING_DEG[0]) & (np.degrees(ang) <= C.FLOOR_BEARING_DEG[1]) & (r < C.FLOOR_RANGE_M)
        dd, _ = tree.query(np.c_[px[ok], py[ok]])
        dists.append(dd); band_all.append(band[ok])
    dd = np.concatenate(dists); bb = np.concatenate(band_all)
    print('%-22s scans %5d  outside band: median %.3f p90 %.3f  all: median %.3f  band share %.3f' % (
        os.path.basename(p), len(sc), np.median(dd[~bb]), np.percentile(dd[~bb], 90), np.median(dd), bb.mean()))
