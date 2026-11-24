#!/usr/bin/env python3
"""Range differences between the original range_libc backends on map f: how far 'pcddt' (the
creating_autonomous_car default, not ported) is from 'rm'. Same f32 queries as pf_rays.bin."""
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".range_libc")]
import numpy as np
import ros_stubs

sys.path.insert(0, os.path.join(ros_stubs.URS, "race_utils/raycaster"))
from raycaster import RaycastEngine

raw = open(os.path.join(HERE, "fixtures/pf_rays.bin"), "rb").read()
n, m, k = struct.unpack("<III", raw[:12])
q = np.frombuffer(raw, "<f4", n * 3, 12).reshape(n, 3).copy()
rm = np.frombuffer(raw, "<f4", n, 12 + 4 * n * 3).copy()
# Keep rays that start in free space, as the filter's particles mostly do.
occ, res, origin = RaycastEngine.load_map_yaml(os.path.join(ros_stubs.URS, "stack_master/maps/f/f.yaml"))
col = ((q[:, 0] - origin[0]) / res).astype(int)
row = ((q[:, 1] - origin[1]) / res).astype(int)
inside = (col >= 0) & (col < occ.shape[1]) & (row >= 0) & (row < occ.shape[0])
free = np.zeros(n, bool)
free[inside] = ~occ[row[inside], col[inside]]
for backend, td in (("pcddt", 112), ("cddt", 112), ("pcddt", 720)):
    e = RaycastEngine(backend, max_range_m=10.0, theta_disc=td).set_map(occ, res, origin)
    out = np.zeros(n, np.float32)
    e._rl.calc_range_many(q, out)
    d = np.abs(out[free] - rm[free])
    print(f"{backend} theta_disc={td}: free-space rays {free.sum()}, |range - rm| mean {d.mean():.4f} m, p95 {np.percentile(d, 95):.4f} m, "
          f"p99 {np.percentile(d, 99):.3f} m, max {d.max():.3f} m")
