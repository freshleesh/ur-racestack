#!/usr/bin/env python3
"""Times the original range_libc RM repeat-angles kernel on a pf_rays fixture (see ray_bench.rs)."""
import os
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".range_libc")]
import numpy as np
import range_libc
import ros_stubs

raw = open(sys.argv[1], "rb").read()
repeats = int(sys.argv[2]) if len(sys.argv) > 2 else 20
n, m, k = struct.unpack("<III", raw[:12])
off = 12 + 4 * (n * 3 + n)
aq = np.frombuffer(raw, "<f4", m * 3, off).reshape(m, 3).copy()
ang = np.frombuffer(raw, "<f4", k, off + 4 * m * 3).copy()
sys.path.insert(0, os.path.join(ros_stubs.URS, "race_utils/raycaster"))
from raycaster import RaycastEngine
occ, res, origin = RaycastEngine.load_map_yaml(os.path.join(ros_stubs.URS, "stack_master/maps/f/f.yaml"))
e = RaycastEngine("rm", max_range_m=10.0).set_map(occ, res, origin)
out = np.zeros(m * k, np.float32)
best = 1e9
for _ in range(repeats):
    t0 = time.perf_counter()
    e._rl.calc_range_repeat_angles(aq, ang, out)
    best = min(best, time.perf_counter() - t0)
print(f"rays {m * k} range_libc {best / (m * k) * 1e9:.2f} ns/ray (best of {repeats})")
