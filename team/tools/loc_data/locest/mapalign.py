"""Rigid (x, y, yaw) refinement of a 2D cell map onto the GLIM wall band (removes the global frame error only; the
map's own distortion stays). Writes cache/map_<name>_r.npz.   python3 -m locest.mapalign <name> [...]  (LOCEST_MAPD = GLIM map folder)"""
import math, os, sys
import numpy as np
from locest import run as R
from locest.field import DistanceField
L = R.L
mn = os.path.basename(os.path.normpath(R.MAPD))
F = DistanceField.from_pcd(os.path.join(R.MAPD, 'glim', mn + '.pcd'))
for name in sys.argv[1:]:
    Z = np.load(os.path.join(L, 'cache', f'map_{name}.npz')); P = Z['cells']; c0 = P.mean(0); Q = P - c0
    X = np.zeros(3)
    for _ in range(40):
        c, s = math.cos(X[2]), math.sin(X[2]); mx = c0[0] + X[0] + c * Q[:, 0] - s * Q[:, 1]; my = c0[1] + X[1] + s * Q[:, 0] + c * Q[:, 1]
        d, gx, gy = F.query(mx, my); w = (d < 0.5) / (1 + (d / 0.05) ** 2)
        J = np.c_[gx, gy, gx * (-s * Q[:, 0] - c * Q[:, 1]) + gy * (c * Q[:, 0] - s * Q[:, 1])]
        st = -np.linalg.solve((J * w[:, None]).T @ J + 1e-6 * np.eye(3), (J * w[:, None]).T @ d); X += st
        if np.abs(st).max() < 1e-6: break
    c, s = math.cos(X[2]), math.sin(X[2]); out = np.c_[c0[0] + X[0] + c * Q[:, 0] - s * Q[:, 1], c0[1] + X[1] + s * Q[:, 0] + c * Q[:, 1]]
    np.savez(os.path.join(L, 'cache', f'map_{name}_r.npz'), cells=out, res=Z['res'])
    print(f'{name}: rigid correction {X[0]*100:+.1f} {X[1]*100:+.1f} cm {math.degrees(X[2]):+.2f} deg, cells within 5 cm of GLIM walls {np.mean(d<0.05)*100:.0f}%')
