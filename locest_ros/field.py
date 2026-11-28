"""Continuous distance field of a 2D occupancy map (.pgm/.yaml grid).

DistanceField(yaml).query(x, y) -> (d, dd/dx, dd/dy) with bilinear interpolation of the Euclidean distance
transform to the nearest occupied cell (clipped at max_dist). The gradient comes from bilinear interpolation of
central-difference gradients, so it is continuous across cells (Gauss-Newton friendly).
"""
import os

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt


class DistanceField:
    def __init__(self, map_yaml, occ_below=90, max_dist=1.0):
        m = yaml.safe_load(open(map_yaml))
        img = np.array(Image.open(os.path.join(os.path.dirname(map_yaml), m['image'])).convert('L'))
        occ = np.flipud(img < occ_below)          # row 0 = y origin
        self.res = float(m['resolution'])
        self.ox, self.oy = float(m['origin'][0]), float(m['origin'][1])
        d = np.minimum(distance_transform_edt(~occ) * self.res, max_dist)
        # cell centers: value d[r, c] lives at (ox + (c + .5) res, oy + (r + .5) res)
        self.d = d
        gy, gx = np.gradient(d, self.res)
        self.gx, self.gy = gx, gy
        self.H, self.W = d.shape
        self.max_dist = max_dist
        self.occ = occ

    @classmethod
    def from_cells(cls, cells, res, max_dist=1.0):
        """distance field from occupied cell centers (e.g. cache/gl5map_1425.npz)"""
        f = cls.__new__(cls); f.res = float(res); f.ox, f.oy = cells.min(0) - 2.0
        c = np.floor((cells[:, 0] - f.ox) / res).astype(int); r = np.floor((cells[:, 1] - f.oy) / res).astype(int)
        f.occ = np.zeros((r.max() + 80, c.max() + 80), bool); f.occ[r, c] = True
        f.d = np.minimum(distance_transform_edt(~f.occ) * res, max_dist)
        f.gy, f.gx = np.gradient(f.d, res); f.H, f.W = f.d.shape; f.max_dist = max_dist
        return f

    def query(self, x, y):
        u = (x - self.ox) / self.res - 0.5
        v = (y - self.oy) / self.res - 0.5
        inside = (u >= 0) & (u < self.W - 1) & (v >= 0) & (v < self.H - 1)
        u = np.clip(u, 0, self.W - 1.001); v = np.clip(v, 0, self.H - 1.001)
        c0 = u.astype(int); r0 = v.astype(int); fu = u - c0; fv = v - r0
        def bil(a):
            return ((1 - fu) * (1 - fv) * a[r0, c0] + fu * (1 - fv) * a[r0, c0 + 1] +
                    (1 - fu) * fv * a[r0 + 1, c0] + fu * fv * a[r0 + 1, c0 + 1])
        d = np.where(inside, bil(self.d), self.max_dist)
        return d, np.where(inside, bil(self.gx), 0.0), np.where(inside, bil(self.gy), 0.0)
