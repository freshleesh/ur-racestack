"""Signed distance + normal field of closed track-boundary curves (curvemap/out/<name>.npz: c0, c1, ... Nx2, track on
the LEFT of each curve's direction).  d > 0 on the track side, d < 0 behind the wall face.
query(x, y) -> (d, nx, ny): bilinear on a 1 cm grid; (nx, ny) = unit normal of the nearest curve point, pointing into
the track (= gradient of d near the curve)."""
import numpy as np
from scipy.spatial import cKDTree


def curve_tangents(P):
    t = np.roll(P, -1, 0) - np.roll(P, 1, 0)
    return t / np.linalg.norm(t, axis=1, keepdims=True)


def curve_normals(P):
    t = curve_tangents(P)
    return np.c_[-t[:, 1], t[:, 0]]              # left normal = into the track


class CurveField:
    @classmethod
    def build(cls, curves, res=0.01, max_dist=1.0, pad=1.0, proj=True):
        """proj=True (2026-11-28): distance to the curve LINE, not to the nearest 1 cm sample: the along-curve part of
        (p - q) is removed up to half the sample spacing (foot point between two samples). Euclidean distance to the
        nearest sample overestimated points on the wall by up to 5 mm (mean 2.5 mm) and made the sign flicker there."""
        f = cls(); f.curves = [np.asarray(c, float) for c in curves]; f.res = res; f.max_dist = max_dist
        P = np.vstack(f.curves); N = np.vstack([curve_normals(c) for c in f.curves])
        Tg = np.vstack([curve_tangents(c) for c in f.curves])
        half = 0.5 * np.median(np.concatenate([np.hypot(*np.diff(c, axis=0).T) for c in f.curves]))
        f.ox, f.oy = P.min(0) - pad
        W = int((P[:, 0].max() + pad - f.ox) / res) + 2; H = int((P[:, 1].max() + pad - f.oy) / res) + 2
        gx, gy = np.meshgrid(f.ox + (np.arange(W) + 0.5) * res, f.oy + (np.arange(H) + 0.5) * res)
        G = np.c_[gx.ravel(), gy.ravel()]
        tree = cKDTree(P)
        dist, i = tree.query(G, k=1, workers=-1)
        n = N[i]
        if proj:
            along = np.minimum(np.abs(np.einsum('ij,ij->i', G - P[i], Tg[i])), half)
            dist = np.sqrt(np.maximum(dist ** 2 - along ** 2, 0.0))
        sgn = np.sign(np.einsum('ij,ij->i', G - P[i], n)); sgn[sgn == 0] = 1
        f.d = np.clip(sgn * dist, -max_dist, max_dist).reshape(H, W).astype(np.float32)
        f.nx = n[:, 0].reshape(H, W).astype(np.float32); f.ny = n[:, 1].reshape(H, W).astype(np.float32)
        f.H, f.W = H, W
        return f

    def save(self, fn):
        np.savez_compressed(fn, n=len(self.curves), res=self.res, max_dist=self.max_dist,
                            **{f'c{i}': c for i, c in enumerate(self.curves)})

    @classmethod
    def load(cls, fn, res=None, proj=True):
        Z = np.load(fn)
        return cls.build([Z[f'c{i}'] for i in range(int(Z['n']))], res=float(res or Z['res'] if 'res' in Z else 0.01), proj=proj)

    def query(self, x, y):
        u = (x - self.ox) / self.res - 0.5; v = (y - self.oy) / self.res - 0.5
        inside = (u >= 0) & (u < self.W - 1) & (v >= 0) & (v < self.H - 1)
        u = np.clip(u, 0, self.W - 1.001); v = np.clip(v, 0, self.H - 1.001)
        c0 = u.astype(int); r0 = v.astype(int); fu = u - c0; fv = v - r0
        def bil(a):
            return ((1 - fu) * (1 - fv) * a[r0, c0] + fu * (1 - fv) * a[r0, c0 + 1] +
                    (1 - fu) * fv * a[r0 + 1, c0] + fu * fv * a[r0 + 1, c0 + 1])
        d = np.where(inside, bil(self.d), self.max_dist)
        # nearest-cell normal (no blending across the medial axis where neighbours belong to different walls)
        rr = np.clip(np.rint(v).astype(int), 0, self.H - 1); cc = np.clip(np.rint(u).astype(int), 0, self.W - 1)
        return d, np.where(inside, self.nx[rr, cc], 0.0), np.where(inside, self.ny[rr, cc], 0.0)
