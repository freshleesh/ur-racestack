"""Obstacle detection on the track (2026-12-02): scan points inside the race area of the curve map, clustered, tracked.

1. Race area: a scan point (in the map frame, each beam placed with the pose at its own time) is a candidate when its
   signed distance to the track-boundary curves (curvefield: positive = into the track) is > `margin` (default 0.30 m: 0.15 left the changed track bits as obstacles on rec_1202_2023, 0.30 almost none). The margin keeps
   the walls out: the real walls sit within ~5 cm of the map, up to ~20 cm where the track was changed (2026-12-02).
2. Clusters: consecutive candidate beams (scan order) closer than `gap` form one cluster; fewer than `min_pts` -> dropped.
3. Tracks: clusters are matched to tracks (nearest predicted position within `gate`). A track is an obstacle once it was
   seen in `confirm` scans; it is dropped after `miss_max` scans without a match. Velocity from the matched positions.
"""
import math

import numpy as np


class Detector:
    def __init__(self, field, margin=0.30, confirm=3, min_pts=3, gap=0.15, gate=0.6, miss_max=8, max_range=8.0):
        self.f = field
        self.margin, self.confirm, self.min_pts, self.gap = margin, confirm, min_pts, gap
        self.gate, self.miss_max, self.max_range = gate, miss_max, max_range
        self.tracks = []          # dicts: id x y vx vy r n hits miss t
        self.next_id = 1

    def candidates(self, wx, wy):
        d, nx, ny = self.f.query(wx, wy)
        on_map = (nx != 0) | (ny != 0)
        return on_map & (d > self.margin)

    def clusters(self, wx, wy, cand):
        """scan-ordered points -> list of (cx, cy, radius, n)"""
        out = []
        idx = np.where(cand)[0]
        if not len(idx):
            return out
        start = 0
        for k in range(1, len(idx) + 1):
            if k == len(idx) or math.hypot(wx[idx[k]] - wx[idx[k - 1]], wy[idx[k]] - wy[idx[k - 1]]) > self.gap:
                g = idx[start:k]
                if len(g) >= self.min_pts:
                    cx, cy = float(wx[g].mean()), float(wy[g].mean())
                    r = float(np.max(np.hypot(wx[g] - cx, wy[g] - cy)))
                    out.append((cx, cy, r, len(g)))
                start = k
        return out

    def update(self, t, wx, wy, rng):
        """one scan (map-frame points in scan order, their ranges) -> (candidate mask, confirmed tracks)"""
        cand = self.candidates(wx, wy) & (rng < self.max_range)
        cl = self.clusters(wx, wy, cand)
        used = set()
        for tr in self.tracks:                       # predict
            dt = max(0.0, t - tr['t'])
            tr['px'], tr['py'] = tr['x'] + tr['vx'] * dt, tr['y'] + tr['vy'] * dt
        pairs = sorted(((math.hypot(c[0] - tr['px'], c[1] - tr['py']), i, j) for j, tr in enumerate(self.tracks)
                        for i, c in enumerate(cl)), key=lambda q: q[0])
        done_t = set()
        for dist, i, j in pairs:
            if dist > self.gate or i in used or j in done_t:
                continue
            used.add(i); done_t.add(j)
            tr = self.tracks[j]; cx, cy, r, n = cl[i]; dt = t - tr['t']
            if dt > 1e-3:
                a = min(1.0, dt / 0.2)               # ~0.2 s smoothing of the velocity
                tr['vx'] += a * ((cx - tr['x']) / dt - tr['vx']); tr['vy'] += a * ((cy - tr['y']) / dt - tr['vy'])
            tr.update(x=cx, y=cy, r=r, n=n, t=t, miss=0); tr['hits'] += 1
        for j, tr in enumerate(self.tracks):
            if j not in done_t:
                tr['miss'] += 1
        self.tracks = [tr for tr in self.tracks if tr['miss'] <= self.miss_max]
        for i, c in enumerate(cl):
            if i not in used:
                self.tracks.append(dict(id=self.next_id, x=c[0], y=c[1], vx=0.0, vy=0.0, r=c[2], n=c[3], hits=1, miss=0, t=t))
                self.next_id += 1
        return cand, [tr for tr in self.tracks if tr['hits'] >= self.confirm]   # held through up to miss_max missed scans
