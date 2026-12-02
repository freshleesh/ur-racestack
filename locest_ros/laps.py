"""Lap split of the estimated trajectory, for /locest/path_current and /locest/path_previous (2026-12-02).

A lap starts where the car first drives (speed > move_v); that pose defines a start line (through the point,
perpendicular to the heading, `half_width` to each side). The lap ends when the car crosses that line forwards again
(heading within `max_dyaw` of the start heading) after at least `min_len` metres. The current lap then becomes the
previous one and a new lap starts there. Points are kept every `step` metres.
"""
import math


class Laps:
    def __init__(self, half_width=1.5, max_dyaw=math.radians(45), min_len=8.0, step=0.05, move_v=0.3):
        self.half_width, self.max_dyaw, self.min_len, self.step, self.move_v = half_width, max_dyaw, min_len, step, move_v
        self.reset()

    def reset(self):
        self.start = None          # (x, y, yaw) where the current lap started
        self.cur = []              # [(x, y, yaw)]
        self.prev = []
        self.length = 0.0
        self.n = 0                 # completed laps
        self.lap_time = None; self.t0 = None

    def update(self, t, x, y, yaw, v):
        """-> True when a lap was completed at this pose"""
        if self.start is None:
            if abs(v) < self.move_v:
                return False
            self.start = (x, y, yaw); self.cur = [(x, y, yaw)]; self.length = 0.0; self.t0 = t
            return False
        lx, ly, _ = self.cur[-1]
        d = math.hypot(x - lx, y - ly)
        if d < self.step:
            return False
        self.cur.append((x, y, yaw)); self.length += d
        sx, sy, syaw = self.start
        c, s = math.cos(syaw), math.sin(syaw)
        a0 = c * (lx - sx) + s * (ly - sy); a1 = c * (x - sx) + s * (y - sy); lat = -s * (x - sx) + c * (y - sy)
        dyaw = abs((yaw - syaw + math.pi) % (2 * math.pi) - math.pi)
        if self.length > self.min_len and a0 < 0 <= a1 and abs(lat) < self.half_width and dyaw < self.max_dyaw:
            self.prev = self.cur; self.cur = [(x, y, yaw)]; self.length = 0.0; self.n += 1
            self.lap_time = t - self.t0; self.t0 = t
            return True
        return False
