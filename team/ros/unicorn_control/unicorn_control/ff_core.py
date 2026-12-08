"""Curvature feed-forward + feedback path tracking ("ff"), ROS-free core.

Design from the racing_adapt notes (Isaac Sim, 2026-11-20):
    kappa_cmd = kappa_path(s + v*tau) - k_e * e - k_psi * e_psi
    delta     = atan(L * kappa_cmd / g)
    omega = min(1/(4 tau), v / l_min),  k_e = omega^2 / v^2,  k_psi = 2 zeta omega / v
  e     : lateral error, + = car LEFT of the path
  e_psi : heading error car - path, + = car turned LEFT of the path
  tau   : actuation delay (gains soften automatically when it is larger)
  ff_preview: how far ahead the feed-forward curvature is read, as time (default = tau). On the car the
          steering responds with ~50 ms delay + ~280 ms first-order lag (rec_1121_1943), so the
          feed-forward needs ~delay + lag of preview while the feedback gains stay on tau.
  g     : steering gain = actual yaw rate / geometric yaw rate (learned online, GainLearner)
          With a speed table (g_table_v / g_table_g, 2026-11-23) the gain is g_table(v) * g: the table holds the
          measured understeer (1.05 at 2 m/s ... 0.57 at 5.2 m/s, 3 bags) and the learner only learns the
          multiplier g (~1). Without a table g is the gain itself, as before.
Longitudinal: planned speed 0.25 s ahead (x speed_scale), rate limited.
Not ported (yet): beta_ex counter-steer, per-corner grip adaptation, planner.
"""
import csv
import math
from collections import deque

import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Raceline:
    """Closed raceline from raceline.csv (s_m,x_m,y_m,psi_rad,kappa_radpm,vx_mps,...), or an open path from points
    (from_points: a local plan, e.g. /behavior_strategy local_wpnts; 2026-12-04)."""

    def __init__(self, path=None):
        if path is None:
            return
        rows = list(csv.DictReader(open(path)))
        g = lambda k: np.array([float(r[k]) for r in rows])  # noqa: E731
        self._setup(g('x_m'), g('y_m'), g('kappa_radpm'), g('vx_mps'), closed=True)

    @classmethod
    def from_points(cls, x, y, kappa, v, closed=False):
        line = cls()
        line._setup(np.asarray(x, float), np.asarray(y, float), np.asarray(kappa, float), np.asarray(v, float), closed)
        return line

    def _setup(self, x, y, kappa, v, closed):
        self.x, self.y, self.kappa, self.v, self.closed = x, y, kappa, v, closed
        # gb_optimizer psi convention is north = 0; recompute the heading from the geometry instead
        nxt = np.roll(np.c_[self.x, self.y], -1, axis=0)
        d = nxt - np.c_[self.x, self.y]
        if not closed:                                  # an open path ends at its last point
            d[-1] = d[-2]
        self.seg = np.hypot(d[:, 0], d[:, 1])
        self.psi = np.arctan2(d[:, 1], d[:, 0])
        if not closed:
            self.seg[-1] = 0.0
        self.s = np.r_[0.0, np.cumsum(self.seg[:-1])]
        self.length = float(self.s[-1] + self.seg[-1])
        self.n = len(self.x)

    def project(self, x, y, hint=None, window=40):
        """Nearest segment (local search around hint, global when hint is None).
        Returns (i, t, s, e, psi_path): segment i, fraction t, arc length s, signed lateral error."""
        if hint is None:
            idx = np.arange(self.n)
        elif self.closed:
            idx = (hint + np.arange(-window // 4, window)) % self.n
        else:
            idx = np.arange(max(hint - window // 4, 0), min(hint + window, self.n))
        if not self.closed:
            idx = idx[idx < self.n - 1]                 # segments i -> i+1 only
        px, py = self.x[idx], self.y[idx]
        j = (idx + 1) % self.n
        dx, dy = self.x[j] - px, self.y[j] - py
        L2 = np.maximum(dx * dx + dy * dy, 1e-9)
        t = np.clip(((x - px) * dx + (y - py) * dy) / L2, 0.0, 1.0)
        qx, qy = px + t * dx, py + t * dy
        d2 = (x - qx) ** 2 + (y - qy) ** 2
        k = int(np.argmin(d2))
        i, tt = int(idx[k]), float(t[k])
        psi = float(self.psi[i])
        e = -math.sin(psi) * (x - qx[k]) + math.cos(psi) * (y - qy[k])
        s = self.s[i] + tt * self.seg[i]
        if self.closed:
            s %= self.length
        return i, tt, s, e, psi

    def at(self, s, arr):
        if self.closed:
            s = s % self.length
        else:
            s = min(max(s, 0.0), self.length)           # beyond the end of an open path: its last point
        i = min(int(np.searchsorted(self.s, s, side='right') - 1), self.n - 1)
        if not self.closed and i >= self.n - 1:
            return float(arr[-1])
        j = (i + 1) % self.n
        t = (s - self.s[i]) / max(self.seg[i], 1e-9)
        return float(arr[i] + t * (arr[j] - arr[i]))


class GainLearner:
    """g = actual yaw rate / (v tan(delta(t - tau)) / L), low-passed, only when informative."""

    def __init__(self, g0=1.0, tau=0.08, L=0.33, t_const=2.0, g_min=0.6, g_max=1.6,
                 v_min=1.0, kappa_min=0.15):
        self.g, self.tau, self.L, self.tc = g0, tau, L, t_const
        self.g_min, self.g_max, self.v_min, self.k_min = g_min, g_max, v_min, kappa_min
        self.hist = deque(maxlen=200)    # (t, delta)

    def push_cmd(self, t, delta):
        self.hist.append((t, delta))

    def delayed_delta(self, t):
        target = t - self.tau
        best = None
        for tt, d in self.hist:
            if tt <= target:
                best = d
            else:
                break
        return best

    norm = None     # optional f(v): learn g_obs / f(v) (the speed-table multiplier) instead of g_obs
    right = 1.0     # right-turn steering factor (FFController.g_right): right samples are learned as g_obs / right

    def update(self, t, v, yaw_rate, dt, frozen=False):
        d = self.delayed_delta(t)
        if frozen or d is None or abs(v) < self.v_min:
            return self.g
        kgeo = math.tan(d) / self.L
        if abs(kgeo) < self.k_min:
            return self.g
        g_obs = yaw_rate / (v * kgeo)
        if self.norm is not None:
            g_obs /= self.norm(abs(v))
        if d < 0 and self.right > 0:
            g_obs /= self.right
        if not (self.g_min <= g_obs <= self.g_max):
            return self.g
        a = min(1.0, dt / self.tc)
        self.g += a * (g_obs - self.g)
        return self.g


class FFController:
    def __init__(self, line, L=0.33, tau=0.08, zeta=0.9, l_min=1.0, g=1.0,
                 steer_max_left=0.31, steer_max_right=0.31, steer_rate=8.0,
                 speed_scale=0.3, v_max=3.0, v_min_cmd=0.5, accel=2.0, decel=3.0,
                 speed_preview=0.25, v_gain_floor=0.5, ff_preview=None, g_table_v=None, g_table_g=None,
                 slip_per_ay=0.0, g_right=1.0, slip_ff=0.0, slip_right=None, slip_offset=0.0):
        self.line, self.L, self.tau, self.zeta, self.l_min = line, L, tau, zeta, l_min
        self.g = g
        self.steer_max_left, self.steer_max_right, self.steer_rate = steer_max_left, steer_max_right, steer_rate
        self.speed_scale, self.v_max, self.v_min_cmd = speed_scale, v_max, v_min_cmd
        self.accel, self.decel, self.speed_preview = accel, decel, speed_preview
        self.v_gain_floor = v_gain_floor
        self.ff_preview = ff_preview
        # body slip angle beta = course - heading ~= -slip_per_ay * a_y (rear tyres slide out). The heading error is
        # taken against the expected course (heading + beta) so the feedback does not steer the car out of a corner.
        self.slip_per_ay = slip_per_ay
        # slip_ff (2026-12-08, 0 = off, 1 = full): the slip angle also CHANGES along a corner. The course (velocity
        # direction) chi = heading + beta turns at kappa, so the heading has to turn at kappa - dbeta/ds =
        # kappa + slip_per_ay * v^2 * dkappa/ds. Without it the car turns in too little while beta builds up at a corner
        # entry and runs wide (map_1207_1629 s 17-22: 20-27 cm at 3-5 m/s; measured beta = -0.021 rad per m/s^2 a_y).
        self.slip_ff = slip_ff
        # 2026-12-08: the slip is not symmetric. slip_per_ay holds for left turns (a_y > 0), slip_right for right turns
        # (None = the same), and slip_offset [rad] is the course - heading on a straight (laser yaw / rear toe):
        # beta(a_y) = slip_offset - k_side * a_y. Measured on 3 runs of map_1207_1629: left 0.021-0.027, right
        # -0.003..0.014 rad per m/s^2, offset +0.2..+0.7 deg; with the left value on both sides the car cut 8-11 cm
        # inside every right bend (S at s 27-31, s 12-16).
        self.slip_right = slip_right
        self.slip_offset = slip_offset
        # ILC (2026-12-08): learned curvature correction per raceline position, added to the feed-forward at the
        # preview point. Table from the ilc node (/ilc/kappa): ilc_ds spacing, ilc_k values over one lap; None = off.
        self.ilc_ds = None
        self.ilc_k = None
        # right turns steer less than left for the same command (servo range 0.29 left / 0.40 right of centre with one
        # linear gain): the steering gain for k_cmd < 0 is multiplied by g_right.
        self.g_right = g_right
        self.set_g_table(g_table_v, g_table_g)
        self.hint = None
        self.delta = 0.0
        self.v_cmd = 0.0

    def set_g_table(self, tv, tg):
        """speed -> steering gain table (understeer); empty = off. Linear inside, held flat outside the end points
        below the first speed, extrapolated with the last slope above the last one (floor 0.4)."""
        ok = tv is not None and tg is not None and len(tv) >= 2 and len(tv) == len(tg)
        self.g_tv = np.asarray(tv, float) if ok else None
        self.g_tg = np.asarray(tg, float) if ok else None

    def g_table(self, v):
        if self.g_tv is None:
            return 1.0
        tv, tg = self.g_tv, self.g_tg
        if v <= tv[-1]:
            return float(np.interp(v, tv, tg))
        slope = (tg[-1] - tg[-2]) / (tv[-1] - tv[-2])
        return float(max(0.4, tg[-1] + slope * (v - tv[-1])))

    def ilc_at(self, s):
        """learned curvature correction at raceline position s (wraps over the lap, linear between bins)"""
        n = len(self.ilc_k)
        x = (s % (n * self.ilc_ds)) / self.ilc_ds
        i = int(x) % n
        f = x - int(x)
        return float((1 - f) * self.ilc_k[i] + f * self.ilc_k[(i + 1) % n])

    def slip_k(self, kappa):
        """slip coefficient [rad per m/s^2] of the turn direction (kappa > 0: left)"""
        if kappa < 0 and self.slip_right is not None:
            return self.slip_right
        return self.slip_per_ay

    def g_eff(self, v):
        return self.g * self.g_table(abs(v))

    def reset(self):
        self.hint, self.delta, self.v_cmd = None, 0.0, 0.0

    def gains(self, v):
        v = max(abs(v), self.v_gain_floor)
        w = min(1.0 / (4.0 * self.tau), v / self.l_min)
        return w * w / (v * v), 2.0 * self.zeta * w / v

    def step(self, x, y, yaw, v, dt):
        """One control step. Returns dict (delta, v_cmd, e, e_psi, kappa_ff, kappa_cmd, s, ...)."""
        i, _, s, e, psi = self.line.project(x, y, self.hint)
        self.hint = i
        e_psi = wrap(yaw - psi)
        vv = max(v, 0.0)
        pre = self.tau if self.ff_preview is None else self.ff_preview
        k_ff = self.line.at(s + vv * pre, self.line.kappa)
        if self.slip_ff and (self.slip_per_ay or self.slip_right):
            sp, h = s + vv * pre, 0.25
            k0 = self.line.at(sp, self.line.kappa)
            dk = (self.line.at(sp + h, self.line.kappa) - self.line.at(sp - h, self.line.kappa)) / (2 * h)
            k_ff += self.slip_ff * self.slip_k(k0) * vv * vv * dk
        if self.ilc_k is not None and len(self.ilc_k) > 1:
            k_ff += self.ilc_at(s + vv * pre)
        if self.slip_per_ay or self.slip_right or self.slip_offset:
            kl = self.line.at(s, self.line.kappa)
            e_psi = wrap(e_psi + self.slip_offset - self.slip_k(kl) * vv * vv * kl)
        k_e, k_psi = self.gains(vv)
        k_cmd = k_ff - k_e * e - k_psi * e_psi
        g_eff = self.g_eff(vv) * (self.g_right if k_cmd < 0 else 1.0)
        d_raw = math.atan(self.L * k_cmd / g_eff)
        d_lim = min(max(d_raw, -self.steer_max_right), self.steer_max_left)
        step = self.steer_rate * dt
        self.delta += min(max(d_lim - self.delta, -step), step)
        v_plan = self.line.at(s + max(vv, self.v_min_cmd) * self.speed_preview, self.line.v)
        # a plan that stops (e.g. the A* planner blocked) is followed to a stop: no v_min_cmd floor then
        v_tgt = 0.0 if v_plan < 0.05 else min(max(self.speed_scale * v_plan, self.v_min_cmd), self.v_max)
        dv = v_tgt - self.v_cmd
        self.v_cmd += min(max(dv, -self.decel * dt), self.accel * dt)
        return {'delta': self.delta, 'delta_raw': d_raw, 'v_cmd': self.v_cmd, 'v_tgt': v_tgt, 'e': e,
                'e_psi': e_psi, 'kappa_ff': k_ff, 'kappa_cmd': k_cmd, 's': s, 'i': i, 'k_e': k_e,
                'k_psi': k_psi, 'saturated': abs(d_lim - d_raw) > 1e-6, 'g_eff': g_eff}
