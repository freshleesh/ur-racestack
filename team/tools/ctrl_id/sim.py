"""Closed-loop simulator of the car on its raceline, built from the identified models (ctrl_id), running the car's own
ff controller code (src/unicorn_control/unicorn_control/ff_core.py) unchanged.

Car (true state x, y, yaw, ground speed v), 500 Hz:
  steering : servo command clipped to the servo range, delay 0.03 s + first-order lag 0.02 s, right turns x c_right
  yaw      : atan(L r / v) + D a_y / (1 - (a_y/a_max)^2) = wheel angle, a_y = v r        (tiremodel D_sat)
  slip     : course = yaw + beta, beta = -D_r a_y (base_link ~ rear axle)
  speed    : v' = clip((v_cmd(t - 0.06) - v) / 0.20, -a_dec_max, a_acc_max)             (measured from the runs)
Sensors to the controller (50 Hz loop like the node): pose + noise (locest ~1 cm, 0.2 deg), wheel speed reading
v (1 + 0.021 max(a_x, 0) - 0.005 max(-a_x, 0)) (wheel spin / lock), IMU yaw rate + noise.
    sim.run(cfg, T=90) -> dict of per-tick arrays;  python3 sim.py  -> validation against rec_1127_2216 / rec_1128_1350
"""
import math, os, sys
import numpy as np
import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'ros', 'unicorn_control'))     # was src/unicorn_control (unicorn_ws layout)
from unicorn_control.ff_core import FFController, GainLearner, Raceline  # noqa: E402

RACELINE = os.path.join(REPO, 'maps', 'map_1127_1959', 'raceline', 'raceline.csv')
CFG_YAML = os.path.join(REPO, 'ros', 'unicorn_control', 'config', 'ff_controller.yaml')
# servo since the 2026-11-30 re-centring (cars/nuc14/sensors/vesc.yaml offset 0.463, gain -1; ends 0.06 / 0.89):
# travel 0.403 left / 0.427 right. Before: 0.285, 0.01 .. 0.70 (SERVO_OLD, with c_right 0.778 for the validation below).
# 2026-12-08: gain -0.72 (measured left -0.71, right -0.86 -> c_right 0.83)
SERVO_OFF, SERVO_GAIN, SERVO_MIN, SERVO_MAX = 0.463, -0.72, 0.06, 0.89
SERVO_OLD = (0.285, -1.0, 0.01, 0.70)

# c_right 0.778 before the 11-30 servo re-centring (g_right 1.0 now)
# 2026-12-08 measured: steering 0.07 s delay (0.03 ff -> drive gate -> arbiter + 0.04 servo) + 0.06 s lag; body slip
# beta = -0.021 rad per m/s^2 a_y (bag_1796695975 / bag_1796699646, course vs heading on the 12-08 curves)
CAR = dict(L=0.325, T_steer=0.07, tau_steer=0.06, c_right=0.83, D=0.0065, a_max=6.2, D_r=0.021,
           T_v=0.06, tau_v=0.20, a_acc_max=6.0, a_dec_max=4.0,
           wheel_spin=0.021, wheel_lock=0.005, pose_sd=0.01, yaw_sd=math.radians(0.2), gyro_sd=0.02)


def ctrl_cfg(**over):
    c = yaml.safe_load(open(CFG_YAML))['/**']['ros__parameters']
    c.update(over)
    return c


class Car:
    def __init__(self, p, x, y, yaw):
        self.p = p; self.x, self.y, self.yaw, self.v, self.r, self.wheel, self.ax = x, y, yaw, 0.0, 0.0, 0.0, 0.0

    def step(self, dt, d_cmd_delayed, v_cmd_delayed):
        p = self.p
        self.wheel += dt / (p['tau_steer'] + dt) * (d_cmd_delayed - self.wheel)
        w = self.wheel * (p['c_right'] if self.wheel < 0 else 1.0)
        ax = np.clip((v_cmd_delayed - self.v) / p['tau_v'], -p['a_dec_max'], p['a_acc_max'])
        self.v = max(0.0, self.v + ax * dt); self.ax = ax
        v = self.v
        if v < 0.3:
            r = v * math.tan(w) / p['L']
        else:
            # solve atan(L r/v) + D ay sat(ay) = w for r (monotonic in r): bisection (fixed point diverges at speed)
            def f(rr):
                ay = v * rr
                return math.atan(p['L'] * rr / v) + p['D'] * ay / max(1.0 - (ay / p['a_max']) ** 2, 0.15) - w
            hi = 1.2 * p['a_max'] / v + abs(math.tan(w)) * v / p['L']; lo = -hi
            for _ in range(40):
                mid = 0.5 * (lo + hi)
                if f(mid) > 0:
                    hi = mid
                else:
                    lo = mid
            r = 0.5 * (lo + hi)
        self.r = r
        beta = p.get('beta0', 0.0) - (p['D_r'] if r >= 0 else p.get('D_r_right', p['D_r'])) * v * r
        self.x += v * math.cos(self.yaw + beta) * dt; self.y += v * math.sin(self.yaw + beta) * dt
        self.yaw += r * dt


def run(cfg=None, car=None, T=90.0, seed=0, dt=0.002, raceline=None, servo=None, ilc=None):
    """ilc: dict(gain, smooth_m, max, ds) = lap-to-lap learning of a feed-forward curvature correction per position, the
    same update as the ros ilc node (2026-12-08): after each lap k(s) <- clip(smooth(k(s) + gain * feedback(s)))."""
    cfg = cfg or ctrl_cfg(); car_p = dict(CAR, **(car or {}))
    SERVO_OFF, SERVO_GAIN, SERVO_MIN, SERVO_MAX = servo or (globals()['SERVO_OFF'], globals()['SERVO_GAIN'],
                                                            globals()['SERVO_MIN'], globals()['SERVO_MAX'])
    rng = np.random.default_rng(seed)
    line = Raceline(raceline or RACELINE)
    C = FFController(line, L=cfg['wheelbase'], tau=cfg['tau'], zeta=cfg['zeta'], l_min=cfg['l_min'], g=cfg['g0'],
                     steer_max_left=cfg['steer_max_left'], steer_max_right=cfg['steer_max_right'],
                     steer_rate=cfg['steer_rate'], speed_scale=cfg['speed_scale'], v_max=cfg['v_max'],
                     v_min_cmd=cfg['v_min_cmd'], accel=cfg['accel'], decel=cfg['decel'],
                     speed_preview=cfg['speed_preview'], ff_preview=cfg['ff_preview'],
                     g_table_v=cfg['g_table_v'], g_table_g=cfg['g_table_g'],
                     slip_per_ay=cfg['slip_per_ay'], g_right=cfg['g_right'], slip_ff=cfg.get('slip_ff', 0.0),
                     slip_right=(None if cfg.get('slip_right', -1.0) < 0 else cfg['slip_right']), slip_offset=cfg.get('slip_offset', 0.0))
    Lr = GainLearner(g0=C.g, tau=cfg['learn_delay'], L=C.L, g_min=cfg['g_min'], g_max=cfg['g_max'])
    if C.g_tv is not None:
        Lr.norm = C.g_table
    Lr.right = C.g_right
    car_ = Car(car_p, line.x[0], line.y[0], line.psi[0])
    if ilc:
        nb = int(round(line.length / ilc['ds']))
        C.ilc_ds, C.ilc_k = line.length / nb, np.zeros(nb)
        acc, cnt, acc_e, s_prev = np.zeros(nb), np.zeros(nb), np.zeros(nb), None
    n_ctrl = int(round(0.02 / dt))
    hist = []                                              # (t, steer cmd, speed cmd) for the actuator delays
    d_cmd, v_cmd = 0.0, 0.0
    log = []
    t = 0.0
    for k in range(int(T / dt)):
        if k % n_ctrl == 0:                                # controller tick (50 Hz)
            px = car_.x + rng.normal(0, car_p['pose_sd']); py = car_.y + rng.normal(0, car_p['pose_sd'])
            pyaw = car_.yaw + rng.normal(0, car_p['yaw_sd'])
            ax = car_.ax
            v_meas = car_.v * (1 + car_p['wheel_spin'] * max(ax, 0) - car_p['wheel_lock'] * max(-ax, 0))
            r_meas = car_.r + rng.normal(0, car_p['gyro_sd'])
            out = C.step(px, py, pyaw, v_meas, 0.02)
            Lr.push_cmd(t, out['delta'])
            if ilc:
                sc = out['s']
                if s_prev is not None and s_prev - sc > 0.5 * line.length:          # lap done: learn
                    m = cnt > 0
                    if ilc.get('signal', 'e') == 'e':
                        # lateral error of the lap, taken lead_m further on: a curvature change shows in e only later
                        e_l = np.where(m, acc_e / np.maximum(cnt, 1), 0.0)
                        sh = int(round(ilc.get('lead_m', 1.0) / C.ilc_ds))
                        k = C.ilc_k - ilc['gain'] * np.roll(e_l, -sh)
                    else:
                        fb = np.where(m, acc / np.maximum(cnt, 1), 0.0)
                        k = C.ilc_k + ilc['gain'] * fb
                    w = max(1, int(round(ilc['smooth_m'] / C.ilc_ds)))
                    k = np.convolve(np.r_[k[-w:], k, k[:w]], np.ones(2 * w + 1) / (2 * w + 1), 'valid')
                    C.ilc_k = np.clip(k, -ilc['max'], ilc['max'])
                    acc[:], cnt[:], acc_e[:] = 0.0, 0.0, 0.0
                b_ = int((sc % line.length) / C.ilc_ds) % nb
                acc[b_] += out['kappa_cmd'] - out['kappa_ff']; acc_e[b_] += out['e']; cnt[b_] += 1
                s_prev = sc
            if cfg.get('learn_g', True):
                C.g = Lr.update(t, v_meas, r_meas, 0.02, frozen=out['saturated'] or abs(v_meas * r_meas) > cfg['learn_ay_max'])
            servo = min(max(SERVO_OFF + SERVO_GAIN * out['delta'], SERVO_MIN), SERVO_MAX)
            d_cmd = (servo - SERVO_OFF) / SERVO_GAIN
            v_cmd = out['v_cmd']
            hist.append((t, d_cmd, v_cmd))
            # true lateral error to the raceline (not the noisy one)
            _, _, s_true, e_true, _ = line.project(car_.x, car_.y, out['i'])
            log.append((t, s_true, e_true, car_.v, out['delta'], float(servo <= SERVO_MIN + 1e-4), v_cmd, car_.r, C.g,
                        car_.x, car_.y, car_.yaw, float(servo >= SERVO_MAX - 1e-4)))
        # delayed actuator inputs
        def delayed(T_, col):
            tt = t - T_
            for h in reversed(hist):
                if h[0] <= tt:
                    return h[col]
            return 0.0
        car_.step(dt, delayed(car_p['T_steer'], 1), delayed(car_p['T_v'], 2))
        t += dt
    A = np.array(log)
    return dict(t=A[:, 0], s=A[:, 1], e=A[:, 2], v=A[:, 3], delta=A[:, 4], sat_left=A[:, 5], v_cmd=A[:, 6],
                r=A[:, 7], g=A[:, 8], x=A[:, 9], y=A[:, 10], yaw=A[:, 11], sat_right=A[:, 12])


def summary(t, s, e, sat=None, skip_laps=1, length=25.6):
    w = np.nonzero(np.diff(s) < -5)[0] + 1
    if len(w) < skip_laps + 2:
        return None
    a, b = w[skip_laps], w[-1]
    laps = np.diff(t[w[skip_laps:]])
    ae = np.abs(e[a:b]) * 100
    grid = np.arange(0.25, length, 0.5); E = []
    for i0, i1 in zip(w[skip_laps:-1], w[skip_laps + 1:]):
        ss = s[i0:i1]; o = np.argsort(ss); E.append(np.interp(grid, ss[o], e[i0:i1][o]))
    return dict(laps=laps, lap=laps.mean(), e_mean=ae.mean(), e_p95=np.percentile(ae, 95), e_max=ae.max(),
                bias=100 * e[a:b].mean(), profile=np.mean(E, 0) * 100,
                sat=None if sat is None else 100 * np.mean(sat[a:b]))


if __name__ == '__main__':
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'loc_data', 'curvemap'))
    from ffstats import read
    from plantdata import load
    old = ctrl_cfg(ff_preview=0.15, learn_delay=0.14, g_right=0.82)   # the config of the 11-27/28 runs
    S = run(old, T=80, car=dict(c_right=0.778), servo=SERVO_OLD)
    sim = summary(S['t'], S['s'], S['e'], S['sat_left'])
    print(f'SIM  (old cfg): lap {sim["lap"]:.2f} s, |e| mean {sim["e_mean"]:.1f} p95 {sim["e_p95"]:.1f} max {sim["e_max"]:.1f} cm, '
          f'bias {sim["bias"]:+.1f}, left steering at limit {sim["sat"]:.1f} %, v max {S["v"].max():.2f}')
    for b in ['rec_1127_2216', 'rec_1128_1350']:
        D, _ = read(b); td, e, dl, s, v = D[:, 0], D[:, 1], D[:, 5], D[:, 8], D[:, 9]
        P = load(b); servo = np.interp(td, P['t'], P['servo'])
        real = summary(td, s, e, (dl >= 0.2745).astype(float))
        c = np.corrcoef(real['profile'], sim['profile'])[0, 1]
        rms_diff = np.sqrt(np.mean((real['profile'] - sim['profile']) ** 2))
        print(f'REAL {b}: lap {real["lap"]:.2f} s, |e| mean {real["e_mean"]:.1f} p95 {real["e_p95"]:.1f} max {real["e_max"]:.1f} cm, '
              f'bias {real["bias"]:+.1f}, at limit {real["sat"]:.1f} %, v max {v.max():.2f} | '
              f'e(s) profile vs sim: corr {c:.2f}, rms diff {rms_diff:.1f} cm')
    np.savez(os.path.join(os.path.dirname(__file__), 'sim_old.npz'), **S)
