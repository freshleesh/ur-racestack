"""Online (causal) Kalman filter for the steering gain: understeer + left/right, from servo command and IMU yaw rate.

Plant  : r = c_s v tan(delta_act) / L / (1 + K v^2)       s = side (left / right turn), delta_act = servo command
         delayed T and first-order lagged tau (delayfit.py: T 0.04 s, tau 0.02 s).
         g(v) = 1 / (a + b v^2) is the "actual / geometric yaw rate" the ff controller divides by (its g_table).
EKF    : state (c_L, c_R, K), measurement = IMU yaw rate. Random-walk parameters (q per second), update only when informative: |geometric yaw rate| > geo_min,
         v > v_min, |a_y| = |v r| < ay_max (tyre limit), and only the side being turned.
    python3 kf_us.py [bags...]   -> per bag: final a, b per side, g(v) table, one-step prediction error vs the car's table
"""
import sys
import numpy as np
from plantdata import load
from delayfit import actuate

L = 0.33
T_DELAY, TAU = 0.04, 0.02
CAR_TV = np.array([1.5, 2.25, 2.75, 3.25, 3.75, 4.5, 6.0]); CAR_TG = np.array([1.00, 0.94, 0.75, 0.69, 0.62, 0.58, 0.45])
CAR_GRIGHT = 0.82


class SteerKF:
    """EKF on theta = (c_left, c_right, K):  r = c_side * geo / (1 + K v^2),  geo = v tan(delta_act) / L.
    c_side: steering angle scale of that side (servo asymmetry), K: understeer [s^2/m^2], shared by both sides
    (a tyre property; right turns alone cover too few speeds on this CCW track to separate it)."""

    def __init__(self, c0=1.0, K0=0.03, sc=0.3, sK=0.03, q_c=1e-5, q_K=1e-6, sig=0.15,
                 geo_min=0.3, v_min=1.0, ay_max=3.5):
        self.th = np.array([c0, c0, K0]); self.P = np.diag([sc ** 2, sc ** 2, sK ** 2])
        self.Q = np.diag([q_c, q_c, q_K]); self.R = sig ** 2
        self.geo_min, self.v_min, self.ay_max = geo_min, v_min, ay_max

    def g(self, v, side):
        return self.th[side] / (1.0 + max(self.th[2], -0.02) * v * v)

    def step(self, dt, v, r, geo):
        self.P = self.P + self.Q * dt
        if v < self.v_min or abs(geo) < self.geo_min or abs(v * r) > self.ay_max:
            return False
        s = int(geo < 0); c, K = self.th[s], self.th[2]; den = 1.0 + K * v * v
        h = c * geo / den
        H = np.zeros(3); H[s] = geo / den; H[2] = -c * geo * v * v / den ** 2
        S = H @ self.P @ H + self.R; Kg = self.P @ H / S
        self.th = self.th + Kg * (r - h)
        self.P = self.P - np.outer(Kg, H) @ self.P
        return True


def car_g(v, side):
    g = np.interp(v, CAR_TV, CAR_TG)
    hi = v > CAR_TV[-1]
    g = np.where(hi, np.maximum(0.4, CAR_TG[-1] + (CAR_TG[-1] - CAR_TG[-2]) / (CAR_TV[-1] - CAR_TV[-2]) * (v - CAR_TV[-1])), g)
    return g * np.where(side == 1, CAR_GRIGHT, 1.0)


def run(P, kf=None):
    kf = kf or SteerKF()
    t, v, r = P['t'], P['v'], P['r']
    da = actuate(t, P['delta'], T_DELAY, TAU)
    geo = v * np.tan(da) / L
    side = (geo < 0).astype(int)
    pred_kf = np.zeros_like(r); used = np.zeros(len(r), bool); hist = []
    dt = np.r_[0.01, np.diff(t)]
    for i in range(len(t)):
        pred_kf[i] = geo[i] * kf.g(v[i], side[i])          # one-step-ahead: parameters BEFORE this sample
        used[i] = kf.step(dt[i], v[i], r[i], geo[i])
        if i % 50 == 0:
            hist.append((t[i], *kf.th, *np.sqrt(np.diag(kf.P))))
    pred_car = geo * car_g(v, side)
    return kf, dict(geo=geo, side=side, pred_kf=pred_kf, pred_car=pred_car, used=used, hist=np.array(hist))


if __name__ == '__main__':
    bags = sys.argv[1:] or ['rec_1127_2150', 'rec_1127_2203', 'rec_1127_2207', 'rec_1127_2216', 'rec_1128_1350']
    vs = np.array([1.5, 2.25, 3.0, 3.75, 4.5, 5.25, 6.0])
    print('g(v) left / right' + ''.join(f'{x:>11.2f}' for x in vs) + '   |   yaw-rate prediction rms (driving, |a_y|<3.5): car table / KF online')
    print('car table        ' + ''.join(f'  {car_g(np.array([x]), np.array([0]))[0]:.2f}/{car_g(np.array([x]), np.array([1]))[0]:.2f}' for x in vs))
    for b in bags:
        P = load(b); kf, O = run(P)
        m = (P['v'] > 1.0) & (np.abs(P['v'] * P['r']) < 3.5) & (np.abs(O['geo']) > 0.05)
        half = m & (P['t'] > P['t'][0] + 20)          # after 20 s (KF warmed up)
        e_car = np.sqrt(np.mean((P['r'][half] - O['pred_car'][half]) ** 2)); e_kf = np.sqrt(np.mean((P['r'][half] - O['pred_kf'][half]) ** 2))
        print(f'{b} KF  ' + ''.join(f'  {kf.g(x, 0):.2f}/{kf.g(x, 1):.2f}' for x in vs) + f'   |   {e_car:.3f} / {e_kf:.3f} rad/s   used {O["used"].mean() * 100:.0f} %'
              + f'   c_L {kf.th[0]:.3f} c_R {kf.th[1]:.3f} K {kf.th[2]:.4f} (sd {np.sqrt(kf.P[0, 0]):.3f} {np.sqrt(kf.P[1, 1]):.3f} {np.sqrt(kf.P[2, 2]):.4f})')
