"""Linear dynamic bicycle model for the yaw response, fitted to ff runs (servo command -> IMU yaw rate).

States lateral velocity vy and yaw rate r; per unit mass (mass is unknown and cancels):
    vy' = -(cf + cr) / v * vy + ((cr lr - cf lf) / v - v) * r + cf * d
    r'  = (cr lr - cf lf) / (k2 v) * vy - (cf lf^2 + cr lr^2) / (k2 v) * r + cf lf / k2 * d
  cf, cr : front / rear cornering stiffness / mass [1/s^2 per rad]
  k2     : yaw inertia / mass (radius of gyration^2) [m^2];  lf = CG to front axle, lr = L - lf
  d      : wheel angle = servo command delayed by T, right turns scaled by c_right (servo asymmetry)
Steady state: r = v d / (L (1 + K v^2)),  K = (lr cr - lf cf) / (L cf cr)  (the understeer of the static models).
    python3 bicycle.py   -> fit on 4 runs, test on rec_1128_1350; compare with the static models
"""
import sys
import numpy as np
from scipy.optimize import least_squares
from plantdata import load
from delayfit import actuate
from kf_us import car_g

L = 0.33
NAMES = ['cf', 'cr', 'k2', 'lf', 'T', 'c_right']
X0 = np.array([30.0, 40.0, 0.01, 0.15, 0.03, 0.85])
LB = np.array([1.0, 1.0, 0.001, 0.05, 0.0, 0.5]); UB = np.array([500.0, 500.0, 0.1, 0.28, 0.12, 1.2])


def simulate(P, p, vmin=0.8):
    cf, cr, k2, lf, T, cR = p; lr = L - lf
    t, v = P['t'], np.maximum(P['v'], 0.0)
    d = actuate(t, P['delta'], T, 0.0)
    d = np.where(d < 0, d * cR, d)
    dt = np.r_[0.01, np.diff(t)]
    vy = 0.0; r = 0.0; out = np.empty(len(t))
    for i in range(len(t)):
        vi = v[i]
        if vi < vmin:                                   # kinematic at low speed
            r = vi * np.tan(d[i]) / L; vy = r * lr; out[i] = r; continue
        h = dt[i]; n = max(1, int(np.ceil(h / 0.005)))  # sub-steps for stiffness at low speed
        hs = h / n
        for _ in range(n):
            dvy = -(cf + cr) / vi * vy + ((cr * lr - cf * lf) / vi - vi) * r + cf * d[i]
            dr = (cr * lr - cf * lf) / (k2 * vi) * vy - (cf * lf * lf + cr * lr * lr) / (k2 * vi) * r + cf * lf / k2 * d[i]
            vy += hs * dvy; r += hs * dr
        out[i] = r
    return out


def mask(P):
    return P['v'] > 1.0


def resid(p, data):
    return np.concatenate([(simulate(P, p) - P['r'])[mask(P)] for P in data])


def static_car(P):
    d = actuate(P['t'], P['delta'], 0.04, 0.02); geo = P['v'] * np.tan(d) / L
    return geo * car_g(P['v'], (d < 0).astype(int))


def static_K(P, K, cR, T=0.04, tau=0.02):
    d = actuate(P['t'], P['delta'], T, tau); d = np.where(d < 0, d * cR, d)
    return P['v'] * np.tan(d) / L / (1 + K * P['v'] ** 2)


def report(name, P, pred):
    m = mask(P); e = (pred - P['r'])[m]; ay = np.abs(P['v'] * P['r'])[m]
    rms = np.sqrt(np.mean(e ** 2)); r2 = 1 - np.sum(e ** 2) / np.sum((P['r'][m] - P['r'][m].mean()) ** 2)
    lo = ay < 3.5
    return f'{name:28s} rms {rms:.3f} rad/s  R^2 {r2:.3f}  (|a_y|<3.5: rms {np.sqrt(np.mean(e[lo] ** 2)):.3f}, >=3.5: {np.sqrt(np.mean(e[~lo] ** 2)):.3f})'


if __name__ == '__main__':
    train = ['rec_1127_2150', 'rec_1127_2203', 'rec_1127_2207', 'rec_1127_2216']; test = 'rec_1128_1350'
    D = [load(b) for b in train]; Pt = load(test)
    fit = least_squares(resid, X0, bounds=(LB, UB), args=(D,), x_scale=np.array([10, 10, 0.01, 0.05, 0.02, 0.1]), max_nfev=200)
    p = fit.x
    cf, cr, k2, lf, T, cR = p; lr = L - lf
    K = (lr * cr - lf * cf) / (L * cf * cr)
    print('fit:', ' '.join(f'{n} {x:.4g}' for n, x in zip(NAMES, p)), f'| understeer K {K:.4f}, lr {lr:.3f}, nfev {fit.nfev}')
    # static K fitted the same way for a fair comparison
    def rs(q, data): return np.concatenate([(static_K(P, q[0], q[1]) - P['r'])[mask(P)] for P in data])
    q = least_squares(rs, [0.05, 0.85], bounds=([-0.05, 0.5], [0.5, 1.2]), args=(D,)).x
    print(f'static fit: K {q[0]:.4f}, c_right {q[1]:.3f}')
    for nm, P in [*zip(train, D), (test + ' (TEST)', Pt)]:
        print(nm)
        print('  ' + report('car table + g_right', P, static_car(P)))
        print('  ' + report('static K (fitted)', P, static_K(P, *q)))
        print('  ' + report('bicycle (fitted)', P, simulate(P, p)))
    np.save('bicycle_fit.npy', p)
