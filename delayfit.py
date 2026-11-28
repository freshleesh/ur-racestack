"""Steering actuator timing from ff runs: wheel angle = first-order lag (tau) of the servo command delayed by T.
Score = how well yaw rate is explained by v tan(delta_act) / L with a free gain per speed bin and turn side
(so the understeer model does not bias the timing). Grid over T, tau; prints the best and the R^2 surface."""
import sys
import numpy as np
from plantdata import load

L = 0.33
BAGS = sys.argv[1:] or ['rec_1127_2150', 'rec_1127_2203', 'rec_1127_2207', 'rec_1127_2216', 'rec_1128_1350']


def actuate(t, delta, T, tau):
    dt = np.median(np.diff(t))
    d = np.interp(t - T, t, delta)
    if tau <= 0:
        return d
    a = dt / (tau + dt); out = np.empty_like(d); y = d[0]
    for i, x in enumerate(d):
        y += a * (x - y); out[i] = y
    return out


def score(data, T, tau):
    X, Y, G = [], [], []
    for P in data:
        da = actuate(P['t'], P['delta'], T, tau)
        geo = P['v'] * np.tan(da) / L
        m = (P['v'] > 1.0) & (np.abs(P['v'] * P['r']) < 3.5)
        vb = np.clip(((P['v'] - 1.0) / 0.5).astype(int), 0, 10)
        side = (da < 0).astype(int)
        X.append(geo[m]); Y.append(P['r'][m]); G.append((vb * 2 + side)[m])
    X, Y, G = np.concatenate(X), np.concatenate(Y), np.concatenate(G)
    res = 0.0
    for g in np.unique(G):
        k = G == g
        c = (X[k] @ Y[k]) / max(X[k] @ X[k], 1e-9)
        res += np.sum((Y[k] - c * X[k]) ** 2)
    return 1 - res / np.sum((Y - Y.mean()) ** 2)


if __name__ == '__main__':
    data = [load(b) for b in BAGS]
    Ts = np.arange(0.0, 0.26, 0.02); taus = np.arange(0.0, 0.31, 0.03)
    S = np.array([[score(data, T, tau) for tau in taus] for T in Ts])
    i, j = np.unravel_index(np.argmax(S), S.shape)
    print('R^2 (rows T [s], cols tau [s])')
    print('  T\\tau ' + ' '.join(f'{x:5.2f}' for x in taus))
    for a, row in zip(Ts, S):
        print(f'  {a:5.2f} ' + ' '.join(f'{x:5.3f}' for x in row))
    print(f'best: T {Ts[i]:.2f} s, tau {taus[j]:.2f} s, R^2 {S[i, j]:.4f}')
    # refine
    Tf = np.arange(max(0, Ts[i] - 0.03), Ts[i] + 0.031, 0.01); tf = np.arange(max(0, taus[j] - 0.04), taus[j] + 0.041, 0.01)
    S2 = np.array([[score(data, T, tau) for tau in tf] for T in Tf]); a, b = np.unravel_index(np.argmax(S2), S2.shape)
    print(f'refined: T {Tf[a]:.2f} s, tau {tf[b]:.2f} s, R^2 {S2[a, b]:.4f}')
    for bg, P in zip(BAGS, data):
        print(f'  {bg}: R^2 at best {score([P], Tf[a], tf[b]):.4f}, at T 0.14 tau 0 {score([P], 0.14, 0):.4f}')
