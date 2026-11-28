"""Gyro (yaw rate about base z) quality: MicroStrain (/microstrain/imu/data_raw) vs Livox Mid-360 (/livox/imu).
    python3 -m locest.imucmp <bag> [<bag> ...]
Reference yaw rate = GT yaw (gt/<bag>_gt.npz) differentiated. NOTE: a GLIM GT fuses the Livox IMU, so for GLIM bags
the reference is not independent of the Livox gyro (it is mostly LiDAR-driven at 10 Hz, but keep it in mind).
"""
import math, os, sys
import numpy as np
from locest.data import load
L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
D2R = math.pi / 180


def box(t_src, w_src, t_q, half):
    c = np.r_[0, np.cumsum(w_src)]; i0 = np.searchsorted(t_src, t_q - half); i1 = np.searchsorted(t_src, t_q + half)
    return (c[i1] - c[i0]) / np.maximum(i1 - i0, 1)


def still_runs(t, v, min_s=1.0):
    s = np.abs(v) < 0.01; d = np.diff(np.r_[0, s.astype(int), 0]); st, en = np.where(d == 1)[0], np.where(d == -1)[0]
    return [(t[a], t[b - 1]) for a, b in zip(st, en) if t[b - 1] - t[a] >= min_s]


def main(bag):
    D = load(bag); g = np.load(os.path.join(L, 'gt', bag + '_gt.npz')); m = g['valid']
    tg, yg = g['t'][m], np.unwrap(g['yaw'][m]); wg = np.gradient(yg, tg)
    od = D['odom']; vw = np.interp(tg, od[:, 0], od[:, 1])
    runs = still_runs(od[:, 0], od[:, 1])
    print(f'== {bag}  ({tg[-1]-tg[0]:.0f} s, still periods: {len(runs)}, {sum(b-a for a,b in runs):.0f} s)')
    print('imu    rate  dt_jit  gap_max | still: bias [deg/s] (spread)  noise raw / 0.1s [deg/s] | moving vs GT: offset [ms]  scale  rms [deg/s] | yaw drift 10 s p95 / end [deg]')
    res = {}
    for name, A in (('ms', D['imu']), ('livox', D.get('imu_livox'))):
        if A is None:
            continue
        t, w = A[:, 0], A[:, 1]; dt = np.diff(t)
        biases, noise, noise10 = [], [], []
        for a, b in runs:
            s = (t > a + 0.2) & (t < b - 0.2)
            if s.sum() < 20: continue
            biases.append(np.mean(w[s])); noise.append(np.std(w[s]))
            n10 = max(1, int(round(0.1 / np.median(dt)))); k = (s.sum() // n10) * n10
            if k >= 3 * n10: noise10.append(np.std(w[s][:k].reshape(-1, n10).mean(1)))
        b0 = biases[0] if biases else 0.0
        # time offset vs GT yaw rate (moving), +: IMU stamps later than GT
        mv = (np.abs(vw) > 0.3) & (tg > t[0] + 1) & (tg < t[-1] - 1)
        best = None
        for off in np.arange(-0.15, 0.1501, 0.005):
            wi = box(t, w, tg[mv] + off, 0.05) - b0
            e = np.sqrt(np.mean((wi - wg[mv]) ** 2))
            if best is None or e < best[1]: best = (off, e)
        off = best[0]; wi = box(t, w, tg[mv] + off, 0.05) - b0
        k_s = np.polyfit(wg[mv], wi, 1)[0]
        # dead reckoning yaw drift with the first still bias
        yi = np.interp(tg, t, np.cumsum(np.r_[0, (w[1:] - b0) * dt]))
        err = (yi - yi[0]) - (yg - yg[0])
        idx = np.searchsorted(tg, tg + 10.0); ok = idx < len(tg)
        d10 = np.abs(err[idx[ok]] - err[ok]) / D2R
        res[name] = dict(t=t, w=w, off=off)
        print(f'{name:6s} {1/np.median(dt):4.0f}  {np.std(dt)*1000:5.2f}ms {dt.max()*1000:5.0f}ms | '
              f'{b0/D2R:+.3f} ({(max(biases)-min(biases))/D2R if len(biases)>1 else 0:.3f})   '
              f'{np.mean(noise)/D2R if noise else float("nan"):.3f} / {np.mean(noise10)/D2R if noise10 else float("nan"):.3f}   | '
              f'{off*1000:+5.0f}      {k_s:.4f}  {best[1]/D2R:5.2f}   | {np.percentile(d10,95):5.2f} / {err[-1]/D2R:+6.2f}')
    if len(res) == 2:   # ms vs livox directly (independent of the GT)
        a, b = res['ms'], res['livox']; tq = np.arange(max(a['t'][0], b['t'][0]) + 1, min(a['t'][-1], b['t'][-1]) - 1, 0.01)
        best = min(((o, np.sqrt(np.mean((box(a['t'], a['w'], tq + o, 0.02) - box(b['t'], b['w'], tq, 0.02)) ** 2))) for o in np.arange(-0.1, 0.1001, 0.002)), key=lambda z: z[1])
        print(f'ms vs livox: time offset {best[0]*1000:+.0f} ms (ms stamps later if +), rms diff {best[1]/D2R:.2f} deg/s')


if __name__ == '__main__':
    for b in sys.argv[1:]:
        main(b)
