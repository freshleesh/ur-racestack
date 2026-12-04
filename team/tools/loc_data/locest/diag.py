"""Error vs time of a run against GT (first N seconds), plus estimator meta.  python3 -m locest.diag <run> <bag> [N]"""
import json, os, sys
import numpy as np
L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
run, bag = sys.argv[1], sys.argv[2]; N = float(sys.argv[3]) if len(sys.argv) > 3 else 30
P = np.load(f'{L}/eval/runs/{run}/{bag}_poses.npy'); g = np.load(f'{L}/gt/{bag}_gt.npz')
S = json.load(open(f'{L}/out/{bag}.json')); Z = np.load(f'{L}/out/{bag}.npz')
t0 = g['t'][0]
for tt in np.arange(t0, t0 + N, 1.0):
    i = np.argmin(np.abs(g['t'] - tt))
    px = np.interp(g['t'][i], P[:, 0], P[:, 1]); py = np.interp(g['t'][i], P[:, 0], P[:, 2]); pa = np.interp(g['t'][i], P[:, 0], np.unwrap(P[:, 4]))
    dyaw = np.degrees((pa - g['yaw'][i] + np.pi) % (2 * np.pi) - np.pi)
    v = np.interp(g['t'][i] - S['start'], Z['t'], Z['v']); yr = np.interp(g['t'][i] - S['start'], Z['t'], Z['yaw_rate'])
    print(f"t+{tt - t0:5.1f}s  err {np.hypot(px - g['x'][i], py - g['y'][i]) * 100:6.1f} cm  yaw {dyaw:+6.2f} deg | v {v:4.2f} yaw rate {yr:+.2f}")
