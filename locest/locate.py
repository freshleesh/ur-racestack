"""Run locest offline on any bag without a reference: global start pose by grid search on the first scans, then the
causal estimator. Writes eval/runs/<run>/<bag>_poses.npy and prints the per-scan inliers.
    LOCEST_BAGS=~/bags/tests LOCEST_MAPD=... LOCEST_MAP=cells:<name> python3 -m locest.locate <bag> <run>"""
import json, math, os, sys
import numpy as np
from locest import run as R
from locest.calib import register
from locest.data import load
from locest.estimator import Estimator, Params

def global_init(F, D, t_start):
    est = Estimator(F, D['laser'], (0, 0, 0), params=Params(deskew=False, beam_step=4))
    sc = [s for s in D['scans'] if s[0] >= t_start][:3]
    P = [est.scan_points(*s)[1:] for s in sc]
    px = np.concatenate([p[0] for p in P]); py = np.concatenate([p[1] for p in P])
    xs = np.arange(F.ox + 0.5, F.ox + F.W * F.res - 0.5, 0.25); ys = np.arange(F.oy + 0.5, F.oy + F.H * F.res - 0.5, 0.25)
    X, Y = np.meshgrid(xs, ys); X, Y = X.ravel(), Y.ravel()
    d, _, _ = F.query(X, Y); keep = d > 0.15; X, Y = X[keep], Y[keep]
    sub = np.random.default_rng(0).choice(len(px), min(150, len(px)), replace=False)
    best = []
    for a in np.radians(np.arange(0, 360, 8)):
        c, s = math.cos(a), math.sin(a)
        qx = X[:, None] + c * px[sub] - s * py[sub]; qy = Y[:, None] + s * px[sub] + c * py[sub]
        dd, _, _ = F.query(qx.ravel(), qy.ravel()); sc_ = np.mean(dd.reshape(qx.shape) < 0.08, 1)
        i = np.argsort(sc_)[-5:]; best += [(sc_[j], X[j], Y[j], a) for j in i]
    best.sort(reverse=True); out = None
    for _, x, y, a in best[:25]:
        Xr, inl, _ = register(F, px, py, (x, y, a), iters=25)
        if out is None or inl > out[1]: out = (Xr, inl)
    return tuple(out[0]), out[1]

def main(bag, run, *sets):
    D = load(bag); F = R.load_field(); prm = Params()
    for kv in sets:                                   # key=value Params overrides, e.g. vis=1 vis_dilate=2
        k, v = kv.split('='); setattr(prm, k, type(getattr(prm, k))(v))
    imu, odom, scans = D['imu'], D['odom'], D['scans']
    init = os.environ.get('LOCEST_INIT')          # "t,x,y,yaw": start there instead of a global search
    if init:
        ti, xi, yi, ai = (float(v) for v in init.split(','))
        k0 = int(np.searchsorted([sc[0] for sc in scans], ti))
        X0, inl0, t_start = (xi, yi, ai), 1.0, scans[k0][0]
    # try several start times (the car may be moving / in a symmetric spot), keep the best global fit
    best = None
    for k in ([] if init else range(0, min(len(scans), 400), 40)):
        Xk, ik = global_init(F, D, scans[k][0])
        if best is None or ik > best[1]:
            best = (Xk, ik, scans[k][0])
        if ik > 0.9:
            break
    if not init:
        X0, inl0, t_start = best
    est = Estimator(F, D['laser'], X0, params=prm)
    still = (imu[:, 0] >= t_start) & (imu[:, 0] < t_start + 1.0)
    vs = np.interp(imu[still, 0], odom[:, 0], odom[:, 1])
    if still.any() and np.all(np.abs(vs) < 0.05): est.b = float(np.median(imu[still, 1]))
    if prm.gyro_bias >= 0: est.b = math.radians(prm.gyro_bias)
    imu = imu[imu[:, 0] >= t_start]
    tr = np.array([s[0] + s[1] * (len(s[4]) - 1) for s in scans]); k = 0; out = []
    for t, w in imu:
        est.predict(t, w, float(np.interp(t, odom[:, 0], odom[:, 1])))
        while k < len(scans) and tr[k] <= t:
            est.update(scans[k]); k += 1
        out.append((t, est.X[0], est.X[1], 0.0, est.X[2], t))
    d = os.path.join(R.L, 'eval', 'runs', run); os.makedirs(d, exist_ok=True)
    np.save(os.path.join(d, bag + '_poses.npy'), np.array(out))
    lg = np.array([(l[0], l[1]) for l in est.log]) if est.log and len(est.log[0]) > 1 else None
    if lg is not None: np.save(os.path.join(d, bag + '_inl.npy'), lg)
    print(json.dumps({'bag': bag, 'start': [round(v, 3) for v in X0], 'start_inlier': round(inl0, 2), 'scans': est.stats['scans'],
                      'rejected': est.stats['rejected'], 'inlier_med': round(float(np.median(lg[:, 1])), 3) if lg is not None else None}))

if __name__ == '__main__':
    main(*sys.argv[1:])
