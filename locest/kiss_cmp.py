"""Candidate runs vs the KISS reference (gt/<bag>_gt.npz from kiss_ref) + an independent judge: GL-5 scan fit
(share of beams within 3 cm of the GLIM wall band) at each trajectory's pose.
    LOCEST_MAPD=... python3 -m locest.kiss_cmp <bag> <run> [<run> ...]"""
import math, os, sys
import numpy as np
from locest import run as R
from locest.data import load
from locest.estimator import Estimator, Params
from locest.field import DistanceField
L = R.L

def fit_at(F, D, traj, step=4):
    """traj: (t, x, y, yaw unwrapped) arrays -> per scan (t, inlier share), deskewed with the trajectory itself"""
    t, x, y, yw = traj
    est = Estimator(F, D['laser'], (0, 0, 0), params=Params(beam_step=2, max_range=8.0))
    out = []
    for s in D['scans'][::step]:
        t1 = s[0] + s[1] * (len(s[4]) - 1)
        if not (t[0] < s[0] - 0.02 and t1 + 0.02 < t[-1]): continue
        est.hist = [(tq, np.interp(tq, t, x), np.interp(tq, t, y), np.interp(tq, t, yw)) for tq in np.linspace(s[0] - 0.01, t1 + 0.01, 6)]
        _, px, py = est.scan_points(*s)
        X = (np.interp(t1, t, x), np.interp(t1, t, y), np.interp(t1, t, yw)); c, sn = math.cos(X[2]), math.sin(X[2])
        d, _, _ = F.query(X[0] + c * px - sn * py, X[1] + sn * px + c * py)
        out.append((t1, float(np.mean(d < 0.03))))
    return np.array(out)

def main(bag, *runs):
    D = load(bag); g = np.load(os.path.join(L, 'gt', bag + '_gt.npz'))
    t, x, y, yw = g['t'], g['x'], g['y'], np.unwrap(g['yaw'])
    v = np.interp(t, D['odom'][:, 0], D['odom'][:, 1]); mov = np.abs(v) > 0.3
    F = DistanceField.from_pcd(os.path.join(R.MAPD, 'glim', os.path.basename(os.path.normpath(R.MAPD)) + '.pcd'))
    fk = fit_at(F, D, (t, x, y, yw))
    print(f'{"KISS":14s} fit med {np.median(fk[:,1]):.3f} p5 {np.percentile(fk[:,1],5):.3f}')
    for r in runs:
        A = np.load(os.path.join(L, 'eval', 'runs', r, bag + '_poses.npy'))
        ta, ya = A[:, 0], np.unwrap(A[:, 4])
        sel = (t > ta[0] + 1.0) & (t < ta[-1])
        ex, ey = np.interp(t, ta, A[:, 1]) - x, np.interp(t, ta, A[:, 2]) - y
        c, s = np.cos(yw), np.sin(yw); lon, lat = c * ex + s * ey, -s * ex + c * ey
        eyw = np.degrees(np.interp(t, ta, ya) - yw); eyw = (eyw + 180) % 360 - 180
        m = sel & mov; e = np.hypot(lon, lat)[m]
        fr = fit_at(F, D, (ta, A[:, 1], A[:, 2], ya))
        # speed bins
        vb = [f'{lo}-{hi}:{np.median(e[(np.abs(v[m])>=lo)&(np.abs(v[m])<hi)])*100:.0f}' for lo, hi in ((0.3, 2), (2, 4), (4, 9))
              if np.any((np.abs(v[m])>=lo)&(np.abs(v[m])<hi))]
        print(f'{r:14s} |d| med {np.median(e)*100:4.1f} p95 {np.percentile(e,95)*100:5.1f} max {e.max()*100:5.1f} cm  '
              f'lon {np.median(lon[m])*100:+5.1f}±{np.median(np.abs(lon[m]-np.median(lon[m])))*100:4.1f}  '
              f'lat {np.median(lat[m])*100:+5.1f}±{np.median(np.abs(lat[m]-np.median(lat[m])))*100:4.1f}  '
              f'yaw p95 {np.percentile(np.abs(eyw[m]),95):.2f}°  >30cm {np.mean(e>0.3)*100:.1f}%  '
              f'v(m/s):cm {" ".join(vb)}  fit med {np.median(fr[:,1]):.3f} p5 {np.percentile(fr[:,1],5):.3f}', flush=True)
        np.savez(os.path.join(L, 'eval', 'runs', r, bag + '_cmp.npz'), t=t[m], lon=lon[m], lat=lat[m], yaw=eyw[m], x=x[m], y=y[m], v=v[m], fit_r=fr, fit_k=fk)

if __name__ == '__main__':
    main(*sys.argv[1:])
