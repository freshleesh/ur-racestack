"""Offline causal replay of locest on a 1127 bag with a pluggable map field; logs per scan what the gate study needs.
    python3 curvemap/replay.py <bag> [--map cells:n1127m_e2] [--set k=v ...] [--out name]
Per scan: t_ref, pred pose X0, final X, inlier ratio, plus per-point d at X0 and at X (subsampled) for gate sizing.
Start = first /locest/odometry pose of the car (cache/<bag>_locodom.npy), gyro bias from the still start.
"""
import argparse, math, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from locest.data import load
from locest.estimator import Estimator, Params, wrap
from locest.field import DistanceField
from curvemap import locodom
from curvemap.curve_est import CurveEstimator, CurveParams

L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def make_field(spec):
    if spec.startswith('cells:'):
        Z = np.load(os.path.join(L, 'cache', f'map_{spec[6:]}.npz'))
        return DistanceField.from_cells(Z['cells'], float(Z['res']))
    if spec.startswith('curve:') or spec.startswith('curveE:'):     # curveE: old Euclidean-to-sample field
        from curvemap.curvefield import CurveField
        return CurveField.load(os.path.join(L, 'curvemap', 'out', spec.split(':', 1)[1] + '.npz'), proj=spec.startswith('curve:'))
    raise ValueError(spec)


def make_logest(base):
  class LogEst(base):
      """records d of every used point at the predicted pose X0 and at the final pose"""
      def update(self, scan):
          t0, dti, amin, ainc, rng = scan
          t_ref, px, py = self.scan_points(t0 + self.p.scan_dt, dti, amin, ainc, rng)
          X0 = self.pose_at(t_ref) if self.hist else None
          ok = super().update(scan)
          if X0 is not None and len(px) >= 30 and self.log and abs(self.log[-1][0] - t_ref) < 1e-9:
              X = self.pose_at(t_ref)
              d0 = self._d(X0, px, py); d1 = self._d(X, px, py)
              self.rec.append((t_ref, *X0, *X, self.log[-1][1], ok))
              self.pts.append(np.c_[np.full(len(px), len(self.rec) - 1), d0, d1])
              if self.keep_pts and len(self.rec) % self.keep_pts == 0:     # map-frame points at the final pose (curve refit)
                  c, s = math.cos(X[2]), math.sin(X[2])
                  self.mpts.append(np.c_[X[0] + c * px - s * py, X[1] + s * px + c * py,
                                         np.full(len(px), X[0] + c * self.lx - s * self.ly), np.full(len(px), X[1] + s * self.lx + c * self.ly), np.full(len(px), len(self.rec) - 1)])
          return ok

      def _d(self, X, px, py):
          c, s = math.cos(X[2]), math.sin(X[2])
          return self.f.query(X[0] + c * px - s * py, X[1] + s * px + c * py)[0]

  return LogEst


def run(bag, field_spec, ov, keep_pts=2):
    D = load(bag); F = make_field(field_spec)
    curve = field_spec.startswith('curve')
    A = locodom.load(bag)
    imu, odom, scans = D['imu'], D['odom'], D['scans']
    t_start = A[0, 0]
    X0 = A[0, 1:4]
    prm = (CurveParams if curve else Params)(**{'min_range': 0.3, **ov})
    est = make_logest(CurveEstimator if curve else Estimator)(F, D['laser'], X0, params=prm)
    est.rec = []; est.pts = []; est.mpts = []; est.keep_pts = keep_pts
    # gyro bias: IMU samples before the wheels first move (car standing still)
    mv = odom[np.abs(odom[:, 1]) > 0.05, 0]; t_mv = mv[0] if len(mv) else imu[-1, 0]
    st = (imu[:, 0] < t_mv - 0.2) & (imu[:, 0] > t_mv - 30)
    est.b = float(np.median(imu[st, 1])) if st.sum() > 50 else 0.0
    imu = imu[imu[:, 0] >= t_start]
    tr = np.array([s[0] + prm.scan_dt + s[1] * (len(s[4]) - 1) for s in scans]); order = np.argsort(tr)
    k = int(np.searchsorted(tr[order], t_start))
    out = []; tc = []
    for t, w in imu:
        est.predict(t, w, float(np.interp(t, odom[:, 0], odom[:, 1])))
        while k < len(order) and tr[order[k]] <= t:
            c0 = time.perf_counter(); est.update(scans[order[k]]); tc.append(time.perf_counter() - c0); k += 1
        out.append((t, *est.X))
    return dict(poses=np.array(out), rec=np.array(est.rec), pts=np.concatenate(est.pts), car=A,
                ms=np.array(tc) * 1000, mpts=np.concatenate(est.mpts) if est.mpts else np.zeros((0, 5)), stats=est.stats, laser=np.array(D['laser']), bias=est.b)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('--map', default='cells:n1127m_e2')
    ap.add_argument('--set', nargs='*', default=[]); ap.add_argument('--out'); ap.add_argument('--keep', type=int, default=2)
    a = ap.parse_args()
    ov = {}
    for kv in a.set:
        kk, v = kv.split('='); cur = getattr(CurveParams(), kk)
        ov[kk] = (v.lower() in ('1', 'true')) if isinstance(cur, bool) else type(cur)(v)
    R = run(a.bag, a.map, ov, keep_pts=a.keep)
    os.makedirs(os.path.join(L, 'curvemap', 'runs'), exist_ok=True)
    f = os.path.join(L, 'curvemap', 'runs', (a.out or a.map.replace(':', '_')) + f'_{a.bag}.npz')
    np.savez(f, **{k: v for k, v in R.items() if k != 'stats'}, scans=R['stats']['scans'], rejected=R['stats']['rejected'])
    print(f, R['stats'], 'bias deg/s %.3f' % math.degrees(R['bias']), 'ms med %.1f p95 %.1f' % (np.median(R['ms']), np.percentile(R['ms'], 95)))
