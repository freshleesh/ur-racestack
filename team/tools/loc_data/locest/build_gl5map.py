"""2D wall map from the GL-5 scans of the mapping bag (rec_1121_1425) placed at the GLIM trajectory poses (gt/<bag>_gt.npz).
Same sensor and height as during localization => thin, exact wall faces (the GLIM wall band is 10-20 cm thick).
    python3 -m locest.build_gl5map [res=0.025] [min_hits=3]      -> cache/gl5map_1425.npz (points of occupied cells)"""
import math, os, sys
import numpy as np
from locest.data import load
from locest.estimator import Estimator, Params
L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

def main(res=0.025, min_hits=3, bag='rec_1121_1425'):
    D = load(bag); g = np.load(f'{L}/gt/{bag}_gt.npz'); m = g['valid']
    t, x, y, yw = g['t'][m], g['x'][m], g['y'][m], np.unwrap(g['yaw'][m])
    gp = lambda tq: (np.interp(tq, t, x), np.interp(tq, t, y), np.interp(tq, t, yw))
    est = Estimator(None, D['laser'], (0, 0, 0), params=Params(beam_step=1, max_range=8.0))
    pts = []
    for s in D['scans']:
        t1 = s[0] + s[1] * (len(s[4]) - 1)
        if not (t[0] < s[0] and t1 < t[-1]): continue
        est.hist = [(tq, *gp(tq)) for tq in np.linspace(s[0] - 0.01, t1 + 0.01, 6)]   # deskew with the GLIM motion
        _, px, py = est.scan_points(*s); X = gp(t1); c, sn = math.cos(X[2]), math.sin(X[2])
        pts.append(np.c_[X[0] + c * px - sn * py, X[1] + sn * px + c * py])
    P = np.concatenate(pts); o = P.min(0) - 2
    ij = np.floor((P - o) / res).astype(int); key, cnt = np.unique(ij, axis=0, return_counts=True)
    occ = key[cnt >= min_hits]
    cells = o + (occ + 0.5) * res
    np.savez(f'{L}/cache/gl5map_1425.npz', cells=cells, res=res)
    print(f'scans {len(pts)}, points {len(P)}, occupied cells {len(occ)} (res {res} m, >= {min_hits} hits)')

if __name__ == '__main__':
    main(*(float(a) if i == 0 else int(a) for i, a in enumerate(sys.argv[1:])))
