"""Residual breakdown of a run vs GT (moving samples): per bag |e| median, signed lon/lat medians, yaw diff,
and a least-squares fit  lat = a + b*v + c*v*w  ,  lon = a + b*v + c*a_long  (bias / lag / centripetal terms).
    python3 -m locest.resid <run>"""
import glob, os, sys
import numpy as np
L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
run = sys.argv[1]
print('bag   |e|med  lon  lat  dyaw | lat=a+b*v+c*vw (cm, cm/(m/s), cm/(m2/s2)) | lon=a+b*v+c*acc (cm, cm/(m/s) => lag ms, cm/(m/s2))')
for f in sorted(glob.glob(f'{L}/eval/runs/{run}/rec_*_poses.npy')):
    bag = os.path.basename(f)[:13]; P = np.load(f); g = np.load(f'{L}/gt/{bag}_gt.npz'); m = g['valid']
    t, gx, gy, ga = g['t'][m], g['x'][m], g['y'][m], np.unwrap(g['yaw'][m])
    vx, vy = np.gradient(gx, t), np.gradient(gy, t); v = np.hypot(vx, vy); w = np.gradient(ga, t)
    acc = np.gradient(np.convolve(v, np.ones(5) / 5, 'same'), t)
    ex = np.interp(t, P[:, 0], P[:, 1]) - gx; ey = np.interp(t, P[:, 0], P[:, 2]) - gy
    lon = np.cos(ga) * ex + np.sin(ga) * ey; lat = -np.sin(ga) * ex + np.cos(ga) * ey
    da = np.degrees(np.angle(np.exp(1j * (np.interp(t, P[:, 0], np.unwrap(P[:, 4])) - ga))))
    mv = (v > 0.5) & (np.hypot(ex, ey) < 0.5)
    A = np.c_[np.ones(mv.sum()), v[mv], (v * w)[mv]]; cl = np.linalg.lstsq(A, lat[mv], rcond=None)[0] * 100
    B = np.c_[np.ones(mv.sum()), v[mv], acc[mv]]; co = np.linalg.lstsq(B, lon[mv], rcond=None)[0] * 100
    print(f'{bag[9:]}  {np.median(np.hypot(ex,ey)[mv])*100:5.1f} {np.median(lon[mv])*100:+5.1f} {np.median(lat[mv])*100:+5.1f} {np.median(da[mv]):+5.2f} | '
          f'{cl[0]:+5.1f} {cl[1]:+5.1f} {cl[2]:+5.2f} | {co[0]:+5.1f} {co[1]:+5.1f} (={-co[1]*10:+.0f} ms) {co[2]:+5.2f}')
