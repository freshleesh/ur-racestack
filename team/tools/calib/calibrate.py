"""GL-5 (2D) <-> Mid-360 (3D) extrinsic calibration from a stationary snapshot.

    python3 calib/calibrate.py calib/snapshot1.npz [calib/snapshot2.npz ...]

1. Ground plane (RANSAC) in the Mid-360 cloud -> Mid-360 height, roll, pitch.
2. Level the cloud (frame L: z up from the ground, x/y/yaw = Mid-360's own).
3. For each candidate GL-5 height, slice L around that height and 2D-ICP the GL-5 scan
   onto the slice (yaw multi-start). Best inlier score -> GL-5 x, y, z, yaw in L.
GL-5 roll/pitch are assumed 0 (scan plane parallel to the ground).
"""
import math
import sys

import numpy as np
from scipy.spatial import cKDTree

rng = np.random.default_rng(0)


# ---------------------------------------------------------------- ground plane
def fit_ground(cloud):
    # Mid-360 sees down to only -7 deg, so the floor appears >~1.5 m away; points close to
    # the sensor below it are the car's own body/mount plate, not the floor.
    d = np.linalg.norm(cloud[:, :2], axis=1)
    P = cloud[(d > 1.0) & (d < 8.0) & (cloud[:, 2] < -0.05)]
    # The floor is the LOWEST horizontal surface; wall/furniture bottoms otherwise win RANSAC.
    P = P[P[:, 2] < np.percentile(P[:, 2], 3) + 0.06]
    best = (0, None)
    for _ in range(600):
        s = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        if n[2] < 0:
            n = -n
        if n[2] < math.cos(math.radians(30)):          # ground within 30 deg of sensor z
            continue
        dist = P @ n - s[0] @ n
        inl = np.abs(dist) < 0.02
        if inl.sum() > best[0]:
            best = (inl.sum(), inl)
    Q = P[best[1]]
    c = Q.mean(axis=0)
    _, _, vt = np.linalg.svd(Q - c)                    # least-squares refine
    n = vt[2] if vt[2][2] > 0 else -vt[2]
    h = -(c @ n)                                       # sensor origin height above plane
    return n, h, len(Q), len(P)


def level_rotation(n):
    """Rotation R with R @ n = +z and no yaw change (roll/pitch only)."""
    roll = math.atan2(n[1], n[2])
    pitch = math.atan2(-n[0], math.hypot(n[1], n[2]))
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    R = Ry @ Rx                                        # sensor -> leveled
    return R, roll, pitch


# ---------------------------------------------------------------- 2D ICP
def rot2(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s], [s, c]])


def icp2d(src, tree, dst, yaw0, iters=40, trim=0.7):
    R, t = rot2(yaw0), np.zeros(2)
    for _ in range(iters):
        cur = src @ R.T + t
        dd, ii = tree.query(cur)
        keep = dd <= np.quantile(dd, trim)
        A, B = src[keep], dst[ii[keep]]
        ca, cb = A.mean(0), B.mean(0)
        U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
        Rn = (U @ Vt).T
        if np.linalg.det(Rn) < 0:
            Vt[1] *= -1
            Rn = (U @ Vt).T
        R, t = Rn, cb - ca @ Rn.T
    cur = src @ R.T + t
    dd, _ = tree.query(cur)
    return R, t, dd


def score(dd, tol=0.04):
    inl = dd < tol
    return inl.mean(), (dd[inl].mean() if inl.any() else 1.0)


def main(paths):
    for path in paths:
        D = np.load(path)
        r, a, cloud = D['ranges'], D['angles'], D['cloud']
        ok = np.isfinite(r) & (r > 0.15) & (r < 8.0)
        gl5 = np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]

        n, h, ninl, ncand = fit_ground(cloud)
        Rl, roll, pitch = level_rotation(n)
        L = cloud @ Rl.T
        L[:, 2] += h                                    # z = height above ground
        L = L[np.linalg.norm(L[:, :2], axis=1) > 0.45]  # drop hits on the car itself
        print(f'\n=== {path}')
        print(f'Mid-360 ground: {ninl}/{ncand} inliers, height {h:.3f} m, '
              f'roll {math.degrees(roll):+.2f} deg, pitch {math.degrees(pitch):+.2f} deg')

        src = gl5[rng.choice(len(gl5), min(500, len(gl5)), replace=False)]
        results = []
        for z in np.arange(0.04, h + 0.25, 0.02):
            sl = L[np.abs(L[:, 2] - z) < 0.015][:, :2]
            sl = sl[np.linalg.norm(sl, axis=1) < 9.0]
            if len(sl) < 300:
                continue
            tree = cKDTree(sl)
            best = None
            for y0 in np.radians(np.arange(0, 360, 15)):
                R, t, dd = icp2d(src, tree, sl, y0, iters=25)
                sc = score(dd)
                if best is None or sc[0] > best[0][0]:
                    best = (sc, R, t)
            results.append((z, *best))
        results.sort(key=lambda x: -x[1][0])
        print(' top heights (z, inlier ratio @4cm, mean inlier err):')
        for z, sc, R, t in results[:5]:
            print(f'   z={z:.2f}  {sc[0]:.3f}  {sc[1]*100:.1f} cm  '
                  f'x={t[0]:+.3f} y={t[1]:+.3f} yaw={math.degrees(math.atan2(R[1,0],R[0,0])):+.1f}')

        # refine around the best height with all points and a finer z step
        z0, _, R0, t0 = results[0]
        fine = []
        for z in np.arange(z0 - 0.03, z0 + 0.031, 0.005):
            sl = L[np.abs(L[:, 2] - z) < 0.01][:, :2]
            if len(sl) < 300:
                continue
            tree = cKDTree(sl)
            R, t, dd = icp2d(gl5, tree, sl, math.atan2(R0[1, 0], R0[0, 0]), iters=60, trim=0.8)
            fine.append((score(dd), z, R, t))
        fine.sort(key=lambda x: -x[0][0])
        (ratio, err), z, R, t = fine[0]
        yaw = math.atan2(R[1, 0], R[0, 0])
        print(f'RESULT (in leveled Mid-360 frame L): GL-5 x={t[0]:+.3f} y={t[1]:+.3f} '
              f'z={z:.3f} (above ground) yaw={math.degrees(yaw):+.2f} deg | '
              f'inliers {ratio*100:.1f}% mean err {err*100:.1f} cm')
        np.savez(path.replace('.npz', '_result.npz'), gl5_xy=t, gl5_z=z, gl5_yaw=yaw,
                 mid_h=h, mid_roll=roll, mid_pitch=pitch, ratio=ratio, err=err)


if __name__ == '__main__':
    main(sys.argv[1:] or ['calib/snapshot1.npz'])
