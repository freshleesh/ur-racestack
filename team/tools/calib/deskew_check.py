"""Deskew both LiDARs with the MicroStrain gyro and measure how well consecutive frames register.

    python3 deskew_check.py <rotate_bag> <static_bag> gl5|mid360

Rotation-only deskew (hand rotation: translation is small). For a time model, each frame is
deskewed to its first measurement time, then consecutive frames are ICP-registered; the median
residual over fast-rotation pairs is the score (lower = timing/extrinsics consistent).

GL-5  : beam i time = stamp + c + s * k(i) * dt_beam, s = +1 (index order) or -1 (reverse order)
Mid-360: point time = point.timestamp + c
"""
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot, Slerp
from sensor_msgs.msg import Imu, LaserScan, PointCloud2

R_BASE_MS = Rot.from_euler('xyz', [0.0167, -0.0035, 3.0955]).as_matrix()
R_BASE_GL5 = Rot.from_euler('xyz', [0.0, 0.0, -0.0164]).as_matrix()
R_BASE_LVX = Rot.from_euler('xyz', [0.0112, 0.0111, 0.0]).as_matrix()
PT = np.dtype({'names': ['x', 'y', 'z', 'ts'], 'formats': ['<f4', '<f4', '<f4', '<f8'],
               'offsets': [0, 4, 8, 18], 'itemsize': 26})
rng = np.random.default_rng(0)


def read(path, want):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions('', ''))
    out = {k: [] for k in want}
    types = {'/microstrain/imu/data_raw': Imu, '/scan': LaserScan, '/livox/lidar': PointCloud2}
    while r.has_next():
        topic, raw, _ = r.read_next()
        if topic in want:
            out[topic].append(deserialize_message(raw, types[topic]))
    return out


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def gyro_orientation(imus, bias):
    """Integrate MicroStrain gyro -> Slerp of R_world_ms(t)."""
    t = np.array([stamp(m) for m in imus])
    w = np.array([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for m in imus]) - bias
    rots = [Rot.identity()]
    for k in range(1, len(t)):
        dt = t[k] - t[k - 1]
        rots.append(rots[-1] * Rot.from_rotvec(0.5 * (w[k] + w[k - 1]) * dt))
    wb = w @ R_BASE_MS.T
    return t, Slerp(t, Rot.concatenate(rots)), wb


def deskew(pts, times, t_ref, slerp, R_ms_s):
    """points measured at `times` (sensor frame) -> sensor frame at t_ref (rotation only)."""
    times = np.clip(times, slerp.times[0], slerp.times[-1])
    R_t = slerp(times).as_matrix()                       # world <- ms at each point
    R_ref = slerp([t_ref]).as_matrix()[0]
    # sensor(t_ref) <- sensor(t) = R_ms_s^T R_ref^T R_t R_ms_s
    M = np.einsum('ij,njk->nik', R_ms_s.T @ R_ref.T, R_t) @ R_ms_s
    return np.einsum('nij,nj->ni', M, pts)


def icp_res(src, dst, dim, iters=25):
    tree = cKDTree(dst[:, :dim])
    R, t = np.eye(dim), np.zeros(dim)
    s = src[:, :dim]
    for _ in range(iters):
        d, i = tree.query(s @ R.T + t)
        k = d < np.quantile(d, 0.8)
        A, B = s[k], dst[i[k], :dim]
        ca, cb = A.mean(0), B.mean(0)
        U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
        D = np.eye(dim)
        D[-1, -1] = np.sign(np.linalg.det(Vt.T @ U.T))
        R = Vt.T @ D @ U.T
        t = cb - ca @ R.T
    d, _ = tree.query(s @ R.T + t)
    return np.median(d)


def main(rot, static, which):
    st = read(static, ['/microstrain/imu/data_raw'])['/microstrain/imu/data_raw']
    bias = np.mean([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for m in st], axis=0)
    topic = '/scan' if which == 'gl5' else '/livox/lidar'
    D = read(rot, ['/microstrain/imu/data_raw', topic])
    tg, slerp, wb = gyro_orientation(D['/microstrain/imu/data_raw'], bias)
    frames = D[topic]

    def rate_at(t):                                      # |w| (base) at time t
        return np.interp(t, tg, np.linalg.norm(wb, axis=1))

    if which == 'gl5':
        R_ms_s = R_BASE_MS.T @ R_BASE_GL5
        n = len(frames[0].ranges)
        fov = frames[0].angle_max - frames[0].angle_min
        dt_beam = 0.025 / (n * 2 * math.pi / fov)          # 25 ms per revolution, 270 deg of it measured
        data = []
        for m in frames:
            r = np.array(m.ranges)
            a = m.angle_min + np.arange(n) * m.angle_increment
            ok = np.isfinite(r) & (r > 0.15) & (r < 8)
            p = np.c_[r * np.cos(a), r * np.sin(a), np.zeros(n)]
            data.append((stamp(m), np.nonzero(ok)[0], p[ok]))
        # pairs with fast YAW rotation (2D scans cannot represent roll/pitch)
        wz = lambda t: abs(np.interp(t, tg, wb[:, 2]))
        rp = lambda t: np.interp(t, tg, np.hypot(wb[:, 0], wb[:, 1]))
        pairs = [k for k in range(1, len(data))
                 if wz(data[k][0]) > 1.0 and rp(data[k][0]) < 0.3 * wz(data[k][0])
                 and len(data[k][2]) > 300 and len(data[k - 1][2]) > 300]
        pairs = list(rng.choice(pairs, min(120, len(pairs)), replace=False))
        print(f'GL-5: {len(pairs)} fast-yaw scan pairs, dt_beam {dt_beam*1e6:.2f} us, '
              f'measured span {dt_beam*n*1000:.1f} ms')

        def score(sdir, c, skew=True):
            res = []
            for k in pairs:
                out = []
                for t0, idx, p in (data[k - 1], data[k]):
                    order = idx if sdir > 0 else (n - 1 - idx)
                    times = t0 + c + order * dt_beam
                    out.append(deskew(p, times, t0 + c, slerp, R_ms_s) if skew else p)
                    out[-1] = (out[-1], t0 + c)
                (pa, ta), (pb, tb) = out
                # bring scan k into scan k-1 time with the gyro too, so ICP only measures shape error
                pb_in_a = deskew(pb, np.full(len(pb), tb), ta, slerp, R_ms_s)
                res.append(icp_res(pb_in_a, pa, 2))
            return np.median(res) * 1000

        # Segment test: register the first and last 30 % of scan k (by beam index) separately onto
        # scan k-1; their yaw difference is the within-scan distortion left after deskewing.
        def icp_yaw(src, dst, iters=30, t_fixed=None, yaw0=0.0, t0=None):
            """2D ICP yaw; with t_fixed, translation is held (rotation-only about the sensor)."""
            tree = cKDTree(dst[:, :2])
            c0, s0 = math.cos(yaw0), math.sin(yaw0)
            R = np.array([[c0, -s0], [s0, c0]])
            t = t_fixed if t_fixed is not None else (np.zeros(2) if t0 is None else t0)
            s = src[:, :2]
            for _ in range(iters):
                d, i = tree.query(s @ R.T + t)
                k = d < max(0.03, np.quantile(d, 0.8))
                A, B = s[k], dst[i[k], :2]
                if t_fixed is None:
                    ca, cb = A.mean(0), B.mean(0)
                else:
                    ca, cb = np.zeros(2), np.zeros(2)
                    B = B - t_fixed
                U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
                Dm = np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))])
                R = Vt.T @ Dm @ U.T
                if t_fixed is None:
                    t = cb - ca @ R.T
            return math.atan2(R[1, 0], R[0, 0]), t

        seg_pairs = [k for k in range(1, len(data))
                     if wz(data[k][0]) > 0.6 and rp(data[k][0]) < 0.35 * wz(data[k][0])
                     and len(data[k][2]) > 600 and len(data[k - 1][2]) > 300]
        print(f'segment test on {len(seg_pairs)} yaw pairs (|wz| > 0.6 rad/s)')

        # Undistorted reference: median GL-5 scan from the static bag (same room, car at rest).
        sst = read(static, ['/scan'])['/scan']
        Rs = np.array([list(m.ranges) for m in sst], dtype=float)
        Rs[~np.isfinite(Rs)] = np.nan
        with np.errstate(all='ignore'):
            rs = np.nanmedian(Rs, axis=0)
        a_all = frames[0].angle_min + np.arange(n) * frames[0].angle_increment
        okr = np.isfinite(rs) & (rs > 0.15) & (rs < 8)
        A_ref = np.c_[rs[okr] * np.cos(a_all[okr]), rs[okr] * np.sin(a_all[okr])]

        # gyro-predicted sensor yaw (relative to the first rotate-bag scan) as ICP initial guess
        def gyro_yaw(t, tref):
            t = float(np.clip(t, slerp.times[0], slerp.times[-1]))
            tref = float(np.clip(tref, slerp.times[0], slerp.times[-1]))
            Rr =R_ms_s.T @ slerp([tref]).as_matrix()[0].T @ slerp([t]).as_matrix()[0] @ R_ms_s
            return math.atan2(Rr[1, 0], Rr[0, 0])

        tfirst = data[0][0]
        Bfirst = data[0][2]
        best0 = None
        for y in np.radians(np.arange(0, 360, 10)):
            yy, tt = icp_yaw(Bfirst, A_ref, yaw0=y)
            Rm = np.array([[math.cos(yy), -math.sin(yy)], [math.sin(yy), math.cos(yy)]])
            res = np.median(cKDTree(A_ref).query(Bfirst[:, :2] @ Rm.T + tt)[0])
            if best0 is None or res < best0[0]:
                best0 = (res, yy, tt)
        print(f'  first rotate scan vs static ref: yaw {math.degrees(best0[1]):+.1f} deg, '
              f'median residual {best0[0]*100:.1f} cm')

        def seg_err(sdir, c, skew=True):
            errs = []
            for k in seg_pairs:
                t0b, ib, pb = data[k]
                ob = ib if sdir > 0 else (n - 1 - ib)
                ref = t0b + c
                A = A_ref
                B = deskew(pb, t0b + c + ob * dt_beam, ref, slerp, R_ms_s) if skew else pb
                lo, hi = ib < np.quantile(ib, 0.3), ib > np.quantile(ib, 0.7)
                if lo.sum() < 100 or hi.sum() < 100:
                    continue
                y_init = best0[1] + gyro_yaw(ref, tfirst + c)
                y_full, t_full = icp_yaw(B, A, yaw0=y_init, t0=best0[2])
                d = icp_yaw(B[hi], A, t_fixed=t_full, yaw0=y_full)[0] - \
                    icp_yaw(B[lo], A, t_fixed=t_full, yaw0=y_full)[0]
                d = (d + math.pi) % (2 * math.pi) - math.pi
                errs.append(math.degrees(d) * (1 if np.interp(t0b, tg, wb[:, 2]) > 0 else -1))
            e = np.array(errs)
            return np.median(e), np.median(np.abs(e))

        exp = [math.degrees(abs(np.interp(data[k][0], tg, wb[:, 2]))) * 0.7 * n * dt_beam * 0.5 * 2 / 2
               for k in seg_pairs]
        print(f'  expected raw distortion between segment centres (|wz| * 13 ms): median {np.median(exp):.3f} deg')
        # sensitivity check: deskew with a deliberately 10x too long beam time
        dtb = dt_beam
        dt_beam = 10 * dtb
        e10 = seg_err(+1, -0.043)
        dt_beam = dtb
        print(f'  sanity (10x beam time, should be ~ -9x expected): signed {e10[0]:+.3f} deg')
        e0 = seg_err(+1, -0.043, skew=False)
        print(f'  no deskew        : signed {e0[0]:+.3f} deg, |err| {e0[1]:.3f} deg  '
              f'(expected ~ w * 13 ms between segment centres)')
        for sdir in (+1, -1):
            row = [(seg_err(sdir, c), c) for c in np.arange(-0.065, -0.0199, 0.0075)]
            print(f'  beam order {"+" if sdir > 0 else "-"}: ' +
                  ' '.join(f'{c*1000:+.0f}:{v[0]:+.3f}/{v[1]:.3f}' for v, c in row))
    else:
        R_ms_s = R_BASE_MS.T @ R_BASE_LVX
        data = []
        for m in frames:
            a = np.frombuffer(m.data, dtype=PT)
            p = np.c_[a['x'], a['y'], a['z']].astype(np.float64)
            ok = np.isfinite(p).all(1) & (np.linalg.norm(p, axis=1) > 0.5) & (np.linalg.norm(p, axis=1) < 15)
            sel = np.nonzero(ok)[0]
            sel = rng.choice(sel, min(6000, len(sel)), replace=False)
            data.append((a['ts'][sel] * 1e-9, p[sel]))
        pairs = [k for k in range(1, len(data)) if rate_at(data[k][0].mean()) > 0.8]
        pairs = list(rng.choice(pairs, min(40, len(pairs)), replace=False))
        print(f'Mid-360: {len(pairs)} fast-rotation frame pairs')

        def score(c, skew=True):
            res = []
            for k in pairs:
                (ta, pa), (tb, pb) = data[k - 1], data[k]
                ra = ta.min() + c
                da = deskew(pa, ta + c, ra, slerp, R_ms_s) if skew else pa
                db = deskew(pb, tb + c, ra, slerp, R_ms_s) if skew else \
                    deskew(pb, np.full(len(pb), tb.min() + c), ra, slerp, R_ms_s)
                res.append(icp_res(db, da, 3))
            return np.median(res) * 1000

        print(f'  no deskew (frame-level gyro only)  : {score(-0.0023, skew=False):.2f} mm')
        row = [(score(c), c) for c in np.arange(-0.020, 0.0201, 0.004)]
        best = min(row)
        print('  per-point deskew, offset c: ' + ' '.join(f'{c*1000:+.0f}:{v:.2f}' for v, c in row) +
              f'  -> best c {best[1]*1000:+.0f} ms ({best[0]:.2f} mm)')


if __name__ == '__main__':
    main(*sys.argv[1:4])
