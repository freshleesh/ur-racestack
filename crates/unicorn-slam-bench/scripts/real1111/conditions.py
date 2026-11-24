"""Per-scan driving conditions for the failure analysis of the real 1111 localization runs.

At each estimate time t (dataset time + t_ref):
- speed, yaw rate: GT (spline) at V;
- beta: slip angle of the rear axle, atan2(v_y, |v_x|) in V axes (NaN below 1 m/s);
- kappa: longitudinal wheel slip (v_wheel - v_x,rear) / max(|v_wheel|, |v_x,rear|, 1 m/s), with
  v_wheel = /vesc/odom twist.linear.x (dataset spec's definition, with the odometry speed);
- clutter: GT position in the changing area left of the track (map README: x -1..3, y -4..3);
- floor: share of the scan's finite beams inside the floor band (bearing -45..90 deg, < 5 m);
- offmap: share of the scan's beams (outside the floor band, < 30 m) more than 0.2 m off the
  map's occupied cells at the deskewed GT pose (offmap_share);
- roll: body roll against the floor plane (map README: the GLIM frame is tilted, floor
  dz/dx = -21 mm/m, dz/dy = -18 mm/m), from the GT attitude (slerp of the 10 Hz quaternions);
  positive with the left side up.
"""
import json, os
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
import real1111_common as C

FLOOR_N = np.array([0.021, 0.018, 1.0]) / np.linalg.norm([0.021, 0.018, 1.0])

CLUTTER = ((-1.0, 3.0), (-4.0, 3.0))


def scan_floor_share(run):
    d = C.read_usds(os.path.join(C.DATA, 'usds', run + '.usds'))
    sc = d['scans']
    nb = sc['r'].shape[1]
    ang = np.degrees(sc['amin'][0] + np.arange(nb) * sc['ainc'][0])
    band = (ang >= C.FLOOR_BEARING_DEG[0]) & (ang <= C.FLOOR_BEARING_DEG[1])
    r = sc['r']
    fin = np.isfinite(r)
    fb = (fin & band[None, :] & (r < C.FLOOR_RANGE_M)).sum(1) / np.maximum(fin.sum(1), 1)
    return sc['t'].astype(float), fb


def conditions(run, t_rel, t_ref):
    z = np.load(os.path.join(C.RAW, run + '.npz'))
    gt = C.GT(z)
    t = np.clip(t_rel + t_ref, gt.t[0], gt.t[-1])
    vx, vy, w = gt.v_twist(t)
    bx, by = C.BASE_IN_V[0], C.BASE_IN_V[1]
    vrx = vx - w * by
    vry = vy + w * bx
    sp = np.hypot(vx, vy)
    beta = np.degrees(np.arctan2(vry, np.abs(vrx)))
    beta[np.hypot(vrx, vry) < 1.0] = np.nan
    vo, tv = z['vodom'], z['vodom_th']
    vw = np.interp(t, tv, vo[:, 7])
    kappa = (vw - vrx) / np.maximum.reduce([np.abs(vw), np.abs(vrx), np.ones_like(vw)])
    p = gt.v_pose(t)
    clutter = (p[:, 0] >= CLUTTER[0][0]) & (p[:, 0] <= CLUTTER[0][1]) & (p[:, 1] >= CLUTTER[1][0]) & (p[:, 1] <= CLUTTER[1][1])
    ts, fb = scan_floor_share(run)
    floor = np.interp(t_rel, ts, fb)
    rot = Slerp(z['gt_th'], R.from_quat(z['gt'][:, 3:7]))(t).as_matrix()
    y_v = -rot[:, :, 1]  # V = IMU * Rz(pi): y_V = -y_IMU
    roll = np.degrees(np.arcsin(np.clip(y_v @ FLOOR_N, -1, 1)))
    to, om = offmap_share(run)
    offmap = np.interp(t_rel, to, om)
    return dict(speed=sp, yawrate=w, beta=beta, kappa=kappa, v_wheel=vw, v_rear=vrx, clutter=clutter, floor=floor,
                roll=roll, offmap=offmap)


def onset_hazard(t, e, horizon=1.0, thr=0.3):
    """For each scan that is not lost (e <= thr): does the error exceed thr within `horizon` s?"""
    lost = e > thr
    nxt = np.full(len(t), np.inf)
    j = len(t)
    for i in range(len(t) - 1, -1, -1):
        if lost[i]:
            j = i
        nxt[i] = t[j] - t[i] if j < len(t) else np.inf
    ok = ~lost
    return ok, ok & (nxt <= horizon)


def offmap_share(run, thr=0.2, rmax=30.0):
    """Per scan: share of the finite beams outside the floor band (range < rmax) whose endpoint,
    placed with the deskewed GT (each beam at its own time, linear interpolation of the 100 Hz
    truth in the .usds), lies more than `thr` from the nearest occupied map cell. It measures how
    well a scan can match the map at the true pose (map README residuals). Cached on disk."""
    cache = os.path.join(C.DATA, 'cond_cache', run + '_offmap.npz')
    if os.path.exists(cache):
        z = np.load(cache)
        return z['t'], z['share']
    from scipy.ndimage import distance_transform_edt
    st, org, res = C.load_map()
    h, w = st.shape
    dist = distance_transform_edt(st != 1) * res  # metres to the nearest occupied cell centre
    d = C.read_usds(os.path.join(C.DATA, 'usds', run + '.usds'))
    sc, tr = d['scans'], d['truth']
    l2b = np.array(d['meta']['laser_to_base'])
    nb = sc['r'].shape[1]
    ang = sc['amin'][0] + np.arange(nb) * sc['ainc'][0]
    angd = np.degrees(ang)
    band = (angd >= C.FLOOR_BEARING_DEG[0]) & (angd <= C.FLOOR_BEARING_DEG[1])
    tinc = float(sc['tinc'][0])
    th_u = np.unwrap(tr[:, 3])
    share = np.full(len(sc), np.nan)
    for k0 in range(0, len(sc), 256):
        blk = sc[k0:k0 + 256]
        tb = blk['t'][:, None] - (nb - 1 - np.arange(nb))[None, :] * tinc
        bx = np.interp(tb, tr[:, 0], tr[:, 1])
        by = np.interp(tb, tr[:, 0], tr[:, 2])
        bt = np.interp(tb, tr[:, 0], th_u)
        lp = C.compose(np.stack([bx, by, bt], axis=-1), l2b)
        r = blk['r'].astype(float)
        ok = np.isfinite(r) & (r < rmax) & ~(band[None, :] & (r < C.FLOOR_RANGE_M))
        px = lp[..., 0] + r * np.cos(lp[..., 2] + ang[None, :])
        py = lp[..., 1] + r * np.sin(lp[..., 2] + ang[None, :])
        with np.errstate(invalid='ignore'):
            ix = np.floor(np.where(ok, px - org[0], 0.0) / res).astype(int)
            iy = h - 1 - np.floor(np.where(ok, py - org[1], 0.0) / res).astype(int)
        inside = ok & (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        dd = np.full(r.shape, np.inf)
        dd[inside] = dist[iy[inside], ix[inside]]
        off = ok & (dd > thr)
        share[k0:k0 + 256] = off.sum(1) / np.maximum(ok.sum(1), 1)
    os.makedirs(os.path.dirname(cache), exist_ok=True)
    t = sc['t'].astype(float)
    np.savez_compressed(cache, t=t, share=share)
    return t, share
