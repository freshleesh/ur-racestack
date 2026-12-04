#!/usr/bin/env python3
"""Quality of the ground truth (KISS-3D replay, scan-rate corrected poses) per bag.

    python3 check_gt.py [bag ...]          (default: every gt/rec_*_poses.npy)

For each GT pose (10 Hz): GL-5 /scan placed at the GT pose (+ base->gl5_laser from the bag) against the
RAW wall points of the map_1121_1425 GLIM map (wall band 5-30 cm above the floor, no dilation):
fraction of scan points within 10 cm of a wall cell. valid = fit >= 0.7 and KISS converged on that scan.
Also: difference to the live recorded KISS (where the bag has it), KISS per-scan compute stats.
Writes gt/<bag>_gt.npz (t, x, y, yaw, fit, conv, valid) and gt/gt_summary.json.
"""
import glob, json, math, os, sys
import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.ndimage import distance_transform_edt

L = os.path.dirname(os.path.abspath(__file__))
MAPD = os.path.join(L, '..', 'car_mirror', 'maps', 'map_1121_1425', 'glim')
BAGS = '/media/unicorn/T7/bag/2026_11'


def raw_wall_dist():
    meta = yaml.safe_load(open(os.path.join(MAPD, 'map_1121_1425.yaml')))
    res, org = meta['resolution'], meta['origin']
    shape = np.array(__import__('PIL.Image', fromlist=['Image']).open(os.path.join(MAPD, 'map_1121_1425.pgm'))).shape
    raw = open(os.path.join(MAPD, 'map_1121_1425.pcd'), 'rb').read()
    i0 = raw.index(b'DATA binary\n') + 12
    n = int([l.split()[1] for l in raw[:i0].decode().splitlines() if l.startswith('POINTS')][0])
    xyz = np.frombuffer(raw[i0:i0 + n * 16], dtype='<f4').reshape(-1, 4)[:, :3]
    h, e = np.histogram(xyz[:, 2], bins=np.arange(xyz[:, 2].min(), xyz[:, 2].max() + 0.02, 0.02))
    floor = e[np.argmax(h)] + 0.01
    b = xyz[(xyz[:, 2] > floor + 0.05) & (xyz[:, 2] < floor + 0.30)]
    c = ((b[:, 0] - org[0]) / res).astype(int); r = ((b[:, 1] - org[1]) / res).astype(int)
    ok = (r >= 0) & (r < shape[0]) & (c >= 0) & (c < shape[1])
    cnt = np.zeros(shape, np.int32); np.add.at(cnt, (r[ok], c[ok]), 1)
    return distance_transform_edt(cnt < 2) * res, res, org


def read(bag, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    T = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in topics}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(T)))
    out = {t: [] for t in T}
    while r.has_next():
        tp, d, _ = r.read_next()
        out[tp].append(deserialize_message(d, T[tp]))
    return out


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    dist, res, org = raw_wall_dist()
    H, W = dist.shape
    names = sys.argv[1:] or sorted(os.path.basename(f)[:-10] for f in glob.glob(os.path.join(L, 'gt', 'rec_*_poses.npy')))
    summary = {}
    for b in names:
        G = np.load(os.path.join(L, 'gt', b + '_poses.npy'))
        if len(G) < 5:
            summary[b] = {'error': f'only {len(G)} GT poses'}; print(b, summary[b]); continue
        stats = [dict(kv.split('=') for kv in l.split('STAT ')[1].split())
                 for l in (open(os.path.join(L, 'gt', b + '.log')) if os.path.exists(os.path.join(L, 'gt', b + '.log')) else []) if 'STAT t=' in l]
        st_t = np.array([float(s['t']) for s in stats]); st_conv = np.array([int(s['conv']) for s in stats])
        st_ms = np.array([float(s['total_ms']) for s in stats])
        D = read(os.path.join(BAGS, b), ['/scan', '/tf_static', '/kiss_loc/odometry'])
        tfs = {f'{t.header.frame_id}->{t.child_frame_id}': t.transform for m in D.get('/tf_static', []) for t in m.transforms}
        las = tfs.get('base_link->gl5_laser')
        lx, ly, lyaw = (las.translation.x, las.translation.y, yaw_of(las.rotation)) if las else (0.27, 0.0, 0.0)
        scans = D['/scan']
        sc_t = np.array([s.header.stamp.sec + s.header.stamp.nanosec * 1e-9 for s in scans])
        fit = np.full(len(G), np.nan)
        for i, (t, x, y, z, yw) in enumerate(G):
            j = int(np.argmin(np.abs(sc_t - t)))
            if abs(sc_t[j] - t) > 0.03:
                continue
            s = scans[j]; rng = np.asarray(s.ranges, np.float32)
            ok = np.isfinite(rng) & (rng > 0.15) & (rng < 12)
            if ok.sum() < 50:
                continue
            a = s.angle_min + s.angle_increment * np.nonzero(ok)[0] + lyaw
            px, py = lx + rng[ok] * np.cos(a), ly + rng[ok] * np.sin(a)
            mx, my = x + math.cos(yw) * px - math.sin(yw) * py, y + math.sin(yw) * px + math.cos(yw) * py
            ci = ((mx - org[0]) / res).astype(int); ri = ((my - org[1]) / res).astype(int)
            inb = (ci >= 0) & (ci < W) & (ri >= 0) & (ri < H)
            d = np.full(len(mx), 9.9); d[inb] = dist[ri[inb], ci[inb]]
            fit[i] = float(np.mean(d < 0.10))
        conv = np.ones(len(G), bool)
        if len(st_t):
            k = np.clip(np.searchsorted(st_t, G[:, 0]), 0, len(st_t) - 1)
            conv = st_conv[k] == 1
        valid = np.nan_to_num(fit, nan=0) >= 0.7
        valid &= conv
        S = {'gt_poses': int(len(G)), 'span_s': round(float(G[-1, 0] - G[0, 0]), 1),
             'fit_median': round(float(np.nanmedian(fit)), 3), 'fit_p05': round(float(np.nanpercentile(fit, 5)), 3),
             'valid_frac': round(float(valid.mean()), 3), 'kiss_conv_frac': round(float(st_conv.mean()), 3) if len(st_conv) else None,
             'kiss_ms_p95': round(float(np.percentile(st_ms, 95)), 1) if len(st_ms) else None}
        live = D.get('/kiss_loc/odometry', [])
        if live:
            lv = np.array([(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y) for m in live])
            lx_ = np.interp(G[:, 0], lv[:, 0], lv[:, 1]); ly_ = np.interp(G[:, 0], lv[:, 0], lv[:, 2])
            dd = np.hypot(lx_ - G[:, 1], ly_ - G[:, 2])
            m = valid & (G[:, 0] > lv[0, 0]) & (G[:, 0] < lv[-1, 0])
            if m.any():
                S['live_vs_gt_cm'] = {'median': round(float(np.median(dd[m])) * 100, 1), 'p95': round(float(np.percentile(dd[m], 95)) * 100, 1),
                                      'max': round(float(dd[m].max()) * 100, 1)}
        np.savez_compressed(os.path.join(L, 'gt', b + '_gt.npz'), t=G[:, 0], x=G[:, 1], y=G[:, 2], yaw=G[:, 4], fit=fit, conv=conv, valid=valid)
        summary[b] = S
        print(b, json.dumps(S), flush=True)
    old = {}
    p = os.path.join(L, 'gt', 'gt_summary.json')
    if os.path.exists(p):
        old = json.load(open(p))
    old.update(summary)
    json.dump(old, open(p, 'w'), indent=1)


if __name__ == '__main__':
    main()
