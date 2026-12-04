"""nuc2 (base car) 2D map from a bag: the offline 2D mapper (locest.mapper) without a GLIM ground truth.

    python3 -m locest.map_nuc2 <bag_dir> <map_name> [--push nuc2@192.168.50.200] [--set key=value ...]

Bag: any nuc2 bag with /scan (Hokuyo, frame gl5_laser), /vesc/sensors/imu/raw (VESC IMU), /vesc/odom, /tf_static
(RViz System panel "bag만" records all of them). Drive slowly (~1 m/s), stand still ~1 s at the start (gyro bias),
close the loop at least once (end where you started).
Map frame = the car's start pose (x forward, y left).  Output in maps_nuc2/<map_name>/ (and on the car with --push):
    locest/map.npz          occupied cell centres + res     -> locest source:=cells (profile "Localization (2D map)")
    grid/<map>.pgm/.yaml    occupancy grid 0.05 m (walls 0, free 254 by ray casting, unknown 205) -> /map in RViz,
                            raceline tool (make_raceline.py <map> --prepare)
    grid/traj.txt           keyframe trajectory "t x y z qx qy qz qw" (start pose + driving direction)
    grid/<map>.png          preview with the trajectory
"""
import os
import sys

L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.environ.setdefault('LOCEST_CACHE', os.path.join(L, 'cache_nuc2'))       # nuc2 bag names repeat nuc4's (rec_MMDD_HHMM)

import argparse  # noqa: E402
import math  # noqa: E402
import subprocess  # noqa: E402

import numpy as np  # noqa: E402


def corrected_scans(M, every=1):
    """(pose in map, scan) for the scans inside the mapped span, pose = keyframe correction (+) dead reckoning"""
    from locest.mapper import wrap
    dr, kf, nodes = M['dr'], M['kf'], M['nodes']
    tk = np.array([k[0] for k in kf])
    C = []
    for (t, Xd), Xn in zip(kf, nodes):
        c, s = math.cos(Xn[2] - Xd[2]), math.sin(Xn[2] - Xd[2])
        C.append((Xn[0] - (c * Xd[0] - s * Xd[1]), Xn[1] - (s * Xd[0] + c * Xd[1]), wrap(Xn[2] - Xd[2])))
    C = np.array(C); C[:, 2] = np.unwrap(C[:, 2])
    t0, t1 = M['t_range']
    for i, s in enumerate(M['scans']):
        if i % every:
            continue
        tr = s[0] + s[1] * (len(s[4]) - 1)
        if not (max(t0, tk[0]) <= s[0] and tr <= min(t1, tk[-1])):
            continue
        cx, cy, ct = (np.interp(tr, tk, C[:, a]) for a in range(3))
        Xd = dr.pose(tr); c, sn = math.cos(ct), math.sin(ct)
        yield np.array([cx + c * Xd[0] - sn * Xd[1], cy + sn * Xd[0] + c * Xd[1], Xd[2] + ct]), s


def grid(M, cells, res=0.05, pad=2.0, every=4):
    from locest.mapper import scan_points, to_global
    lo = cells.min(0) - pad; hi = cells.max(0) + pad
    W, H = (np.ceil((hi - lo) / res).astype(int) + 1)
    free = np.zeros((H, W), np.int32)
    p = M['p']
    for X, s in corrected_scans(M, every):
        _, px, py = scan_points(s, M['laser'], M['dr'], p)
        gx, gy = to_global(X, px, py)
        lx, ly, lyaw = M['laser']
        ox, oy = to_global(X, np.array([lx]), np.array([ly]))
        d = np.hypot(gx - ox, gy - oy)
        n = np.maximum((d / res).astype(int) - 2, 0)                     # stop 2 cells short of the hit
        k = np.repeat(np.arange(len(n)), n); f = (np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n)) / np.repeat(np.maximum(d / res, 1), n)
        fx = ox + (gx[k] - ox) * f; fy = oy + (gy[k] - oy) * f
        c = ((fx - lo[0]) / res).astype(int); r = ((fy - lo[1]) / res).astype(int)
        ok = (c >= 0) & (c < W) & (r >= 0) & (r < H)
        np.add.at(free, (r[ok], c[ok]), 1)
    img = np.full((H, W), 205, np.uint8)
    img[free >= 2] = 254
    c = ((cells[:, 0] - lo[0]) / res).astype(int); r = ((cells[:, 1] - lo[1]) / res).astype(int)
    img[r, c] = 0
    return np.flipud(img), lo                                              # pgm row 0 = top (max y)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag'); ap.add_argument('name')
    ap.add_argument('--push', default=None, help='user@host: copy maps_nuc2/<name> to ~/unicorn_ws/maps/<name> on the car')
    ap.add_argument('--set', nargs='*', default=[])
    a = ap.parse_args()
    bag = os.path.abspath(a.bag.rstrip('/'))
    os.environ['LOCEST_BAGS'] = os.path.dirname(bag)
    from locest.mapper import MParams, build, render
    from PIL import Image, ImageDraw
    ov = {}
    for kv in a.set:
        k, v = kv.split('='); cur = getattr(MParams(), k)
        ov[k] = (v.lower() in ('1', 'true')) if isinstance(cur, bool) else type(cur)(v)
    p = MParams(**ov)
    M = build(os.path.basename(bag), p)
    cells = render(M)
    out = os.path.join(L, 'maps_nuc2', a.name)
    os.makedirs(os.path.join(out, 'locest'), exist_ok=True); os.makedirs(os.path.join(out, 'grid'), exist_ok=True)
    np.savez(os.path.join(out, 'locest', 'map.npz'), cells=cells, res=p.res, nodes=M['nodes'], scale=M['scale'],
             bag=bag)
    img, lo = grid(M, cells)
    Image.fromarray(img).save(os.path.join(out, 'grid', a.name + '.pgm'))
    with open(os.path.join(out, 'grid', a.name + '.yaml'), 'w') as f:
        f.write(f'image: {a.name}.pgm\nresolution: 0.05\norigin: [{lo[0]:.4f}, {lo[1]:.4f}, 0.0]\nnegate: 0\n'
                f'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    with open(os.path.join(out, 'grid', 'traj.txt'), 'w') as f:
        for (t, _), X in zip(M['kf'], M['nodes']):
            f.write(f'{t:.9f} {X[0]:.6f} {X[1]:.6f} 0 0 0 {math.sin(X[2] / 2):.6f} {math.cos(X[2] / 2):.6f}\n')
    rgb = Image.fromarray(img).convert('RGB'); dr = ImageDraw.Draw(rgb); H = img.shape[0]
    pts = [((X[0] - lo[0]) / 0.05, H - 1 - (X[1] - lo[1]) / 0.05) for X in M['nodes']]
    dr.line(pts, fill=(220, 40, 40), width=1); dr.ellipse([pts[0][0] - 3, pts[0][1] - 3, pts[0][0] + 3, pts[0][1] + 3], outline=(0, 150, 0))
    rgb.save(os.path.join(out, 'grid', a.name + '.png'))
    close = float(np.hypot(*(M['nodes'][-1, :2] - M['nodes'][0, :2])))
    print(f'MAP_DONE {a.name}: {len(cells)} cells, {len(M["kf"])} keyframes, {M["loops"]} loop edges, wheel scale '
          f'{M["scale"]:.4f}, end-start {close:.2f} m  -> {out}', flush=True)
    if M['loops'] == 0:
        print('WARNING: no loop closure - drive back over the start (or more laps) for a consistent map')
    if a.push:
        subprocess.run(['ssh', a.push, f'mkdir -p ~/unicorn_ws/maps/{a.name}'], check=True)
        subprocess.run(['rsync', '-a', out + '/', f'{a.push}:unicorn_ws/maps/{a.name}/'], check=True)
        print(f'pushed to {a.push}:~/unicorn_ws/maps/{a.name}')


if __name__ == '__main__':
    sys.exit(main())
