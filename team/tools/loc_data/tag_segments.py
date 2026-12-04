"""Scenario tags per bag (10 Hz series from bag_inventory), no raceline needed.
narrow  = local track width < 0.7 m (duct lanes), from the painted map_1121_1425 track mask (raw walls):
          width = 2 x (largest distance to the track edge within 0.4 m) = inscribed circle there.
hairpin = driven path curvature |yaw rate / v| > 0.8 1/m.  Plus speed / yaw-rate bins.
GT-usable = recorded KISS fresh (<50 ms) and its GL-5 scan fits the map walls (>= 0.8 of points within 10 cm)."""
import glob, json, os
import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt, maximum_filter

meta = yaml.safe_load(open('../carto_ds/out/ref.yaml'))
res, org = meta['resolution'], meta['origin']
track = np.flipud(np.array(Image.open('../paint/map_1121_1425/track_mask_clean.png').convert('L')) >= 128)
edge = distance_transform_edt(track) * res
wmap = 2 * maximum_filter(edge, size=int(0.8 / res) | 1)
H, W = wmap.shape
out = {}
for f in sorted(glob.glob('out/rec_*.npz')):
    if f.endswith('_tags.npz'):
        continue
    b = os.path.basename(f)[:-4]
    Z = dict(np.load(f)); S = json.load(open(f'out/{b}.json'))
    t, v, yr = Z['t'], Z['v'], np.abs(Z['yaw_rate'])
    mv = v > 0.8
    kap = np.where(mv, yr / np.maximum(v, 0.1), 0)
    res_b = {'duration': round(S['duration_s'], 1), 'moving_s': round(float(mv.sum() * 0.1), 1)}
    tags = {'hairpin (|k|>0.8)': mv & (kap > 0.8), 'v>3 m/s': v > 3, 'v>5 m/s': v > 5, 'yaw rate>1.5 rad/s': mv & (yr > 1.5)}
    if 'x' in Z:
        ci = ((Z['x'] - org[0]) / res).astype(int); ri = ((Z['y'] - org[1]) / res).astype(int)
        inb = (ci >= 0) & (ci < W) & (ri >= 0) & (ri < H)
        width = np.full(len(t), np.nan)
        width[inb] = np.where(track[ri[inb], ci[inb]], wmap[ri[inb], ci[inb]], np.nan)
        tags = {'narrow (duct, <0.7 m)': mv & (width < 0.7), **tags}
        gt = (Z['kiss_age'] < 0.05) & (np.nan_to_num(Z.get('fit', np.ones_like(t)), nan=0) >= 0.8)
        res_b['gt_usable_frac_moving'] = round(float(gt[mv].mean()), 3) if mv.any() else 0.0
        res_b['tags_gt_s'] = {k: round(float((m & gt).sum() * 0.1), 1) for k, m in tags.items()}
        np.savez_compressed(f'out/{b}_tags.npz', width=width, gt=gt, kappa=kap, **{k.split()[0]: m for k, m in tags.items()})
    else:
        res_b['note'] = 'no KISS in bag (RC drive): ground truth must come from GLIM / KISS replay on the car'
    res_b['tags_s'] = {k: round(float(m.sum() * 0.1), 1) for k, m in tags.items()}
    out[b] = res_b
    print(b, json.dumps(res_b, ensure_ascii=False))
json.dump(out, open('out/tags_summary.json', 'w'), indent=1, ensure_ascii=False)
