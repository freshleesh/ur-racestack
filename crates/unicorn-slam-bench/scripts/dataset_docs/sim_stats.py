#!/usr/bin/env python3
"""Per-sequence statistics of the sim datasets from `examples/dataset_docs usds` exports.
Usage: sim_stats.py <export_root>   (export_root/<set>/<name>/{truth.csv,meta.json})"""
import json, sys, glob, os
import numpy as np

root = sys.argv[1]
rows = []
for d in sorted(glob.glob(os.path.join(root, '*', '*'))):
    m = json.load(open(os.path.join(d, 'meta.json')))
    t = np.genfromtxt(os.path.join(d, 'truth.csv'), delimiter=',', names=True)
    if t.size < 2:
        continue
    # speed over 0.1 s windows (truth at 200 Hz)
    k = 20
    v = np.hypot(np.diff(t['x'][::k]), np.diff(t['y'][::k])) / np.diff(t['t'][::k])
    tv = t['t'][::k][1:]
    a = np.diff(v) / np.diff(tv)
    dist = np.hypot(np.diff(t['x']), np.diff(t['y'])).sum()
    notes = m['meta']['notes']
    spec = notes.get('spec', {})
    hold = spec.get('hold_s', 0.0)
    moving = v > 0.2
    rows.append(dict(set=os.path.basename(os.path.dirname(d)), name=os.path.basename(d),
                     version=m['meta']['version'], dur=float(t['t'][-1]), dist=float(dist),
                     vmax=float(v.max()), vmean=float(v[moving].mean()) if moving.any() else 0.0,
                     amax=float(np.percentile(a, 99)), amin=float(np.percentile(a, 1)),
                     scale=notes.get('odom_scale'), bias=notes.get('gyro_bias'),
                     hold=hold, laps=spec.get('laps'), crashed=notes.get('crashed_at'),
                     scans=m['scans'], scan_hz=m['meta']['scan_hz'], beams=m['beams'],
                     map=m['meta'].get('map_yaml')))
json.dump(rows, open(os.path.join(root, 'stats.json'), 'w'), indent=1)
for r in rows:
    print(f"{r['set']:18s} {r['name']:26s} {r['version']} dur {r['dur']:6.1f}s dist {r['dist']:6.1f}m "
          f"vmax {r['vmax']:4.2f} vmean {r['vmean']:4.2f} a99 {r['amax']:5.1f} a1 {r['amin']:6.1f} "
          f"scale {r['scale'] if r['scale'] is None else round(r['scale'],4)} bias {r['bias'] if r['bias'] is None else round(r['bias'],4)} hold {r['hold']} crash {r['crashed']} scans {r['scans']}@{r['scan_hz']}")
