#!/usr/bin/env python3
"""Per-run summary of the live ROS sim recordings (target/slam-data/live/<run>/).
Wall hits are counted from the truth stream as RESULTS §8.8 does: truth speed > 2 m/s
followed by ~0 within one sample (the gym stops the car on contact).
Usage: live_stats.py <live_dir> <out.json>"""
import json, os, re, sys, glob
import numpy as np

live, out = sys.argv[1], sys.argv[2]
rows = []
for d in sorted(glob.glob(os.path.join(live, '*'))):
    if not os.path.isdir(d):
        continue
    name = os.path.basename(d)
    r = dict(run=name, bag=os.path.isfile(os.path.join(d, 'bag', 'metadata.yaml')))
    try:
        txt = open(os.path.join(d, 'odom_noise.log')).read()
        m = re.search(r'scale ([0-9.]+) yaw bias (-?[0-9.]+)', txt)
        if m:
            r['odom_scale'], r['yaw_bias'] = float(m.group(1)), float(m.group(2))
    except OSError:
        pass
    try:
        sc = json.load(open(os.path.join(d, 'scenario.json')))
        r['args'] = sc.get('args')
        r['laps'] = len(sc.get('lap_times_s') or [])
        r['lap_mean'] = float(np.mean(sc['lap_times_s'])) if sc.get('lap_times_s') else None
        r['top_speed'] = sc.get('top_speed')
        r['distance_m'] = sc.get('distance_m')
    except (OSError, ValueError):
        pass
    try:
        lj = json.load(open(os.path.join(d, 'live.json')))
        r['err_mean'] = lj.get('pos_err_mean_m'); r['err_p95'] = lj.get('pos_err_p95_m'); r['err_max'] = lj.get('pos_err_max_m')
    except (OSError, ValueError):
        pass
    ls = os.path.join(d, 'live_stream.csv')
    if os.path.isfile(ls):
        a = np.genfromtxt(ls, delimiter=',', names=True, dtype=None, encoding=None)
        tr = a[a['kind'] == 'truth']
        v = np.hypot(tr['vx'], tr['vy'])
        hits = np.where((v[:-1] > 2.0) & (v[1:] < 0.05))[0]
        r['hits'] = int(len(hits))
        r['hit_t'] = [float(tr['stamp'][i + 1] - tr['stamp'][0]) for i in hits]
        r['stream_s'] = float(tr['stamp'][-1] - tr['stamp'][0])
    rows.append(r)
json.dump(rows, open(out, 'w'), indent=1)
for r in rows:
    print(r['run'], r.get('bag'), r.get('odom_scale'), r.get('laps'), r.get('hits'), r.get('err_mean'), r.get('top_speed'), r.get('stream_s'), r.get('args', [])[-1:] if r.get('args') else '')
