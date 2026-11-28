"""ff run summary from /ff/debug [e, e_psi, kappa_ff, kappa_cmd, delta, v_cmd, g, s, v, yaw_rate]
    python3 ffstats.py <bag> [<bag> ...]   (bags in ~/bags/2026_11)"""
import os, sys
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float64MultiArray, Float32MultiArray
B = os.path.expanduser('~/bags/2026_11')

def read(bag):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=os.path.join(B, bag), storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    T = Float64MultiArray if types.get('/ff/debug', '').endswith('Float64MultiArray') else Float32MultiArray
    r.set_filter(rosbag2_py.StorageFilter(topics=['/ff/debug']))
    out = []
    while r.has_next():
        _, d, t = r.read_next(); out.append((t * 1e-9, *deserialize_message(d, T).data[:10]))
    return np.array(out), ('/locest/curves' in types)

for bag in sys.argv[1:]:
    D, curve = read(bag)
    t, e, ep, kff, kc, dl, vc, g, s, v = D[:, :10].T
    drive = (v > 1.0) & (vc > 0.5)
    wraps = np.nonzero(np.diff(s) < -5)[0]
    laps = np.diff(t[wraps + 1]) if len(wraps) > 1 else np.array([])
    ae = np.abs(e[drive]) * 100
    print(f'{bag}  locest={"curve" if curve else "cells"}  driving {drive.sum() / 50:.0f}s?  laps {len(laps)}: '
          + ' '.join(f'{x:.2f}' for x in laps))
    print(f'   |e| cm: mean {ae.mean():.1f}  p50 {np.median(ae):.1f}  p95 {np.percentile(ae, 95):.1f}  max {ae.max():.1f}   e mean {100 * e[drive].mean():+.1f} cm'
          f'   |e_psi| p95 {np.degrees(np.percentile(np.abs(ep[drive]), 95)):.1f} deg   v max {v.max():.2f}')
