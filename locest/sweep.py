#!/usr/bin/env python3
"""Sweep one Params field on given bags, one compact line per value.
    python3 -m locest.sweep <param> <v1,v2,...> [--bags b1 b2] [--set k=v ...]"""
import argparse, json, os, sys
from multiprocessing import Pool
import numpy as np
from locest.run import run_bag, L
from locest.estimator import Params

def err(bag, P):
    """position error and signed longitudinal error (+ = ahead of GT) over moving GT samples"""
    g = np.load(f'{L}/gt/{bag}_gt.npz'); m = g['valid']
    t, gx, gy, ga = g['t'][m], g['x'][m], g['y'][m], g['yaw'][m]
    v = np.hypot(np.gradient(gx, t), np.gradient(gy, t)); mv = v > 0.3
    ex = np.interp(t, P[:, 0], P[:, 1]) - gx; ey = np.interp(t, P[:, 0], P[:, 2]) - gy
    lon = np.cos(ga) * ex + np.sin(ga) * ey
    return np.hypot(ex, ey)[mv], lon[mv]

def job(a):
    bag, key, val, ov, out = a
    o = dict(ov); o[key] = val
    d = os.path.join(out, f'{key}_{val}'); os.makedirs(d, exist_ok=True)
    meta = run_bag((bag, d, o))
    e, lon = err(bag, np.load(os.path.join(d, bag + '_poses.npy')))
    return val, bag, e, lon, meta['rejected'] / max(meta['scans'], 1)

ap = argparse.ArgumentParser(); ap.add_argument('param'); ap.add_argument('values'); ap.add_argument('--bags', nargs='*', default=['rec_1121_2104'])
ap.add_argument('--set', nargs='*', default=[]); a = ap.parse_args()
typ = type(getattr(Params(), a.param)); vals = [typ(v) for v in a.values.split(',')]
ov = {}
for kv in a.set:
    k, v = kv.split('='); ov[k] = type(getattr(Params(), k))(v)
from locest.data import load
for b in a.bags: load(b)                     # build caches once, before the pool
out = os.path.join(L, 'eval', 'runs', '_sweep'); os.makedirs(out, exist_ok=True)
with Pool(12) as p:
    R = p.map(job, [(b, a.param, v, ov, out) for v in vals for b in a.bags])
for v in vals:
    rs = [r for r in R if r[0] == v]
    e = np.concatenate([r[2] for r in rs]); lon = np.concatenate([r[3] for r in rs])
    lost = {r[1][9:]: np.mean(r[2] > 0.5) for r in rs}; wb = max(lost, key=lost.get)
    print(f"{a.param}={v}: med {np.median(e)*100:5.1f} p95 {np.percentile(e,95)*100:4.0f} lost {np.mean(e>0.5)*100:4.1f}% | lon med {np.median(lon)*100:+5.1f} p95 {np.percentile(abs(lon),95)*100:4.0f} | worst {wb} {lost[wb]*100:.0f}% | rej {np.mean([r[4] for r in rs])*100:.0f}%", flush=True)
print('SWEEP_DONE')
