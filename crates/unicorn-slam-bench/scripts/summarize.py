#!/usr/bin/env python3
"""Summarises eval JSONL: mean ± 95 % t-CI per (system, group) for chosen metrics.
Group = dataset name without the seed suffix (e.g. f_v0.8). Usage: summarize.py file.jsonl [metric...]"""
import json, math, sys, collections
T = [12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228, 2.201, 2.179, 2.160, 2.145, 2.131]
def ci(v):
    n = len(v); m = sum(v) / n
    if n < 2: return m, float('nan')
    s = math.sqrt(sum((x - m) ** 2 for x in v) / (n - 1))
    return m, (T[n - 2] if n - 2 < len(T) else 1.96) * s / math.sqrt(n)
def get(r, k):
    o = r
    for p in k.split('.'):
        o = o.get(p) if isinstance(o, dict) else None
    return o
rows = [json.loads(l) for l in open(sys.argv[1]) if l.strip()]
metrics = sys.argv[2:] or ['metrics.ate_rmse_m', 'metrics.rpe_1m_pct', 'metrics.yaw_rmse_deg']
g = collections.defaultdict(list)
for r in rows:
    grp = r['dataset'].rsplit('_s', 1)[0]
    g[(grp, r['system'])].append(r)
    g[('ALL', r['system'])].append(r)
print('| group | system | n | ' + ' | '.join(m.split('.')[-1] for m in metrics) + ' |')
print('|---|---|---|' + '---|' * len(metrics))
for (grp, sysn), rs in sorted(g.items()):
    cells = []
    for m in metrics:
        v = [get(r, m) for r in rs if get(r, m) is not None and not (isinstance(get(r, m), float) and math.isnan(get(r, m)))]
        if not v: cells.append('-'); continue
        mu, h = ci(v); cells.append(f'{mu:.4g} ± {h:.2g}')
    print(f'| {grp} | {sysn} | {len(rs)} | ' + ' | '.join(cells) + ' |')
