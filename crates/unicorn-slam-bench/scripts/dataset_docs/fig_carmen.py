#!/usr/bin/env python3
"""Odometry paths of the five Freiburg/Radish CARMEN logs (data-index/freiburg-carmen-logs.md),
from `examples/dataset_docs usds` exports of target/slam-data/carmen_flaserodom/*.usds.
Usage: fig_carmen.py <export_dir> <assets_dir>"""
import sys, json
import numpy as np
import common as c
from common import plt

exp, assets = sys.argv[1:3]
logs = ['intel', 'aces', 'fr079', 'mit-csail', 'mit-killian']
fig, axs = plt.subplots(1, 5, figsize=(13, 3.2))
for ax, n in zip(axs, logs):
    o = c.csv(f'{exp}/{n}/odom.csv'); m = json.load(open(f'{exp}/{n}/meta.json'))
    d = np.hypot(np.diff(o['x']), np.diff(o['y'])).sum()
    ax.plot(o['x'], o['y'], lw=0.5)
    ax.plot(o['x'][0], o['y'][0], 'k^', ms=5)
    ax.set_aspect('equal', adjustable='datalim'); ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(f"{n}\n스캔 {m['scans']}개, {o['t'][-1]-o['t'][0]:.0f} s, 오도메트리 {d:.0f} m", fontsize=8)
fig.suptitle('공개 CARMEN 로그: 스캔마다 붙은 오도메트리(FLASER 줄)만으로 그린 경로 (보정 전, 표류 포함)', fontsize=9)
fig.tight_layout()
out = f'{assets}/dataset-freiburg-carmen-logs-odometry.png'
fig.savefig(out, dpi=100); print(out)
