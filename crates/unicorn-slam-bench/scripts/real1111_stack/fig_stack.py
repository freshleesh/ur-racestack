#!/usr/bin/env python3
"""Figures for phase 2: per driving group, the stack localizers next to the proposed Rust configuration,
and time-series cases. Colours: the dataviz reference palette's categorical slots 1-4 in their fixed order
(blue, orange, aqua, yellow; the reference validates them on the adjacent pairlist used by grouped bars and
lines), every series named in a legend; aqua and yellow are below 3:1 on the light surface, so every number
is also in tables.md.

    fig_stack.py --dir DIR [--case RUN --window T0 T1]
"""
import argparse
import csv
import json
import os
import sys
from collections import defaultdict

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'real1111'))
import real1111_common as C  # noqa: E402

plt.rcParams.update({
    'font.family': ['DejaVu Sans'], 'axes.unicode_minus': False, 'font.size': 9,
    'figure.facecolor': '#fcfcfb', 'axes.facecolor': '#fcfcfb', 'savefig.facecolor': '#fcfcfb',
    'axes.edgecolor': '#c3c2b7', 'axes.labelcolor': '#52514e', 'xtick.color': '#52514e', 'ytick.color': '#52514e',
    'text.color': '#0b0b0b', 'axes.grid': True, 'grid.color': '#e1e0d9', 'grid.linewidth': 0.8,
    'axes.spines.top': False, 'axes.spines.right': False, 'legend.frameon': False, 'lines.linewidth': 1.6})
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import ur_paths  # noqa: E402
RES = ur_paths.RESULTS
SERIES = [('carto', 'stack Cartographer, 6-run map (raw scans + VESC IMU)', '#2a78d6'),
          ('carto-map1', 'stack Cartographer, 1-run map', '#eb6834'),
          ('stack-pf', 'stack particle filter (raw scans + /vesc/odom)', '#1baf7a'),
          ('C-E+r0.45', 'Rust SLAM, proposed real-car config', '#eda100')]
GROUPS = ['all'] + ['group:' + g for g in C.GROUPS]


def rd(p):
    with open(p) as f:
        return list(csv.DictReader(f))


def per_group(d):
    pg = defaultdict(dict)
    for r in rd(os.path.join(d, 'per_group.csv')):
        pg[r['method']][(r['set'], r['ref'])] = r
    for r in rd(os.path.join(RES, '2026-11-14-real-car-config', 'per_group.csv')):
        if r['method'] == 'C-E+r0.45':
            pg[r['method']][(r['set'], r['ref'])] = r
    return pg


def fig_groups(d, path):
    pg = per_group(d)
    fig, axes = plt.subplots(3, 1, figsize=(9.5, 7.2), sharex=True)
    for ax in axes:
        ax.grid(False, axis='x')
    x = np.arange(len(GROUPS))
    wbar = 0.2
    for k, (m, name, col) in enumerate(SERIES):
        if m not in pg:
            continue
        for ax, key, scale in ((axes[0], 'median_m', 100), (axes[1], 'p95_m', 100), (axes[2], 'lost_pct', 1)):
            v = [float(pg[m][(g, 'raw')][key]) * scale if (g, 'raw') in pg[m] else np.nan for g in GROUPS]
            ax.bar(x + (k - 1.5) * wbar, v, wbar * 0.92, color=col, label=name, zorder=3)
    axes[0].set_ylabel('median error [cm]')
    axes[1].set_ylabel('p95 error [cm], log')
    axes[1].set_yscale('log')
    axes[2].set_ylabel('time lost (> 0.3 m) [%]')
    axes[2].set_xticks(x)
    axes[2].set_xticklabels([g.split(':')[-1] for g in GROUPS])
    axes[0].legend(loc='upper left', fontsize=7.5, ncol=2)
    fig.suptitle('Real 1111 runs, errors at the IMU point against the GT (raw), pooled per driving group', fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def load_scan(method, run, d_runs):
    import evaluate as E
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        idx = json.load(f)['runs']
    return E.per_scan(os.path.join(d_runs, method), run, C.map_offsets(), idx)


def fig_case(run, window, path):
    import conditions as K
    runs2 = os.path.join(C.DATA, 'phase2_stack', 'runs')
    src = {'carto': runs2, 'carto-map1': runs2, 'stack-pf': runs2, 'C-E+r0.45': os.path.join(C.DATA, 'runs')}
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        t_ref = json.load(f)['runs'][run]['t_ref']
    fig, axes = plt.subplots(3, 1, figsize=(9.5, 6.6), sharex=True)
    for m, name, col in SERIES:
        s = load_scan(m, run, src[m])
        if s is None:
            continue
        h = s['have']
        axes[0].plot(s['t'][h], s['e_raw'][h], color=col, label=name)
        axes[1].plot(s['t'][h], np.abs(s['eyaw_raw'][h]), color=col, label=name)
        if m == 'carto':
            cnd = K.conditions(run, s['t'], t_ref)
            axes[2].plot(s['t'], np.abs(cnd['yawrate']), color='#52514e', label='|yaw rate| [rad/s] (GT)')
            axes[2].plot(s['t'], np.abs(cnd['beta']) / 10.0, color='#898781', linestyle='--', label='|slip angle| / 10 [deg] (GT)')
            axes[2].plot(s['t'], s['speed'], color='#0b0b0b', linewidth=1.0, label='speed [m/s] (GT)')
    axes[0].axhline(0.3, color='#898781', linewidth=0.8, linestyle=':')
    axes[0].set_yscale('log')
    axes[0].set_ylim(1e-3, 50)
    axes[0].set_ylabel('position error [m], log')
    axes[1].set_yscale('log')
    axes[1].set_ylim(1e-2, 300)
    axes[1].set_ylabel('|heading error| [deg], log')
    axes[2].set_ylabel('conditions')
    axes[2].set_xlabel('time [s]')
    axes[0].legend(loc='lower left', bbox_to_anchor=(0.0, 1.02), fontsize=7.5, ncol=2, borderaxespad=0.0)
    axes[2].legend(loc='lower left', bbox_to_anchor=(0.0, 1.02), fontsize=7.5, ncol=3, borderaxespad=0.0)
    axes[2].set_xlabel('time [s] (dataset clock: seconds after the run\'s reference second)')
    if window:
        axes[2].set_xlim(*window)
    fig.suptitle(f'{run}: stack localizers vs the proposed Rust configuration (dotted: 0.3 m)', fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True)
    ap.add_argument('--case', nargs='*', default=[])
    a = ap.parse_args()
    fig_groups(a.dir, os.path.join(a.dir, 'fig_groups.png'))
    for run in a.case:
        fig_case(run, None, os.path.join(a.dir, f'fig_case_{run}.png'))


if __name__ == '__main__':
    main()
