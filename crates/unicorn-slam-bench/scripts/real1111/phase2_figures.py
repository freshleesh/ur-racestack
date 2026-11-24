#!/usr/bin/env python3
"""Figures of phase 2 (2026-11-14-real-car-config): per-group comparison, slip-gate cases and the
relocalization sweep. Korean labels, NanumGothic with DejaVu Sans fallback; colours: the dataviz
reference palette slots 1-3 (validated all-pairs, light; aqua is below 3:1, so every series has
a legend entry).

Usage: phase2_figures.py --dir <evaluate.py output> --runs-dir data/real_1111/runs
         --variants A B C-E --labels ... --cases launch_2 launch_normal_2 --sweep ... --out <dir>
"""
import argparse, csv, json, os, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import real1111_common as C  # noqa: E402
import evaluate as E  # noqa: E402

plt.rcParams.update({
    'font.family': ['NanumGothic', 'DejaVu Sans'], 'axes.unicode_minus': False, 'font.size': 9,
    'figure.facecolor': '#fcfcfb', 'axes.facecolor': '#fcfcfb', 'savefig.facecolor': '#fcfcfb',
    'axes.edgecolor': '#c3c2b7', 'axes.labelcolor': '#52514e', 'xtick.color': '#52514e', 'ytick.color': '#52514e',
    'text.color': '#0b0b0b', 'axes.grid': True, 'grid.color': '#e1e0d9', 'grid.linewidth': 0.8, 'grid.linestyle': '-',
    'axes.spines.top': False, 'axes.spines.right': False, 'legend.frameon': False, 'lines.linewidth': 2,
    'lines.solid_capstyle': 'round', 'lines.solid_joinstyle': 'round',
    'legend.facecolor': '#fcfcfb', 'legend.framealpha': 0.9, 'legend.edgecolor': '#fcfcfb'})
COLS = ['#2a78d6', '#eb6834', '#1baf7a']
SHADE = '#e1e0d9'
INK2, MUTED = '#52514e', '#898781'
GROUP_KO = {'slow': 'slow (느림)', 'fast': 'fast', 'very_fast': 'very_fast', 'overshoot': 'overshoot',
            'launch': 'launch (급출발)', 'spin': 'spin', 'donut': 'donut', 'grip_low': 'grip_low (1개)', 'all': '전체 38개'}


def plain_log_ticks(axis, ticks, labels=None):
    """Log axis with plain-number tick labels (no mathtext exponents)."""
    axis.set_ticks(ticks)
    axis.set_ticklabels(labels or [f'{t:g}' for t in ticks])
    axis.set_minor_formatter(matplotlib.ticker.NullFormatter())


def rd(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def fig_groups(a, pg):
    by = {(r['method'], r['set'], r['ref']): r for r in pg}
    sets = ['group:' + g for g in C.GROUPS] + ['all']
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.6), sharey=True)
    y = np.arange(len(sets))[::-1]
    for k, (m, lab) in enumerate(zip(a.variants, a.labels)):
        p95 = [float(by[(m, s, 'raw')]['p95_m']) for s in sets]
        lost = [float(by[(m, s, 'raw')]['lost_pct']) for s in sets]
        off = (k - 1) * 0.22
        axs[0].scatter(p95, y + off, s=36, color=COLS[k], edgecolor='#fcfcfb', linewidth=1.5, zorder=3, label=lab)
        axs[1].scatter(np.maximum(lost, 0.02), y + off, s=36, color=COLS[k], edgecolor='#fcfcfb', linewidth=1.5,
                       zorder=3, label=lab)
    axs[0].set_xscale('log')
    plain_log_ticks(axs[0].xaxis, [0.03, 0.1, 0.3, 1, 3, 10])
    axs[0].set_xlim(0.03, 12)
    axs[0].set_xlabel('위치 오차 p95 [m] (로그 눈금)')
    axs[0].axvline(0.3, color=MUTED, linewidth=1, zorder=1)
    axs[0].text(0.31, y[0] + 0.45, '0.3 m (길 잃음 기준)', color=MUTED, fontsize=8, va='bottom')
    axs[1].set_xscale('log')
    plain_log_ticks(axs[1].xaxis, [0.02, 0.1, 1, 10, 100], ['0', '0.1', '1', '10', '100'])
    axs[1].set_xlim(0.015, 130)
    axs[1].set_xlabel('길 잃은 시간 비율 [%] (오차 > 0.3 m, 로그 눈금)')
    axs[0].set_yticks(y)
    axs[0].set_yticklabels([GROUP_KO[s.split(':')[-1]] for s in sets])
    h, l = axs[0].get_legend_handles_labels()
    fig.legend(h, l, loc='upper left', bbox_to_anchor=(0.01, 0.95), ncol=3, fontsize=8.5)
    fig.suptitle('주행 유형별 위치 추정 결과 (실차 38개 주행, GT 그대로)', x=0.01, ha='left', fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(os.path.join(a.out, 'fig_groups.png'), dpi=150)
    plt.close(fig)


def fig_case(a, run, idx, off):
    z = np.load(os.path.join(C.RAW, run + '.npz'))
    gt = C.GT(z)
    t_ref = idx[run]['t_ref']
    fig, axs = plt.subplots(2, 1, figsize=(9, 5.4), sharex=True, gridspec_kw=dict(height_ratios=[1, 1.2]))
    # wheel speed (identified gain) vs GT forward speed of base_link; gate state of the last variant
    od = np.loadtxt(os.path.join(C.DATA, 'odom', 'sysid', run + '.csv'), delimiter=',', skiprows=1)
    tt = od[:, 0]
    vx, vy, w = gt.v_twist(np.clip(tt + t_ref, gt.t[0], gt.t[-1]))
    rx, ry = C.BASE_IN_V[0], C.BASE_IN_V[1]
    vbx, vby = vx - w * ry, vy + w * rx
    phi = C.BASE_IN_V[2]
    v_gt = np.cos(phi) * vbx + np.sin(phi) * vby
    gv = a.variants[-1]
    tr = np.genfromtxt(os.path.join(a.runs_dir, gv, run + '.csv'), delimiter=',', names=True)
    if 'gate' in tr.dtype.names:
        closed = tr['gate'] == 0
        t_s = tr['t']
        start = None
        for i in range(len(t_s)):
            if closed[i] and start is None:
                start = t_s[i]
            if (not closed[i] or i == len(t_s) - 1) and start is not None:
                for ax in axs:
                    ax.axvspan(start, t_s[i], color=SHADE, linewidth=0, zorder=0)
                start = None
    axs[0].plot(tt, od[:, 4], color=COLS[1], linewidth=1.5, label='바퀴 속도 (ERPM, 식별된 타이어별 계수)')
    axs[0].plot(tt, v_gt, color=COLS[0], linewidth=1.5, label='GT 전진 속도 (뒤축)')
    axs[0].set_ylabel('속도 [m/s]')
    top = max(np.nanmax(od[:, 4]), np.nanmax(v_gt))
    axs[0].set_ylim(top=top * 1.35 + 0.5)
    axs[0].legend(loc='upper left', fontsize=8, ncol=2)
    axs[0].set_title(f'{run}: 회색 = 슬립 게이트가 닫힌 구간 (제안 설정이 바퀴 속도 대신 스캔 속도를 쓴 때)',
                     loc='left', fontsize=10)
    for k, (m, lab) in enumerate(zip(a.variants, a.labels)):
        s = E.per_scan(os.path.join(a.runs_dir, m), run, off, idx)
        h = s['have']
        axs[1].plot(s['t'][h], np.maximum(s['e_raw'][h], 1e-3), color=COLS[k], linewidth=1.5, label=lab)
    axs[1].set_yscale('log')
    plain_log_ticks(axs[1].yaxis, [0.01, 0.03, 0.1, 0.3, 1, 3, 10])
    axs[1].set_ylim(0.005, 80)
    axs[1].axhline(0.3, color=MUTED, linewidth=1)
    axs[1].set_ylabel('위치 오차 [m] (로그)')
    axs[1].set_xlabel('시간 [s]')
    axs[1].legend(loc='upper left', fontsize=8, ncol=3)
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, f'fig_case_{run}.png'), dpi=150)
    plt.close(fig)


def fig_sweep(a, pg):
    rs = {(r['method'], r['set']): r for r in rd(os.path.join(a.dir, 'reloc_summary.csv'))}
    by = {(r['method'], r['set'], r['ref']): r for r in pg}
    sc = rd(os.path.join(a.dir, 'reloc_pool_scores.csv'))
    fig, axs = plt.subplots(1, 3, figsize=(13, 3.9), gridspec_kw=dict(width_ratios=[1.25, 1, 1]))
    # (a) scores of correct best candidates and of wrong places (any candidate > 0.5 m off),
    # pooled over the sweep and kidnap runs, each distinct search once (reloc_eval.py --pool)
    ok = [float(r['score']) for r in sc if r['place'] == 'correct_best']
    bad = [float(r['score']) for r in sc if r['place'] == 'wrong']
    bins = np.arange(0.2, 0.701, 0.01)
    axs[0].hist(ok, bins=bins, histtype='step', linewidth=2, color=COLS[0], label=f'맞는 위치 (최고 후보, {len(ok)}개)')
    axs[0].hist(bad, bins=bins, histtype='step', linewidth=2, color=COLS[1], label=f'틀린 위치 (> 0.5 m, {len(bad)}개)')
    for x, txt in ((0.45, '제안 0.45'), (0.6, '기존 0.6')):
        axs[0].axvline(x, color=MUTED, linewidth=1)
        axs[0].text(x + 0.004, axs[0].get_ylim()[1] * 0.97, txt, color=INK2, fontsize=8, va='top')
    axs[0].set_xlabel('전역 탐색 점수')
    axs[0].set_ylabel('후보 수')
    axs[0].legend(fontsize=8, loc='upper left')
    axs[0].set_title('(a) 실제 지도에서 맞는/틀린 위치의 점수', loc='left', fontsize=10)
    for k, (ms, lab) in enumerate(((a.sweep, '초기 자세 = GT'), (a.kidnap, '납치 시험: 초기 자세 3.2 m, 46° 어긋남'))):
        if not ms:
            continue
        thr = [float(m.rsplit('+r', 1)[1]) for m in ms]
        rec = [int(rs[(m, 'all')]['applied_recovery']) for m in ms]
        lost = [float(by[(m, 'all', 'raw')]['lost_pct']) for m in ms]
        axs[1].plot(thr, rec, color=COLS[k], marker='o', markersize=7, markeredgecolor='#fcfcfb', label=lab)
        axs[2].plot(thr, lost, color=COLS[k], marker='o', markersize=7, markeredgecolor='#fcfcfb', label=lab)
    wrong = sum(int(rs[(m, 'all')]['applied_wrong']) for m in a.sweep + a.kidnap if (m, 'all') in rs)
    axs[1].set_xlabel('수락 점수 min_score')
    axs[1].set_ylabel('복구 (적용된 재위치추정, 38개 주행 합)')
    axs[1].set_ylim(bottom=-2)
    axs[1].legend(fontsize=8, loc='center right')
    axs[1].set_title(f'(b) 복구 횟수 (잘못 적용 > 0.5 m: 모든 점수에서 {wrong}건)', loc='left', fontsize=10)
    axs[2].set_xlabel('수락 점수 min_score')
    axs[2].set_ylabel('길 잃은 시간 비율 [%]')
    axs[2].legend(fontsize=8, loc='upper left')
    axs[2].set_title('(c) 길 잃은 시간', loc='left', fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, 'fig_reloc_sweep.png'), dpi=150)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True)
    ap.add_argument('--runs-dir', required=True)
    ap.add_argument('--variants', nargs=3, required=True)
    ap.add_argument('--labels', nargs=3, required=True)
    ap.add_argument('--cases', nargs='*', default=[])
    ap.add_argument('--sweep', nargs='*', default=[])
    ap.add_argument('--kidnap', nargs='*', default=[])
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    pg = rd(os.path.join(a.dir, 'per_group.csv'))
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        idx = json.load(f)['runs']
    off = C.map_offsets()
    fig_groups(a, pg)
    for run in a.cases:
        fig_case(a, run, idx, off)
    if a.sweep or a.kidnap:
        fig_sweep(a, pg)


if __name__ == '__main__':
    main()
