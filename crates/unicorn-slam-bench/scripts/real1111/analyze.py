#!/usr/bin/env python3
"""Failure analysis, tables and figures for the real 1111 localization evaluation.

Reads the runs written by run_all.sh (data/real_1111/runs/<variant>/<run>.csv/.json), recomputes
the per-scan errors (evaluate.per_scan) and the driving conditions (conditions.py), and writes to
--out: episodes.csv (every lost episode with the conditions in the second before its onset),
hazard.csv (probability of becoming lost within 1 s by condition bin), tables.md, and figures.
"""
import argparse, csv, json, os, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import real1111_common as C  # noqa: E402
import evaluate as E  # noqa: E402
import conditions as K  # noqa: E402

plt.rcParams.update({
    'font.family': ['NanumGothic', 'DejaVu Sans'], 'axes.unicode_minus': False, 'font.size': 9,
    'figure.facecolor': '#fcfcfb', 'axes.facecolor': '#fcfcfb', 'savefig.facecolor': '#fcfcfb',
    'axes.edgecolor': '#c3c2b7', 'axes.labelcolor': '#52514e', 'xtick.color': '#52514e', 'ytick.color': '#52514e',
    'text.color': '#0b0b0b', 'axes.grid': True, 'grid.color': '#e1e0d9', 'grid.linewidth': 0.8, 'grid.linestyle': '-',
    'axes.spines.top': False, 'axes.spines.right': False, 'legend.frameon': False, 'lines.linewidth': 2,
    'lines.solid_capstyle': 'round', 'lines.solid_joinstyle': 'round'})
INK, INK2, MUTED = '#0b0b0b', '#52514e', '#898781'
# Reference palette slots 1-3 (validated all-pairs, light): blue, orange, aqua.
COL = {'slam-loc': '#2a78d6', 'pf': '#eb6834', 'slam-loc-noodom': '#1baf7a'}
NAME = {'slam-loc': 'SLAM 위치 추정 (기본: 휠 오도메트리 + 자이로)',
        'slam-loc-noodom': 'SLAM 위치 추정 (휠 오도메트리 없이: 자이로 + 스캔)',
        'pf': 'PF (스택 pf.yaml, /vesc/odom 속도·yaw rate)',
        'pf-gyro': 'PF (yaw rate만 자이로)', 'slam-loc-nomask': 'SLAM 기본, 바닥 띠 안 가림',
        'pf-nomask': 'PF, 바닥 띠 안 가림', 'slam-loc-noodom-nomask': 'SLAM 오도메트리 없이, 바닥 띠 안 가림'}
SHORT = {'slam-loc': 'SLAM 기본', 'slam-loc-noodom': 'SLAM 오도메트리 없이', 'pf': 'PF'}
GROUP_KO = {'slow': 'slow\n(느림)', 'fast': 'fast', 'very_fast': 'very_fast', 'overshoot': 'overshoot',
            'launch': 'launch\n(급출발)', 'spin': 'spin', 'donut': 'donut', 'grip_low': 'grip_low\n(1개)'}
LOST = E.LOST_M


def load(runs_dir, method, idx, offsets):
    out = {}
    for run in C.all_runs():
        s = E.per_scan(os.path.join(runs_dir, method), run, offsets, idx)
        if s is not None:
            s.update(K.conditions(run, s['t'], idx[run]['t_ref']))
            out[run] = s
    return out


def episodes_table(data):
    rows = []
    for m, runs in data.items():
        for run, s in runs.items():
            h = s['have']
            t, e = s['t'][h], s['e_raw'][h]
            for (a, b, rec) in E.episodes(t, e > LOST):
                w = (s['t'] >= a - 1.0) & (s['t'] <= a)
                fl = lambda k, f: float(f(s[k][w])) if w.any() and np.isfinite(s[k][w]).any() else float('nan')
                kmax = fl('kappa', np.nanmax)
                kmin = fl('kappa', np.nanmin)
                bmax = float(np.nanmax(np.abs(s['beta'][w]))) if np.isfinite(s['beta'][w]).any() else 0.0
                wmax = fl('yawrate', lambda v: np.nanmax(np.abs(v)))
                rmax = fl('roll', lambda v: np.nanmax(np.abs(v)))
                omax = fl('offmap', np.nanmax)
                causes = []
                if kmax > 0.2:
                    causes.append('wheelspin')
                if kmin < -0.2:
                    causes.append('braking_slide')
                if bmax > 20 or wmax > 3.0:
                    causes.append('spin_sideslip')
                if rmax > 2.0:
                    causes.append('roll_gt_2deg')
                if omax > 0.15:
                    causes.append('scan_off_map')
                if s['clutter'][w].any():
                    causes.append('clutter')
                if not causes:
                    causes.append('other')
                rows.append(dict(method=m, run=run, group=C.group_of(run), tire=C.tire_of(run),
                                 onset_s=round(a - t[0], 2), end_s=round(b - t[0], 2), recovered=rec,
                                 duration_s=round(b - a, 2), peak_err_m=round(float(e[(t >= a) & (t <= b)].max()), 3),
                                 speed=round(fl('speed', np.nanmean), 2), kappa_max=round(kmax, 2), kappa_min=round(kmin, 2),
                                 beta_abs_max=round(bmax, 1), yawrate_abs_max=round(wmax, 2), roll_abs_max=round(rmax, 2), offmap_max=round(omax, 3),
                                 floor_share=round(fl('floor', np.nanmean), 3), clutter=bool(s['clutter'][w].any()),
                                 causes='+'.join(causes)))
    return rows


BINS = {
    'kappa': ([-1.0, -0.2, -0.05, 0.05, 0.2, 0.5, 1.5], '휠 슬립률 κ (휠 속도가 빠르면 +)'),
    'beta_abs': ([0, 5, 10, 20, 45, 90], '뒤차축 미끄럼각 |β| [deg]'),
    'yawrate_abs': ([0, 0.5, 1, 2, 3, 5, 9], '|yaw rate| [rad/s] (GT)'),
    'speed': ([0, 1, 2, 3, 4, 5, 6, 8], '속도 [m/s] (GT)'),
    'roll_abs': ([0, 0.5, 1, 1.5, 2, 2.5, 4], '차체 roll |φ| [deg] (바닥면 기준)'),
    'offmap': ([0, 0.03, 0.06, 0.1, 0.15, 0.25, 0.6], 'GT 자세에서 지도 밖(>20 cm) 점 비율'),
}


def hazard_table(data):
    rows = []
    for m, runs in data.items():
        cols = {k: [] for k in BINS}
        oks, ons = [], []
        for run, s in runs.items():
            h = s['have']
            ok, on = K.onset_hazard(s['t'][h], s['e_raw'][h])
            oks.append(ok)
            ons.append(on)
            cols['kappa'].append(s['kappa'][h])
            cols['beta_abs'].append(np.abs(s['beta'][h]))
            cols['yawrate_abs'].append(np.abs(s['yawrate'][h]))
            cols['speed'].append(s['speed'][h])
            cols['roll_abs'].append(np.abs(s['roll'][h]))
            cols['offmap'].append(s['offmap'][h])
        ok, on = np.concatenate(oks), np.concatenate(ons)
        for k, (edges, _) in BINS.items():
            v = np.concatenate(cols[k])
            for lo, hi in zip(edges[:-1], edges[1:]):
                sel = ok & (v >= lo) & (v < hi)
                n = int(sel.sum())
                rows.append(dict(method=m, condition=k, lo=lo, hi=hi, n_scans_not_lost=n,
                                 onsets_within_1s=int((on & sel).sum()),
                                 hazard=float((on & sel).sum() / n) if n >= 200 else float('nan')))
    return rows


def fig_groups(per_group, methods, path):
    groups = C.GROUPS
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
    for ax, ref, title in zip(axes, ('raw', 'off'), ('GT 그대로', '주행별 GT 고정 오프셋을 뺀 뒤')):
        x = np.arange(len(groups))
        for k, m in enumerate(methods):
            dx = (k - (len(methods) - 1) / 2) * 0.22
            med, p95 = [], []
            for g in groups:
                r = [p for p in per_group if p['method'] == m and p['set'] == 'group:' + g and p['ref'] == ref]
                med.append(r[0]['median_m'] if r else np.nan)
                p95.append(r[0]['p95_m'] if r else np.nan)
            for xi, a, b in zip(x + dx, med, p95):
                ax.plot([xi, xi], [a, b], color=COL[m], lw=2, alpha=0.55, solid_capstyle='round')
            ax.scatter(x + dx, med, s=34, color=COL[m], edgecolor='#fcfcfb', linewidth=1.5, zorder=3,
                       label=f'{SHORT[m]}: 중앙값' if ref == 'raw' else None)
            ax.scatter(x + dx, p95, s=34, marker='D', facecolor='#fcfcfb', edgecolor=COL[m], linewidth=1.6, zorder=3,
                       label=f'{SHORT[m]}: p95' if ref == 'raw' else None)
        ax.axhline(LOST, color=MUTED, lw=1, label='길을 잃음 기준 (0.3 m)' if ref == 'raw' else None)
        ax.set_yscale('log')
        ax.set_ylim(0.01, 12)
        ax.set_xticks(x, [GROUP_KO[g] for g in groups], fontsize=8)
        ax.set_title(title, fontsize=10, color=INK, loc='left')
        ax.grid(axis='x', visible=False)
    axes[0].set_ylabel('위치 오차 [m] (IMU 지점, 로그 축)')
    axes[0].yaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, _: f'{v:g}'))
    fig.legend(loc='lower center', ncol=4, fontsize=8, bbox_to_anchor=(0.5, -0.02))
    fig.suptitle('주행 방식별 위치 오차: 중앙값(●)과 p95(◆), 주행 38개를 한데 모은 스캔 단위 통계', fontsize=11, x=0.01, ha='left')
    fig.tight_layout(rect=(0, 0.1, 1, 0.95))
    fig.savefig(path, dpi=150)
    plt.close(fig)


def fig_hazard(hz, methods, path):
    fig, axes = plt.subplots(1, len(BINS), figsize=(17, 3.6), sharey=True)
    for ax, (k, (edges, label)) in zip(axes, BINS.items()):
        for m in methods:
            r = [h for h in hz if h['method'] == m and h['condition'] == k]
            xc = np.arange(len(r))
            ax.plot(xc, [h['hazard'] * 100 for h in r], color=COL[m], marker='o', ms=5, mec='#fcfcfb', mew=1.2,
                    label=SHORT[m])
        ax.set_xticks(np.arange(len(edges) - 1), [f'{a:g}~{b:g}' for a, b in zip(edges[:-1], edges[1:])],
                      rotation=35, fontsize=7.5)
        ax.set_xlabel(label, fontsize=8.5)
        ax.grid(axis='x', visible=False)
    axes[0].set_ylabel('1초 안에 0.3 m를 넘을 확률 [%]')
    axes[0].legend(fontsize=8, loc='upper left')
    fig.suptitle('어떤 조건에서 길을 잃기 시작하나: 아직 0.3 m 안쪽인 스캔 가운데 1초 안에 0.3 m를 넘는 비율 (스캔 200개 미만인 칸은 비움)',
                 fontsize=11, x=0.01, ha='left')
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(path, dpi=150)
    plt.close(fig)


def map_image():
    st, org, res = C.load_map()
    h, w = st.shape
    img = np.full((h, w, 3), 0.93)
    img[st == 0] = (0.99, 0.99, 0.985)
    img[st == 1] = (0.32, 0.32, 0.31)
    return img, (org[0], org[0] + w * res, org[1], org[1] + h * res)


def fig_case(case, data, path):
    run, methods, t_win, title = case['run'], case['methods'], case.get('window'), case['title']
    img, ext = map_image()
    fig = plt.figure(figsize=(13, 8.0))
    gs = fig.add_gridspec(6, 2, width_ratios=[1.0, 1.25], hspace=0.45, wspace=0.12)
    axm = fig.add_subplot(gs[:, 0])
    axm.imshow(img, extent=ext, origin='upper', interpolation='nearest')
    s0 = data[methods[0]][run]
    t = s0['t'] - s0['t'][0]
    sel = np.ones(len(t), bool) if t_win is None else (t >= t_win[0]) & (t <= t_win[1])
    axm.plot(s0['gt_x'][sel], s0['gt_y'][sel], color=INK, lw=2.6, label='참값 (GLIM GT)', zorder=2)
    for m in methods:
        s = data[m][run]
        tt = s['t'] - s['t'][0]
        ss = np.ones(len(tt), bool) if t_win is None else (tt >= t_win[0]) & (tt <= t_win[1])
        ss &= s['have']
        axm.plot(s['est_x'][ss], s['est_y'][ss], color=COL[m], lw=1.3, alpha=0.95, label=SHORT[m], zorder=3)
        lost = ss & (s['e_raw'] > LOST)
        on = np.nonzero(lost & ~np.r_[False, lost[:-1]])[0]
        if len(on):
            i = on[0]
            axm.scatter(s['gt_x'][i], s['gt_y'][i], s=60, marker='X', color=COL[m], edgecolor='#fcfcfb', lw=1.5, zorder=5)
    xs = np.r_[s0['gt_x'][sel]]
    ys = np.r_[s0['gt_y'][sel]]
    pad = 2.5
    axm.set_xlim(max(ext[0], xs.min() - pad), min(ext[1], xs.max() + pad))
    axm.set_ylim(max(ext[2], ys.min() - pad), min(ext[3], ys.max() + pad))
    axm.set_aspect('equal')
    axm.grid(False)
    axm.set_xlabel('x [m] (GLIM 지도 좌표)')
    axm.set_ylabel('y [m]')
    axm.legend(fontsize=8, loc='best', frameon=True, facecolor='#fcfcfb', edgecolor='none', framealpha=0.92)
    axm.set_title('경로 (✕: 처음 0.3 m를 넘은 곳, 참값 위치)', fontsize=9, loc='left', color=INK2)
    axes = [fig.add_subplot(gs[i, 1]) for i in range(6)]
    for m in methods:
        s = data[m][run]
        tt = s['t'] - s['t'][0]
        e = np.where(s['have'], s['e_raw'], np.nan)
        axes[0].plot(tt, np.maximum(e, 1e-3), color=COL[m], lw=1.4, label=SHORT[m])
    axes[0].axhline(LOST, color=MUTED, lw=1)
    axes[0].set_yscale('log')
    axes[0].set_ylim(0.005, 30)
    axes[0].yaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, _: f'{v:g}'))
    axes[0].set_ylabel('위치 오차 [m]')
    axes[0].legend(fontsize=7.5, loc='lower left', bbox_to_anchor=(0.0, 0.98), ncol=len(methods), borderaxespad=0.0)
    axes[1].plot(t, s0['speed'], color=INK, lw=1.2, label='GT 속도')
    axes[1].plot(t, s0['v_wheel'], color=MUTED, lw=1.2, label='휠 속도 (/vesc/odom)')
    axes[1].set_ylabel('속도 [m/s]')
    axes[1].legend(fontsize=7.5, loc='lower left', bbox_to_anchor=(0.0, 0.98), ncol=2, borderaxespad=0.0)
    axes[2].plot(t, s0['yawrate'], color=INK, lw=1.2)
    axes[2].set_ylabel('yaw rate\n[rad/s] (GT)')
    axes[3].plot(t, s0['beta'], color=INK, lw=1.2)
    axes[3].set_ylabel('뒤차축\n미끄럼각 β [deg]')
    axes[4].plot(t, s0['roll'], color=INK, lw=1.2)
    axes[4].set_ylabel('차체 roll\n[deg]')
    axes[5].plot(t, 100 * s0['offmap'], color=INK, lw=1.2)
    axes[5].set_ylabel('GT 자세에서\n지도 밖 점 [%]')
    axes[5].set_xlabel('주행 시작 뒤 시간 [s]')
    for ax in axes:
        if t_win is not None:
            ax.set_xlim(*t_win)
        ax.grid(axis='x', visible=False)
    for ax in axes[:-1]:
        ax.tick_params(labelbottom=False)
    fig.suptitle(title, fontsize=11, x=0.01, ha='left')
    fig.savefig(path, dpi=140, bbox_inches='tight')
    plt.close(fig)


def fig_compute(timing, path):
    fig, ax = plt.subplots(figsize=(8.5, 3.8))
    for m, v in timing.items():
        v = np.sort(v[np.isfinite(v)])
        ax.plot(v, np.arange(1, len(v) + 1) / len(v) * 100, color=COL[m], label=f'{SHORT[m]} (평균 {v.mean():.1f} ms, p99 {np.percentile(v, 99):.1f} ms)')
    ax.axvline(25, color=MUTED, lw=1)
    ax.text(25 * 1.08, 50, '스캔 주기 25 ms', color=INK2, fontsize=8, va='center')
    ax.set_xscale('log')
    ax.set_xlim(1, 3000)
    ax.xaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, _: f'{v:g}'))
    ax.set_xlabel('스캔 하나 처리 시간 [ms] (로그 축, 주행마다 스레드 1개, 4개 주행 동시 실행)')
    ax.set_ylabel('누적 비율 [%]')
    ax.legend(fontsize=8, loc='lower right')
    ax.set_title('스캔당 계산 시간 (주행 38개 전체 스캔, SLAM은 포즈 그래프·재위치 찾기까지 스캔 스레드에서)', fontsize=10, loc='left')
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs-dir', default=os.path.join(C.DATA, 'runs'))
    ap.add_argument('--timing-dir', default=os.path.join(C.DATA, 'timing'))
    ap.add_argument('--methods', nargs='+', default=['slam-loc', 'slam-loc-noodom', 'pf'])
    ap.add_argument('--metrics', required=True, help='metrics.json from evaluate.py')
    ap.add_argument('--out', required=True)
    ap.add_argument('--cases', default='', help='JSON list of {run, methods, window, title, file}')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        idx = json.load(f)['runs']
    offsets = C.map_offsets()
    data = {m: load(a.runs_dir, m, idx, offsets) for m in a.methods}
    with open(a.metrics) as f:
        met = json.load(f)
    eps = episodes_table(data)
    hz = hazard_table(data)
    for name, rows in (('episodes.csv', eps), ('hazard.csv', hz)):
        with open(os.path.join(a.out, name), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    fig_groups(met['per_group'], a.methods, os.path.join(a.out, 'fig_groups.png'))
    fig_hazard(hz, a.methods, os.path.join(a.out, 'fig_hazard.png'))
    if a.cases:
        for case in json.loads(open(a.cases).read()):
            fig_case(case, data, os.path.join(a.out, case['file']))
    timing = {}
    for m in a.methods:
        d = os.path.join(a.timing_dir, m)
        if os.path.isdir(d):
            v = [np.genfromtxt(os.path.join(d, f), delimiter=',', names=True)['ms'] for f in sorted(os.listdir(d)) if f.endswith('.csv') and 'online' not in f]
            if v:
                timing[m] = np.concatenate(v)
    if timing:
        fig_compute(timing, os.path.join(a.out, 'fig_compute.png'))
        with open(os.path.join(a.out, 'compute.json'), 'w') as f:
            json.dump({m: dict(n=int(len(v)), mean_ms=float(np.nanmean(v)), p50_ms=float(np.nanpercentile(v, 50)),
                               p99_ms=float(np.nanpercentile(v, 99)), max_ms=float(np.nanmax(v)),
                               over_25ms_pct=float(100 * np.mean(v > 25))) for m, v in timing.items()}, f, indent=1)
    # Summary of episode causes.
    summ = {}
    for r in eps:
        key = (r['method'], r['causes'].split('+')[0])
        summ[key] = summ.get(key, 0) + 1
    print(json.dumps({f'{k[0]}|{k[1]}': v for k, v in sorted(summ.items())}, indent=0))


if __name__ == '__main__':
    main()
