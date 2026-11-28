import json, html
T = json.load(open('out/tags_summary.json'))
bags = sorted(T)
def S(b): return json.load(open(f'out/{b}.json'))
mode_ko = {'ff (autonomous /drive)': 'ff 자율', 'RC (ROS commands all zero)': 'RC 수동', 'ROS command': 'ROS 명령'}
notes = {
 'rec_1121_1305': 'IMU 재보정용 주행. KISS 없음',
 'rec_1121_1425': '매핑 백 (map_1121_1425의 원본). KISS 없음',
 'rec_1121_1943': '첫 ff 주행, 2 m/s 상한. 깨끗함',
 'rec_1121_2002': '폭 제한 프로파일, 4바퀴 14.1 s 후 헤어핀에서 정지',
 'rec_1121_2026': '6.3 m/s 직선에서 KISS 367 ms 멈춤 후 로스트',
 'rec_1121_2043': '헤어핀 출구 오차 후 덕트 벽 접촉, 스핀',
 'rec_1121_2051': '4.4~5 m/s 직선에서 KISS 멈춤·점프 (벽 접촉 없음)',
 'rec_1121_2059': '올바른 맵 확인 후 3바퀴 11.6~11.7 s, 4바퀴째 s 16.8 이탈',
 'rec_1121_2104': '가장 긴 주행 (252 m). 처음 분석',
}
rows = []
for b in bags:
    s, t = S(b), T[b]; m = s.get('motion', {}); k = s.get('kiss', {}); mc = s.get('map_check', {})
    gt = t.get('gt_usable_frac_moving')
    fit = mc.get('fit_median')
    fit_cls = '' if fit is None else ('ok' if fit > 0.9 else ('warn' if fit > 0.6 else 'bad'))
    gt_cls = '' if gt is None else ('ok' if gt > 0.95 else ('warn' if gt > 0.8 else 'bad'))
    rows.append(f"""<tr><td class="mono">{b[4:]}</td><td>{mode_ko.get(s['mode'], s['mode'])}</td>
<td class="num">{s['duration_s']:.0f}</td><td class="num">{m.get('distance_m', 0):.0f}</td><td class="num">{m.get('v_max', 0):.1f}</td>
<td class="num">{m.get('yaw_rate_abs_p99', 0):.1f}</td><td class="num">{m.get('ay_abs_p99', 0):.1f}</td>
<td class="num">{'–' if not k.get('present') else f"{k.get('gaps_over_80ms')} / {k.get('max_gap_ms'):.0f}"}</td>
<td class="num"><span class="pill {fit_cls}">{'–' if fit is None else f'{fit:.2f}'}</span></td>
<td class="num"><span class="pill {gt_cls}">{'–' if gt is None else f'{gt*100:.0f}%'}</span></td>
<td class="note">{html.escape(notes.get(b, ''))}</td></tr>""")
keys = [('narrow (duct, <0.7 m)', '덕트 (폭 &lt; 0.7 m)'), ('hairpin (|k|>0.8)', '헤어핀 (곡률 &gt; 0.8)'), ('yaw rate>1.5 rad/s', '요레이트 &gt; 1.5 rad/s'), ('v>3 m/s', '3 m/s 초과'), ('v>5 m/s', '5 m/s 초과')]
C = json.load(open('gt/gt_coverage.json'))
ck = [('narrow', '덕트 (폭 &lt; 0.7 m)'), ('hairpin', '헤어핀 (곡률 &gt; 0.8)'), ('yaw15', '요레이트 &gt; 1.5 rad/s'), ('v3', '3 m/s 초과'), ('v5', '5 m/s 초과'), ('moving', '주행 전체 (0.8 m/s 초과)')]
cov = []
for kk, label in ck:
    per = ' · '.join(f"{b[9:]} {c[kk]:.0f}" for b, c in sorted(C['per_bag'].items()) if c[kk] >= 1)
    cov.append(f"<tr><td>{label}</td><td class='num'><b>{C['total'][kk]:.1f}</b></td><td class='note mono'>{per}</td></tr>")
G = json.load(open('gt/gt_summary.json'))
gtr = []
for b in sorted(G):
    g = G[b]
    if b == 'rec_1121_1305':
        gtr.append(f"<tr><td class='mono'>{b[4:]}</td><td>KISS 재생</td><td class='num'>–</td><td class='num'>–</td><td class='num'><span class='pill bad'>제외</span></td><td class='num'>–</td><td class='note'>맵 이전 주행이라 시작 위치를 몰라 KISS가 맞춰지지 않음</td></tr>")
        continue
    src = 'GLIM 매핑 궤적' if b == 'rec_1121_1425' else 'KISS 재생'
    lv = g.get('live_vs_gt_cm'); lvs = f"{lv['median']:.1f} / {lv['p95']:.1f} / {lv['max']:.0f}" if lv else '–'
    vf = g['valid_frac']; cls = 'ok' if vf > 0.95 else ('warn' if vf > 0.8 else 'bad')
    verdict = '정답으로 사용' if vf > 0.95 else '유효 구간만 사용'
    if lv and lv['max'] > 30: verdict += ' · 실차는 위치를 잃음'
    gtr.append(f"<tr><td class='mono'>{b[4:]}</td><td>{src}</td><td class='num'>{g['gt_poses']}</td><td class='num'>{g['fit_median']:.2f} / {g['fit_p05']:.2f}</td><td class='num'><span class='pill {cls}'>{vf*100:.0f}%</span></td><td class='num'>{lvs}</td><td class='note'>{verdict}</td></tr>")
dur = sum(S(b)['duration_s'] for b in bags); dist = sum(S(b).get('motion', {}).get('distance_m', 0) for b in bags)
SM = json.load(open('eval/runs/summary.json'))
base = []
for run in ['kiss_live', 'carto_base', 'carto_odom']:
    if run not in SM: continue
    r = SM[run]; cells = []
    for k in ['all_moving', 'narrow', 'hairpin', 'yaw15', 'v3']:
        c = r['by'].get(k)
        if not c: cells.append('<td class="num">–</td>'); continue
        cls = 'ok' if c['lost_pct'] < 1 else ('warn' if c['lost_pct'] < 10 else 'bad')
        cells.append(f"<td class='num'>{c['pos_med_cm']:.1f} / {c['pos_p95_cm']:.0f} <span class='pill {cls}'>{c['lost_pct']:.0f}%</span></td>")
    a = r['by']['all_moving']
    base.append(f"<tr><td>{r['name']}</td>{''.join(cells)}<td class='num'>{a['lon_p95_cm']:.0f} / {a['lat_p95_cm']:.0f}</td><td class='num'>{r['jumps']} / {r['lost_longest_s']:.1f} s</td></tr>")
page = open('page_template.html').read()
page = page.replace('{{ROWS}}', '\n'.join(rows)).replace('{{COV}}', '\n'.join(cov)).replace('{{GT}}', '\n'.join(gtr)).replace('{{BASE}}', '\n'.join(base)).replace('{{DUR}}', f'{dur/60:.1f}').replace('{{DIST}}', f'{dist:.0f}').replace('{{NBAGS}}', str(len(bags)))
open('page/index.html', 'w').write(page)
print('written', len(page))
