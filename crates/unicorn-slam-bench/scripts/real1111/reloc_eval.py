#!/usr/bin/env python3
"""Relocalization searches of unicorn-slam runs (examples/real_loc.rs `<run>.reloc.csv`) against
the GT, for the acceptance-score sweep of phase 2 (2026-11-14-real-car-config).

Per search (synchronous: found and decided at the same scan): the estimate it was run from and
the accepted pose (if the score and ambiguity checks passed) are compared with the GT at that
scan (position at V, raw GT, as evaluate.py). Classes:
- accepted: verdict Accepted; wrong when the accepted pose is > 0.5 m from the GT (the
  relocalizer's own confirm distance and the divergence threshold of the sim results);
- applied: the pose was corrected (decision Apply, or Confirm with apply_close);
  - recovery: the estimate was > 0.5 m off and the applied pose is within 0.5 m;
  - wrong: the applied pose is > 0.5 m off (a false accept that moved the estimate, whether or
    not the estimate was already off);
  - refine: estimate and applied pose both within 0.5 m (a small correction while tracking).
- error 1 s after an applied correction (the next scan at least 1 s later): whether the run is
  within 0.3 m then.
Writes <out>/reloc_searches.csv (every search) and <out>/reloc_summary.csv (per variant and set);
the pooled analyses below use --pool (default: every method), each distinct search once;
with the best/second candidate poses in the log (phase-2 build) also reloc_counterfactual.csv (which
of the observed searches each threshold would accept, pooled over the methods) and
reloc_score_distribution.json (scores of correct best candidates, of wrong best candidates, and of
every wrong place the search scored: wrong best candidates and second candidates > 0.5 m off).
Usage: reloc_eval.py --runs-dir data/real_1111/runs --methods C C+r0.45 ... --out <dir>
"""
import argparse, csv, json, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import real1111_common as C  # noqa: E402

WRONG_M = 0.5
LOST_M = 0.3


def err_at(gt, t_abs, pose_b):
    v = C.compose(np.asarray(pose_b, float), np.array(C.V_IN_BASE))
    g = gt.v_pose(np.clip(t_abs, gt.t[0], gt.t[-1]))
    return float(np.hypot(v[0] - g[0], v[1] - g[1])), float(np.degrees(C.wrap(v[2] - g[2])))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs-dir', required=True)
    ap.add_argument('--methods', nargs='+', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--pool', nargs='*', default=None,
                    help='methods pooled for the score distribution and the counterfactual (default: all); '
                         'searches repeated identically in several methods count once')
    a = ap.parse_args()
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        idx = json.load(f)['runs']
    rows = []
    for m in a.methods:
        for run in C.all_runs():
            p = os.path.join(a.runs_dir, m, run + '.reloc.csv')
            if not os.path.exists(p):
                continue
            with open(p) as f:
                srch = list(csv.DictReader(f))
            if not srch:
                continue
            z = np.load(os.path.join(C.RAW, run + '.npz'))
            gt = C.GT(z)
            t_ref = idx[run]['t_ref']
            tr = np.genfromtxt(os.path.join(a.runs_dir, m, run + '.csv'), delimiter=',', names=True)
            for s in srch:
                t = float(s['t'])
                est = [float(s['est_x']), float(s['est_y']), float(s['est_theta'])]
                e_est = err_at(gt, t + t_ref, est)[0] if np.isfinite(est).all() else np.nan
                acc = [float(s['acc_x']), float(s['acc_y']), float(s['acc_theta'])]
                accepted = s['verdict'] == 'Accepted'
                e_acc = err_at(gt, t + t_ref, acc)[0] if accepted else np.nan
                applied = s['applied'] == '1'
                # error 1 s later (first scan >= t + 1 with a pose)
                k = np.searchsorted(tr['t'], t + 1.0)
                e_1s = np.nan
                while k < len(tr) and not np.isfinite(tr['x'][k]):
                    k += 1
                if k < len(tr) and gt.valid(tr['t'][k] + t_ref):
                    e_1s = err_at(gt, tr['t'][k] + t_ref, [tr['x'][k], tr['y'][k], tr['theta'][k]])[0]
                # Best / second candidate of the search (logged since phase 2's sweep build).
                e_best = e_second = np.nan
                if s.get('best_x') not in (None, '', 'NaN'):
                    b = [float(s['best_x']), float(s['best_y']), float(s['best_theta'])]
                    if np.isfinite(b).all():
                        e_best = err_at(gt, t + t_ref, b)[0]
                    c2 = [float(s['second_x']), float(s['second_y']), float(s['second_theta'])]
                    if np.isfinite(c2).all():
                        e_second = err_at(gt, t + t_ref, c2)[0]
                cls = ''
                if applied:
                    if e_acc > WRONG_M:
                        cls = 'wrong'
                    elif e_est > WRONG_M:
                        cls = 'recovery'
                    else:
                        cls = 'refine'
                rows.append(dict(method=m, run=run, group=C.group_of(run), tire=C.tire_of(run), t=t,
                                 verdict=s['verdict'], best_score=float(s['best_score']),
                                 second_score=float(s['second_score']), decision=s['decision'],
                                 applied=applied, err_est_m=e_est, err_acc_m=e_acc, err_1s_m=e_1s,
                                 err_best_m=e_best, err_second_m=e_second,
                                 accepted_wrong=bool(accepted and e_acc > WRONG_M), applied_class=cls))
    os.makedirs(a.out, exist_ok=True)
    if not rows:
        print('no searches')
        return
    with open(os.path.join(a.out, 'reloc_searches.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})
    summ = []
    for m in a.methods:
        sets = {'all': lambda r: True}
        for g in C.GROUPS:
            sets['group:' + g] = (lambda gg: (lambda r: r['group'] == gg))(g)
        for name, sel in sets.items():
            rs = [r for r in rows if r['method'] == m and sel(r)]
            if not rs and name != 'all':
                continue
            acc = [r for r in rs if r['verdict'] == 'Accepted']
            app = [r for r in rs if r['applied']]
            summ.append(dict(
                method=m, set=name, searches=len(rs),
                searches_lost=sum(1 for r in rs if r['err_est_m'] > LOST_M),
                rejected_score=sum(1 for r in rs if r['verdict'] == 'LowScore'),
                rejected_ambiguous=sum(1 for r in rs if r['verdict'] == 'Ambiguous'),
                accepted=len(acc), accepted_wrong=sum(r['accepted_wrong'] for r in acc),
                held=sum(1 for r in acc if r['decision'] == 'Hold'),
                applied=len(app), applied_recovery=sum(r['applied_class'] == 'recovery' for r in app),
                applied_refine=sum(r['applied_class'] == 'refine' for r in app),
                applied_wrong=sum(r['applied_class'] == 'wrong' for r in app),
                applied_ok_after_1s=sum(1 for r in app if r['err_1s_m'] <= LOST_M),
                runs_with_wrong_applied=len({r['run'] for r in app if r['applied_class'] == 'wrong'})))
    with open(os.path.join(a.out, 'reloc_summary.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(summ[0].keys()))
        w.writeheader()
        for r in summ:
            w.writerow(r)
    for r in summ:
        if r['set'] == 'all':
            print(' '.join(f'{k}={v}' for k, v in r.items()))
    # Counterfactual acceptance over the searches as they happened (pooled over the given
    # methods; searches with a logged best candidate): which would pass min_score and the
    # ambiguity margin (0.05), and how many of those have a wrong best candidate (> 0.5 m).
    pool = set(a.pool) if a.pool else set(a.methods)
    cf, seen = [], set()
    for r in rows:
        key = (r['run'], round(r['t'], 4), r['best_score'], r['second_score'])
        if r['method'] in pool and np.isfinite(r['err_best_m']) and key not in seen:
            seen.add(key)
            cf.append(r)
    if cf:
        out = []
        for thr in np.round(np.arange(0.30, 0.651, 0.05), 2):
            ok = [r for r in cf if r['best_score'] >= thr and not (np.isfinite(r['second_score'])
                                                                    and r['best_score'] - r['second_score'] < 0.05)]
            out.append(dict(min_score=float(thr), searches=len(cf),
                            searches_best_correct=sum(1 for r in cf if r['err_best_m'] <= WRONG_M),
                            would_accept=len(ok), would_accept_wrong=sum(1 for r in ok if r['err_best_m'] > WRONG_M),
                            would_accept_while_lost=sum(1 for r in ok if r['err_est_m'] > WRONG_M),
                            would_accept_while_lost_correct=sum(1 for r in ok if r['err_est_m'] > WRONG_M
                                                                and r['err_best_m'] <= WRONG_M)))
        with open(os.path.join(a.out, 'reloc_counterfactual.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
            w.writeheader()
            for r in out:
                w.writerow(r)
        sc_ok = np.array([r['best_score'] for r in cf if r['err_best_m'] <= WRONG_M])
        sc_bad = np.array([r['best_score'] for r in cf if r['err_best_m'] > WRONG_M])
        # Wrong places that the search did score: every candidate > 0.5 m from the GT, best or
        # second (the second is the best distinct alternative, >= 1 m or >= 30 deg away).
        sc_alt = np.array([r['best_score'] for r in cf if r['err_best_m'] > WRONG_M]
                          + [r['second_score'] for r in cf if np.isfinite(r['err_second_m'])
                             and r['err_second_m'] > WRONG_M])
        dist = dict(n_correct=int(len(sc_ok)), n_wrong=int(len(sc_bad)), n_wrong_place_any=int(len(sc_alt)))
        for nm, v in (('correct', sc_ok), ('wrong', sc_bad), ('wrong_place_any', sc_alt)):
            if len(v):
                dist[nm] = {f'p{q}': float(np.percentile(v, q)) for q in (1, 5, 10, 25, 50, 75, 90, 95, 99)}
                dist[nm]['max'] = float(v.max())
        dist['pool'] = sorted(pool)
        with open(os.path.join(a.out, 'reloc_score_distribution.json'), 'w') as f:
            json.dump(dist, f, indent=1)
        with open(os.path.join(a.out, 'reloc_pool_scores.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['score', 'place'])
            for v in sc_ok:
                w.writerow([round(float(v), 4), 'correct_best'])
            for v in sc_alt:
                w.writerow([round(float(v), 4), 'wrong'])
        for r in out:
            print('counterfactual', ' '.join(f'{k}={v}' for k, v in r.items()))
        print('best-candidate scores:', json.dumps(dist))


if __name__ == '__main__':
    main()
