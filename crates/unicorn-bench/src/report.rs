//! JSONL records, CSV/Markdown summaries and a static HTML leaderboard.

use crate::runner::RunRecord;
use serde::Serialize;
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::io::Write as _;
use std::path::Path;

#[derive(Debug, Clone, Serialize)]
pub struct Summary {
    pub driver: String,
    pub scenario: String,
    pub track: String,
    pub runs: usize,
    pub completion_rate: f64,
    pub lap_mean_s: Option<f64>,
    pub lap_std_s: Option<f64>,
    pub lap_best_s: Option<f64>,
    pub est_lap_time_s: f64,
    pub crash_wall: usize,
    pub crash_car: usize,
    pub crash_obstacle: usize,
    pub timeouts: usize,
    pub progress_at_crash_mean: Option<f64>,
    pub avg_speed_mps: f64,
    pub lat_err_rms_m: f64,
    pub lat_err_max_m: f64,
    pub steer_rate_rms_radps: f64,
    pub saturation_frac: f64,
    pub compute_p50_us: f64,
    pub compute_p95_us: f64,
    pub compute_p99_us: f64,
    pub deadline_misses: usize,
    /// Detection, pooled over the group's runs (TP/FP/FN summed).
    pub det: Option<DetSummary>,
    /// Slow-opponent runs: mean passes of the opponent and car contacts by role.
    pub overtakes_mean: Option<f64>,
    /// Fraction of runs ahead of the opponent at the end.
    pub ahead_rate: Option<f64>,
    pub contacts_caused: usize,
    pub contacts_suffered: usize,
}

#[derive(Debug, Clone, Serialize, Default)]
pub struct DetSummary {
    pub detector: String,
    pub precision: Option<f64>,
    pub recall_near: Option<f64>,
    pub recall_far: Option<f64>,
    pub rmse_s_m: Option<f64>,
    pub rmse_d_m: Option<f64>,
    pub rmse_vs_mps: Option<f64>,
    pub id_switches: usize,
    pub fp_per_tick: f64,
}

fn pool_det(rs: &[&RunRecord]) -> Option<DetSummary> {
    let ds: Vec<_> = rs.iter().filter_map(|r| r.detection.as_ref()).collect();
    let first = ds.first()?;
    let sum =
        |f: fn(&crate::runner::DetectionStats) -> usize| ds.iter().map(|d| f(d)).sum::<usize>();
    let (tp, fp, fnf, tpn, fnn) = (
        sum(|d| d.tp),
        sum(|d| d.fp),
        sum(|d| d.fn_far),
        sum(|d| d.tp_near),
        sum(|d| d.fn_near),
    );
    let ticks = sum(|d| d.ticks);
    let r = |a: usize, b: usize| (a + b > 0).then(|| a as f64 / (a + b) as f64);
    let rm = |f: fn(&crate::runner::DetectionStats) -> Option<f64>| {
        let num: f64 = ds
            .iter()
            .map(|d| f(d).map_or(0.0, |v| v * v * d.tp as f64))
            .sum();
        (tp > 0).then(|| (num / tp as f64).sqrt())
    };
    Some(DetSummary {
        detector: first.detector.clone(),
        precision: r(tp, fp),
        recall_near: r(tpn, fnn),
        recall_far: r(tp, fnf),
        rmse_s_m: rm(|d| d.rmse_s_m),
        rmse_d_m: rm(|d| d.rmse_d_m),
        rmse_vs_mps: rm(|d| d.rmse_vs_mps),
        id_switches: sum(|d| d.id_switches),
        fp_per_tick: fp as f64 / ticks.max(1) as f64,
    })
}

/// Head-to-head outcome for an unordered pair (A, B) on one track, over both start orders.
#[derive(Debug, Clone, Serialize, Default)]
pub struct PairSummary {
    pub a: String,
    pub b: String,
    pub track: String,
    pub races: usize,
    pub a_wins: usize,
    pub b_wins: usize,
    /// Wins when starting behind.
    pub a_wins_from_behind: usize,
    pub b_wins_from_behind: usize,
    pub a_overtakes: u32,
    pub b_overtakes: u32,
    pub contacts_caused_by_a: usize,
    pub contacts_caused_by_b: usize,
    pub contacts_side: usize,
    pub a_solo_crashes: usize,
    pub b_solo_crashes: usize,
    pub both_finished: usize,
    pub a_time_to_overtake_mean_s: Option<f64>,
}

/// Pairs from head-to-head records (always written from A's side, A = the ego).
pub fn summarise_h2h(records: &[RunRecord]) -> Vec<PairSummary> {
    let mut groups: BTreeMap<(String, String, String), PairSummary> = BTreeMap::new();
    let mut order = Vec::new();
    let mut tto: BTreeMap<(String, String, String), Vec<f64>> = BTreeMap::new();
    for r in records {
        let Some(rs) = &r.race else { continue };
        let key = (r.track.clone(), r.driver_label.clone(), rs.rival.clone());
        if !groups.contains_key(&key) {
            order.push(key.clone());
        }
        let p = groups.entry(key.clone()).or_insert_with(|| PairSummary {
            a: key.1.clone(),
            b: key.2.clone(),
            track: key.0.clone(),
            ..Default::default()
        });
        p.races += 1;
        let a_won = rs.final_position == 1;
        if a_won {
            p.a_wins += 1;
            if !rs.ego_started_ahead {
                p.a_wins_from_behind += 1;
            }
        } else {
            p.b_wins += 1;
            if rs.ego_started_ahead {
                p.b_wins_from_behind += 1;
            }
        }
        p.a_overtakes += rs.overtakes_made;
        p.b_overtakes += rs.overtakes_suffered;
        match rs.contact {
            Some("caused") => p.contacts_caused_by_a += 1,
            Some("suffered") => p.contacts_caused_by_b += 1,
            Some(_) => p.contacts_side += 1,
            None => {}
        }
        if r.crash.as_ref().is_some_and(|c| c.kind != "car") {
            p.a_solo_crashes += 1;
        }
        if rs.rival_crash.is_some_and(|k| k != "car") {
            p.b_solo_crashes += 1;
        }
        if r.completed && rs.rival_completed {
            p.both_finished += 1;
        }
        if let Some(t) = rs.time_to_overtake_s {
            tto.entry(key).or_default().push(t);
        }
    }
    order
        .into_iter()
        .map(|k| {
            let mut p = groups.remove(&k).expect("key from order");
            p.a_time_to_overtake_mean_s = tto.get(&k).map(|v| mean(v));
            p
        })
        .collect()
}

/// Pair tables per track plus a per-driver roll-up.
pub fn h2h_markdown(pairs: &[PairSummary]) -> String {
    if pairs.is_empty() {
        return String::new();
    }
    let mut out = String::from("\n### Head-to-head\n");
    let mut tracks: Vec<&str> = pairs.iter().map(|p| p.track.as_str()).collect();
    tracks.dedup();
    for t in tracks {
        let _ = writeln!(out, "\n#### {t}\n");
        out.push_str("| A | B | races | A wins (from behind) | B wins (from behind) | passes A/B | contacts caused A/B/side | solo crashes A/B | both finished |\n|---|---|---|---|---|---|---|---|---|\n");
        for p in pairs.iter().filter(|p| p.track == t) {
            let _ = writeln!(
                out,
                "| {} | {} | {} | {} ({}) | {} ({}) | {}/{} | {}/{}/{} | {}/{} | {} |",
                p.a,
                p.b,
                p.races,
                p.a_wins,
                p.a_wins_from_behind,
                p.b_wins,
                p.b_wins_from_behind,
                p.a_overtakes,
                p.b_overtakes,
                p.contacts_caused_by_a,
                p.contacts_caused_by_b,
                p.contacts_side,
                p.a_solo_crashes,
                p.b_solo_crashes,
                p.both_finished
            );
        }
    }
    let mut roll: BTreeMap<&str, (usize, usize, usize, usize)> = BTreeMap::new();
    for p in pairs {
        let a = roll.entry(&p.a).or_default();
        a.0 += p.a_wins;
        a.1 += p.races;
        a.2 += p.contacts_caused_by_a;
        a.3 += p.a_overtakes as usize;
        let b = roll.entry(&p.b).or_default();
        b.0 += p.b_wins;
        b.1 += p.races;
        b.2 += p.contacts_caused_by_b;
        b.3 += p.b_overtakes as usize;
    }
    out.push_str("\n#### All tracks, per driver\n\n| driver | wins / races | contacts caused | passes made |\n|---|---|---|---|\n");
    let mut rows: Vec<_> = roll.into_iter().collect();
    rows.sort_by(|x, y| (y.1 .0 * x.1 .1).cmp(&(x.1 .0 * y.1 .1)));
    for (d, (w, n, c, o)) in rows {
        let _ = writeln!(out, "| {d} | {w} / {n} | {c} | {o} |");
    }
    out
}

fn mean(v: &[f64]) -> f64 {
    if v.is_empty() {
        0.0
    } else {
        v.iter().sum::<f64>() / v.len() as f64
    }
}

fn std(v: &[f64]) -> f64 {
    if v.len() < 2 {
        return 0.0;
    }
    let m = mean(v);
    (v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / (v.len() - 1) as f64).sqrt()
}

/// One row per (driver label, scenario, track), in input order of first appearance.
pub fn summarise(records: &[RunRecord]) -> Vec<Summary> {
    let mut groups: BTreeMap<(String, String, String), Vec<&RunRecord>> = BTreeMap::new();
    let mut order = Vec::new();
    for r in records {
        let key = (r.scenario.clone(), r.track.clone(), r.driver_label.clone());
        if !groups.contains_key(&key) {
            order.push(key.clone());
        }
        groups.entry(key).or_default().push(r);
    }
    order
        .into_iter()
        .map(|key| {
            let rs = &groups[&key];
            let laps: Vec<f64> = rs
                .iter()
                .flat_map(|r| r.lap_times_s.iter().copied())
                .collect();
            let crashes: Vec<f64> = rs
                .iter()
                .filter_map(|r| r.crash.as_ref().map(|c| c.progress_frac))
                .collect();
            let count = |k: &str| {
                rs.iter()
                    .filter(|r| r.crash.as_ref().is_some_and(|c| c.kind == k))
                    .count()
            };
            let f = |g: fn(&RunRecord) -> f64| mean(&rs.iter().map(|r| g(r)).collect::<Vec<_>>());
            Summary {
                driver: key.2.clone(),
                scenario: key.0.clone(),
                track: key.1.clone(),
                runs: rs.len(),
                completion_rate: rs.iter().filter(|r| r.completed).count() as f64 / rs.len() as f64,
                lap_mean_s: (!laps.is_empty()).then(|| mean(&laps)),
                lap_std_s: (!laps.is_empty()).then(|| std(&laps)),
                lap_best_s: laps.iter().cloned().reduce(f64::min),
                est_lap_time_s: rs[0].est_lap_time_s,
                crash_wall: count("wall"),
                crash_car: count("car"),
                crash_obstacle: count("obstacle"),
                timeouts: rs.iter().filter(|r| r.timeout).count(),
                progress_at_crash_mean: (!crashes.is_empty()).then(|| mean(&crashes)),
                avg_speed_mps: f(|r| r.avg_speed_mps),
                lat_err_rms_m: f(|r| r.lat_err_rms_m),
                lat_err_max_m: f(|r| r.lat_err_max_m),
                steer_rate_rms_radps: f(|r| r.steer_rate_rms_radps),
                saturation_frac: f(|r| r.saturation_frac),
                compute_p50_us: f(|r| r.compute.p50_us),
                compute_p95_us: f(|r| r.compute.p95_us),
                compute_p99_us: rs.iter().map(|r| r.compute.p99_us).fold(0.0, f64::max),
                deadline_misses: rs.iter().map(|r| r.compute.deadline_misses).sum(),
                det: pool_det(rs),
                overtakes_mean: rs
                    .iter()
                    .any(|r| r.race.is_some())
                    .then(|| f(|r| r.race.as_ref().map_or(0.0, |x| x.overtakes_made as f64))),
                ahead_rate: rs.iter().any(|r| r.race.is_some()).then(|| {
                    rs.iter()
                        .filter(|r| r.race.as_ref().is_some_and(|x| x.final_position == 1))
                        .count() as f64
                        / rs.len() as f64
                }),
                contacts_caused: rs
                    .iter()
                    .filter(|r| r.race.as_ref().is_some_and(|x| x.contact == Some("caused")))
                    .count(),
                contacts_suffered: rs
                    .iter()
                    .filter(|r| {
                        r.race
                            .as_ref()
                            .is_some_and(|x| x.contact == Some("suffered"))
                    })
                    .count(),
            }
        })
        .collect()
}

pub fn write_jsonl(path: &Path, records: &[RunRecord]) -> std::io::Result<()> {
    let mut f = std::io::BufWriter::new(std::fs::File::create(path)?);
    for r in records {
        serde_json::to_writer(&mut f, r)?;
        f.write_all(b"\n")?;
    }
    f.flush()
}

fn opt(v: Option<f64>, prec: usize) -> String {
    v.map(|x| format!("{x:.prec$}")).unwrap_or_default()
}

fn csv_field(s: &str) -> String {
    if s.contains([',', '"', '\n']) {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_string()
    }
}

pub fn write_csv(path: &Path, rows: &[Summary]) -> std::io::Result<()> {
    let mut out = String::from(
        "driver,scenario,track,runs,completion_rate,lap_mean_s,lap_std_s,lap_best_s,est_lap_time_s,\
crash_wall,crash_car,crash_obstacle,timeouts,progress_at_crash_mean,avg_speed_mps,lat_err_rms_m,\
lat_err_max_m,steer_rate_rms_radps,saturation_frac,compute_p50_us,compute_p95_us,compute_p99_us,deadline_misses,\
detector,det_precision,det_recall_near,det_recall_far,det_rmse_s_m,det_rmse_d_m,det_rmse_vs_mps,det_id_switches,det_fp_per_tick,\
overtakes_mean,contacts_caused,contacts_suffered\n",
    );
    for r in rows {
        let _ = writeln!(
            out,
            "{},{},{},{},{:.3},{},{},{},{:.3},{},{},{},{},{},{:.3},{:.4},{:.4},{:.4},{:.4},{:.1},{:.1},{:.1},{},{},{},{},{},{},{},{},{},{},{},{},{}",
            csv_field(&r.driver),
            r.scenario,
            r.track,
            r.runs,
            r.completion_rate,
            opt(r.lap_mean_s, 3),
            opt(r.lap_std_s, 3),
            opt(r.lap_best_s, 3),
            r.est_lap_time_s,
            r.crash_wall,
            r.crash_car,
            r.crash_obstacle,
            r.timeouts,
            opt(r.progress_at_crash_mean, 3),
            r.avg_speed_mps,
            r.lat_err_rms_m,
            r.lat_err_max_m,
            r.steer_rate_rms_radps,
            r.saturation_frac,
            r.compute_p50_us,
            r.compute_p95_us,
            r.compute_p99_us,
            r.deadline_misses,
            r.det.as_ref().map_or("", |d| d.detector.as_str()),
            opt(r.det.as_ref().and_then(|d| d.precision), 4),
            opt(r.det.as_ref().and_then(|d| d.recall_near), 4),
            opt(r.det.as_ref().and_then(|d| d.recall_far), 4),
            opt(r.det.as_ref().and_then(|d| d.rmse_s_m), 4),
            opt(r.det.as_ref().and_then(|d| d.rmse_d_m), 4),
            opt(r.det.as_ref().and_then(|d| d.rmse_vs_mps), 4),
            r.det.as_ref().map_or(String::new(), |d| d.id_switches.to_string()),
            opt(r.det.as_ref().map(|d| d.fp_per_tick), 4),
            opt(r.overtakes_mean, 2),
            r.contacts_caused,
            r.contacts_suffered
        );
    }
    std::fs::write(path, out)
}

fn sorted_groups(rows: &[Summary]) -> Vec<((String, String), Vec<&Summary>)> {
    let mut g: Vec<((String, String), Vec<&Summary>)> = Vec::new();
    for r in rows {
        let key = (r.scenario.clone(), r.track.clone());
        match g.iter_mut().find(|(k, _)| *k == key) {
            Some((_, v)) => v.push(r),
            None => g.push((key, vec![r])),
        }
    }
    for (_, v) in &mut g {
        v.sort_by(|a, b| {
            b.completion_rate
                .total_cmp(&a.completion_rate)
                .then(
                    a.lap_mean_s
                        .unwrap_or(f64::INFINITY)
                        .total_cmp(&b.lap_mean_s.unwrap_or(f64::INFINITY)),
                )
                .then(
                    b.progress_at_crash_mean
                        .unwrap_or(0.0)
                        .total_cmp(&a.progress_at_crash_mean.unwrap_or(0.0)),
                )
        });
    }
    g
}

fn lap_cell(r: &Summary) -> String {
    match (r.lap_mean_s, r.lap_std_s) {
        (Some(m), Some(s)) => format!("{m:.2} ± {s:.2}"),
        _ => "—".into(),
    }
}

/// Markdown tables, one per (scenario, track), for pasting into docs.
pub fn markdown(rows: &[Summary]) -> String {
    let mut out = String::new();
    for ((sc, tr), v) in sorted_groups(rows) {
        let _ = writeln!(
            out,
            "\n#### {sc} — {tr} (est. lap {:.2} s)\n",
            v[0].est_lap_time_s
        );
        out.push_str("| driver | done | lap mean ± std [s] | best [s] | crashes w/c/o | timeouts | prog@crash | lat RMS [m] | lat max [m] | steer-rate RMS [rad/s] | sat. | p50/p99 [µs] |\n");
        out.push_str("|---|---|---|---|---|---|---|---|---|---|---|---|\n");
        for r in v {
            let _ = writeln!(
                out,
                "| {} | {}/{} | {} | {} | {}/{}/{} | {} | {} | {:.3} | {:.3} | {:.2} | {:.3} | {:.0}/{:.0} |",
                r.driver,
                (r.completion_rate * r.runs as f64).round(),
                r.runs,
                lap_cell(r),
                opt(r.lap_best_s, 2),
                r.crash_wall,
                r.crash_car,
                r.crash_obstacle,
                r.timeouts,
                opt(r.progress_at_crash_mean, 2),
                r.lat_err_rms_m,
                r.lat_err_max_m,
                r.steer_rate_rms_radps,
                r.saturation_frac,
                r.compute_p50_us,
                r.compute_p99_us
            );
        }
    }
    let race: Vec<&Summary> = rows.iter().filter(|r| r.overtakes_mean.is_some()).collect();
    if !race.is_empty() {
        out.push_str("\n### Slow opponent: racing\n\n| driver | scenario | track | done | passes / run | ahead at end | contacts caused / suffered |\n|---|---|---|---|---|---|---|\n");
        for r in race {
            let _ = writeln!(
                out,
                "| {} | {} | {} | {}/{} | {} | {} | {} / {} |",
                r.driver,
                r.scenario,
                r.track,
                (r.completion_rate * r.runs as f64).round(),
                r.runs,
                opt(r.overtakes_mean, 2),
                opt(r.ahead_rate, 2),
                r.contacts_caused,
                r.contacts_suffered
            );
        }
    }
    let det: Vec<&Summary> = rows.iter().filter(|r| r.det.is_some()).collect();
    if !det.is_empty() {
        out.push_str("\n### Detection (pooled over runs; gates 5 m / 10 m, match radius 1 m)\n\n| driver | scenario | track | detector | precision | recall ≤5 m | recall ≤10 m | RMSE s / d [m] | RMSE vs [m/s] | id switches | FP/tick |\n|---|---|---|---|---|---|---|---|---|---|---|\n");
        for r in det {
            let d = r.det.as_ref().expect("filtered");
            let _ = writeln!(
                out,
                "| {} | {} | {} | {} | {} | {} | {} | {} / {} | {} | {} | {:.3} |",
                r.driver,
                r.scenario,
                r.track,
                d.detector,
                opt(d.precision, 3),
                opt(d.recall_near, 3),
                opt(d.recall_far, 3),
                opt(d.rmse_s_m, 3),
                opt(d.rmse_d_m, 3),
                opt(d.rmse_vs_mps, 2),
                d.id_switches,
                d.fp_per_tick
            );
        }
    }
    out
}

fn esc(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

/// Self-contained static HTML leaderboard (no external resources).
pub fn html(rows: &[Summary], pairs: &[PairSummary], meta: &serde_json::Value) -> String {
    let mut body = String::new();
    if !pairs.is_empty() {
        body.push_str("<section><h2>Head-to-head</h2><div class=\"scroll\"><table class=\"sortable\"><thead><tr><th>Track</th><th>A</th><th>B</th><th>Races</th><th>A wins (from behind)</th><th>B wins (from behind)</th><th>Passes A / B</th><th>Contacts caused A / B / side</th><th>Solo crashes A / B</th></tr></thead><tbody>");
        for p in pairs {
            let _ = write!(
                body,
                "<tr><td>{}</td><td class=\"drv\">{}</td><td class=\"drv\">{}</td><td>{}</td><td>{} ({})</td><td>{} ({})</td><td>{} / {}</td><td>{} / {} / {}</td><td>{} / {}</td></tr>",
                esc(&p.track), esc(&p.a), esc(&p.b), p.races, p.a_wins, p.a_wins_from_behind, p.b_wins, p.b_wins_from_behind,
                p.a_overtakes, p.b_overtakes, p.contacts_caused_by_a, p.contacts_caused_by_b, p.contacts_side, p.a_solo_crashes, p.b_solo_crashes
            );
        }
        body.push_str("</tbody></table></div></section>");
    }
    for ((sc, tr), v) in sorted_groups(rows) {
        let _ = write!(
            body,
            "<section><h2>{} <span class=\"muted\">· {}</span></h2><p class=\"muted\">Reference lap estimate {:.2} s · {} runs per driver</p>\
<div class=\"scroll\"><table class=\"sortable\"><thead><tr>\
<th>#</th><th>Driver</th><th>Completion</th><th>Lap mean ± std [s]</th><th>Best [s]</th>\
<th>Crashes wall / car / obstacle</th><th>Timeouts</th><th>Progress at crash</th><th>Avg speed [m/s]</th>\
<th>Lateral RMS [m]</th><th>Lateral max [m]</th><th>Steer-rate RMS [rad/s]</th><th>Saturation</th>\
<th>Compute p50 / p95 / p99 [µs]</th></tr></thead><tbody>",
            esc(&sc),
            esc(&tr),
            v[0].est_lap_time_s,
            v[0].runs
        );
        for (i, r) in v.iter().enumerate() {
            let pct = r.completion_rate * 100.0;
            let _ = write!(
                body,
                "<tr><td>{}</td><td class=\"drv\">{}</td><td data-v=\"{:.4}\"><div class=\"bar\"><span style=\"width:{:.0}%\"></span></div>{:.0}%</td>\
<td data-v=\"{}\">{}</td><td data-v=\"{}\">{}</td><td>{} / {} / {}</td><td>{}</td><td data-v=\"{}\">{}</td><td>{:.2}</td>\
<td>{:.3}</td><td>{:.3}</td><td>{:.2}</td><td>{:.3}</td><td data-v=\"{:.1}\">{:.0} / {:.0} / {:.0}</td></tr>",
                i + 1,
                esc(&r.driver),
                r.completion_rate,
                pct,
                pct,
                r.lap_mean_s.unwrap_or(1e9),
                lap_cell(r),
                r.lap_best_s.unwrap_or(1e9),
                opt(r.lap_best_s, 2),
                r.crash_wall,
                r.crash_car,
                r.crash_obstacle,
                r.timeouts,
                r.progress_at_crash_mean.unwrap_or(-1.0),
                r.progress_at_crash_mean.map(|p| format!("{:.0}%", p * 100.0)).unwrap_or_else(|| "—".into()),
                r.avg_speed_mps,
                r.lat_err_rms_m,
                r.lat_err_max_m,
                r.steer_rate_rms_radps,
                r.saturation_frac,
                r.compute_p99_us,
                r.compute_p50_us,
                r.compute_p95_us,
                r.compute_p99_us
            );
        }
        body.push_str("</tbody></table></div></section>");
    }
    let meta_txt = esc(&serde_json::to_string_pretty(meta).unwrap_or_default());
    format!(
        r#"<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Zoo Leaderboard</title>
<style>
:root {{ --bg:#fbfbfa; --fg:#1d1f21; --muted:#6b6f76; --line:#e3e3e0; --head:#f1f1ee; --accent:#2f6fde; }}
@media (prefers-color-scheme: dark) {{ :root:not([data-theme="light"]) {{ --bg:#16181b; --fg:#e6e6e3; --muted:#9aa0a6; --line:#2c2f34; --head:#1f2226; --accent:#6aa0ff; }} }}
:root[data-theme="dark"] {{ --bg:#16181b; --fg:#e6e6e3; --muted:#9aa0a6; --line:#2c2f34; --head:#1f2226; --accent:#6aa0ff; }}
body {{ background:var(--bg); color:var(--fg); font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif; margin:0; padding:24px 16px; }}
main {{ max-width:1400px; margin:0 auto; }}
h1 {{ font-size:22px; margin:0 0 4px; }} h2 {{ font-size:17px; margin:28px 0 2px; }}
.muted {{ color:var(--muted); font-weight:normal; }}
.scroll {{ overflow-x:auto; border:1px solid var(--line); border-radius:6px; }}
table {{ border-collapse:collapse; width:100%; font-variant-numeric:tabular-nums; }}
th,td {{ padding:6px 10px; border-bottom:1px solid var(--line); text-align:right; white-space:nowrap; }}
th {{ background:var(--head); cursor:pointer; user-select:none; font-weight:600; }}
td.drv, th:nth-child(2) {{ text-align:left; font-family:ui-monospace,Menlo,monospace; }}
.bar {{ display:inline-block; width:48px; height:6px; background:var(--line); border-radius:3px; margin-right:6px; vertical-align:middle; }}
.bar span {{ display:block; height:100%; background:var(--accent); border-radius:3px; }}
details {{ margin-top:32px; }} pre {{ white-space:pre-wrap; font-size:12px; color:var(--muted); }}
</style></head><body><main>
<h1>Algorithm zoo · stage 1 leaderboard</h1>
<p class="muted">Sorted by completion rate, then mean lap time over completed laps. Click a header to sort. Lap times on centreline tracks use a synthetic speed profile and are not comparable with raceline tracks.</p>
{body}
<details><summary>Run configuration</summary><pre>{meta_txt}</pre></details>
</main>
<script>
document.querySelectorAll('table.sortable').forEach(t => {{
  t.querySelectorAll('th').forEach((th, i) => th.addEventListener('click', () => {{
    const rows = [...t.tBodies[0].rows];
    const key = r => {{ const c = r.cells[i]; const v = c.dataset.v ?? c.textContent; const n = parseFloat(v); return isNaN(n) ? v : n; }};
    const dir = th.dataset.dir = th.dataset.dir === 'asc' ? 'desc' : 'asc';
    rows.sort((a, b) => {{ const x = key(a), y = key(b); return (x > y ? 1 : x < y ? -1 : 0) * (dir === 'asc' ? 1 : -1); }});
    rows.forEach(r => t.tBodies[0].appendChild(r));
  }}));
}});
</script></body></html>
"#
    )
}
