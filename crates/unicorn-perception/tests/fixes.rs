//! The `fix_*` flags of `TrackerParams`. Each test shows the recorded defect with the flag off and
//! the corrected behaviour with it on. `measure_*` tests print the before and after numbers in the
//! report: run with `cargo test --release --test fixes -- --nocapture --test-threads=1`.

mod scenarios;

use scenarios::{angle_increment, angle_min, cruise, map_dir, raceline, run, Rail, Scenario};
use std::collections::HashMap;
use unicorn_core::msgs::{LaserScan, Obstacle};
use unicorn_perception::detect::{Detect, DetectParams, Transform};
use unicorn_perception::tracking::{normalize_s, StaticDynamic, TrackerParams};
use unicorn_perception::GridFilter;

const YAML: &str = "../../../unicorn-racing-stack/stack_master/config/opponent_tracker_params.yaml";
const ASSOCIATION_M: f64 = 1.0;

fn yaml_path() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(YAML)
}

fn base_params() -> TrackerParams {
    TrackerParams::from_yaml(yaml_path()).unwrap()
}

fn with_fix_ttl(on: bool) -> TrackerParams {
    TrackerParams {
        fix_ttl_dynamic: on,
        ..base_params()
    }
}

#[derive(Default, Debug, Clone)]
struct TickLog {
    obstacles: Vec<Obstacle>,
    raw: Vec<Obstacle>,
    max_p00: f64,
}

/// Runs scan -> `Detect` -> `StaticDynamic` in lock-step at 40 Hz.
fn replay(s: &Scenario, params: TrackerParams) -> Vec<TickLog> {
    let dir = map_dir();
    let grid = GridFilter::load_map_from_yaml(dir.join("f.yaml"), dir.join("f.png")).unwrap();
    let mut det = Detect::new(DetectParams::from_yaml(yaml_path()).unwrap(), grid);
    let wpnts = raceline();
    det.path_cb(&wpnts).unwrap();
    let mut t = StaticDynamic::new(params);
    t.path_callback(&wpnts).unwrap();
    let mut out = Vec::with_capacity(s.frames.len());
    let mut ranges = Vec::new();
    for (k, f) in s.frames.iter().enumerate() {
        ranges.clear();
        ranges.extend(s.scan(k).iter().map(|&r| f64::from(r)));
        det.laser_cb(LaserScan {
            angle_min: angle_min(),
            angle_increment: angle_increment(),
            ranges: ranges.clone(),
            ..Default::default()
        });
        let tf = Transform {
            translation: [f.tf[0], f.tf[1], f.tf[2]],
            rotation: [f.tf[3], f.tf[4], f.tf[5], f.tf[6]],
        };
        let raw = det
            .timer_callback(Some(&tf))
            .expect("scan and path were given")
            .raw_obstacles
            .clone();
        t.obstacle_callback(k as f64, &raw);
        t.car_state_callback(f.car_s);
        t.car_state_glob_callback(f.car_x, f.car_y, f.car_yaw);
        t.scans_callback(&ranges);
        let o = t.timer_callback().expect("all inputs were given");
        let (obstacles, raw) = (o.obstacles.clone(), o.raw_obstacles.clone());
        let max_p00 = t
            .tracked_obstacles()
            .iter()
            .filter(|o| o.static_flag == Some(false) && o.dynamic_state.is_initialised)
            .map(|o| o.dynamic_state.p[0][0])
            .fold(0.0, f64::max);
        out.push(TickLog {
            obstacles,
            raw,
            max_p00,
        });
    }
    out
}

fn length() -> f64 {
    raceline().last().unwrap().s_m
}

fn dist(o: &Obstacle, truth: (f64, f64), l: f64) -> f64 {
    normalize_s(o.s_center - truth.0, l).hypot(o.d_center - truth.1)
}

/// Everything the tracker publishes in a tick, once per id.
fn published(t: &TickLog) -> impl Iterator<Item = &Obstacle> {
    let raw_only = t
        .raw
        .iter()
        .filter(|r| !t.obstacles.iter().any(|o| o.id == r.id));
    t.obstacles.iter().chain(raw_only)
}

#[derive(Debug, Default)]
struct Metrics {
    /// Same definition as integration-race: the id within 1 m of the true car changed.
    id_switches: u32,
    /// Those with the previous association at most 0.5 s earlier.
    continuous: u32,
    coverage: f64,
    /// Moving messages on `/tracking/obstacles` with no present car within 1 m.
    false_moving_msgs: u32,
    /// Ticks with more moving messages than cars present.
    excess_moving_ticks: u32,
    max_p00: f64,
}

fn metrics(s: &Scenario, log: &[TickLog]) -> Metrics {
    let l = length();
    let n_cars = s.truth[0].len();
    let mut m = Metrics::default();
    let (mut present, mut covered) = (0u32, 0u32);
    let mut last: Vec<Option<(i32, usize)>> = vec![None; n_cars];
    for (k, t) in log.iter().enumerate() {
        m.max_p00 = m.max_p00.max(t.max_p00);
        let cars = &s.truth[k];
        for (c, truth) in cars.iter().enumerate() {
            let Some(truth) = truth else { continue };
            present += 1;
            let nearest = published(t)
                .map(|o| (dist(o, *truth, l), o.id))
                .filter(|(d, _)| *d < ASSOCIATION_M)
                .min_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((_, id)) = nearest {
                covered += 1;
                if let Some((prev, at)) = last[c] {
                    if prev != id {
                        m.id_switches += 1;
                        if k - at <= 20 {
                            m.continuous += 1;
                        }
                    }
                }
                last[c] = Some((id, k));
            }
        }
        let moving: Vec<&Obstacle> = t.obstacles.iter().filter(|o| !o.is_static).collect();
        for o in &moving {
            if !cars
                .iter()
                .flatten()
                .any(|c| dist(o, *c, l) < ASSOCIATION_M)
            {
                m.false_moving_msgs += 1;
            }
        }
        if moving.len() > cars.iter().flatten().count() {
            m.excess_moving_ticks += 1;
        }
    }
    m.coverage = if present > 0 {
        f64::from(covered) / f64::from(present)
    } else {
        0.0
    };
    m
}

/// A car 4 m ahead of ego, both at 2 m/s, that disappears from the scans during `gap`.
fn gap_scenario(name: &'static str, gap: std::ops::Range<usize>, ticks: usize) -> Scenario {
    let opp: Rail =
        Box::new(move |k| (!gap.contains(&k)).then_some((64.0 + 2.0 * k as f64 / 40.0, 1.0)));
    run(name, ticks, cruise(60.0, 2.0, 0.6), vec![opp])
}

/// Same, but it stopped while out of sight, so the prediction runs away from it.
fn stops_hidden(gap: std::ops::Range<usize>, ticks: usize) -> Scenario {
    let stop_at = gap.start;
    let opp: Rail = Box::new(move |k| {
        if gap.contains(&k) {
            None
        } else {
            Some((64.0 + 2.0 * k.min(stop_at) as f64 / 40.0, 1.0))
        }
    });
    run("stops_hidden", ticks, cruise(60.0, 2.0, 0.6), vec![opp])
}

/// Ids carrying the moving car just before `gap_start` and at the end of the run.
fn id_before_and_after(
    s: &Scenario,
    log: &[TickLog],
    gap_start: usize,
) -> (Option<i32>, Option<i32>) {
    let l = length();
    let id_at = |k: usize| {
        let truth = s.truth[k][0]?;
        published(&log[k])
            .map(|o| (dist(o, truth, l), o.id))
            .filter(|(d, _)| *d < ASSOCIATION_M)
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, id)| id)
    };
    (id_at(gap_start - 1), id_at(log.len() - 1))
}

/// Ticks after `from` on which `id` is published, and on which it is published as moving.
fn lifetime_after(log: &[TickLog], from: usize, id: i32) -> (u32, u32) {
    let (mut any, mut moving) = (0, 0);
    for t in &log[from..] {
        if published(t).any(|o| o.id == id) {
            any += 1;
        }
        if t.obstacles.iter().any(|o| o.id == id && !o.is_static) {
            moving += 1;
        }
    }
    (any, moving)
}

#[test]
fn ttl_dynamic_keeps_the_id_through_a_short_gap_and_flag_off_does_not() {
    let (start, gap_len) = (120, 20);
    let s = gap_scenario("gap_20", start..start + gap_len, 240);
    let off = replay(&s, with_fix_ttl(false));
    let on = replay(&s, with_fix_ttl(true));
    let (before_off, after_off) = id_before_and_after(&s, &off, start);
    let (before_on, after_on) = id_before_and_after(&s, &on, start);
    assert!(before_off.is_some() && after_off.is_some() && before_on.is_some());
    assert_ne!(
        before_off, after_off,
        "the recorded defect: a new id after 0.5 s out of sight"
    );
    assert_eq!(before_on, after_on, "the same id is kept with the flag on");
}

#[test]
fn ttl_dynamic_limits_how_long_a_removed_car_lingers() {
    let start = 120;
    let s = gap_scenario("removed", start..100_000, 260);
    let id = |log: &[TickLog]| {
        id_before_and_after(&s, log, start)
            .0
            .expect("tracked before removal")
    };
    let off = replay(&s, with_fix_ttl(false));
    let on = replay(&s, with_fix_ttl(true));
    let (off_any, _) = lifetime_after(&off, start, id(&off));
    let (on_any, _) = lifetime_after(&on, start, id(&on));
    assert!(off_any <= 4, "flag off, {off_any} ticks");
    // ttl_dynamic = 40: gone after 41 ticks, about 1 s, and not later.
    assert!(on_any > off_any && on_any <= 41, "flag on, {on_any} ticks");
}

/// `var_pub` so small that the moving track is always over it.
fn tiny_var_pub() -> TrackerParams {
    TrackerParams {
        var_pub: 1e-9,
        ..base_params()
    }
}

fn mover(params: TrackerParams, ticks: usize) -> StaticDynamic {
    let wpnts = raceline();
    let mut t = StaticDynamic::new(params);
    t.path_callback(&wpnts).unwrap();
    t.car_state_callback(30.0);
    t.car_state_glob_callback(wpnts[300].x_m, wpnts[300].y_m, wpnts[300].psi_rad);
    for k in 0..ticks {
        let o = Obstacle {
            s_center: 33.0 + 0.05 * k as f64,
            d_center: 0.1,
            size: 0.4,
            ..Default::default()
        };
        t.obstacle_callback(k as f64, &[o]);
        t.timer_callback();
    }
    t
}

#[test]
fn invalid_position_reports_the_measurement_instead_of_the_start_line() {
    let off = mover(tiny_var_pub(), 40);
    let o = &off.output().raw_obstacles[0];
    assert_eq!((o.s_center, o.d_center), (0.0, 0.0), "the recorded defect");

    let on = mover(
        TrackerParams {
            fix_invalid_position: true,
            ..tiny_var_pub()
        },
        40,
    );
    assert!(on.output().obstacles.is_empty(), "still not an estimate");
    let o = &on.output().raw_obstacles[0];
    assert!(
        (o.s_center - (33.0 + 0.05 * 39.0)).abs() < 1e-9,
        "s {}",
        o.s_center
    );
    assert!((o.d_center - 0.1).abs() < 1e-12);
    assert!((o.s_start - (o.s_center - o.size / 2.0)).abs() < 1e-9);
}

/// Position jumps past the speed gate, so a moving track loses its filter.
fn gated(params: TrackerParams) -> Vec<Vec<Obstacle>> {
    let wpnts = raceline();
    let mut t = StaticDynamic::new(params);
    t.path_callback(&wpnts).unwrap();
    t.car_state_callback(17.0);
    t.car_state_glob_callback(wpnts[170].x_m, wpnts[170].y_m, wpnts[170].psi_rad);
    let mut s = 20.0;
    let mut out = Vec::new();
    for k in 0..40 {
        s += if k == 30 { 0.3 } else { 0.05 };
        let o = Obstacle {
            s_center: s,
            size: 0.4,
            ..Default::default()
        };
        t.obstacle_callback(k as f64, &[o]);
        t.timer_callback();
        let uninit: Vec<Obstacle> = t
            .tracked_obstacles()
            .iter()
            .filter(|o| o.static_flag == Some(false) && !o.dynamic_state.is_initialised)
            .flat_map(|o| {
                t.output()
                    .raw_obstacles
                    .iter()
                    .filter(|m| m.id == o.id)
                    .cloned()
                    .collect::<Vec<_>>()
            })
            .collect();
        out.push(uninit);
    }
    out
}

#[test]
fn static_flag_marks_a_moving_track_without_a_filter_as_moving() {
    let off: Vec<Obstacle> = gated(base_params()).into_iter().flatten().collect();
    assert!(!off.is_empty(), "the speed gate must trip");
    assert!(off.iter().all(|o| o.is_static), "the recorded defect");
    let on: Vec<Obstacle> = gated(TrackerParams {
        fix_static_flag: true,
        ..base_params()
    })
    .into_iter()
    .flatten()
    .collect();
    assert_eq!(on.len(), off.len());
    assert!(on.iter().all(|o| !o.is_static));
}

#[test]
fn flags_default_to_false_and_are_read_from_the_block() {
    let p = base_params();
    assert!(!p.fix_ttl_dynamic && !p.fix_invalid_position && !p.fix_static_flag);
    let text = std::fs::read_to_string(yaml_path()).unwrap().replace(
        "    rate_tracking: 40",
        "    rate_tracking: 40\n    fix_ttl_dynamic: true\n    fix_static_flag: true\n    fix_invalid_position: true",
    );
    let p = TrackerParams::from_yaml_str(&text).unwrap();
    assert!(p.fix_ttl_dynamic && p.fix_invalid_position && p.fix_static_flag);
}

#[test]
fn measure_gaps() {
    println!("gap ticks | id kept off/on | ticks published with no car in view (moving) off/on");
    for gap_len in [4, 6, 8, 12, 20, 30, 38, 45, 60, 80] {
        let start = 120;
        let s = gap_scenario("gap", start..start + gap_len, 280);
        let row = |on: bool| {
            let log = replay(&s, with_fix_ttl(on));
            let (a, b) = id_before_and_after(&s, &log, start);
            let id = a.unwrap_or(-1);
            let ghost: Vec<_> = log[start..start + gap_len].to_vec();
            let (any, moving) = lifetime_after(&ghost, 0, id);
            (a == b && a.is_some(), any, moving)
        };
        let (k_off, a_off, m_off) = row(false);
        let (k_on, a_on, m_on) = row(true);
        println!("{gap_len:>3} | {k_off}/{k_on} | {a_off}({m_off}) / {a_on}({m_on})");
    }
}

#[test]
fn measure_removed_ghost() {
    let start = 120;
    let s = gap_scenario("removed", start..100_000, 280);
    let l = length();
    for on in [false, true] {
        let log = replay(&s, with_fix_ttl(on));
        let id = id_before_and_after(&s, &log, start).0.unwrap();
        let (any, moving) = lifetime_after(&log, start, id);
        let last_true = s.truth[start - 1][0].unwrap();
        let travelled = log[start..]
            .iter()
            .flat_map(|t| t.obstacles.iter().filter(|o| o.id == id && !o.is_static))
            .map(|o| dist(o, last_true, l))
            .fold(0.0, f64::max);
        println!("removed, fix={on}: published {any} ticks ({:.3} s), moving on /tracking/obstacles {moving} ticks, coasted up to {travelled:.2} m from the last true position", f64::from(any) / 40.0);
    }
    // A car stops while out of sight: the prediction runs ahead of it.
    for gap in [20, 30, 45] {
        let s = stops_hidden(start..start + gap, 280);
        for on in [false, true] {
            let log = replay(&s, with_fix_ttl(on));
            let (a, b) = id_before_and_after(&s, &log, start);
            let m = metrics(&s, &log);
            println!("stops hidden gap {gap}, fix={on}: id kept {}, excess moving ticks {}, false moving msgs {}", a == b, m.excess_moving_ticks, m.false_moving_msgs);
        }
    }
}

#[test]
fn measure_scenarios() {
    println!("scenario | fix | id switches | continuous | coverage | false moving msgs | excess moving ticks | max P00");
    for s in scenarios::all() {
        for on in [false, true] {
            let log = replay(&s, with_fix_ttl(on));
            let m = metrics(&s, &log);
            println!(
                "{} | {on} | {} | {} | {:.3} | {} | {} | {:.4}",
                s.name,
                m.id_switches,
                m.continuous,
                m.coverage,
                m.false_moving_msgs,
                m.excess_moving_ticks,
                m.max_p00
            );
        }
    }
}

#[test]
fn measure_status_flags_on_default_params() {
    // How often T4 and T5 fire with the shipped parameters, and with fix_ttl_dynamic as well.
    let (mut total, mut t4, mut t5) = (0, 0, 0);
    for s in scenarios::all() {
        for on in [false, true] {
            let log = replay(&s, with_fix_ttl(on));
            let fixed = replay(
                &s,
                TrackerParams {
                    fix_static_flag: true,
                    fix_invalid_position: true,
                    ..with_fix_ttl(on)
                },
            );
            for (a, b) in log.iter().zip(&fixed) {
                for (x, y) in a.raw.iter().zip(&b.raw) {
                    total += 1;
                    if x.s_center != y.s_center || x.d_center != y.d_center {
                        t4 += 1;
                    }
                    if x.is_static != y.is_static {
                        t5 += 1;
                    }
                }
            }
        }
    }
    println!("raw messages {total}: changed position (T4) {t4}, changed is_static (T5) {t5}");
}

/// T7 and T8 need no flag to evaluate: the filter inputs are visible, so this computes the
/// alternatives from the same run.
#[test]
fn measure_filter_shift() {
    let mut scens = scenarios::all();
    scens.retain(|s| s.name == "moving_across_seam" || s.name == "stop_vanish_reappear");
    for s in &scens {
        let dir = map_dir();
        let grid = GridFilter::load_map_from_yaml(dir.join("f.yaml"), dir.join("f.png")).unwrap();
        let mut det = Detect::new(DetectParams::from_yaml(yaml_path()).unwrap(), grid);
        let wpnts = raceline();
        det.path_cb(&wpnts).unwrap();
        let mut t = StaticDynamic::new(base_params());
        t.path_callback(&wpnts).unwrap();
        let mut hist: HashMap<i32, Vec<f64>> = HashMap::new();
        let mut seen: HashMap<i32, i64> = HashMap::new();
        let (mut published, mut proper) = (Vec::new(), Vec::new());
        for (k, f) in s.frames.iter().enumerate() {
            let ranges: Vec<f64> = s.scan(k).iter().map(|&r| f64::from(r)).collect();
            det.laser_cb(LaserScan {
                angle_min: angle_min(),
                angle_increment: angle_increment(),
                ranges: ranges.clone(),
                ..Default::default()
            });
            let tf = Transform {
                translation: [f.tf[0], f.tf[1], f.tf[2]],
                rotation: [f.tf[3], f.tf[4], f.tf[5], f.tf[6]],
            };
            let raw = det.timer_callback(Some(&tf)).unwrap().raw_obstacles.clone();
            t.obstacle_callback(k as f64, &raw);
            t.car_state_callback(f.car_s);
            t.car_state_glob_callback(f.car_x, f.car_y, f.car_yaw);
            t.scans_callback(&ranges);
            t.timer_callback();
            for o in t.tracked_obstacles() {
                let ds = &o.dynamic_state;
                // A new measurement this tick that reached the filter.
                let fresh = seen.insert(o.id, o.nb_meas) != Some(o.nb_meas);
                if fresh && ds.is_initialised && ds.vs_filt[0] == ds.x[1] && ds.vs_filt[0] != 0.0 {
                    let h = hist.entry(o.id).or_default();
                    h.push(ds.x[1]);
                    if h.len() >= 5 {
                        published.push(ds.vs_filt.iter().sum::<f64>() / 5.0);
                        proper.push(h[h.len() - 5..].iter().sum::<f64>() / 5.0);
                    }
                }
            }
        }
        let stats = |v: &[f64]| {
            let n = v.len() as f64;
            let mean = v.iter().sum::<f64>() / n;
            (
                mean,
                (v.iter().map(|x| (x - mean) * (x - mean)).sum::<f64>() / n).sqrt(),
            )
        };
        let diff = published
            .iter()
            .zip(&proper)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        println!(
            "{}: n={} published (mean, std) {:?}, 5-sample window {:?}, max abs difference {:.4} m/s",
            s.name,
            published.len(),
            stats(&published),
            stats(&proper),
            diff
        );
    }
}
