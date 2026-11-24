//! Determinism and sanity of the full-stack race. Assertions are on the run itself; no fixture.

use std::path::PathBuf;
use unicorn_stack::race::{run, run_seeds, RaceConfig};

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../unicorn-racing-stack")
}

fn preset(name: &str, duration: f64) -> RaceConfig {
    let mut c = RaceConfig::preset(name, root()).expect("known scenario");
    c.duration_s = duration;
    c
}

fn outcome_json(c: &RaceConfig) -> String {
    serde_json::to_string(&run(c).expect("run").outcome).expect("plain data")
}

#[test]
fn same_seed_gives_identical_outcome_with_opponent_and_noise() {
    // Covers tracking, the GP fit and the avoidance planner, with noise on.
    let c = preset("slow_opponent_ot", 60.0);
    assert!(c.noise);
    assert_eq!(outcome_json(&c), outcome_json(&c));
}

#[test]
fn same_seed_gives_identical_outcome_with_sqp() {
    let mut c = preset("slow_opponent_ot", 45.0);
    c.ot_planner = unicorn_stack::race::OtPlanner::Sqp;
    assert_eq!(outcome_json(&c), outcome_json(&c));
}

#[test]
fn different_seed_changes_the_run() {
    let mut a = preset("slow_opponent_ot", 30.0);
    let h1 = run(&a).expect("run").outcome.trajectory_hash;
    a.seed = 2;
    let h2 = run(&a).expect("run").outcome.trajectory_hash;
    assert_ne!(h1, h2);
}

#[test]
fn box_noise_is_seeded() {
    // Without placement jitter, the seed reaches the driven path only through this noise.
    let mut c = preset("slow_opponent_ot", 45.0);
    c.placement_jitter_m = 0.0;
    c.box_noise_std = 0.01;
    assert_eq!(outcome_json(&c), outcome_json(&c));
    let h1 = run(&c).expect("run").outcome.trajectory_hash;
    c.seed = 2;
    let h2 = run(&c).expect("run").outcome.trajectory_hash;
    assert_ne!(h1, h2);
}

#[test]
fn threads_do_not_change_outcomes() {
    let c = preset("timetrial", 15.0);
    let seeds = [1, 2, 3];
    let json = |jobs| -> Vec<String> {
        run_seeds(&c, &seeds, jobs)
            .into_iter()
            .map(|r| serde_json::to_string(&r.expect("run").outcome).expect("plain data"))
            .collect()
    };
    assert_eq!(json(1), json(3));
}

#[test]
fn timetrial_completes_laps_on_the_raceline() {
    let o = run(&preset("timetrial", 45.0)).expect("run").outcome;
    assert!(o.laps.completed >= 2, "laps {:?}", o.laps);
    // results/rust_timetrial.json has 18.26 s for the controller alone on the same line.
    for lap in &o.laps.lap_times_s {
        assert!((17.5..19.5).contains(lap), "lap {lap}");
    }
    assert_eq!(o.collisions.wall, 0);
    assert_eq!(o.collisions.opponent, 0);
    assert!(o.lateral.max_abs_d_m < 0.2, "{:?}", o.lateral);
    assert!(o.planner_errors.is_empty(), "{:?}", o.planner_errors);
    assert_eq!(o.states.transition_count, 0, "{:?}", o.states.transitions);
    assert_eq!(o.tracking.false_obstacle_msgs, 0);
    assert_eq!(o.warnings.ego_state_non_finite, 0);
    assert_eq!(o.warnings.controller_non_finite_speed, 0);
}

#[test]
fn opponent_reaches_the_scan_and_the_tracker() {
    let o = run(&preset("slow_opponent", 25.0)).expect("run").outcome;
    let t = &o.tracking;
    assert!(t.opponent_near_ticks > 100, "{t:?}");
    assert!(t.opponent_near_coverage.expect("near ticks") > 0.8, "{t:?}");
    assert!(
        o.states.time_s.contains_key("TRAILING"),
        "{:?}",
        o.states.time_s
    );
    assert_eq!(o.collisions.wall, 0);
}

#[test]
fn static_obstacle_is_passed_without_contact() {
    let o = run(&preset("static_obstacle", 30.0)).expect("run").outcome;
    assert!(o.laps.completed >= 1, "{:?}", o.laps);
    assert_eq!(o.collisions.static_obstacle, 0);
    assert!(
        o.states.time_s.contains_key("OVERTAKE"),
        "{:?}",
        o.states.time_s
    );
}

#[test]
fn off_line_start_leaves_recovery() {
    let o = run(&preset("recovery", 15.0)).expect("run").outcome;
    assert_eq!(o.collisions.wall, 0);
    let first = o.recovery.first_exit_s.expect("an exit from RECOVERY");
    assert!(first < 10.0, "{:?}", o.recovery);
    assert!(o.states.time_s.contains_key("GB_TRACK"));
}

#[test]
fn compounding_metric_agrees_with_its_samples() {
    // Holds with and without the sector_tuner bug: the metric must stay a measurement.
    let o = run(&preset("timetrial_scaled", 8.0)).expect("run").outcome;
    let st = &o.sector_tuner;
    assert!((st.configured_scaling - 0.9).abs() < 1e-12);
    let min = st
        .first_samples
        .iter()
        .map(|s| s.ratio)
        .fold(f64::INFINITY, f64::min);
    assert!((st.min_compounding - min / 0.9).abs() < 1e-9, "{st:?}");
    let shipped = run(&preset("timetrial", 8.0)).expect("run").outcome;
    assert!((shipped.sector_tuner.min_compounding - 1.0).abs() < 1e-9);
}

#[test]
fn overrides_leave_the_map_files_alone_and_are_reported() {
    let path = root().join("stack_master/maps/f/ot_sectors.yaml");
    let before = std::fs::read(&path).expect("read");
    let o = run(&preset("slow_opponent_ot", 4.0)).expect("run").outcome;
    assert_eq!(before, std::fs::read(&path).expect("read"));
    let names: Vec<&str> = o.param_overrides.iter().map(|p| p.name.as_str()).collect();
    assert!(
        names.contains(&"ot_sector_tuner.Overtaking_sector0"),
        "{names:?}"
    );
    assert!(
        names.contains(&"opponent_controller.max_speed"),
        "{names:?}"
    );
}

/// Flags off must stay the reference. A change here means flags-off behaviour moved, in this crate or
/// any other.
///
/// History: first pinned to the `results/race/` runs from before any flag existed (timetrial
/// ebc94dc884f29db3, slow_opponent_ot 19a9446c70762ed3), and those still matched with all flags in
/// place. Re-pinned 2026-11-08, when serde_json `float_roundtrip` became workspace-wide. Without it, the
/// JSON waypoints were parsed up to 1 ulp off, and the result depended on whether some other crate in
/// the build (e.g. clarabel) enabled the feature. Only the parse changed.
#[test]
fn flags_off_reproduce_the_results_from_before_the_flags() {
    let pinned = [
        ("timetrial", 60.0, "c492230b6f85f32b"),
        ("slow_opponent_ot", 180.0, "c5049f7a8b0491ac"),
    ];
    for (name, duration, hash) in pinned {
        let o = run(&preset(name, duration)).expect("run").outcome;
        assert_eq!(o.trajectory_hash, hash, "{name}");
        assert!(o.active_fixes.is_empty());
    }
}

#[test]
fn fixes_are_parsed_and_listed() {
    use unicorn_stack::race::scenario::{parse_fixes, ALL_FIXES};
    assert!(parse_fixes("fix_nonsense").is_err());
    assert_eq!(parse_fixes("all").expect("all").len(), ALL_FIXES.len());
    assert!(parse_fixes("none").expect("none").is_empty());
    let mut c = preset("timetrial", 3.0);
    c.fixes = parse_fixes("fix_heading_check,fix_ttl_dynamic").expect("known");
    let o = run(&c).expect("run").outcome;
    assert_eq!(o.active_fixes, ["fix_heading_check", "fix_ttl_dynamic"]);
}

#[test]
fn every_flag_can_be_set_without_error() {
    let mut c = preset("slow_opponent_ot", 30.0);
    c.fixes = unicorn_stack::race::scenario::parse_fixes("all").expect("all");
    let o = run(&c).expect("run").outcome;
    assert_eq!(
        o.active_fixes.len(),
        unicorn_stack::race::scenario::ALL_FIXES.len()
    );
}
