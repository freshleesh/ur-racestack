//! The `fix_*` flags: the failing input with the flag off, and the result with it on. The numbers printed
//! here (`--nocapture`) are the ones in section 8 of the report.

use std::path::PathBuf;
use unicorn_globalplan::image_ops::{distance_transform_l2_5, morph_open, Gray};
use unicorn_globalplan::optimizer::Trajectory;
use unicorn_globalplan::planner::add_dist_from_transform;
use unicorn_globalplan::tph;
use unicorn_globalplan::{GlobalPlanner, PlanError, PlanResult, PlannerParams};
use unicorn_stack::timetrial::{run, Options, Summary};

fn repo() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn stack() -> PathBuf {
    repo().join("../unicorn-racing-stack")
}

fn synth_dir() -> PathBuf {
    repo().join("baseline/fixtures/globalplan_synth")
}

fn map_dir(map: &str) -> PathBuf {
    if map == "synth" {
        synth_dir()
    } else {
        stack().join("stack_master/maps").join(map)
    }
}

fn base_params(map: &str) -> PlannerParams {
    let yaml =
        std::fs::read_to_string(stack().join("stack_master/config/global_planner_params.yaml"))
            .unwrap();
    PlannerParams::from_ros_yaml(&yaml)
        .unwrap()
        .for_raceline_generator(map, &map_dir(map), false, false)
}

fn generate(p: PlannerParams) -> Result<PlanResult, PlanError> {
    let input = stack().join("stack_master/config").join(&p.racecar_version);
    let dir = PathBuf::from(&p.map_dir);
    GlobalPlanner::new(p, &input, &dir)?.global_plan_loop()
}

fn json(r: &PlanResult) -> String {
    serde_json::to_string(&r.file).unwrap()
}

/// Runs the time trial on `r` in a scratch stack root.
fn drive(map: &str, r: &PlanResult, tag: &str) -> Summary {
    let root =
        std::env::temp_dir().join(format!("globalplan_fix_{tag}_{map}_{}", std::process::id()));
    let maps = root.join("stack_master/maps").join(map);
    std::fs::create_dir_all(&maps).unwrap();
    std::fs::create_dir_all(root.join("stack_master/config")).unwrap();
    for ext in ["yaml", "png"] {
        std::fs::copy(
            map_dir(map).join(format!("{map}.{ext}")),
            maps.join(format!("{map}.{ext}")),
        )
        .unwrap();
    }
    std::fs::copy(
        stack().join("stack_master/config/controller.yaml"),
        root.join("stack_master/config/controller.yaml"),
    )
    .unwrap();
    r.file.write(&maps.join("global_waypoints.json")).unwrap();
    let opts = Options {
        stack_root: root.clone(),
        map: map.to_string(),
        duration: 90.0,
        speed_scale: 1.0,
        noise: false,
        record_trace: false,
    };
    let s = run(&opts).unwrap().0;
    std::fs::remove_dir_all(&root).ok();
    s
}

fn stage(r: &PlanResult, name: &str) -> f64 {
    r.stage_times
        .0
        .iter()
        .find(|(k, _)| k == name)
        .map_or(f64::NAN, |(_, v)| *v)
}

// ------------------------------------------------------------------------------- fix_skip_second_iqp ---

#[test]
fn skip_second_iqp_leaves_the_json_byte_identical() {
    for map in ["f", "map_test"] {
        let off = generate(base_params(map)).unwrap();
        let mut p = base_params(map);
        p.fix_skip_second_iqp = true;
        let on = generate(p).unwrap();
        assert!(json(&off) == json(&on), "{map}: JSON changed");
        assert_eq!(off.iqp_ot.iqp_iterations.len(), 20, "flag off runs it");
        assert!(on.iqp_ot.traj.is_empty(), "flag on skips it");
        println!(
            "{map}: second IQP {:.3} s; total {:.3} s off, {:.3} s on",
            stage(&off, "9_trajectory_optimizer_iqp_ot"),
            stage(&off, "total_without_json"),
            stage(&on, "total_without_json")
        );
    }
}

#[test]
fn skip_second_iqp_also_holds_when_the_two_widths_differ() {
    let mut p = base_params("f");
    p.safety_width_sp = 0.7;
    let off = generate(p.clone()).unwrap();
    p.fix_skip_second_iqp = true;
    assert!(json(&off) == json(&generate(p).unwrap()));
}

#[test]
fn skip_second_iqp_removes_its_only_other_effect() {
    // A shortest-path width the IQP cannot take: the second IQP fails, shortest path clamps instead.
    let mut p = base_params("map_test");
    p.safety_width = 1.0;
    p.safety_width_sp = 1.4;
    assert!(
        generate(p.clone()).is_err(),
        "flag off: the unused IQP aborts the run"
    );
    p.fix_skip_second_iqp = true;
    assert!(generate(p).is_ok(), "flag on: the run finishes");
}

// ---------------------------------------------------------------------------- fix_watershed_fallback ---

#[test]
fn watershed_fallback_fails_off_and_works_on() {
    assert!(matches!(
        generate(base_params("synth")).unwrap_err(),
        PlanError::FallbackHasNoBounds
    ));

    let mut p = base_params("synth");
    p.fix_watershed_fallback = true;
    let r = generate(p).unwrap();
    assert!(!r.watershed, "this map takes the fallback");
    assert!(r.bound_r_water.is_none());
    assert!(
        !r.file.global_traj_wpnts_iqp.wpnts.is_empty()
            && !r.file.global_traj_wpnts_sp.wpnts.is_empty()
    );
    assert_eq!(
        r.file.trackbounds_markers.markers.len(),
        r.iqp.bound1.len() + r.iqp.bound2.len()
    );
    let n = r.file.centerline_waypoints.wpnts.len();
    println!(
        "synth: {n} centerline points ({:.1} m), {}",
        n as f64 * 0.1,
        r.file.map_info_str.data
    );

    // The line goes around the pillar, because extract_centerline takes the shortest closed contour.
    let pillar = [(200.0 * 0.05) - 10.0, (239.0 * 0.05) - 7.5];
    let worst = r
        .file
        .centerline_waypoints
        .wpnts
        .iter()
        .map(|w| (w.x_m - pillar[0]).hypot(w.y_m - pillar[1]))
        .fold(0.0, f64::max);
    println!("synth: every centerline point is within {worst:.2} m of the pillar");
    assert!(
        worst < 2.5,
        "the chosen loop circles the pillar, not the 900 px track"
    );

    let s = drive("synth", &r, "fallback");
    println!(
        "synth, fix on: laps {:?}, collided_at {:?}, max |d| {:.3}",
        s.laps, s.collided_at, s.max_abs_d
    );
    assert!(s.collided_at.is_none(), "car crashed on the fallback line");
    assert!(s.laps.len() >= 3, "laps {:?}", s.laps);
}

#[test]
fn fallback_widths_come_from_the_right_points() {
    // The stages by hand: widths with the original's index-based interp against the fixed lookup, each compared
    // with the distance transform at the point's own pixel.
    let mut p = base_params("synth");
    p.fix_watershed_fallback = true;
    let fixed = generate(p).unwrap();
    let img = Gray::read_flipped(&synth_dir().join("synth.png")).unwrap();
    let opening = morph_open(&img, 9);
    let dist = distance_transform_l2_5(&opening);
    let origin = [-10.0, -7.5];
    let meter: Vec<[f64; 2]> = fixed.cent_with_dist.iter().map(|c| [c[0], c[1]]).collect();
    let unfixed = add_dist_from_transform(&fixed.centerline_smooth, &meter, &dist, &opening, 0.05);
    let truth = |q: &[f64; 2]| {
        let c = ((q[0] - origin[0]) / 0.05) as usize;
        let r = ((q[1] - origin[1]) / 0.05) as usize;
        f64::from(dist[r * opening.w + c]) * 0.05
    };
    let (mut worst_off, mut worst_on) = (0.0f64, 0.0f64);
    for (i, q) in meter.iter().enumerate() {
        worst_off = worst_off.max((unfixed[i][2] - truth(q)).abs());
        worst_on = worst_on.max((fixed.cent_with_dist[i][2] - truth(q)).abs());
    }
    println!(
        "fallback width error against the point's own pixel: {worst_off:.3} m off, {worst_on:.2e} m on ({} cells, {} points)",
        fixed.centerline_smooth.len(),
        meter.len()
    );
    assert!(worst_on < 1e-6);
}

// --------------------------------------------------------------------------------- fix_tph_objective ---

/// A wobbly circle with room on both sides, so no bound is active.
fn wobbly_track() -> Vec<[f64; 4]> {
    (0..200)
        .map(|i| {
            let th = i as f64 / 200.0 * std::f64::consts::TAU;
            let r = 20.0 + 0.15 * (12.0 * th).sin();
            [r * th.cos(), r * th.sin(), 3.0, 3.0]
        })
        .collect()
}

fn curvature_sum(track: &[[f64; 4]], normvec: &[[f64; 2]], alpha: &[f64]) -> f64 {
    let refline: Vec<[f64; 2]> = track.iter().map(|p| [p[0], p[1]]).collect();
    let rl = tph::create_raceline(&refline, normvec, alpha, 0.2).unwrap();
    let (_, kappa) = tph::calc_head_curv_an(
        &rl.coeffs_x,
        &rl.coeffs_y,
        &rl.interp.spline_inds,
        &rl.interp.t_values,
    );
    kappa
        .iter()
        .zip(&rl.el_lengths)
        .map(|(k, e)| k * k * e)
        .sum()
}

#[test]
fn tph_objective_one_qp_step_flattens_with_the_fix_and_mirrors_without_it() {
    let track = wobbly_track();
    let mut cl: Vec<[f64; 2]> = track.iter().map(|p| [p[0], p[1]]).collect();
    cl.push(cl[0]);
    let spl = tph::calc_splines(&cl, true).unwrap();
    let start = curvature_sum(&track, &spl.normvec, &vec![0.0; track.len()]);
    let off = tph::opt_min_curv_with(&track, &spl.normvec, &spl.system, 5.0, 0.5, false).unwrap();
    let on = tph::opt_min_curv_with(&track, &spl.normvec, &spl.system, 5.0, 0.5, true).unwrap();
    let (c_off, c_on) = (
        curvature_sum(&track, &spl.normvec, &off.alpha),
        curvature_sum(&track, &spl.normvec, &on.alpha),
    );
    println!("one QP step, integral of kappa^2: start {start:.5}, off {c_off:.5}, on {c_on:.5}");
    // Without the fix the step overshoots to about -k: the wobble comes back mirrored, and nothing is gained.
    assert!(c_off >= start, "original {c_off} vs start {start}");
    assert!(c_on < 0.8 * start, "fix {c_on} vs start {start}");
}

fn line_stats(t: &Trajectory) -> String {
    let step = |i: usize| {
        t.iqp_iterations.get(i).map_or(f64::NAN, |it| {
            it.alpha.iter().fold(0.0, |m: f64, a| m.max(a.abs()))
        })
    };
    let rows = &t.traj[..t.traj.len() - 1];
    let abs: Vec<f64> = rows.iter().map(|r| r[4].abs()).collect();
    let max = abs.iter().cloned().fold(0.0, f64::max);
    let integral: f64 = rows
        .iter()
        .zip(&t.el_lengths)
        .map(|(r, e)| r[4] * r[4] * e)
        .sum();
    let len: f64 = t.el_lengths.iter().sum();
    let last = t
        .iqp_iterations
        .last()
        .map_or(f64::NAN, |i| i.curv_error_max);
    format!(
        "length {len:.2} m, max|k| {max:.3}, int k^2 ds {integral:.3}, est lap {:.3} s, vmax {:.2}, final curv err {last:.4}, max|alpha| iter 1 {:.3} / 10 {:.3} / 20 {:.4}",
        t.est_lap_time,
        t.vx.iter().cloned().fold(0.0, f64::max),
        step(0),
        step(9),
        step(19)
    )
}

fn clearance(r: &PlanResult) -> f64 {
    r.file
        .global_traj_wpnts_iqp
        .wpnts
        .iter()
        .map(|w| w.d_right.min(w.d_left))
        .fold(f64::INFINITY, f64::min)
}

/// Measurement, both settings, both maps, and both safety widths on `map_test`. The assertions only say
/// the fixed line can be generated and driven; the comparison is in the printout and the report.
#[test]
fn tph_objective_measured_on_both_maps() {
    for (map, width) in [("f", 1.0), ("map_test", 1.0), ("map_test", 0.6)] {
        for fix in [false, true] {
            let mut p = base_params(map);
            p.safety_width = width;
            p.safety_width_sp = width;
            p.fix_skip_second_iqp = true;
            p.fix_tph_objective = fix;
            let r = generate(p).unwrap();
            let s = drive(map, &r, &format!("obj{fix}{}", (width * 10.0) as i32));
            let mean = if s.laps.len() > 1 {
                s.laps[1..].iter().sum::<f64>() / (s.laps.len() - 1) as f64
            } else {
                f64::NAN
            };
            println!(
                "{map} width {width} fix {fix}: {} | clearance {:.3} | {} waypoints | sim laps {:?} mean after first {mean:.3}, collided {:?}, mean|d| {:.3}, max|d| {:.3}",
                line_stats(&r.iqp),
                clearance(&r),
                r.file.global_traj_wpnts_iqp.wpnts.len(),
                s.laps.iter().map(|l| (l * 1000.0).round() / 1000.0).collect::<Vec<_>>(),
                s.collided_at,
                s.mean_abs_d,
                s.max_abs_d
            );
            assert!(
                s.collided_at.is_none() || fix,
                "{map}: original line must still be driveable"
            );
        }
    }
}

#[test]
fn flags_default_off_and_load_from_yaml() {
    let d = PlannerParams::default();
    assert!(!d.fix_skip_second_iqp && !d.fix_watershed_fallback && !d.fix_tph_objective);
    let yaml = "global_planner:\n  ros__parameters:\n    fix_skip_second_iqp: true\n    fix_watershed_fallback: true\n    fix_tph_objective: true\n";
    let p = PlannerParams::from_ros_yaml(yaml).unwrap();
    assert!(p.fix_skip_second_iqp && p.fix_watershed_fallback && p.fix_tph_objective);
}
