//! End-to-end parity with the original pipeline, stage by stage, on the real maps. The fixtures come from
//! `baseline/gen_unicorn-globalplan_fixtures.py`, which runs the original without ROS.
//!
//! Tolerances are stated next to each comparison. Two Python runs of the same code differ too (the committed
//! `maps/f/global_waypoints.json` against a fresh run differ by up to 2.1e-8 in ax_mps2 and 5.6e-10 in kappa
//! and vx), so the IQP outputs get tolerances just above that floor.

use serde_json::Value;
use std::path::{Path, PathBuf};
use unicorn_core::{GlobalWaypoints, Wpnt};
use unicorn_globalplan::config::VehicleConfig;
use unicorn_globalplan::image_ops::{distance_transform_l2_5, morph_open, Gray};
use unicorn_globalplan::optimizer::{prep_track, trajectory_optimizer, CurvOptType};
use unicorn_globalplan::output::{resolve_source_map_dir, waypoints_path, GlobalWaypointsFile};
use unicorn_globalplan::planner::{
    add_dist_from_transform, compare_direction, extract_track_bounds,
};
use unicorn_globalplan::publisher::GlobalRepublisher;
use unicorn_globalplan::skeleton::skeletonize_lee;
use unicorn_globalplan::tph::interp_points;
use unicorn_globalplan::{GlobalPlanner, PlanError, PlanResult, PlannerParams};

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn stack() -> PathBuf {
    root().join("../unicorn-racing-stack")
}

fn params(map: &str, map_dir: &Path, reverse: bool) -> PlannerParams {
    let yaml =
        std::fs::read_to_string(stack().join("stack_master/config/global_planner_params.yaml"))
            .unwrap();
    PlannerParams::from_ros_yaml(&yaml)
        .unwrap()
        .for_raceline_generator(map, map_dir, false, reverse)
}

fn run(map: &str, map_dir: &Path, reverse: bool, width: Option<f64>) -> PlanResult {
    let mut p = params(map, map_dir, reverse);
    if let Some(w) = width {
        p.safety_width = w;
        p.safety_width_sp = w;
    }
    let input = stack().join("stack_master/config").join(&p.racecar_version);
    GlobalPlanner::new(p, &input, map_dir)
        .unwrap()
        .global_plan_loop()
        .unwrap()
}

fn stock(map: &str) -> PlanResult {
    run(
        map,
        &stack().join("stack_master/maps").join(map),
        false,
        None,
    )
}

fn fixture(path: &str) -> Value {
    serde_json::from_slice(&std::fs::read(root().join("baseline/fixtures").join(path)).unwrap())
        .unwrap()
}

fn f(v: &Value) -> f64 {
    v.as_f64().unwrap_or(f64::NAN)
}

fn vf(v: &Value) -> Vec<f64> {
    v.as_array().unwrap().iter().map(f).collect()
}

fn rows<const N: usize>(v: &Value) -> Vec<[f64; N]> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|r| {
            let mut out = [0.0; N];
            for (i, o) in out.iter_mut().enumerate() {
                *o = f(&r[i]);
            }
            out
        })
        .collect()
}

/// Skeletons are recorded as skimage's bool array, which the node turns into 0/255.
fn binary(mut g: Gray) -> Gray {
    g.data
        .iter_mut()
        .for_each(|v| *v = if *v != 0 { 255 } else { 0 });
    g
}

/// Expands the driver script's run-length encoding.
fn gray(v: &Value) -> Gray {
    let (h, w) = (
        v["h"].as_u64().unwrap() as usize,
        v["w"].as_u64().unwrap() as usize,
    );
    let mut data = Vec::with_capacity(h * w);
    for (val, run) in v["values"]
        .as_array()
        .unwrap()
        .iter()
        .zip(v["runs"].as_array().unwrap())
    {
        data.resize(
            data.len() + run.as_u64().unwrap() as usize,
            val.as_u64().unwrap() as u8,
        );
    }
    Gray { h, w, data }
}

#[track_caller]
fn close<const N: usize>(a: &[[f64; N]], b: &[[f64; N]], tol: f64, what: &str) -> f64 {
    assert_eq!(a.len(), b.len(), "{what}: length");
    let mut worst = 0.0f64;
    for (x, y) in a.iter().zip(b) {
        for k in 0..N {
            worst = worst.max((x[k] - y[k]).abs());
        }
    }
    println!("    {what}: max |diff| = {worst:.2e} (tol {tol:.0e})");
    assert!(worst <= tol, "{what}: {worst} > {tol}");
    worst
}

#[track_caller]
fn close1(a: &[f64], b: &[f64], tol: f64, what: &str) -> f64 {
    let x: Vec<[f64; 1]> = a.iter().map(|v| [*v]).collect();
    let y: Vec<[f64; 1]> = b.iter().map(|v| [*v]).collect();
    close(&x, &y, tol, what)
}

fn wp_rows(w: &[Wpnt]) -> Vec<[f64; 9]> {
    w.iter()
        .map(|p| {
            [
                p.s_m,
                p.x_m,
                p.y_m,
                p.d_right,
                p.d_left,
                p.psi_rad,
                p.kappa_radpm,
                p.vx_mps,
                p.ax_mps2,
            ]
        })
        .collect()
}

fn check_stages(map: &str) {
    println!("=== stages on {map}");
    let fx = fixture(&format!("globalplan_{map}.json"));
    let r = stock(map);
    assert!(r.bw == gray(&fx["bw"]), "flipped map");
    assert!(r.opening == gray(&fx["opening"]), "opening is exact");
    assert!(
        r.skeleton == binary(gray(&fx["skeleton"])),
        "skeleton is exact"
    );
    let cent: Vec<[f64; 2]> = r
        .centerline
        .iter()
        .map(|p| [f64::from(p[0]), f64::from(p[1])])
        .collect();
    close(
        &cent,
        &rows::<2>(&fx["centerline"]),
        0.0,
        "contour centerline [cells]",
    );
    close(
        &r.centerline_smooth,
        &rows::<2>(&fx["centerline_smooth_oriented"]),
        2e-9,
        "smoothed centerline [cells]",
    );
    close(
        r.bound_r_water.as_ref().unwrap(),
        &rows::<2>(&fx["bound_r_water"]),
        1e-13,
        "right bound [m]",
    );
    close(
        r.bound_l_water.as_ref().unwrap(),
        &rows::<2>(&fx["bound_l_water"]),
        1e-13,
        "left bound [m]",
    );
    close(
        &r.cent_with_dist,
        &rows::<4>(&fx["cent_with_dist"]),
        1e-9,
        "centerline with widths [m]",
    );

    let prep = &fx["prep_track"][0];
    close(
        &r.prepared_reftrack,
        &rows::<4>(&prep["reftrack"]),
        1e-8,
        "prep_track reftrack [m]",
    );
    close(
        &r.prepared_normvec,
        &rows::<2>(&prep["normvec"]),
        1e-9,
        "prep_track normals",
    );

    // Every IQP iteration of both IQP runs, and the QP's iteration counts.
    let mc = fx["opt_min_curv"].as_array().unwrap();
    let iters: Vec<_> = r
        .iqp
        .iqp_iterations
        .iter()
        .chain(&r.iqp_ot.iqp_iterations)
        .collect();
    assert_eq!(iters.len(), mc.len(), "number of IQP iterations");
    let qp_counts = fx["qp_iters"].as_array().unwrap();
    let mut worst_alpha = 0.0f64;
    let mut count_diffs = 0;
    for (i, (it, want)) in iters.iter().zip(mc).enumerate() {
        let want_alpha = vf(&want["alpha"]);
        assert_eq!(it.alpha.len(), want_alpha.len(), "iteration {i}");
        for (a, b) in it.alpha.iter().zip(&want_alpha) {
            worst_alpha = worst_alpha.max((a - b).abs());
        }
        assert!(
            (it.curv_error_max - f(&want["curv_error_max"])).abs() < 1e-6,
            "iteration {i} curv error"
        );
        let qc = &qp_counts[i];
        if (it.qp_iterations[0] as i64, it.qp_iterations[1] as i64)
            != (qc[0].as_i64().unwrap(), qc[1].as_i64().unwrap())
        {
            count_diffs += 1;
        }
    }
    println!("    all {} IQP iterations: max |alpha diff| = {worst_alpha:.2e} m; QP counts differ in {count_diffs}", iters.len());
    assert!(worst_alpha < 1e-6, "alpha {worst_alpha}");

    let opts = fx["trajectory_optimizer"].as_array().unwrap();
    let vels = fx["calc_vel_profile"].as_array().unwrap();
    for (i, (t, name)) in [(&r.iqp, "iqp"), (&r.iqp_ot, "iqp_ot"), (&r.sp, "sp")]
        .into_iter()
        .enumerate()
    {
        close(
            &t.traj,
            &rows::<7>(&opts[i]["traj"]),
            3e-7,
            &format!("{name} trajectory"),
        );
        close1(
            &t.kappa,
            &vf(&vels[i]["kappa"]),
            1e-7,
            &format!("{name} curvature"),
        );
        close1(
            &t.vx,
            &vf(&vels[i]["vx"]),
            1e-7,
            &format!("{name} velocity"),
        );
        let dt = (t.est_lap_time - f(&opts[i]["est_t"])).abs();
        println!(
            "    {name} lap time: {} vs {} (diff {dt:.2e} s)",
            t.est_lap_time,
            f(&opts[i]["est_t"])
        );
        assert!(dt < 1e-8);
        close(
            &t.bound1,
            &rows::<2>(&opts[i]["bound1"]),
            1e-7,
            &format!("{name} bound1"),
        );
        close(
            &t.bound2,
            &rows::<2>(&opts[i]["bound2"]),
            1e-7,
            &format!("{name} bound2"),
        );
    }
    // TPH's alpha, before the node's 7-point moving average.
    let sp_raw =
        unicorn_globalplan::optimizer::moving_average_closed(&vf(&fx["shortest_path_alpha"][0]), 3);
    close1(&r.sp.alpha, &sp_raw, 1e-9, "sp alpha");
    assert_eq!(
        r.file.map_info_str.data,
        fx["result"]["map_info_str"].as_str().unwrap(),
        "map_info_str"
    );
    assert!((r.file.est_lap_time.data - f(&fx["result"]["est_lap_time"])).abs() < 1e-8);
    assert!(r.watershed);
}

#[test]
fn stages_match_on_f() {
    check_stages("f");
}

#[test]
fn stages_match_on_map_test() {
    check_stages("map_test");
}

/// Compares against a committed file. Those were generated before this port, so this also shows whether
/// the file is reproducible from the current configuration.
fn check_committed(r: &PlanResult, path: &Path, tol_xy: f64, tol_dyn: f64) {
    let want = GlobalWaypoints::load(path).unwrap();
    for (got, want, name) in [
        (
            &r.file.centerline_waypoints.wpnts,
            &want.centerline,
            "centerline",
        ),
        (&r.file.global_traj_wpnts_iqp.wpnts, &want.iqp, "iqp"),
        (
            &r.file.global_traj_wpnts_sp.wpnts,
            &want.shortest_path,
            "sp",
        ),
    ] {
        let (a, b) = (wp_rows(got), wp_rows(want));
        let geo = |v: &[[f64; 9]]| {
            v.iter()
                .map(|r| [r[0], r[1], r[2], r[3], r[4]])
                .collect::<Vec<_>>()
        };
        let dyn_ = |v: &[[f64; 9]]| {
            v.iter()
                .map(|r| [r[5], r[6], r[7], r[8]])
                .collect::<Vec<_>>()
        };
        close(
            &geo(&a),
            &geo(&b),
            tol_xy,
            &format!("{name} s,x,y,d_right,d_left vs committed"),
        );
        close(
            &dyn_(&a),
            &dyn_(&b),
            tol_dyn,
            &format!("{name} psi,kappa,vx,ax vs committed"),
        );
    }
    let f = serde_json::from_slice::<Value>(&std::fs::read(path).unwrap()).unwrap();
    assert_eq!(
        r.file.map_info_str.data,
        f["map_info_str"]["data"].as_str().unwrap()
    );
    assert!((r.file.est_lap_time.data - want.est_lap_time).abs() < 1e-8);
}

#[test]
fn matches_committed_f() {
    println!("=== committed maps/f/global_waypoints.json");
    let r = stock("f");
    check_committed(
        &r,
        &stack().join("stack_master/maps/f/global_waypoints.json"),
        1e-9,
        5e-7,
    );
    let committed =
        GlobalWaypointsFile::read(&stack().join("stack_master/maps/f/global_waypoints.json"))
            .unwrap();
    assert_eq!(
        r.file.trackbounds_markers.markers.len(),
        committed.trackbounds_markers.markers.len()
    );
    for (a, b) in r
        .file
        .trackbounds_markers
        .markers
        .iter()
        .zip(&committed.trackbounds_markers.markers)
    {
        assert!((a.pose.position.x - b.pose.position.x).abs() < 1e-13);
        assert_eq!(a.color, b.color);
        assert_eq!(a.id, b.id);
    }
}

/// The committed map_test file was not made with the current yaml's `safety_width: 1.0`. Its IQP and shortest
/// path come from `safety_width = safety_width_sp = 0.6`, which this reproduces. See the report.
#[test]
fn matches_committed_map_test_with_its_safety_width() {
    println!("=== committed maps/map_test/global_waypoints.json at safety_width 0.6");
    let map_dir = stack().join("stack_master/maps/map_test");
    let r = run("map_test", &map_dir, false, Some(0.6));
    check_committed(&r, &map_dir.join("global_waypoints.json"), 1e-9, 5e-7);
}

#[test]
fn stock_yaml_does_not_reproduce_committed_map_test() {
    let r = stock("map_test");
    let want =
        GlobalWaypoints::load(stack().join("stack_master/maps/map_test/global_waypoints.json"))
            .unwrap();
    assert_ne!(r.file.global_traj_wpnts_iqp.wpnts.len(), want.iqp.len());
    assert_eq!(
        r.file.centerline_waypoints.wpnts.len(),
        want.centerline.len()
    );
}

#[test]
fn reverse_mapping_matches() {
    println!("=== reverse_mapping on f");
    let r = run("f", &stack().join("stack_master/maps/f"), true, None);
    let want = root().join("baseline/fixtures/globalplan_f_reverse_waypoints.json");
    check_committed(&r, &want, 1e-9, 5e-7);
}

/// A pillar in the track gives three closed contours, so the node falls back to the distance transform.
/// The original then fails: its second `add_dist_to_cent` gets neither a transform nor bounds and raises an
/// uncaught IOError, so this path never writes a JSON. The port returns the same failure, and everything
/// up to that point is compared.
#[test]
fn distance_transform_fallback_matches_up_to_the_originals_failure() {
    println!("=== watershed fallback on the synthetic map");
    let dir = root().join("baseline/fixtures/globalplan_synth");
    let fx = fixture("globalplan_synth/fixture.json");
    assert_eq!(
        fx["result"]["watershed"], false,
        "fixture took the fallback"
    );
    assert_eq!(fx["result"]["exception"]["type"], "OSError");
    assert_eq!(fx["result"]["exception"]["where"], "add_dist_to_cent");

    let p = params("synth", &dir, false);
    let input = stack().join("stack_master/config").join(&p.racecar_version);
    let mut planner = GlobalPlanner::new(p, &input, &dir).unwrap();
    assert!(matches!(
        planner.global_plan_loop().unwrap_err(),
        PlanError::FallbackHasNoBounds
    ));
    assert!(!planner.watershed);

    // The stages before the failure, called one by one.
    let img = Gray::read_flipped(&dir.join("synth.png")).unwrap();
    let opening = morph_open(&img, 9);
    assert!(opening == gray(&fx["opening"]));
    let skeleton = skeletonize_lee(&opening);
    assert!(skeleton == binary(gray(&fx["skeleton"])));
    let smooth = rows::<2>(&fx["centerline_smooth"]);
    let origin = [-10.0, -7.5];
    assert!(
        extract_track_bounds(&smooth, &opening, 0.05, origin)
            .unwrap()
            .is_none(),
        "not two contours"
    );
    let m: Vec<[f64; 2]> = smooth
        .iter()
        .map(|p| [p[0] * 0.05 + origin[0], p[1] * 0.05 + origin[1]])
        .collect();
    let mut meter_int = interp_points(&m, 0.1);
    let mut oriented = smooth.clone();
    let i0 = meter_int
        .iter()
        .enumerate()
        .min_by(|a, b| a.1[0].hypot(a.1[1]).total_cmp(&b.1[0].hypot(b.1[1])))
        .unwrap()
        .0;
    let prev = meter_int[(i0 + meter_int.len() - 1) % meter_int.len()];
    if !compare_direction(
        (meter_int[i0][1] - prev[1]).atan2(meter_int[i0][0] - prev[0]),
        0.0,
    ) {
        oriented.reverse();
        meter_int.reverse();
    }
    let dist = distance_transform_l2_5(&opening);
    let cwd = add_dist_from_transform(&oriented, &meter_int, &dist, &opening, 0.05);
    close(
        &cwd,
        &rows::<4>(&fx["cent_with_dist"]),
        1e-9,
        "centerline with dist-transform widths",
    );
    let cfg = VehicleConfig::load(&input).unwrap();
    let prepared = prep_track(&cwd, &cfg).unwrap();
    close(
        &prepared.reftrack,
        &rows::<4>(&fx["prep_track"][0]["reftrack"]),
        1e-8,
        "prep_track",
    );
    let iqp = trajectory_optimizer(&prepared, &cfg, CurvOptType::MincurvIqp, 1.0).unwrap();
    close(
        &iqp.traj,
        &rows::<7>(&fx["trajectory_optimizer"][0]["traj"]),
        3e-7,
        "first IQP",
    );
    close(
        &iqp.bound1,
        &rows::<2>(&fx["trajectory_optimizer"][0]["bound1"]),
        1e-7,
        "optimizer bound1",
    );
    close(
        &iqp.bound2,
        &rows::<2>(&fx["trajectory_optimizer"][0]["bound2"]),
        1e-7,
        "optimizer bound2",
    );
}

/// Every key, in file order, in the first `n` bytes after `from`.
fn key_tokens(raw: &str, from: &str, n: usize) -> Vec<String> {
    let start = raw.find(from).expect("section present");
    let end = (start + n).min(raw.len());
    let bytes = &raw.as_bytes()[start..end];
    let mut out = Vec::new();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'"' {
            let mut j = i + 1;
            while j < bytes.len() && bytes[j] != b'"' {
                j += 1;
            }
            let mut k = j + 1;
            while k < bytes.len() && bytes[k] == b' ' {
                k += 1;
            }
            if k < bytes.len() && bytes[k] == b':' {
                out.push(String::from_utf8_lossy(&bytes[i + 1..j]).into_owned());
            }
            i = j + 1;
        } else {
            i += 1;
        }
    }
    out
}

#[test]
fn json_schema_and_key_order_match_committed() {
    let r = stock("f");
    let out = std::env::temp_dir().join(format!("globalplan_schema_{}.json", std::process::id()));
    r.file.write(&out).unwrap();
    let mine = std::fs::read_to_string(&out).unwrap();
    let theirs =
        std::fs::read_to_string(stack().join("stack_master/maps/f/global_waypoints.json")).unwrap();
    std::fs::remove_file(&out).ok();
    for section in [
        "\"map_info_str\"",
        "\"centerline_markers\"",
        "\"centerline_waypoints\"",
        "\"global_traj_markers_iqp\"",
        "\"global_traj_wpnts_iqp\"",
        "\"global_traj_markers_sp\"",
        "\"global_traj_wpnts_sp\"",
        "\"trackbounds_markers\"",
    ] {
        // Number formatting differs in length, so compare the first keys a fixed count apart.
        let a = key_tokens(&mine, section, 3000);
        let b = key_tokens(&theirs, section, 4000);
        let n = 45.min(a.len()).min(b.len());
        assert!(n >= 30, "{section}: only {n} keys");
        assert_eq!(a[..n], b[..n], "{section}");
    }
    // Top-level order follows the sections' offsets.
    let order = |text: &str| {
        let mut v: Vec<(usize, &str)> = [
            "map_info_str",
            "est_lap_time",
            "centerline_markers",
            "centerline_waypoints",
            "global_traj_markers_iqp",
            "global_traj_wpnts_iqp",
            "global_traj_markers_sp",
            "global_traj_wpnts_sp",
            "trackbounds_markers",
        ]
        .iter()
        .map(|k| (text.find(&format!("\"{k}\"")).unwrap(), *k))
        .collect();
        v.sort();
        v.into_iter().map(|(_, k)| k).collect::<Vec<_>>()
    };
    assert_eq!(order(&mine), order(&theirs));
    // Same structure when both are parsed, and values round-trip through the shared loader.
    let parsed: GlobalWaypointsFile = serde_json::from_str(&mine).unwrap();
    assert!(parsed == r.file, "file round-trips exactly");
    let theirs: GlobalWaypointsFile = serde_json::from_str(&theirs).unwrap();
    assert_eq!(
        parsed.centerline_markers.markers[3].kind,
        theirs.centerline_markers.markers[3].kind
    );
    assert_eq!(
        parsed.global_traj_markers_iqp.markers[3].scale.x,
        theirs.global_traj_markers_iqp.markers[3].scale.x
    );
    assert_eq!(
        parsed.global_traj_markers_sp.markers[3].color,
        theirs.global_traj_markers_sp.markers[3].color
    );
}

#[test]
fn publisher_republishes_the_committed_file() {
    let path = stack().join("stack_master/maps/f/global_waypoints.json");
    let mut pb = GlobalRepublisher::from_file(&path).unwrap();
    let out = pb.step(true);
    let (wpnts, markers) = out.global_waypoints.unwrap();
    assert_eq!(wpnts.wpnts.len(), 778);
    assert_eq!(markers.unwrap().markers.len(), 778);
    assert_eq!(out.track_bounds.unwrap().markers.len(), 3404);
    assert!(out.lattice.is_none());

    // Marker switch off: waypoints and track bounds stay, the other markers go.
    let out = pb.step(false);
    let (wpnts, markers) = out.shortest_path.unwrap();
    assert_eq!(wpnts.wpnts.len(), 740);
    assert!(markers.is_none());
    assert_eq!(out.track_bounds.unwrap().markers.len(), 3404);
    pb.glb_markers = None;
    assert!(
        pb.step(true).global_waypoints.is_none(),
        "the original needs both waypoints and markers"
    );
    assert!(pb.step(false).global_waypoints.is_some());

    let msg = pb.glb_wpnts.clone().unwrap();
    let last = msg.wpnts.last().unwrap().s_m;
    pb.glb_wpnts_cb(msg.clone(), Some(last));
    assert_eq!(pb.track_length, Some(last));
    pb.glb_wpnts_cb(msg, None);
    assert_eq!(
        pb.track_length,
        Some(last),
        "an empty message leaves track_length alone"
    );
    let converted = pb.clone().into_messages(
        |w| w.wpnts.len(),
        |m| m.markers.len(),
        |s| s.data,
        |f| f.data as f32,
    );
    assert_eq!(converted.track_bounds, Some(3404));
    let empty: GlobalRepublisher = GlobalRepublisher::default();
    assert!(empty.step(true).global_waypoints.is_none());
}

#[test]
fn map_paths_follow_symlinks_like_the_original() {
    let root = std::env::temp_dir().join(format!("globalplan_paths_{}", std::process::id()));
    let (src, share) = (root.join("src/maps/m"), root.join("share/stack_master"));
    let install = share.join("maps/m");
    std::fs::create_dir_all(&src).unwrap();
    std::fs::create_dir_all(&install).unwrap();
    std::fs::write(src.join("m.yaml"), "x").unwrap();
    std::os::unix::fs::symlink(src.join("m.yaml"), install.join("m.yaml")).unwrap();
    let real = std::fs::canonicalize(&src).unwrap();
    assert_eq!(resolve_source_map_dir(&install, "m"), real);
    assert_eq!(
        waypoints_path(&share, "m"),
        real.join("global_waypoints.json")
    );
    // Nothing resolvable: the given path stays.
    assert_eq!(resolve_source_map_dir(&install, "other"), install);
    assert_eq!(resolve_source_map_dir(Path::new(""), "m"), PathBuf::new());
    std::fs::remove_dir_all(&root).ok();
}

#[test]
fn bad_inputs_are_errors_not_panics() {
    let dir = std::env::temp_dir().join(format!("globalplan_bad_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let config = stack().join("stack_master/config/CAR");
    let p = |map: &str| params(map, &dir, false);
    assert!(
        GlobalPlanner::new(p("missing"), &config, &dir).is_err(),
        "no yaml"
    );

    std::fs::write(
        dir.join("noorigin.yaml"),
        "resolution: 0.05\norigin: [1.0]\n",
    )
    .unwrap();
    assert!(
        GlobalPlanner::new(p("noorigin"), &config, &dir).is_err(),
        "short origin"
    );

    std::fs::write(
        dir.join("nopng.yaml"),
        "resolution: 0.05\norigin: [0, 0, 0]\n",
    )
    .unwrap();
    let mut planner = GlobalPlanner::new(p("nopng"), &config, &dir).unwrap();
    assert!(planner.global_plan_loop().is_err(), "no image");

    // A blank map has no skeleton contour at all.
    std::fs::write(
        dir.join("blank.yaml"),
        "resolution: 0.05\norigin: [0, 0, 0]\n",
    )
    .unwrap();
    image::GrayImage::new(64, 64)
        .save(dir.join("blank.png"))
        .unwrap();
    let mut planner = GlobalPlanner::new(p("blank"), &config, &dir).unwrap();
    assert!(planner.global_plan_loop().is_err(), "blank map");

    let mut bad = p("blank");
    bad.enable_mintime = true;
    assert!(
        GlobalPlanner::new(bad, &config, &dir).is_err(),
        "mintime is refused"
    );
    let mut bad = p("blank");
    bad.create_map = true;
    assert!(
        GlobalPlanner::new(bad, &config, &dir).is_err(),
        "create_map is refused"
    );
    std::fs::remove_dir_all(&dir).ok();

    let missing = dir.join("nothing/racecar");
    assert!(
        GlobalPlanner::new(p("blank"), &missing, &dir).is_err(),
        "no ini"
    );
}
