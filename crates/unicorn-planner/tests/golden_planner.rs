//! Replays event logs recorded from the ORIGINAL Python nodes on the real `f` map.
//! Regenerate with `baseline/.env/bin/python baseline/gen_planner_fixtures.py`.
//! Run with `--nocapture` to see the measured errors that the report quotes.

use serde_json::Value;
use std::collections::BTreeMap;
use std::path::PathBuf;
use unicorn_core::msgs::{BehaviorStrategy, LaserScan, Obstacle, OtWpntArray};
use unicorn_core::{GlobalWaypoints, Wpnt};
use unicorn_planner::ccma::Ccma;
use unicorn_planner::dynamic_avoidance::DynamicParams;
use unicorn_planner::interp::{BPolyCubic, InterpolatedUnivariateSpline, PiecewiseCubic};
use unicorn_planner::local_planning::{quaternion_to_yaw, scan_to_xy, LocalPlanningParams, Track};
use unicorn_planner::recovery::RecoveryParams;
use unicorn_planner::savgol::savgol_filter_quadratic;
use unicorn_planner::spliner::SplinerParams;
use unicorn_planner::static_avoidance::StaticParams;
use unicorn_planner::tph::calc_head_curv_num;
use unicorn_planner::update_waypoints::UpdateWaypointsParams;
use unicorn_planner::{
    quat2euler_yaw, DynamicAvoidance, GridFilter, LocalPlanning, ObstacleSpliner, OccupancyGrid,
    RecoverySpliner, StartSplineV1, StartSplineV2, StaticAvoidance, UpdateWaypoints,
};

const SCALE: f64 = 0.8;
const PATH_TOL: f64 = 1e-9;

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn fixture(name: &str) -> Value {
    let path = root().join(format!("baseline/fixtures/planner_{name}.json"));
    let bytes = std::fs::read(&path).unwrap_or_else(|e| {
        panic!(
            "{}: {e}; run baseline/gen_planner_fixtures.py",
            path.display()
        )
    });
    serde_json::from_slice(&bytes).unwrap()
}

fn num(v: &Value) -> f64 {
    match v {
        Value::String(s) if s == "nan" => f64::NAN,
        Value::String(s) if s == "inf" => f64::INFINITY,
        Value::String(s) if s == "-inf" => f64::NEG_INFINITY,
        _ => v.as_f64().unwrap_or_else(|| panic!("not a number: {v}")),
    }
}

fn nums(v: &Value) -> Vec<f64> {
    v.as_array().unwrap().iter().map(num).collect()
}

fn pairs(v: &Value) -> Vec<[f64; 2]> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|p| [num(&p[0]), num(&p[1])])
        .collect()
}

fn map_dir() -> PathBuf {
    root().join("../unicorn-racing-stack/stack_master/maps/f")
}

fn raceline() -> Vec<Wpnt> {
    GlobalWaypoints::load(map_dir().join("global_waypoints.json"))
        .unwrap()
        .iqp
}

fn scaled() -> Vec<Wpnt> {
    raceline()
        .into_iter()
        .map(|w| Wpnt {
            vx_mps: w.vx_mps * SCALE,
            ..w
        })
        .collect()
}

/// nav2 map_server's trinary conversion for `f.yaml`, as the fixture generator applies it.
fn occupancy() -> OccupancyGrid {
    let img = image::open(map_dir().join("f.png")).unwrap().into_luma8();
    let (w, h) = (img.width() as usize, img.height() as usize);
    let mut data = vec![0i8; w * h];
    for y in 0..h {
        for x in 0..w {
            let occ = (255.0 - f64::from(img.get_pixel(x as u32, (h - 1 - y) as u32).0[0])) / 255.0;
            data[y * w + x] = if occ > 0.65 {
                100
            } else if occ < 0.196 {
                0
            } else {
                -1
            };
        }
    }
    OccupancyGrid {
        width: w,
        height: h,
        resolution: 0.05,
        origin_x: -5.0,
        origin_y: -8.35,
        data,
    }
}

fn obstacle(v: &Value) -> Obstacle {
    Obstacle {
        id: v["id"].as_i64().unwrap() as i32,
        s_start: num(&v["s_start"]),
        s_end: num(&v["s_end"]),
        s_center: num(&v["s_center"]),
        d_center: num(&v["d_center"]),
        d_left: num(&v["d_left"]),
        d_right: num(&v["d_right"]),
        size: num(&v["size"]),
        vs: num(&v["vs"]),
        vd: num(&v["vd"]),
        is_static: v["is_static"].as_bool().unwrap(),
        is_visible: true,
        ..Obstacle::default()
    }
}

fn obstacles(v: &Value) -> Vec<Obstacle> {
    v.as_array().unwrap().iter().map(obstacle).collect()
}

/// Largest absolute error per field across a test, plus outcome counts.
#[derive(Default)]
struct Report {
    max_err: BTreeMap<&'static str, f64>,
    points: usize,
    outcomes: BTreeMap<String, usize>,
}

impl Report {
    fn close(&mut self, field: &'static str, a: f64, b: f64, tol: f64, ctx: &str) {
        if a.is_nan() && b.is_nan() {
            return;
        }
        assert!(
            !a.is_nan() && !b.is_nan(),
            "{ctx} {field}: rust {a} python {b}"
        );
        if a == b {
            self.max_err.entry(field).or_insert(0.0);
            return;
        }
        let e = (a - b).abs();
        let m = self.max_err.entry(field).or_insert(0.0);
        if e > *m {
            *m = e;
        }
        assert!(e <= tol, "{ctx} {field}: rust {a} python {b} (err {e:e})");
    }

    fn path(&mut self, got: &[Wpnt], want: &Value, ctx: &str) {
        let x = nums(&want["x_m"]);
        assert_eq!(got.len(), x.len(), "{ctx}: path length");
        self.points += got.len();
        let cols = [
            ("x_m", &want["x_m"]),
            ("y_m", &want["y_m"]),
            ("s_m", &want["s_m"]),
            ("d_m", &want["d_m"]),
            ("vx_mps", &want["vx_mps"]),
            ("psi_rad", &want["psi_rad"]),
            ("kappa_radpm", &want["kappa_radpm"]),
            ("id", &want["id"]),
        ];
        for (field, col) in cols {
            let c = nums(col);
            for (i, w) in got.iter().enumerate() {
                let v = match field {
                    "x_m" => w.x_m,
                    "y_m" => w.y_m,
                    "s_m" => w.s_m,
                    "d_m" => w.d_m,
                    "vx_mps" => w.vx_mps,
                    "psi_rad" => w.psi_rad,
                    "kappa_radpm" => w.kappa_radpm,
                    _ => f64::from(w.id),
                };
                let tol = if field == "kappa_radpm" {
                    1e-6
                } else {
                    PATH_TOL
                };
                self.close(field, v, c[i], tol, &format!("{ctx}[{i}]"));
            }
        }
    }

    fn outcome(&mut self, name: impl Into<String>) {
        *self.outcomes.entry(name.into()).or_insert(0) += 1;
    }

    fn print(&self, title: &str) {
        println!(
            "[{title}] points={} outcomes={:?} max_err={:?}",
            self.points, self.outcomes, self.max_err
        );
    }
}

fn expected_error(expect: &Value) -> bool {
    expect.get("error").is_some()
}

fn check_ot(rep: &mut Report, out: &OtWpntArray, expect: &Value, ctx: &str) {
    rep.path(&out.wpnts, &expect["wpnts"], ctx);
    assert_eq!(
        out.ot_side,
        expect["ot_side"].as_str().unwrap(),
        "{ctx}: ot_side"
    );
    assert_eq!(
        out.ot_line,
        expect["ot_line"].as_str().unwrap(),
        "{ctx}: ot_line"
    );
    assert_eq!(
        out.side_switch,
        expect["side_switch"].as_bool().unwrap(),
        "{ctx}: side_switch"
    );
    rep.close(
        "last_switch_time",
        out.last_switch_time,
        num(&expect["last_switch_time"]),
        1e-12,
        ctx,
    );
    rep.close("stamp", out.stamp, num(&expect["stamp"]), 1e-12, ctx);
    rep.outcome(if out.wpnts.is_empty() {
        "empty"
    } else {
        "path"
    });
}

fn spliner_params(p: &Value, base: SplinerParams) -> SplinerParams {
    let mut o = base;
    for (k, v) in p.as_object().unwrap() {
        let f = num(v);
        match k.as_str() {
            "pre_apex_dist0" => o.pre_apex_dist0 = f,
            "pre_apex_dist1" => o.pre_apex_dist1 = f,
            "pre_apex_dist2" => o.pre_apex_dist2 = f,
            "evasion_dist" => o.evasion_dist = f,
            "post_apex_dist0" => o.post_apex_dist0 = f,
            "fixed_pred_time" => o.fixed_pred_time = f,
            other => panic!("unhandled param {other}"),
        }
    }
    o
}

#[test]
fn spliner_matches_original() {
    let cases = fixture("spliner");
    let (gb, sc) = (raceline(), scaled());
    let mut rep = Report::default();
    for case in cases.as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let st = &case["state"];
        let mut params = SplinerParams::default();
        let mut node = ObstacleSpliner::new(&params, 0.0);
        params.rebase_on(node.tuning());
        node.on_global_waypoints(&gb).unwrap();
        node.on_global_waypoints_scaled(sc.clone());
        node.on_odom_frenet(num(&st["s"]), num(&st["d"]), num(&st["vs"]));
        for ev in case["events"].as_array().unwrap() {
            match ev["type"].as_str().unwrap() {
                "params" => {
                    params = spliner_params(&ev["params"], params);
                    node.set_params(&params);
                    params.rebase_on(node.tuning());
                }
                "obstacles" => node.on_obstacles(obstacles(&ev["obstacles"])),
                "step" => {
                    let got = node.step(num(&ev["now"]));
                    let expect = &ev["expect"];
                    if expected_error(expect) {
                        assert!(
                            got.is_err(),
                            "{name}: python raised {expect}, rust returned Ok"
                        );
                        rep.outcome("raises");
                        continue;
                    }
                    let out = got.unwrap_or_else(|e| panic!("{name}: {e}"));
                    check_ot(&mut rep, &out, expect, name);
                    assert_eq!(
                        node.last_ot_side(),
                        expect["node_last_side"].as_str().unwrap(),
                        "{name}"
                    );
                    rep.close(
                        "node_last_switch",
                        node.last_switch_time(),
                        num(&expect["node_last_switch"]),
                        1e-12,
                        name,
                    );
                    // The in-place propagation of the held message.
                    for (o, w) in node.obstacles().iter().zip(nums(&expect["held_s_center"])) {
                        rep.close("held_s_center", o.s_center, w, 1e-9, name);
                    }
                }
                other => panic!("{other}"),
            }
        }
        let d = &case["params_derived"];
        if case["events"]
            .as_array()
            .unwrap()
            .iter()
            .all(|e| e["type"] != "params")
        {
            let t = node.tuning();
            for (a, b) in t.spline_params.iter().zip(nums(&d["spline_params"])) {
                rep.close("spline_params", *a, b, 1e-12, name);
            }
            rep.close(
                "evasion_dist",
                t.evasion_dist,
                num(&d["evasion_dist"]),
                1e-12,
                name,
            );
            rep.close(
                "fixed_pred_time",
                t.fixed_pred_time,
                num(&d["fixed_pred_time"]),
                1e-12,
                name,
            );
        } else {
            let t = node.tuning();
            for (a, b) in t.spline_params.iter().zip(nums(&d["spline_params"])) {
                rep.close("spline_params", *a, b, 1e-12, name);
            }
        }
    }
    rep.print("spliner");
}

#[test]
fn static_avoidance_matches_original() {
    let cases = fixture("static");
    let (gb, sc, map) = (raceline(), scaled(), occupancy());
    let mut rep = Report::default();
    for case in cases.as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let st = &case["state"];
        let mut params = StaticParams::default();
        let mut node = StaticAvoidance::new(&params).unwrap();
        if case["with_map"].as_bool().unwrap() {
            node.on_map(&map).unwrap();
        }
        node.on_global_waypoints(&gb).unwrap();
        node.on_global_waypoints_scaled(sc.clone());
        node.on_odom_frenet(num(&st["s"]));
        node.on_odom(num(&st["x"]), num(&st["y"]), num(&st["yaw"]));
        for ev in case["events"].as_array().unwrap() {
            match ev["type"].as_str().unwrap() {
                "params" => {
                    for (k, v) in ev["params"].as_object().unwrap() {
                        let f = num(v);
                        match k.as_str() {
                            "kernel_size" => params.kernel_size = f as i64,
                            "evasion_dist" => params.evasion_dist = f,
                            "spline_scale" => params.spline_scale = f,
                            "post_min_dist" => params.post_min_dist = f,
                            "post_sampling_dist" => params.post_sampling_dist = f,
                            other => panic!("{other}"),
                        }
                    }
                    node.set_params(&params).unwrap();
                }
                "behavior" => node.on_behavior(&BehaviorStrategy {
                    overtaking_targets: obstacles(&ev["obstacles"]),
                    ..BehaviorStrategy::default()
                }),
                "step" => {
                    let got = node.step(num(&ev["now"]));
                    let expect = &ev["expect"];
                    if expected_error(expect) {
                        assert!(got.is_err(), "{name}: python raised {expect}");
                        rep.outcome("raises");
                        continue;
                    }
                    check_ot(
                        &mut rep,
                        &got.unwrap_or_else(|e| panic!("{name}: {e}")),
                        expect,
                        name,
                    );
                }
                other => panic!("{other}"),
            }
        }
    }
    rep.print("static_avoidance");
}

#[test]
fn start_splines_match_original() {
    let cases = fixture("start");
    let (gb, sc, map) = (raceline(), scaled(), occupancy());
    let mut rep = Report::default();
    for case in cases.as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let st = &case["state"];
        let target = case["params"].get("start_target_m").map_or(1.0, num);
        let (x, y, yaw, s) = (num(&st["x"]), num(&st["y"]), num(&st["yaw"]), num(&st["s"]));
        let check = |rep: &mut Report, got: Result<OtWpntArray, _>, expect: &Value| {
            if expected_error(expect) {
                assert!(got.is_err(), "{name}: python raised {expect}");
                rep.outcome("raises");
            } else {
                let got: OtWpntArray =
                    got.unwrap_or_else(|e: unicorn_planner::PlannerError| panic!("{name}: {e}"));
                check_ot(rep, &got, expect, name);
            }
        };
        if case["version"].as_i64().unwrap() == 1 {
            let mut node = StartSplineV1::new(target).unwrap();
            node.on_map(&map).unwrap();
            node.on_global_waypoints(&gb).unwrap();
            node.on_global_waypoints_scaled(sc.clone());
            node.on_odom_frenet(s);
            node.on_odom(x, y, yaw);
            for ev in case["events"].as_array().unwrap() {
                check(&mut rep, node.step(num(&ev["now"])), &ev["expect"]);
            }
        } else {
            let mut node = StartSplineV2::new(target).unwrap();
            node.on_map(&map).unwrap();
            node.on_global_waypoints(&gb).unwrap();
            node.on_global_waypoints_scaled(sc.clone());
            node.on_odom_frenet(s);
            node.on_odom(x, y, yaw);
            for ev in case["events"].as_array().unwrap() {
                match ev["type"].as_str().unwrap() {
                    "click" => node.on_goal_pose(num(&ev["x"]), num(&ev["y"]), num(&ev["yaw"])),
                    "clear_clicks" => node.on_save_start_traj(),
                    "step" => check(&mut rep, node.step(num(&ev["now"])), &ev["expect"]),
                    other => panic!("{other}"),
                }
            }
        }
    }
    rep.print("start_spline");
}

#[test]
fn recovery_matches_original() {
    let cases = fixture("recovery");
    let (gb, sc, map) = (raceline(), scaled(), occupancy());
    let mut rep = Report::default();
    for case in cases.as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let st = &case["state"];
        let mut params = RecoveryParams::default();
        let mut node = RecoverySpliner::new(&params).unwrap();
        node.on_map(&map).unwrap();
        node.on_global_waypoints(&gb).unwrap();
        node.on_global_waypoints_scaled(sc.clone());
        node.on_odom_frenet(num(&st["s"]), num(&st["d"]));
        node.on_odom(num(&st["x"]), num(&st["y"]), num(&st["yaw"]));
        for ev in case["events"].as_array().unwrap() {
            match ev["type"].as_str().unwrap() {
                "params" => {
                    for (k, v) in ev["params"].as_object().unwrap() {
                        let f = num(v);
                        match k.as_str() {
                            "smooth_len" => params.smooth_len = f,
                            "spline_scale" => params.spline_scale = f,
                            "min_candidates_lookahead_n" => {
                                params.min_candidates_lookahead_n = f as i64
                            }
                            "num_kappas" => params.num_kappas = f as i64,
                            "kernel_size" => params.kernel_size = f as i64,
                            other => panic!("{other}"),
                        }
                    }
                    node.set_params(&params).unwrap();
                }
                "ot_wpnts" => {
                    let wpnts = ev["points"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .map(|p| Wpnt {
                            x_m: num(&p[0]),
                            y_m: num(&p[1]),
                            s_m: num(&p[2]),
                            d_m: num(&p[3]),
                            ..Wpnt::default()
                        })
                        .collect();
                    node.on_ot_wpnts(
                        &OtWpntArray {
                            wpnts,
                            ..OtWpntArray::default()
                        },
                        num(&ev["now"]),
                    );
                }
                "step" => {
                    let got = node.step(num(&ev["now"]));
                    let expect = &ev["expect"];
                    if expected_error(expect) {
                        assert!(got.is_err(), "{name}: python raised {expect}");
                        rep.outcome("raises");
                        continue;
                    }
                    let out = got.unwrap_or_else(|e| panic!("{name}: {e}"));
                    rep.path(
                        &out.recovery,
                        &expect["recovery"],
                        &format!("{name}/recovery"),
                    );
                    rep.path(&out.blended, &expect["blended"], &format!("{name}/blended"));
                    rep.outcome(if out.recovery.is_empty() {
                        "recovery_empty"
                    } else {
                        "recovery_path"
                    });
                    rep.outcome(if out.blended.is_empty() {
                        "blended_empty"
                    } else {
                        "blended_path"
                    });
                }
                other => panic!("{other}"),
            }
        }
    }
    rep.print("recovery");
}

#[test]
fn dynamic_avoidance_matches_original() {
    let data = fixture("dynamic");
    assert!(
        data["original_wait_for_messages_raises"].is_string(),
        "the fixture records the startup crash"
    );
    let (gb, sc, map) = (raceline(), scaled(), occupancy());
    let mut rep = Report::default();
    for case in data["cases"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let st = &case["state"];
        let mut params = DynamicParams::default();
        let mut node = DynamicAvoidance::new(&params).unwrap();
        node.on_map(&map).unwrap();
        node.on_global_waypoints(&gb).unwrap();
        node.on_global_waypoints_scaled(sc.clone()).unwrap();
        node.on_behavior();
        node.on_odom_frenet(num(&st["s"]), num(&st["d"]), num(&st["vs"]));
        node.on_odom(num(&st["x"]), num(&st["y"]), num(&st["yaw"]));
        for ev in case["events"].as_array().unwrap() {
            match ev["type"].as_str().unwrap() {
                "params" => {
                    for (k, v) in ev["params"].as_object().unwrap() {
                        let f = num(v);
                        match k.as_str() {
                            "evasion_dist" => params.evasion_dist = f,
                            "spline_bound_mindist" => params.spline_bound_mindist = f,
                            "lookahead_dist" => params.lookahead_dist = f,
                            "back_to_raceline_after" => params.back_to_raceline_after = f,
                            "obs_traj_tresh" => params.obs_traj_tresh = f,
                            other => panic!("{other}"),
                        }
                    }
                    node.set_params(&params);
                }
                "ot_section" => node.on_ot_section_check(ev["value"].as_bool().unwrap()),
                "obstacles" => node.on_obstacles(obstacles(&ev["obstacles"])),
                "updated" => node.on_updated_waypoints(&sc).unwrap(),
                "prediction" => {
                    node.on_obstacle_prediction(obstacles(&ev["obstacles"]));
                    node.on_prediction_id(ev["id"].as_i64().unwrap() as i32);
                }
                "step" => {
                    let got = node.step(num(&ev["now"]));
                    let expect = &ev["expect"];
                    if expected_error(expect) {
                        assert!(got.is_err(), "{name}: python raised {expect}");
                        rep.outcome("raises");
                        continue;
                    }
                    let out = got.unwrap_or_else(|e| panic!("{name}: {e}"));
                    match (&out.evasion, expect["evasion"].is_null()) {
                        (None, true) => rep.outcome("none"),
                        (Some(ot), false) => {
                            rep.path(&ot.wpnts, &expect["evasion"], name);
                            rep.outcome("path");
                        }
                        (a, b) => panic!(
                            "{name}: rust {:?} python null={b}",
                            a.as_ref().map(|o| o.wpnts.len())
                        ),
                    }
                    match (&out.merger, expect["merger"].is_null()) {
                        (None, true) => {}
                        (Some(m), false) => {
                            let w = nums(&expect["merger"]);
                            rep.close("merger", m[0], w[0], PATH_TOL, name);
                            rep.close("merger", m[1], w[1], PATH_TOL, name);
                        }
                        (a, b) => panic!("{name}: merger rust {a:?} python null={b}"),
                    }
                    assert_eq!(
                        node.last_ot_side(),
                        expect["last_ot_side"].as_str().unwrap(),
                        "{name}"
                    );
                    let (r, k) = node.radius_state();
                    rep.close("min_radius", r, num(&expect["min_radius"]), 1e-12, name);
                    rep.close("max_kappa", k, num(&expect["max_kappa"]), 1e-12, name);
                }
                other => panic!("{other}"),
            }
        }
    }
    rep.print("dynamic_avoidance");
}

#[test]
fn update_waypoints_matches_original() {
    let data = fixture("update");
    let (gb, sc) = (raceline(), scaled());
    let mut params = UpdateWaypointsParams::default();
    let mut node = UpdateWaypoints::new(&params);
    node.on_global_waypoints(&gb);
    node.on_global_waypoints_scaled(sc);
    let mut rep = Report::default();
    for ev in data["events"].as_array().unwrap() {
        let e = &ev["event"];
        match e[0].as_str().unwrap() {
            "odom" => node.on_odom_frenet(num(&e[1]), num(&e[2]), num(&e[3])),
            "state" => node.on_state_machine(e[1].as_str().unwrap(), num(&e[2])),
            _ => {
                params.update_waypoints = e[1].as_bool().unwrap();
                params.speed_offset = num(&e[2]);
                node.set_params(&params);
            }
        }
        let got = node.step().unwrap();
        for (w, v) in got.iter().zip(nums(&ev["vx"])) {
            rep.close("vx_mps", w.vx_mps, v, 1e-12, "update_waypoints");
            rep.points += 1;
        }
    }
    rep.close(
        "max_speed",
        node.max_speed_scaled(),
        num(&data["max_speed_scaled"]),
        1e-12,
        "max_speed",
    );
    rep.print("update_waypoints");
}

#[test]
fn local_planning_matches_original() {
    let data = fixture("local");
    let gb = raceline();
    let mut rep = Report::default();
    let base: LocalPlanningParams = serde_json::from_value(data["params"].clone())
        .map_err(|e| e.to_string())
        .unwrap();
    let scan = LaserScan {
        angle_min: -1.0,
        angle_increment: 0.1,
        ranges: vec![1.0; 20],
        ..LaserScan::default()
    };
    for case in data["cases"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let mut params = base.clone();
        for (k, v) in case["overrides"].as_object().unwrap() {
            match k.as_str() {
                "mode" => params.mode = v.as_str().unwrap().to_string(),
                "d_safe" => params.d_safe = num(v),
                "clamp_to_walls" => params.clamp_to_walls = v.as_bool().unwrap(),
                other => panic!("{other}"),
            }
        }
        let mut node = LocalPlanning::new(&params);
        node.on_global_waypoints(&gb).unwrap();
        let mut t = 0.0;
        for (tick, expect) in case["ticks"]
            .as_array()
            .unwrap()
            .iter()
            .zip(case["results"].as_array().unwrap())
        {
            let st = &tick["state"];
            node.on_odom(
                num(&st["x"]),
                num(&st["y"]),
                num(&st["yaw"]),
                num(&st["vs"]),
            );
            node.track = if tick["track"].is_null() {
                None
            } else {
                let v = nums(&tick["track"]);
                Some(Track {
                    state: [v[0], v[1], v[2], v[3]],
                    misses: 0,
                })
            };
            t += 0.05;
            let got = node.on_scan(&scan, t);
            if expected_error(expect) {
                assert!(got.is_err(), "{name}: python raised {expect}");
                rep.outcome("raises");
                break;
            }
            let out = got
                .unwrap_or_else(|e| panic!("{name}: {e}"))
                .expect("pose and waypoints were given");
            assert_eq!(
                out.used_mode.name(),
                expect["used_mode"].as_str().unwrap(),
                "{name}"
            );
            rep.path(&out.wpnts, &expect["wpnts"], name);
            let (s, d) = node.ego_frenet();
            rep.close("ego_s", s, num(&expect["ego"][0]), 1e-8, name);
            rep.close("ego_d", d, num(&expect["ego"][1]), 1e-9, name);
            assert_eq!(
                node.avoid_state().map(|a| a.label),
                expect["committed"].as_str(),
                "{name}"
            );
            assert_eq!(
                node.track.is_some(),
                expect["track_left"].as_bool().unwrap(),
                "{name}"
            );
            rep.outcome(out.used_mode.name());
        }
    }
    let mut node = LocalPlanning::new(&base);
    node.on_global_waypoints(&gb).unwrap();
    for p in data["frenet_probe"].as_array().unwrap() {
        let (x, y) = node.to_cartesian(num(&p["s"]), num(&p["d"])).unwrap();
        rep.close("to_cartesian", x, num(&p["x"]), 1e-10, "probe");
        rep.close("to_cartesian", y, num(&p["y"]), 1e-10, "probe");
        let (s, d) = node.to_frenet(x + 0.02, y - 0.01).unwrap();
        rep.close("to_frenet", s, num(&p["frenet"][0]), 1e-8, "probe");
        rep.close("to_frenet", d, num(&p["frenet"][1]), 1e-9, "probe");
    }
    for h in data["helpers"]["quat_yaw"].as_array().unwrap() {
        let q = nums(&h["q"]);
        rep.close(
            "quat_yaw",
            quaternion_to_yaw(q[1], q[2], q[3], q[0]),
            num(&h["local"]),
            1e-12,
            "yaw",
        );
        rep.close(
            "quat2euler",
            quat2euler_yaw(q[0], q[1], q[2], q[3]),
            num(&h["t3d"]),
            1e-12,
            "t3d",
        );
    }
    let mut free = base.clone();
    free.mode = "free".to_string();
    let mut node = LocalPlanning::new(&free);
    node.on_global_waypoints(&gb).unwrap();
    for c in data["helpers"]["candidates"].as_array().unwrap() {
        node.on_odom(num(&c["x"]), num(&c["y"]), 0.0, 0.0);
        node.plan().unwrap();
        let (ego_s, _) = node.ego_frenet();
        let sign = num(&c["sign"]);
        let st = node
            .make_avoidance_state(
                ego_s + num(&c["gap"]),
                sign * base.d_safe,
                "probe",
                num(&c["d_obs"]),
            )
            .unwrap()
            .unwrap();
        rep.close("cand_s_d", st.s_d, num(&c["s_d"]), 1e-9, "cand");
        let d_seq = nums(&c["d_seq"]);
        match (
            node.evaluate_state(&st, num(&c["ox"]), num(&c["oy"])),
            c["cost"].is_null(),
        ) {
            (None, true) => rep.outcome("cand_infeasible"),
            (Some(cost), false) => {
                rep.close("cand_cost", cost, num(&c["cost"]), 1e-9, "cand");
                rep.outcome("cand_feasible");
            }
            (a, b) => panic!("candidate cost: rust {a:?}, python null={b}"),
        }
        // Rust's own samples: its ego_s differs from Python's by ulps, and a Python sample just
        // below that ego_s would wrap a whole lap in `_avoid_d_at`.
        let seq = unicorn_planner::np::linspace(st.ego_s_init, st.s_d, 60);
        for (i, (s, d)) in seq.iter().zip(&d_seq).enumerate() {
            rep.close(
                "cand_d",
                node.avoid_d_at(&st, *s).unwrap(),
                *d,
                1e-9,
                &format!("cand i={i}"),
            );
        }
    }
    assert!(
        data["helpers"]["gap_1e-9"].is_string(),
        "the original rejects this raceline"
    );
    let mut open_line = gb.clone();
    open_line[gb.len() - 1].x_m += 1e-9;
    assert!(LocalPlanning::new(&base)
        .on_global_waypoints(&open_line)
        .is_err());
    let s = &data["helpers"]["scan"];
    let xy = scan_to_xy(&nums(&s["ranges"]), -0.5, 0.25);
    for (a, b) in xy.x.iter().zip(nums(&s["x"])) {
        rep.close("scan_to_xy", *a, b, 1e-12, "scan");
    }
    for (a, b) in xy.y.iter().zip(nums(&s["y"])) {
        rep.close("scan_to_xy", *a, b, 1e-12, "scan");
    }
    rep.print("local_planning");
}

#[test]
fn local_yaml_loads_the_values_the_launch_uses() {
    let path = root().join("../creating_autonomous_car/stack_master/config/local_planning.yaml");
    let p = LocalPlanningParams::from_ros_yaml(&std::fs::read_to_string(path).unwrap()).unwrap();
    assert_eq!(p.mode, "spline_avoid");
    assert_eq!(p.trigger_range, 10.0);
    assert_eq!(p.margin, 0.1);
    let d = LocalPlanningParams::default();
    assert_eq!(d.trigger_range, 8.0);
    assert_eq!(d.margin, 0.2);
    assert!(LocalPlanningParams::from_ros_yaml("{}").is_err());
}

type Build<'a> = &'a dyn Fn(&[f64], &[f64], &Value) -> PiecewiseCubic;

fn name_rel(name: &'static str) -> &'static str {
    match name {
        "natural" => "natural_extrap_rel",
        _ => "pchip_extrap_rel",
    }
}

#[test]
fn interpolators_match_scipy() {
    let d = fixture("interp");
    let mut rep = Report::default();
    println!(
        "scipy {} numpy {}",
        d["versions"]["scipy"], d["versions"]["numpy"]
    );
    // Far extrapolation amplifies rounding, so it is scored by relative error.
    let inside = |c: &Value, t: f64| {
        let x = nums(&c["x"]);
        t >= x[0] && t <= x[x.len() - 1]
    };
    for c in d["bpoly"].as_array().unwrap() {
        let p = BPolyCubic::from_derivatives(&nums(&c["x"]), &pairs(&c["yi"])).unwrap();
        for (q, v) in nums(&c["q"]).iter().zip(nums(&c["v"])) {
            if inside(c, *q) {
                rep.close("bpoly_interior", p.eval(*q), v, 1e-12, "bpoly");
            } else {
                rep.close(
                    "bpoly_extrap_rel",
                    p.eval(*q) / (1.0 + v.abs()),
                    v / (1.0 + v.abs()),
                    1e-12,
                    "bpoly",
                );
            }
            rep.points += 1;
        }
    }
    for c in d["ius"].as_array().unwrap() {
        let p = InterpolatedUnivariateSpline::new(&nums(&c["x"]), &nums(&c["y"])).unwrap();
        for (q, v) in nums(&c["q"]).iter().zip(nums(&c["v"])) {
            if inside(c, *q) {
                rep.close("ius_interior", p.eval(*q), v, 1e-11, "ius");
            } else {
                rep.close(
                    "ius_extrap_rel",
                    p.eval(*q) / (1.0 + v.abs()),
                    v / (1.0 + v.abs()),
                    1e-10,
                    "ius",
                );
            }
            rep.points += 1;
        }
    }
    let mut cubic = |name: &'static str, key: &str, build: Build| {
        for c in d[key].as_array().unwrap() {
            let (x, y) = (nums(&c["x"]), nums(&c["y"]));
            let p = build(&x, &y, c);
            let q = nums(&c["q"]);
            for (nu, col) in [(0u8, "v"), (1, "d1"), (2, "d2")] {
                for (t, v) in q.iter().zip(nums(&c[col])) {
                    let got = p.eval_nu(*t, nu);
                    if key == "periodic" || (*t >= x[0] && *t <= x[x.len() - 1]) {
                        rep.close(name, got, v, 1e-9, key);
                    } else {
                        let scale = 1.0 + v.abs();
                        rep.close(name_rel(name), got / scale, v / scale, 1e-11, key);
                    }
                    rep.points += 1;
                }
            }
        }
    };
    cubic("natural", "natural", &|x, y, _| {
        PiecewiseCubic::natural(x, y).unwrap()
    });
    cubic("periodic", "periodic", &|x, y, _| {
        PiecewiseCubic::periodic(x, y).unwrap()
    });
    cubic("pchip", "pchip", &|x, y, c| {
        PiecewiseCubic::pchip(x, y, c["extrapolate"].as_bool().unwrap()).unwrap()
    });
    for c in d["savgol"].as_array().unwrap() {
        let got = savgol_filter_quadratic(&nums(&c["x"]), 51).unwrap();
        for (a, b) in got.iter().zip(nums(&c["y"])) {
            rep.close("savgol", *a, b, 1e-9, "savgol");
            rep.points += 1;
        }
    }
    for c in d["tph"].as_array().unwrap() {
        let (psi, kappa) = calc_head_curv_num(&pairs(&c["path"]), 0.1).unwrap();
        for (a, b) in psi.iter().zip(nums(&c["psi"])) {
            rep.close("tph_psi", *a, b, 1e-12, "tph");
        }
        for (a, b) in kappa.iter().zip(nums(&c["kappa"])) {
            rep.close("tph_kappa", *a, b, 1e-10, "tph");
        }
    }
    let ccma = Ccma::new(10, 3);
    for c in d["ccma"].as_array().unwrap() {
        let name = c["name"].as_str().unwrap();
        let got = ccma.filter(&pairs(&c["points"])).unwrap();
        let want = pairs(&c["filtered"]);
        assert_eq!(got.len(), want.len(), "{name}");
        for (a, b) in got.iter().zip(&want) {
            rep.close("ccma", a[0], b[0], 1e-9, name);
            rep.close("ccma", a[1], b[1], 1e-9, name);
            rep.points += 2;
        }
    }
    for c in d["sequences"].as_array().unwrap() {
        let want = nums(&c["v"]);
        let got = if c["kind"] == "arange" {
            unicorn_planner::np::arange(num(&c["a"]), num(&c["b"]), num(&c["c"])).unwrap()
        } else {
            unicorn_planner::np::linspace(num(&c["a"]), num(&c["b"]), num(&c["c"]) as usize)
        };
        assert_eq!(got.len(), want.len(), "{c}");
        for (a, b) in got.iter().zip(&want) {
            rep.close(
                "arange_linspace_rel",
                *a / (1.0 + b.abs()),
                *b / (1.0 + b.abs()),
                4.0 * f64::EPSILON,
                "sequences",
            );
        }
    }
    let e = &d["errors"];
    assert!(e["bpoly_first_repeat"].is_string());
    assert!(BPolyCubic::from_derivatives(&[0.0, 0.0, 1.0], &[[0.0, 1.0]; 3]).is_err());
    assert!(e["ius_three_points"].is_string());
    assert!(InterpolatedUnivariateSpline::new(&[0.0, 1.0, 2.0], &[0.0, 1.0, 2.0]).is_err());
    assert!(e["ius_not_increasing"].is_string());
    assert!(
        InterpolatedUnivariateSpline::new(&[0.0, 2.0, 1.0, 3.0], &[0.0, 1.0, 2.0, 3.0]).is_err()
    );
    assert!(e["periodic_open"].is_string());
    assert!(PiecewiseCubic::periodic(&[0.0, 1.0, 2.0, 3.0], &[0.0, 1.0, 0.0, 1e-9]).is_err());
    assert!(e["pchip_not_increasing"].is_string());
    assert!(PiecewiseCubic::pchip(&[0.0, 1.0, 1.0], &[0.0, 1.0, 2.0], false).is_err());
    rep.print("interp");
}

#[test]
fn grid_filter_matches_cv2() {
    let d = fixture("interp");
    let map = occupancy();
    let free = map.data.iter().filter(|v| **v != 100).count();
    assert_eq!(
        free as u64,
        d["grid"]["map_free"].as_u64().unwrap(),
        "same occupancy grid as the fixture"
    );
    let mut checked = 0;
    for row in d["grid"]["kernels"].as_array().unwrap() {
        let k = row["k"].as_i64().unwrap();
        let mut f = GridFilter::new();
        f.set_erosion_kernel_size(k).unwrap();
        f.map_callback(&map).unwrap();
        let e = f.eroded().unwrap();
        let mut h: u64 = 0xcbf29ce484222325;
        for b in e {
            h = (h ^ u64::from(*b)).wrapping_mul(0x100000001b3);
        }
        assert_eq!(
            format!("{h:016x}"),
            row["fnv"].as_str().unwrap(),
            "kernel {k}: eroded image differs"
        );
        assert_eq!(
            e.iter().filter(|v| **v == 255).count() as u64,
            row["free"].as_u64().unwrap()
        );
        for p in row["points"].as_array().unwrap() {
            assert_eq!(
                f.is_point_inside(num(&p[0]), num(&p[1])).unwrap(),
                p[2].as_bool().unwrap()
            );
            checked += 1;
        }
    }
    println!(
        "[grid_filter] kernels={} points={checked}",
        d["grid"]["kernels"].as_array().unwrap().len()
    );
}

#[test]
fn nothing_panics_on_bad_input() {
    let (gb, sc) = (raceline(), scaled());
    let bad = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1e300, 1e300];
    for &v in &bad {
        let o = Obstacle {
            s_start: v,
            s_end: v,
            s_center: v,
            d_center: 0.1,
            d_left: v,
            d_right: v,
            size: v,
            vs: v,
            vd: v,
            is_static: true,
            ..Obstacle::default()
        };
        let mut s = ObstacleSpliner::new(&SplinerParams::default(), 0.0);
        s.on_global_waypoints(&gb).unwrap();
        s.on_global_waypoints_scaled(sc.clone());
        s.on_odom_frenet(10.0, 0.0, v);
        s.on_obstacles(vec![o.clone()]);
        let _ = s.step(0.1);
        let mut n = StaticAvoidance::new(&StaticParams::default()).unwrap();
        n.on_global_waypoints(&gb).unwrap();
        n.on_global_waypoints_scaled(sc.clone());
        n.on_odom_frenet(10.0);
        n.on_odom(v, v, v);
        n.on_behavior(&BehaviorStrategy {
            overtaking_targets: vec![o.clone()],
            ..BehaviorStrategy::default()
        });
        let _ = n.step(0.1);
        let mut r = RecoverySpliner::new(&RecoveryParams::default()).unwrap();
        r.on_global_waypoints(&gb).unwrap();
        r.on_global_waypoints_scaled(sc.clone());
        r.on_odom_frenet(v, v);
        r.on_odom(v, v, v);
        let _ = r.step(0.1);
        let mut y = DynamicAvoidance::new(&DynamicParams::default()).unwrap();
        y.on_global_waypoints(&gb).unwrap();
        y.on_global_waypoints_scaled(sc.clone()).unwrap();
        y.on_updated_waypoints(&sc).unwrap();
        y.on_behavior();
        y.on_ot_section_check(true);
        y.on_odom_frenet(10.0, 0.0, v);
        y.on_odom(v, v, v);
        y.on_obstacles(vec![Obstacle {
            is_static: false,
            ..o.clone()
        }]);
        let _ = y.step(0.1);
        let mut l = LocalPlanning::new(&LocalPlanningParams::default());
        l.on_global_waypoints(&gb).unwrap();
        l.on_odom(v, v, v, v);
        l.track = Some(Track {
            state: [v, v, v, v],
            misses: 0,
        });
        let _ = l.plan();
    }
    // Waypoint lists that are too short or degenerate.
    let one = vec![Wpnt::default()];
    let mut s = ObstacleSpliner::new(&SplinerParams::default(), 0.0);
    assert!(s.on_global_waypoints(&one).is_err());
    assert!(s.on_global_waypoints(&[]).is_err());
    assert!(s.step(0.0).is_err(), "not ready");
    let mut l = LocalPlanning::new(&LocalPlanningParams::default());
    assert!(
        l.on_global_waypoints(&one).is_ok(),
        "ignored, as in the original"
    );
    assert!(l.plan().is_err());
    let mut y = DynamicAvoidance::new(&DynamicParams::default()).unwrap();
    assert!(y.on_global_waypoints_scaled(Vec::new()).is_err());
    assert!(y.step(0.0).is_err());
}
