//! Compares the Rust port with fixtures from `baseline/gen_perception_fixtures.py`: the original
//! `detect.cpp` (built against stub ROS headers), `multi_tracking.py`, `grid_filter.py` and real
//! OpenCV. Each test prints the largest error it saw, so `--nocapture` shows measured tolerances.

mod scenarios;

use scenarios::{angle_increment, angle_min, workspace, Scenario, NUM_BEAMS};
use serde_json::Value;
use std::cell::Cell;
use unicorn_core::msgs::{LaserScan, Obstacle};
use unicorn_core::Wpnt;
use unicorn_perception::detect::{Detect, DetectParams, Transform};
use unicorn_perception::tracking::{
    normalize_s, yaw_from_quaternion, FilterProbe, StaticDynamic, TrackerParams,
};
use unicorn_perception::{CppFrenetConverter, GridFilter, PolygonFilter};

const DETECT_TOL: f64 = 1e-9;
const TRACK_TOL: f64 = 1e-9;

fn fixture(name: &str) -> Value {
    let path = workspace().join("baseline/fixtures").join(name);
    let bytes = std::fs::read(&path).unwrap_or_else(|e| {
        panic!(
            "{}: {e}; run baseline/gen_perception_fixtures.py",
            path.display()
        )
    });
    serde_json::from_slice(&bytes).unwrap()
}

fn params_yaml() -> std::path::PathBuf {
    workspace().join("../unicorn-racing-stack/stack_master/config/opponent_tracker_params.yaml")
}

fn floats(v: &Value) -> Vec<f64> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect()
}

fn f(v: &Value) -> f64 {
    v.as_f64().unwrap_or_else(|| panic!("not a number: {v}"))
}

/// Tracks the largest absolute difference.
#[derive(Default)]
struct MaxErr(Cell<f64>);

impl MaxErr {
    fn check(&self, what: &str, got: f64, want: f64, tol: f64) {
        let e = (got - want).abs();
        assert!(e <= tol, "{what}: got {got}, want {want}, err {e}");
        if e > self.0.get() {
            self.0.set(e);
        }
    }
}

fn tf_from(v: &[f64]) -> Transform {
    Transform {
        translation: [v[0], v[1], v[2]],
        rotation: [v[3], v[4], v[5], v[6]],
    }
}

fn check_tick(det: &Detect, want: &Value, err: &MaxErr, ctx: &str) {
    let clusters = want["clusters"].as_array().unwrap();
    assert_eq!(det.clusters().len(), clusters.len(), "{ctx}: cluster count");
    for (c, w) in det.clusters().iter().zip(clusters) {
        let w = w.as_array().unwrap();
        assert_eq!(
            c.len() as u64,
            w[0].as_u64().unwrap(),
            "{ctx}: cluster size"
        );
        let (sx, sy) = c.iter().fold((0.0, 0.0), |a, p| (a.0 + p.0, a.1 + p.1));
        for (got, want) in [c[0].0, c[0].1, c[c.len() - 1].0, c[c.len() - 1].1, sx, sy]
            .iter()
            .zip(&w[1..])
        {
            err.check(ctx, *got, f(want), DETECT_TOL);
        }
    }
    let fits = want["fits"].as_array().unwrap();
    assert_eq!(det.fits().len(), fits.len(), "{ctx}: fit count");
    for (o, w) in det.fits().iter().zip(fits) {
        for (got, i) in [(o.center_x, 0), (o.center_y, 1), (o.size, 2), (o.theta, 3)] {
            err.check(ctx, got, f(&w[i]), DETECT_TOL);
        }
    }
    let obs = want["obstacles"].as_array().unwrap();
    let got = &det.output().raw_obstacles;
    assert_eq!(got.len(), obs.len(), "{ctx}: obstacle count");
    for (o, w) in got.iter().zip(obs) {
        assert_eq!(o.id as i64, w[0].as_i64().unwrap(), "{ctx}: id");
        for (v, i) in [
            (o.s_start, 1),
            (o.s_end, 2),
            (o.d_right, 3),
            (o.d_left, 4),
            (o.s_center, 5),
            (o.d_center, 6),
            (o.size, 7),
        ] {
            err.check(ctx, v, f(&w[i]), DETECT_TOL);
        }
    }
}

fn scan_msg(ranges: Vec<f64>, amin: f64, inc: f64) -> LaserScan {
    LaserScan {
        angle_min: amin,
        angle_increment: inc,
        ranges,
        ..Default::default()
    }
}

#[test]
fn detection_matches_cpp_on_simulated_scans() {
    let golden = fixture("perception_detect_golden.json");
    let scenarios = scenarios::all();
    let grid = GridFilter::load_map_from_yaml(
        scenarios::map_dir().join("f.yaml"),
        scenarios::map_dir().join("f.png"),
    )
    .unwrap();
    let params = DetectParams::from_yaml(params_yaml()).unwrap();
    let wpnts = scenarios::raceline();
    let err = MaxErr::default();
    let mut total_ticks = 0;
    for s in &scenarios {
        let want = &golden["scenarios"][s.name];
        assert_eq!(
            s.hash().to_string(),
            want["hash"].as_str().unwrap(),
            "{}: scan inputs differ",
            s.name
        );
        let mut det = Detect::new(params.clone(), grid.clone());
        det.path_cb(&wpnts).unwrap();
        for (k, w) in want["ticks"].as_array().unwrap().iter().enumerate() {
            let frame = &s.frames[k];
            det.laser_cb(scan_msg(
                s.scan(k).iter().map(|&r| r as f64).collect(),
                angle_min(),
                angle_increment(),
            ));
            det.timer_callback(Some(&tf_from(&frame.tf)))
                .expect("scan and path were given");
            check_tick(&det, w, &err, &format!("{} tick {k}", s.name));
            total_ticks += 1;
        }
    }
    println!(
        "detect scenarios: {total_ticks} ticks, max error {:e}",
        err.0.get()
    );
}

fn params_from_json(v: &Value) -> DetectParams {
    let mut p = DetectParams::default();
    let get = |k: &str, d: f64| v.get(k).and_then(Value::as_f64).unwrap_or(d);
    p.rate_detect = get("rate_detect", p.rate_detect);
    p.min_size_n = get("min_size_n", p.min_size_n as f64) as i32;
    p.min_size_m = get("min_size_m", p.min_size_m);
    p.max_size_m = get("max_size_m", p.max_size_m);
    p.lambda_deg = get("lambda_deg", p.lambda_deg);
    p.sigma = get("sigma", p.sigma);
    p.min_2_points_dist = get("min_2_points_dist", p.min_2_points_dist);
    p.new_cluster_threshold_m = get("new_cluster_threshold_m", p.new_cluster_threshold_m);
    p.filter_kernel_size = get("filter_kernel_size", p.filter_kernel_size as f64) as i32;
    p
}

fn json_wpnts(v: &Value) -> Vec<Wpnt> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|w| Wpnt {
            id: w["id"].as_i64().unwrap() as i32,
            s_m: f(&w["s_m"]),
            x_m: f(&w["x_m"]),
            y_m: f(&w["y_m"]),
            psi_rad: f(&w["psi_rad"]),
            d_left: f(&w["d_left"]),
            d_right: f(&w["d_right"]),
            ..Default::default()
        })
        .collect()
}

#[test]
fn detection_matches_cpp_on_edge_cases() {
    let golden = fixture("perception_detect_golden.json");
    let edge = &golden["edge"];
    let m = &edge["map"];
    let top_down: Vec<u8> = m["gray"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_u64().unwrap() as u8)
        .collect();
    let origin = floats(&m["origin"]);
    let (w, h) = (
        m["width"].as_u64().unwrap() as usize,
        m["height"].as_u64().unwrap() as usize,
    );
    // `loadMapFromYAML` flips the image it reads, and `from_image` takes the flipped form.
    let mut grey = Vec::with_capacity(top_down.len());
    for row in top_down.chunks_exact(w).rev() {
        grey.extend_from_slice(row);
    }
    let grid =
        GridFilter::from_image(grey, w, h, f(&m["resolution"]), [origin[0], origin[1]]).unwrap();
    let wpnts = json_wpnts(&edge["wpnts"]);
    let err = MaxErr::default();
    let mut seen = Vec::new();
    for case in edge["cases"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        seen.push(name);
        let mut det = Detect::new(params_from_json(&case["params"]), grid.clone());
        det.path_cb(&wpnts).unwrap();
        for (k, (input, want)) in case["inputs"]
            .as_array()
            .unwrap()
            .iter()
            .zip(case["ticks"].as_array().unwrap())
            .enumerate()
        {
            let ranges: Vec<f64> = input["ranges"]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| match v.as_str() {
                    Some(text) => text.parse().unwrap(),
                    None => f(v),
                })
                .collect();
            det.laser_cb(scan_msg(
                ranges,
                f(&edge["angle_min"]),
                f(&edge["angle_increment"]),
            ));
            let tf = (!input["tf"].is_null()).then(|| tf_from(&floats(&input["tf"])));
            det.timer_callback(tf.as_ref())
                .expect("scan and path were given");
            check_tick(&det, want, &err, &format!("{name} tick {k}"));
        }
    }
    assert!(seen.len() >= 17);
    println!(
        "detect edge cases: {} cases, max error {:e}",
        seen.len(),
        err.0.get()
    );
}

#[test]
fn cpp_frenet_converter_matches_cpp() {
    let golden = fixture("perception_detect_golden.json");
    let fr = &golden["frenet"];
    let mut conv = CppFrenetConverter::new(&scenarios::raceline(), true).unwrap();
    let err = MaxErr::default();
    for (q, r) in fr["queries"]
        .as_array()
        .unwrap()
        .iter()
        .zip(fr["results"].as_array().unwrap())
    {
        let q = q.as_array().unwrap();
        let ctx = format!("{q:?}");
        match q[0].as_str().unwrap() {
            "frenet" => {
                let mut idx = q[4].as_i64().unwrap() as i32;
                let (s, d) = conv.get_frenet_point(
                    f(&q[1]),
                    f(&q[2]),
                    &mut idx,
                    q[3].as_i64().unwrap() != 0,
                );
                err.check(&ctx, s, f(&r[0]), DETECT_TOL);
                err.check(&ctx, d, f(&r[1]), DETECT_TOL);
                assert_eq!(idx as i64, r[2].as_i64().unwrap(), "{ctx}");
            }
            "globalpt" => {
                let (x, y) = conv.get_global_point(f(&q[1]), f(&q[2]));
                err.check(&ctx, x, f(&r[0]), DETECT_TOL);
                err.check(&ctx, y, f(&r[1]), DETECT_TOL);
            }
            "closest_s" => {
                assert_eq!(
                    conv.get_closest_index_s(f(&q[1])) as i64,
                    r[0].as_i64().unwrap(),
                    "{ctx}"
                );
            }
            "odom" => {
                let mut idx = q[6].as_i64().unwrap() as i32;
                let (s, d, vs, vd) = conv.get_frenet_odometry(
                    f(&q[1]),
                    f(&q[2]),
                    f(&q[3]),
                    f(&q[4]),
                    f(&q[5]),
                    &mut idx,
                );
                for (got, i) in [(s, 0), (d, 1), (vs, 2), (vd, 3)] {
                    err.check(&ctx, got, f(&r[i]), DETECT_TOL);
                }
                assert_eq!(idx as i64, r[4].as_i64().unwrap(), "{ctx}");
            }
            other => panic!("unknown query {other}"),
        }
    }
    println!(
        "cpp frenet: {} queries, max error {:e}",
        fr["queries"].as_array().unwrap().len(),
        err.0.get()
    );
}

/// Field order is `msg_to_list` in the generator.
fn check_msg(o: &Obstacle, w: &Value, err: &MaxErr, ctx: &str) {
    assert_eq!(o.id as i64, w[0].as_i64().unwrap(), "{ctx}: id");
    assert_eq!(o.is_static, w[4].as_bool().unwrap(), "{ctx}: is_static");
    assert_eq!(o.is_visible, w[5].as_bool().unwrap(), "{ctx}: is_visible");
    for (v, i) in [
        (o.size, 1),
        (o.vs, 2),
        (o.vd, 3),
        (o.s_center, 6),
        (o.d_center, 7),
        (o.s_var, 8),
        (o.vs_var, 9),
        (o.d_var, 10),
        (o.vd_var, 11),
        (o.s_start, 12),
        (o.s_end, 13),
        (o.d_right, 14),
        (o.d_left, 15),
        (o.x_m, 16),
        (o.y_m, 17),
    ] {
        err.check(&format!("{ctx} field {i}"), v, f(&w[i]), TRACK_TOL);
    }
}

fn check_tracker_tick(t: &StaticDynamic, want: &Value, err: &MaxErr, ctx: &str) {
    let out = t.output();
    let obs = want["obstacles"].as_array().unwrap();
    let raw = want["raw"].as_array().unwrap();
    assert_eq!(out.obstacles.len(), obs.len(), "{ctx}: obstacles count");
    assert_eq!(out.raw_obstacles.len(), raw.len(), "{ctx}: raw count");
    for (o, w) in out.obstacles.iter().zip(obs) {
        check_msg(o, w, err, &format!("{ctx} obstacles"));
    }
    for (o, w) in out.raw_obstacles.iter().zip(raw) {
        check_msg(o, w, err, &format!("{ctx} raw"));
    }
    let tracks = want["tracks"].as_array().unwrap();
    assert_eq!(
        t.tracked_obstacles().len(),
        tracks.len(),
        "{ctx}: track count"
    );
    for (o, w) in t.tracked_obstacles().iter().zip(tracks) {
        let c = format!("{ctx} track {}", o.id);
        assert_eq!(o.id as i64, w["id"].as_i64().unwrap(), "{c}: order");
        assert_eq!(o.static_flag, w["flag"].as_bool(), "{c}: flag");
        assert_eq!(o.ttl, w["ttl"].as_i64().unwrap(), "{c}: ttl");
        assert_eq!(o.nb_meas, w["nb"].as_i64().unwrap(), "{c}: nb_meas");
        assert_eq!(
            o.static_count,
            w["sc"].as_i64().unwrap(),
            "{c}: static_count"
        );
        assert_eq!(o.total_count, w["tc"].as_i64().unwrap(), "{c}: total_count");
        assert_eq!(o.is_in_front, w["front"].as_bool().unwrap(), "{c}: front");
        assert_eq!(o.is_visible, w["vis"].as_bool().unwrap(), "{c}: vis");
        assert_eq!(o.current_lap, w["lap"].as_i64().unwrap(), "{c}: lap");
        let ds = &o.dynamic_state;
        assert_eq!(ds.is_initialised, w["init"].as_bool().unwrap(), "{c}: init");
        assert_eq!(
            ds.vs_list.len() as u64,
            w["nvs"].as_u64().unwrap(),
            "{c}: vs_list"
        );
        err.check(&c, o.mean[0], f(&w["mean"][0]), TRACK_TOL);
        err.check(&c, o.mean[1], f(&w["mean"][1]), TRACK_TOL);
        err.check(&c, ds.avg_vs, f(&w["avg"]), TRACK_TOL);
        // Before the first initialisation Python's x has shape (4, 1) of zeros; flattened alike.
        for i in 0..4 {
            err.check(&c, ds.x[i], f(&w["x"][i]), TRACK_TOL);
            err.check(&c, ds.p[i][i], f(&w["p"][i]), TRACK_TOL);
        }
    }
}

fn apply_overrides(text: &str, overrides: &Value) -> TrackerParams {
    let mut p = TrackerParams::from_yaml_str(text).unwrap();
    for (k, v) in overrides.as_object().unwrap() {
        match k.as_str() {
            "noMemoryMode" => p.noMemoryMode = v.as_bool().unwrap(),
            "publish_static" => p.publish_static = v.as_bool().unwrap(),
            "ttl_static" => p.ttl_static = v.as_i64().unwrap(),
            "ttl_dynamic" => p.ttl_dynamic = v.as_i64().unwrap(),
            "var_pub" => p.var_pub = f(v),
            "max_dist" => p.max_dist = f(v),
            other => panic!("add override {other}"),
        }
    }
    p
}

fn measured(v: &Value) -> Vec<Obstacle> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|o| Obstacle {
            s_center: f(&o[0]),
            d_center: f(&o[1]),
            size: f(&o[2]),
            ..Default::default()
        })
        .collect()
}

#[test]
fn tracker_matches_python_on_simulated_sequences() {
    let golden = fixture("perception_tracker_golden.json");
    let detect = fixture("perception_detect_golden.json");
    let text = std::fs::read_to_string(params_yaml()).unwrap();
    let scenarios = scenarios::all();
    let wpnts = scenarios::raceline();
    let err = MaxErr::default();
    let mut ticks = 0;
    for run in golden["scenarios"].as_array().unwrap() {
        let name = run["scenario"].as_str().unwrap();
        let s: &Scenario = scenarios.iter().find(|s| s.name == name).unwrap();
        let stride = run["stride"].as_u64().unwrap() as usize;
        let mut t = StaticDynamic::new(apply_overrides(&text, &run["overrides"]));
        t.path_callback(&wpnts).unwrap();
        let det = detect["scenarios"][name]["ticks"].as_array().unwrap();
        let mut scan = vec![0.0; NUM_BEAMS];
        for (k, want) in run["ticks"].as_array().unwrap().iter().enumerate() {
            if k % stride == 0 {
                let obs: Vec<Obstacle> = det[k]["obstacles"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|o| Obstacle {
                        s_center: f(&o[5]),
                        d_center: f(&o[6]),
                        size: f(&o[7]),
                        ..Default::default()
                    })
                    .collect();
                t.obstacle_callback(k as f64, &obs);
            }
            let fr = &s.frames[k];
            t.car_state_callback(fr.car_s);
            t.car_state_glob_callback(fr.car_x, fr.car_y, fr.car_yaw);
            for (d, &r) in scan.iter_mut().zip(s.scan(k)) {
                *d = r as f64;
            }
            t.scans_callback(&scan);
            t.timer_callback();
            check_tracker_tick(
                &t,
                want,
                &err,
                &format!("{name}/{} tick {k}", run["variant"]),
            );
            ticks += 1;
        }
    }
    println!(
        "tracker scenarios: {ticks} ticks, max error {:e}",
        err.0.get()
    );
}

#[test]
fn tracker_matches_python_on_scripted_sequences() {
    let golden = fixture("perception_tracker_golden.json");
    let text = std::fs::read_to_string(params_yaml()).unwrap();
    let wpnts = scenarios::raceline();
    let err = MaxErr::default();
    let mut ticks = 0;
    for case in golden["scripted"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let mut t = StaticDynamic::new(apply_overrides(&text, &case["overrides"]));
        t.path_callback(&wpnts).unwrap();
        for (k, (input, want)) in case["inputs"]
            .as_array()
            .unwrap()
            .iter()
            .zip(case["ticks"].as_array().unwrap())
            .enumerate()
        {
            if !input["obs"].is_null() {
                t.obstacle_callback(f(&input["stamp"]), &measured(&input["obs"]));
            }
            let car = floats(&input["car"]);
            t.car_state_callback(car[0]);
            t.car_state_glob_callback(car[1], car[2], car[3]);
            if !input["scan"].is_null() {
                let n = input["scan"][0].as_u64().unwrap() as usize;
                t.scans_callback(&vec![f(&input["scan"][1]); n]);
            }
            t.timer_callback();
            check_tracker_tick(&t, want, &err, &format!("{name} tick {k}"));
            ticks += 1;
        }
    }
    println!(
        "tracker scripted: {ticks} ticks, max error {:e}",
        err.0.get()
    );
}

#[test]
fn opponent_state_matches_filterpy() {
    let golden = fixture("perception_tracker_golden.json");
    let probe = &golden["probe"];
    let text = std::fs::read_to_string(params_yaml()).unwrap();
    let wpnts = scenarios::raceline();
    let length = wpnts[wpnts.len() - 1].s_m;
    let mut p = FilterProbe::new(TrackerParams::from_yaml_str(&text).unwrap(), wpnts, length);
    let start = floats(&probe["start"]["x"]);
    p.state.x = [start[0], start[1], start[2], start[3]];
    p.state.is_initialised = true;
    let err = MaxErr::default();
    for (k, row) in probe["rows"].as_array().unwrap().iter().enumerate() {
        let c = format!("row {k}");
        p.state.use_target_vel = row["use_target"].as_bool().unwrap();
        p.predict();
        for i in 0..4 {
            err.check(&c, p.state.x[i], f(&row["after_predict"][i]), TRACK_TOL);
        }
        if !row["meas_s"].is_null() {
            p.update(&floats(&row["meas_s"]), &floats(&row["meas_d"]));
        }
        for i in 0..4 {
            err.check(&c, p.state.x[i], f(&row["x"][i]), TRACK_TOL);
            for j in 0..4 {
                err.check(&c, p.state.p[i][j], f(&row["p"][i][j]), TRACK_TOL);
            }
        }
        for i in 0..5 {
            err.check(&c, p.state.vs_filt[i], f(&row["vs_filt"][i]), TRACK_TOL);
            err.check(&c, p.state.vd_filt[i], f(&row["vd_filt"][i]), TRACK_TOL);
        }
        err.check(&c, p.state.avg_vs, f(&row["avg_vs"]), TRACK_TOL);
        let list = floats(&row["vs_list"]);
        assert_eq!(p.state.vs_list.len(), list.len(), "{c}");
        for (a, b) in p.state.vs_list.iter().zip(&list) {
            err.check(&c, *a, *b, TRACK_TOL);
        }
        assert_eq!(
            p.state.is_initialised,
            row["init"].as_bool().unwrap(),
            "{c}"
        );
    }
    let n = &probe["normalize"];
    for (i, o) in floats(&n["in"]).iter().zip(floats(&n["out"])) {
        assert_eq!(normalize_s(*i, f(&n["L"])), o, "normalize_s({i})");
    }
    for (q, yaw) in probe["quat"]["in"]
        .as_array()
        .unwrap()
        .iter()
        .zip(floats(&probe["quat"]["yaw"]))
    {
        let q = floats(q);
        err.check(
            "quat",
            yaw_from_quaternion(q[0], q[1], q[2], q[3]),
            yaw,
            1e-12,
        );
    }
    println!("opponent state: max error {:e}", err.0.get());
}

fn fnv(data: &[u8]) -> String {
    let mut h: u64 = 0xcbf29ce484222325;
    for b in data {
        h ^= *b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    h.to_string()
}

fn bytes(v: &Value) -> Vec<u8> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_u64().unwrap() as u8)
        .collect()
}

#[test]
fn grid_filter_matches_opencv_and_python() {
    let golden = fixture("perception_filters_golden.json");
    let g = &golden["grid"];
    for c in g["erode"].as_array().unwrap() {
        let (w, h, k) = (
            c["w"].as_u64().unwrap() as usize,
            c["h"].as_u64().unwrap() as usize,
            c["k"].as_i64().unwrap() as i32,
        );
        let mut grid = GridFilter::from_image(bytes(&c["image"]), w, h, 1.0, [0.0, 0.0]).unwrap();
        grid.set_erosion_kernel_size(k);
        assert_eq!(
            grid.eroded_image(),
            bytes(&c["eroded"]).as_slice(),
            "erode {w}x{h} k={k}"
        );
    }

    let dir = scenarios::map_dir();
    let mut f_map = GridFilter::load_map_from_yaml(dir.join("f.yaml"), dir.join("f.png")).unwrap();
    for (k, hash) in g["f_png"].as_object().unwrap() {
        f_map.set_erosion_kernel_size(k.parse().unwrap());
        assert_eq!(
            &fnv(f_map.eroded_image()),
            hash.as_str().unwrap(),
            "f.png kernel {k}"
        );
    }

    let occ = &g["occupancy"];
    let data: Vec<i8> = occ["data"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_i64().unwrap() as i8)
        .collect();
    let origin = floats(&occ["origin"]);
    let points: Vec<Vec<f64>> = occ["points"]
        .as_array()
        .unwrap()
        .iter()
        .map(floats)
        .collect();
    for run in occ["runs"].as_array().unwrap() {
        let mut grid = GridFilter::from_occupancy_grid(
            &data,
            occ["w"].as_u64().unwrap() as usize,
            occ["h"].as_u64().unwrap() as usize,
            f(&occ["resolution"]),
            [origin[0], origin[1]],
        )
        .unwrap();
        grid.set_erosion_kernel_size(run["kernel"].as_i64().unwrap() as i32);
        for (p, want) in points.iter().zip(run["inside"].as_array().unwrap()) {
            assert_eq!(
                grid.is_point_inside(p[0], p[1]),
                want.as_bool().unwrap(),
                "{p:?}, run {}",
                run["kernel"]
            );
        }
    }

    // imread(IMREAD_GRAYSCALE) on non-grey PNGs, through the public loader with kernel 1.
    let tmp_yaml = workspace().join("target/unicorn-perception/perception_test_map.yaml");
    std::fs::create_dir_all(tmp_yaml.parent().unwrap()).unwrap();
    std::fs::write(&tmp_yaml, "resolution: 1.0\norigin: [0.0, 0.0, 0]\n").unwrap();
    for c in g["png"].as_array().unwrap() {
        let path = workspace()
            .join("baseline/fixtures")
            .join(c["file"].as_str().unwrap());
        let mut grid = GridFilter::load_map_from_yaml(&tmp_yaml, &path).unwrap();
        grid.set_erosion_kernel_size(1);
        let (w, h) = (
            c["w"].as_u64().unwrap() as usize,
            c["h"].as_u64().unwrap() as usize,
        );
        let want = bytes(&c["grey"]);
        let mut flipped = Vec::new();
        for row in want.chunks_exact(w).rev() {
            flipped.extend_from_slice(row);
        }
        assert_eq!(grid.dimensions(), (w, h));
        assert_eq!(grid.eroded_image(), flipped.as_slice(), "{}", c["file"]);
    }
}

#[test]
fn polygon_filter_matches_opencv() {
    let golden = fixture("perception_filters_golden.json");
    let mut points = 0;
    for c in golden["polygon"]["cases"].as_array().unwrap() {
        let (w, h) = (c["w"].as_i64().unwrap(), c["h"].as_i64().unwrap());
        let mut filter =
            PolygonFilter::from_image(bytes(&c["image"]), w as usize, h as usize).unwrap();
        filter.set_erosion_kernel_size(c["k"].as_i64().unwrap() as i32);
        let inside = c["inside"].as_array().unwrap();
        let mut i = 0;
        for y in -1..=h {
            for x in -1..=w {
                let want = inside[i].as_bool().unwrap();
                assert_eq!(
                    filter.is_point_inside(x as f64, y as f64),
                    want,
                    "pixel ({x}, {y}) of {w}x{h}, k={}",
                    c["k"]
                );
                i += 1;
                points += 1;
            }
        }
    }
    println!("polygon filter: {points} pixels compared with findContours + pointPolygonTest");
}

#[test]
fn tf_tree_matches_real_tf2() {
    let golden = fixture("perception_tf_golden.json");
    let err = MaxErr::default();
    let (mut found, mut failed) = (0, 0);
    for (name, case) in golden.as_object().unwrap() {
        let mut tree = unicorn_perception::TfTree::new();
        let ops = case["ops"].as_array().unwrap();
        for (k, (op, step)) in ops
            .iter()
            .zip(case["steps"].as_array().unwrap())
            .enumerate()
        {
            let t = floats(&op[3]);
            let q = floats(&op[4]);
            let _ = tree.set_transform(
                op[0].as_str().unwrap(),
                op[1].as_str().unwrap(),
                op[2].as_i64().unwrap(),
                [t[0], t[1], t[2]],
                [q[0], q[1], q[2], q[3]],
                op[5].as_bool().unwrap(),
            );
            for (query, want) in step.as_object().unwrap() {
                let (tgt, src) = query.split_once('|').unwrap();
                let got = tree.lookup_latest(tgt, src);
                let ctx = format!("{name} step {k} {query}");
                match (got, want.is_null()) {
                    (Ok(g), false) => {
                        found += 1;
                        let w = floats(want);
                        // q and -q are the same rotation.
                        let dot: f64 = (0..4).map(|i| g.rotation[i] * w[3 + i]).sum();
                        let sign = if dot < 0.0 { -1.0 } else { 1.0 };
                        for (got, want) in g.translation.iter().zip(&w) {
                            err.check(&ctx, *got, *want, 1e-9);
                        }
                        for i in 0..4 {
                            err.check(&ctx, sign * g.rotation[i], w[3 + i], 1e-9);
                        }
                    }
                    (Err(_), true) => failed += 1,
                    (g, _) => panic!("{ctx}: rust {g:?}, tf2 {want}"),
                }
            }
        }
    }
    println!(
        "tf tree: {found} lookups found, {failed} both failed, max error {:e}",
        err.0.get()
    );
}
