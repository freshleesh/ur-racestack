//! frenet_conversion_server, frenet_odom_republisher, lap_analyser and pitwall.

mod common;
use common::*;
use std::collections::BTreeMap;
use unicorn_tools::frenet_conversion_server::*;
use unicorn_tools::frenet_odom_republisher::*;
use unicorn_tools::lap_analyser::*;
use unicorn_tools::pitwall::*;

#[test]
fn frenet_server_matches_the_original_on_map_f() {
    let f = fixture("frenet");
    let wp = iqp();
    let mut s = FrenetConversionServer::new();
    assert!(s.glob2frenet(1.0, 2.0).is_none());
    assert_eq!(nums(&f["no_traj"]), vec![0.0, 0.0, 0.0]);
    s.on_global_waypoints(&wp).unwrap();
    let mut perception: Vec<&str> = service_names(true).to_vec();
    perception.sort_unstable();
    let exp: Vec<&str> = f["perception"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap())
        .collect();
    assert_eq!(perception, exp);

    let mut worst = 0.0_f64;
    let (mut xs, mut ys) = (Vec::new(), Vec::new());
    for row in f["g2f"].as_array().unwrap() {
        let (x, y) = (num(&row[0]), num(&row[1]));
        xs.push(x);
        ys.push(y);
        let (a, b, i) = s.glob2frenet(x, y).unwrap();
        assert_eq!(i, row[4].as_i64().unwrap(), "closest index at {x},{y}");
        worst = worst
            .max((a - num(&row[2])).abs())
            .max((b - num(&row[3])).abs());
    }
    let (a, b, i) = s.glob2frenet_arr(&xs, &ys).unwrap().unwrap();
    worst = worst
        .max(max_err(&a, &nums(&f["arr"][0]), 1e-7, "arr s"))
        .max(max_err(&b, &nums(&f["arr"][1]), 1e-7, "arr d"));
    assert_eq!(
        i,
        f["arr"][2]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_i64().unwrap())
            .collect::<Vec<_>>()
    );
    let (mut ss, mut ds) = (Vec::new(), Vec::new());
    for row in f["f2g"].as_array().unwrap() {
        ss.push(num(&row[0]));
        ds.push(num(&row[1]));
        let (x, y) = s.frenet2glob(num(&row[0]), num(&row[1])).unwrap();
        worst = worst
            .max((x - num(&row[2])).abs())
            .max((y - num(&row[3])).abs());
    }
    let (x, y) = s.frenet2glob_arr(&ss, &ds).unwrap().unwrap();
    worst = worst
        .max(max_err(&x, &nums(&f["arr2"][0]), 1e-7, "arr2 x"))
        .max(max_err(&y, &nums(&f["arr2"][1]), 1e-7, "arr2 y"));
    println!("frenet server: worst difference {worst:e}");
    assert!(worst < 1e-7);
    assert_eq!(
        s.glob2frenet_arr(&[1.0], &[]).unwrap_err(),
        FrenetServerError::LengthMismatch(1, 0)
    );
}

#[test]
fn frenet_odom_matches_the_original_on_map_f() {
    let f = fixture("frenet");
    let wp = iqp();
    let mut r = FrenetOdomRepublisher::new();
    assert!(r.on_odom(&OdomInput::default()).is_none());
    assert_eq!(f["silent"], 0);
    r.on_global_waypoints(&wp).unwrap();
    let mut worst = 0.0_f64;
    for row in f["odom"].as_array().unwrap() {
        let yaw = num(&row[2]);
        let out = r
            .on_odom(&OdomInput {
                x: num(&row[0]),
                y: num(&row[1]),
                qz: (yaw / 2.0).sin(),
                qw: (yaw / 2.0).cos(),
                vx: num(&row[3]),
                vy: num(&row[4]),
                ..OdomInput::default()
            })
            .unwrap();
        worst = worst
            .max((out.s - num(&row[5])).abs())
            .max((out.d - num(&row[6])).abs())
            .max((out.s_dot - num(&row[7])).abs())
            .max((out.d_dot - num(&row[8])).abs());
        assert_eq!(
            out.closest_index.to_string(),
            row[9].as_str().unwrap().trim()
        );
        assert_close(num(&row[10]), num(&row[5]), 0.0, "pose copies odom");
        assert_close(num(&row[11]), num(&row[6]), 0.0, "pose copies odom");
    }
    println!("frenet odom: worst difference {worst:e}");
    assert!(worst < 1e-7);
    for row in f["yaw_cases"].as_array().unwrap() {
        let q = nums(&row[0]);
        assert_close(
            euler_yaw(q[0], q[1], q[2], q[3]),
            num(&row[1]),
            1e-12,
            "yaw",
        );
    }
}

#[test]
fn lap_analysis_matches_the_original_on_map_f() {
    let f = fixture("lap");
    let wp = iqp();
    let mut a = LapAnalyser::new(1_000_000_000);
    let mut tele = VecTelemetry::default();
    let mut got = Vec::new();
    for op in f["ops"].as_array().unwrap() {
        match op[0].as_str().unwrap() {
            "wp" => a.on_waypoints(&wp),
            "xy" => a.on_odom_xy(num(&op[1]), num(&op[2])),
            "marker" => a.on_state_marker(),
            "start" => a.on_start_log(),
            _ => {
                if let Some(ev) = a
                    .on_frenet_odom(num(&op[1]), num(&op[2]), op[3].as_i64().unwrap(), &mut tele)
                    .unwrap()
                {
                    got.push(ev);
                }
            }
        }
    }
    let exp = f["laps"].as_array().unwrap();
    assert_eq!(got.len(), exp.len());
    assert!(
        exp.len() >= 20,
        "fixture should reach the 10-lap statistics"
    );
    for (g, e) in got.iter().zip(exp) {
        let ctx = format!("lap {}", e["lap_count"]);
        assert_eq!(i64::from(g.lap.lap_count), e["lap_count"].as_i64().unwrap());
        assert_close(g.lap.lap_time, num(&e["lap_time"]), 0.0, &ctx);
        assert_close(
            g.lap.average_lateral_error_to_global_waypoints,
            num(&e["avg"]),
            1e-12,
            &ctx,
        );
        assert_close(
            g.lap.max_lateral_error_to_global_waypoints,
            num(&e["max"]),
            0.0,
            &ctx,
        );
        assert_eq!(
            format!("{}\n", g.log_lines.join("\n")),
            e["log"].as_str().unwrap(),
            "{ctx}"
        );
        assert_eq!(g.text_marker.as_deref(), e["text"].as_str(), "{ctx}");
        assert_eq!(g.min_distance.is_some(), !e["min_dist"].is_null(), "{ctx}");
        if let Some(d) = g.min_distance {
            assert_close(d, num(&e["min_dist"]), 0.0, &ctx);
        }
        match &g.markers {
            None => assert!(e["traj_len"].is_null(), "{ctx}"),
            Some(m) => {
                assert_eq!(
                    m.trajectory.len() as u64,
                    e["traj_len"].as_u64().unwrap(),
                    "{ctx}"
                );
                let (lo, hi) = (m.min_boundary.unwrap(), m.max_d.unwrap());
                assert_eq!(vec![lo.x, lo.y], nums(&e["min_xy"]), "{ctx}");
                assert_eq!(vec![hi.x, hi.y], nums(&e["max_xy"]), "{ctx}");
                assert_eq!(
                    format!("Min boundary: {:.2}m", lo.dist_to_boundary),
                    e["min_text"].as_str().unwrap()
                );
                assert_eq!(
                    format!("Max d: {:.2}m", hi.d),
                    e["max_text"].as_str().unwrap()
                );
            }
        }
    }
    assert_eq!(i64::from(a.lap_count()), f["lap_count"].as_i64().unwrap());

    // Telemetry grouped by topic, as the original's publishers received it.
    let mut by_topic: BTreeMap<String, Vec<f64>> = BTreeMap::new();
    for (k, v) in &tele.logs {
        by_topic
            .entry(scalar_topic("/pitwall", k))
            .or_default()
            .push(*v);
    }
    for (topic, data) in f["tele"].as_object().unwrap() {
        if topic == "/pitwall/events" {
            let e: Vec<&str> = data
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_str().unwrap())
                .collect();
            assert_eq!(tele.events, e);
        } else {
            max_err(&by_topic[topic], &nums(data), 1e-12, topic);
        }
    }

    // Two wraps in a row with no samples: the original divides by zero.
    let mut a = LapAnalyser::new(1_000_000_000);
    let mut res = Vec::new();
    for op in f["ops_zero"].as_array().unwrap() {
        match op[0].as_str().unwrap() {
            "wp" => a.on_waypoints(&wp),
            "start" => a.on_start_log(),
            _ => res.push(a.on_frenet_odom(
                num(&op[1]),
                num(&op[2]),
                op[3].as_i64().unwrap(),
                &mut NullTelemetry,
            )),
        }
    }
    assert_eq!(f["zero"][0]["error"], "ZeroDivisionError");
    assert_eq!(
        res.last().unwrap().as_ref().unwrap_err(),
        &LapError::NoDatapoints
    );
}

#[test]
fn pitwall_names_and_monitor_match_the_original() {
    let f = fixture("pitwall");
    for row in f["sanitize"].as_array().unwrap() {
        assert_eq!(sanitize(row[0].as_str().unwrap()), row[1].as_str().unwrap());
    }
    for (env, exp) in f["prefixes"].as_object().unwrap() {
        let e = if env == "None" {
            None
        } else {
            Some(env.as_str())
        };
        assert_eq!(topic_prefix(e), exp.as_str().unwrap(), "{env}");
    }
    let (cpu, rss) = parse_proc(
        f["stat42"].as_str().unwrap(),
        f["statm42"].as_str().unwrap(),
    )
    .unwrap();
    assert_eq!(cpu, f["proc42"][0].as_u64().unwrap());
    assert_close(rss as f64, num(&f["proc42"][1]), 1e-9, "rss pages");
    assert!(parse_proc(
        f["stat43"].as_str().unwrap(),
        f["statm43"].as_str().unwrap()
    )
    .is_none());
    assert!(f["proc43"].is_null());

    let mut m = RecorderMonitor::default();
    let clk = num(&f["clk_tck"]);
    for (k, s) in f["samples"].as_array().unwrap().iter().enumerate() {
        let samples: Vec<(i32, u64, f64)> = s
            .as_array()
            .unwrap()
            .iter()
            .map(|r| {
                (
                    r[0].as_i64().unwrap() as i32,
                    r[1].as_u64().unwrap(),
                    num(&r[2]),
                )
            })
            .collect();
        let (cpu, rss) = m.tick(k as f64, clk, &samples);
        assert_close(cpu, num(&f["monitor"][k][0]), 1e-9, "cpu");
        assert_close(rss, num(&f["monitor"][k][1]), 0.0, "rss");
    }
}
