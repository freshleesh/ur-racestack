//! The lane change planner against the recorded original.

mod common;

use common::*;
use unicorn_core::msgs::OtWpntArray;
use unicorn_overtake::sqp::Side;

const PATH_TOL: f64 = 1e-6;

fn check(name: &str, msg: &OtWpntArray, want: &[Vec<f64>], max_s: f64) -> f64 {
    assert_eq!(msg.wpnts.len(), want.len(), "{name}: waypoint count");
    let mut worst = 0.0f64;
    for (w, r) in msg.wpnts.iter().zip(want) {
        let ds = (w.s_m - r[0]).abs();
        let ds = ds.min((ds - max_s).abs());
        for e in [
            ds,
            w.d_m - r[1],
            w.x_m - r[2],
            w.y_m - r[3],
            w.vx_mps - r[6],
        ] {
            worst = worst.max(e.abs());
        }
        assert_eq!(w.id, 0, "{name}: the original's ids are all 0");
    }
    worst
}

#[test]
fn lanes_match() {
    let data = fixture();
    let wp = waypoints();
    let grid = occupancy();
    let node = make_lane(&serde_json::json!({}), &wp, &grid);
    let lanes = node.lanes().unwrap();
    let mut worst = 0.0f64;
    for (got, want) in [
        (&lanes.outer, rows(&data["lanes"]["outer"])),
        (&lanes.inner, rows(&data["lanes"]["inner"])),
    ] {
        assert_eq!(got.len(), want.len());
        for (w, r) in got.iter().zip(&want) {
            for e in [
                w.s_m - r[0],
                w.d_m - r[1],
                w.x_m - r[2],
                w.y_m - r[3],
                w.psi_rad - r[4],
                w.kappa_radpm - r[5],
            ] {
                worst = worst.max(e.abs());
            }
        }
    }
    println!("lanes worst {worst:e}");
    assert!(worst < 1e-8, "{worst}");
}

#[test]
fn node_matches_original() {
    let data = fixture();
    let wp = waypoints();
    let grid = occupancy();
    let max_s = num(&data["max_s"]);
    let (mut ticks, mut paths, mut cleared, mut exceptions) = (0, 0, 0, 0);
    let mut worst = 0.0f64;
    for case in data["lane"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let mut node = make_lane(case, &wp, &grid);
        let mut clock = 1000.0;
        for (i, t) in case["ticks"].as_array().unwrap().iter().enumerate() {
            let label = format!("{name}#{i}");
            let now = apply_lane_tick(&mut node, t, clock);
            clock += 0.05;
            ticks += 1;
            let out = &t["out"];
            let got = node.step(now);
            if !out["exception"].is_null() {
                exceptions += 1;
                assert!(
                    got.is_err(),
                    "{label}: Python raised {} and Rust did not",
                    out["exception"]
                );
                continue;
            }
            let got = got.unwrap_or_else(|e| panic!("{label}: {e}"));
            assert_eq!(
                got.cleared,
                out["cleared"].as_bool().unwrap(),
                "{label}: cleared"
            );
            cleared += usize::from(got.cleared);
            let side = node
                .committed_side()
                .map(|s| if s == Side::Left { "left" } else { "right" });
            assert_eq!(
                side,
                out["committed_side"].as_str(),
                "{label}: committed side"
            );
            match (&got.evasion, out["evasion"].is_null()) {
                (None, true) => {}
                (Some(msg), false) => {
                    let want = rows(&out["evasion"]);
                    paths += usize::from(!want.is_empty());
                    worst = worst.max(check(&label, msg, &want, max_s));
                }
                (a, _) => panic!(
                    "{label}: published {:?}, want {}",
                    a.is_some(),
                    !out["evasion"].is_null()
                ),
            }
            match (got.merger, out["merger"].as_array()) {
                (None, None) => {}
                (Some(m), Some(w)) => {
                    assert!(
                        (m[0] - num(&w[0])).abs() < PATH_TOL,
                        "{label}: merger {m:?} vs {w:?}"
                    );
                    let d = (m[1] - num(&w[1])).abs();
                    assert!(
                        d.min((d - max_s).abs()) < PATH_TOL,
                        "{label}: merger {m:?} vs {w:?}"
                    );
                }
                (a, b) => panic!("{label}: merger {a:?} vs {b:?}"),
            }
        }
    }
    println!("lane node: {ticks} ticks, {paths} paths, {cleared} clears, {exceptions} exceptions, worst {worst:e}");
    assert!(paths > 100, "only {paths} paths");
    assert!(worst < PATH_TOL, "{worst}");
}
