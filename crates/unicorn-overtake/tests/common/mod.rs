//! Fixture reading, and drivers that feed the recorded messages to the Rust nodes the same way
//! `baseline/gen_unicorn_overtake_fixtures.py` feeds the originals.
#![allow(dead_code)]

use serde_json::Value;
use std::path::PathBuf;
use unicorn_core::msgs::{
    Obstacle, Odom, OppWpnt, OpponentTrajectory, Prediction, PredictionArray,
};
use unicorn_core::wpnt::{GlobalWaypoints, Wpnt};
use unicorn_overtake::grid_filter::OccupancyGrid;
use unicorn_overtake::lane_change::{LaneChange, LaneChangeParams};
use unicorn_overtake::sqp::{SqpAvoidance, SqpParams};

pub fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

pub fn map_dir() -> PathBuf {
    workspace().join("../unicorn-racing-stack/stack_master/maps/f")
}

pub fn fixture() -> Value {
    let path = workspace().join("baseline/fixtures/overtake_golden.json");
    let bytes = std::fs::read(&path).unwrap_or_else(|e| {
        panic!(
            "{}: {e}; run baseline/gen_unicorn_overtake_fixtures.py",
            path.display()
        )
    });
    serde_json::from_slice(&bytes).unwrap()
}

pub fn waypoints() -> GlobalWaypoints {
    GlobalWaypoints::load(map_dir().join("global_waypoints.json")).unwrap()
}

/// A JSON number, or NaN for null.
pub fn num(v: &Value) -> f64 {
    v.as_f64().unwrap_or(f64::NAN)
}

pub fn floats(v: &Value) -> Vec<f64> {
    v.as_array().unwrap().iter().map(num).collect()
}

pub fn rows(v: &Value) -> Vec<Vec<f64>> {
    v.as_array().unwrap().iter().map(floats).collect()
}

pub fn pts(v: &Value) -> Vec<[f64; 2]> {
    rows(v).iter().map(|r| [r[0], r[1]]).collect()
}

pub fn obstacle(v: &Value) -> Obstacle {
    Obstacle {
        id: v["id"].as_i64().unwrap() as i32,
        s_start: num(&v["s_start"]),
        s_end: num(&v["s_end"]),
        d_left: num(&v["d_left"]),
        d_right: num(&v["d_right"]),
        s_center: num(&v["s_center"]),
        d_center: num(&v["d_center"]),
        vs: num(&v["vs"]),
        is_static: v["is_static"].as_bool().unwrap(),
        ..Default::default()
    }
}

pub fn obstacles(v: &Value) -> Vec<Obstacle> {
    v.as_array()
        .map(|a| a.iter().map(obstacle).collect())
        .unwrap_or_default()
}

pub fn narrowed(rows: &[Wpnt], narrow: &Value) -> Vec<Wpnt> {
    let mut out = rows.to_vec();
    if let Some(v) = narrow.as_f64() {
        for w in &mut out {
            w.d_left = v;
            w.d_right = v;
        }
    }
    out
}

pub fn make_sqp(case: &Value, iqp: &[Wpnt]) -> SqpAvoidance {
    let mut params = SqpParams::default();
    if case["params"]["avoid_static_obs"].as_bool() == Some(true) {
        params.avoid_static_obs = true;
    }
    let mut node = SqpAvoidance::new(params, iqp).unwrap();
    node.scaled_wpnts_cb(&narrowed(iqp, &case["narrow"]))
        .unwrap();
    node.behavior_cb();
    node.state_cartesian_cb(&Odom::default());
    if case["updated"].as_bool() != Some(false) {
        node.updated_wpnts_cb(iqp).unwrap();
    }
    if let Some(offset) = case["opp_offset"].as_f64() {
        node.opponent_trajectory_cb(&OpponentTrajectory {
            oppwpnts: iqp
                .iter()
                .enumerate()
                .map(|(i, w)| OppWpnt {
                    id: i as i32,
                    s_m: w.s_m,
                    d_m: offset,
                    ..Default::default()
                })
                .collect(),
            ..Default::default()
        });
    }
    node
}

pub fn apply_sqp_tick(node: &mut SqpAvoidance, t: &Value) {
    node.state_frenet_cb(&Odom {
        x: num(&t["s"]),
        y: num(&t["d"]),
        yaw: num(&t["yaw_seen"]),
        vx: num(&t["vx"]),
        ..Default::default()
    });
    let xy = floats(&t["xy"]);
    node.state_cartesian_cb(&Odom {
        x: xy[0],
        y: xy[1],
        vx: num(&t["vx"]),
        ..Default::default()
    });
    node.ot_sections_check_cb(t["ot"].as_bool().unwrap());
    let tracking = obstacles(&t["tracking"]);
    if !tracking.is_empty() {
        node.obs_perception_cb(&tracking);
    }
    let prediction = obstacles(&t["prediction"]);
    if !prediction.is_empty() {
        node.obs_prediction_cb(&prediction);
    }
}

/// `/map` as nav2's map_server would publish `f.yaml` (mode trinary).
pub fn occupancy() -> OccupancyGrid {
    let img = image::open(map_dir().join("f.png")).unwrap().to_luma8();
    let (w, h) = (img.width() as usize, img.height() as usize);
    let mut data = vec![0i8; w * h];
    for (x, y, p) in img.enumerate_pixels() {
        let occ = (255.0 - f64::from(p[0])) / 255.0;
        let v = if occ > 0.65 {
            100
        } else if occ < 0.196 {
            0
        } else {
            -1
        };
        data[(h - 1 - y as usize) * w + x as usize] = v;
    }
    OccupancyGrid {
        resolution: 0.05,
        origin_x: -5.0,
        origin_y: -8.35,
        width: w,
        height: h,
        data,
    }
}

pub fn make_lane(case: &Value, wp: &GlobalWaypoints, grid: &OccupancyGrid) -> LaneChange {
    let mut node = LaneChange::new(LaneChangeParams::default(), &wp.iqp).unwrap();
    node.scaled_wpnts_cb(&narrowed(&wp.iqp, &case["narrow"]))
        .unwrap();
    node.behavior_cb();
    node.state_cartesian_cb();
    node.state_frenet_cb(0.0, 0.0);
    node.center_wpnts_cb(&wp.centerline).unwrap();
    if case["map"].as_bool() != Some(false) {
        node.map_cb(grid).unwrap();
    }
    node
}

/// Applies a tick and returns the clock value to step with.
pub fn apply_lane_tick(node: &mut LaneChange, t: &Value, clock: f64) -> f64 {
    let now = t["now"].as_f64().unwrap_or(clock);
    node.state_frenet_cb(num(&t["s"]), num(&t["d"]));
    node.state_cartesian_cb();
    node.obs_perception_cb(&obstacles(&t["tracking"]));
    if !t["prediction"].is_null() {
        node.obs_prediction_cb(&obstacles(&t["prediction"]));
    }
    if t["send_pred"].as_bool() == Some(true) {
        node.obstacle_prediction_cb(
            &PredictionArray {
                id: t["pred_id"].as_i64().unwrap() as i32,
                dt: 0.0,
                predictions: vec![Prediction::default(); t["n_pred"].as_u64().unwrap() as usize],
            },
            now,
        );
    }
    node.force_trailing_cb(t["trailing"].as_bool().unwrap());
    now
}
