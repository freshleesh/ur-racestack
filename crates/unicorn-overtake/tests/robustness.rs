//! Bad external input must give a value or an error, never a panic.

mod common;

use common::*;
use unicorn_core::msgs::{Obstacle, Odom, OpponentTrajectory, Prediction, PredictionArray};
use unicorn_core::wpnt::Wpnt;
use unicorn_overtake::grid_filter::{GridFilter, OccupancyGrid};
use unicorn_overtake::lane_change::{LaneChange, LaneChangeParams};
use unicorn_overtake::slsqp::{minimize, Options, Problem, SlsqpError, Workspace};
use unicorn_overtake::sqp::{SqpAvoidance, SqpError, SqpParams};

fn bad_obstacles() -> Vec<Vec<Obstacle>> {
    let base = Obstacle {
        id: 1,
        s_start: 12.0,
        s_end: 12.5,
        d_left: 0.3,
        d_right: 0.1,
        s_center: 12.2,
        d_center: 0.2,
        ..Default::default()
    };
    let mut out = vec![vec![base.clone()]];
    for v in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1e300, 1e300] {
        for field in 0..6 {
            let mut o = base.clone();
            match field {
                0 => o.s_start = v,
                1 => o.s_end = v,
                2 => o.d_left = v,
                3 => o.d_right = v,
                4 => o.s_center = v,
                _ => o.d_center = v,
            }
            out.push(vec![o.clone()]);
            o.is_static = true;
            out.push(vec![o]);
        }
    }
    out
}

fn states() -> Vec<(f64, f64, f64, f64)> {
    let mut out = vec![(10.0, 0.0, 0.1, 3.0)];
    for v in [f64::NAN, f64::INFINITY, -1e300] {
        out.push((v, 0.0, 0.1, 3.0));
        out.push((10.0, v, 0.1, 3.0));
        out.push((10.0, 0.0, v, 3.0));
        out.push((10.0, 0.0, 0.1, v));
    }
    out
}

#[test]
fn sqp_survives_bad_messages() {
    let wp = waypoints();
    for obstacles in bad_obstacles() {
        for (s, d, yaw, vx) in states() {
            let params = SqpParams {
                avoid_static_obs: true,
                ..Default::default()
            };
            let mut node = SqpAvoidance::new(params, &wp.iqp).unwrap();
            node.scaled_wpnts_cb(&wp.iqp).unwrap();
            node.updated_wpnts_cb(&wp.iqp).unwrap();
            node.behavior_cb();
            node.state_cartesian_cb(&Odom {
                x: s,
                y: d,
                ..Default::default()
            });
            node.state_frenet_cb(&Odom {
                x: s,
                y: d,
                yaw,
                vx,
                ..Default::default()
            });
            node.ot_sections_check_cb(true);
            node.obs_prediction_cb(&obstacles);
            node.obs_perception_cb(&obstacles);
            let _ = node.step(0.0);
            node.opponent_trajectory_cb(&OpponentTrajectory::default());
            let _ = node.step(0.0);
        }
    }
}

#[test]
fn sqp_rejects_bad_waypoints_and_startup_order() {
    let wp = waypoints();
    let mut node = SqpAvoidance::new(SqpParams::default(), &wp.iqp).unwrap();
    assert!(matches!(node.step(0.0), Err(SqpError::NotReady)));
    assert!(node.scaled_wpnts_cb(&[]).is_err());
    assert!(node.scaled_wpnts_cb(&wp.iqp[..1]).is_err());
    assert!(node.updated_wpnts_cb(&[]).is_err());
    assert!(SqpAvoidance::new(SqpParams::default(), &[]).is_err());

    // Zero spacing and bad ids reach the planner without panicking.
    let mut flat: Vec<Wpnt> = wp.iqp.clone();
    for w in &mut flat {
        w.s_m = 5.0;
    }
    let mut zero_ids: Vec<Wpnt> = wp.iqp.clone();
    for w in &mut zero_ids {
        w.id = 0;
    }
    let mut huge_ids: Vec<Wpnt> = wp.iqp.clone();
    for w in &mut huge_ids {
        w.id = i32::MAX;
    }
    let ob = Obstacle {
        s_start: 5.0,
        s_end: 5.5,
        d_left: 0.3,
        d_right: 0.1,
        d_center: 0.2,
        s_center: 5.2,
        ..Default::default()
    };
    for rows in [&flat, &zero_ids, &huge_ids] {
        let mut node = SqpAvoidance::new(SqpParams::default(), &wp.iqp).unwrap();
        node.scaled_wpnts_cb(rows).unwrap();
        node.updated_wpnts_cb(rows).unwrap();
        node.behavior_cb();
        node.state_cartesian_cb(&Odom::default());
        node.state_frenet_cb(&Odom {
            x: 1.0,
            vx: 3.0,
            ..Default::default()
        });
        node.ot_sections_check_cb(true);
        node.obs_prediction_cb(std::slice::from_ref(&ob));
        let _ = node.step(0.0);
    }

    let small = SqpParams {
        avoidance_resolution: 2,
        ..Default::default()
    };
    let mut node = SqpAvoidance::new(small, &wp.iqp).unwrap();
    node.scaled_wpnts_cb(&wp.iqp).unwrap();
    node.updated_wpnts_cb(&wp.iqp).unwrap();
    node.behavior_cb();
    node.state_cartesian_cb(&Odom::default());
    node.state_frenet_cb(&Odom {
        x: 1.0,
        vx: 3.0,
        ..Default::default()
    });
    node.ot_sections_check_cb(true);
    node.obs_prediction_cb(&[ob]);
    assert!(matches!(node.step(0.0), Err(SqpError::BadResolution)));
}

#[test]
fn lane_change_survives_bad_messages() {
    let wp = waypoints();
    let grid = occupancy();
    let pred = PredictionArray {
        id: 99,
        dt: 0.1,
        predictions: vec![Prediction::default(); 3],
    };
    for obstacles in bad_obstacles() {
        for (s, d, _, _) in states() {
            let mut node = LaneChange::new(LaneChangeParams::default(), &wp.iqp).unwrap();
            node.scaled_wpnts_cb(&wp.iqp).unwrap();
            node.center_wpnts_cb(&wp.centerline).unwrap();
            node.map_cb(&grid).unwrap();
            node.behavior_cb();
            node.state_cartesian_cb();
            node.state_frenet_cb(s, d);
            node.force_trailing_cb(false);
            node.obstacle_prediction_cb(&pred, 0.0);
            node.obs_perception_cb(&obstacles);
            let _ = node.step(0.1);
            // And with those obstacles as the prediction list.
            let mut with_id: Vec<Obstacle> = obstacles.clone();
            for o in &mut with_id {
                o.id = 99;
                o.is_static = false;
            }
            node.obs_prediction_cb(&with_id);
            node.obs_perception_cb(&with_id);
            let _ = node.step(0.1);
        }
    }
}

#[test]
fn lane_change_rejects_bad_setup() {
    let wp = waypoints();
    let mut node = LaneChange::new(LaneChangeParams::default(), &wp.iqp).unwrap();
    assert!(node.step(0.0).is_err());
    assert!(node.center_wpnts_cb(&[]).is_err());
    assert!(node.center_wpnts_cb(&wp.centerline[..1]).is_err());
    assert!(node.scaled_wpnts_cb(&[]).is_err());
    assert!(LaneChange::new(LaneChangeParams::default(), &[]).is_err());

    // Zero spacing: the sample count would be infinite.
    let mut flat: Vec<Wpnt> = wp.iqp.clone();
    for w in &mut flat {
        w.s_m = 5.0;
    }
    let ob = Obstacle {
        id: 5,
        s_start: 5.0,
        s_end: 5.5,
        d_left: 0.3,
        d_right: 0.1,
        d_center: 0.2,
        s_center: 5.2,
        ..Default::default()
    };
    let mut node = LaneChange::new(LaneChangeParams::default(), &wp.iqp).unwrap();
    node.scaled_wpnts_cb(&flat).unwrap();
    node.center_wpnts_cb(&wp.centerline).unwrap();
    node.behavior_cb();
    node.state_cartesian_cb();
    node.state_frenet_cb(1.0, 0.0);
    node.force_trailing_cb(false);
    node.obstacle_prediction_cb(
        &PredictionArray {
            id: 99,
            dt: 0.1,
            predictions: vec![Prediction::default()],
        },
        0.0,
    );
    node.obs_perception_cb(&[ob]);
    let _ = node.step(0.1);
}

#[test]
fn grid_rejects_wrong_size_and_keeps_the_first_map() {
    let mut f = GridFilter::new(7);
    let bad = OccupancyGrid {
        width: 3,
        height: 3,
        resolution: 1.0,
        data: vec![0; 2],
        ..Default::default()
    };
    assert!(f.map_callback(&bad).is_err());
    assert!(!f.has_map());
    let good = OccupancyGrid {
        width: 3,
        height: 3,
        resolution: 1.0,
        data: vec![0; 9],
        ..Default::default()
    };
    f.map_callback(&good).unwrap();
    let other = OccupancyGrid {
        width: 3,
        height: 3,
        resolution: 1.0,
        data: vec![100; 9],
        ..Default::default()
    };
    f.map_callback(&other).unwrap();
    assert!(f.is_point_inside(1.5, 1.5));
    let _ = f.is_point_inside(f64::NAN, 1.5);
}

struct Quadratic;

impl Problem for Quadratic {
    fn objective(&self, x: &[f64]) -> f64 {
        x.iter().map(|v| v * v).sum()
    }
    fn constraints(&self, _: &[f64], _: &mut [f64]) {}
}

#[test]
fn slsqp_reports_bad_arguments() {
    let mut ws = Workspace::default();
    let o = Options::default();
    assert_eq!(
        minimize(&Quadratic, &[1.0], &[], 0, 0, o, &mut ws),
        Err(SlsqpError::BoundsLength { bounds: 0, n: 1 })
    );
    assert_eq!(
        minimize(&Quadratic, &[1.0], &[(2.0, 1.0)], 0, 0, o, &mut ws),
        Err(SlsqpError::LbGtUb(0))
    );
    assert_eq!(
        minimize(&Quadratic, &[1.0], &[(0.0, 1.0)], 2, 1, o, &mut ws),
        Err(SlsqpError::ConstraintCount { meq: 2, m: 1 })
    );
    // NaN objective and start must end, not hang or panic.
    let inf = (f64::NEG_INFINITY, f64::INFINITY);
    assert!(minimize(&Quadratic, &[f64::NAN], &[inf], 0, 0, o, &mut ws).is_ok());
    assert!(minimize(&Quadratic, &[], &[], 0, 0, o, &mut ws).is_ok());
}
