//! Each `fix_*` flag on the failing input from docs/reports/unicorn-overtake.md, off then on.

mod common;

use common::*;
use serde_json::Value;
use unicorn_core::msgs::{Obstacle, Odom, Prediction, PredictionArray};
use unicorn_overtake::lane_change::{LaneChange, LaneChangeParams};
use unicorn_overtake::slsqp::Problem;
use unicorn_overtake::sqp::{ConsecutiveForm, Side, SqpAvoidance, SqpError, SqpParams, SqpProblem};

fn case<'a>(data: &'a Value, name: &str) -> &'a Value {
    data["sqp"]
        .as_array()
        .unwrap()
        .iter()
        .find(|c| c["name"].as_str() == Some(name))
        .unwrap()
}

/// `sequence_3` and `sequence_4` approach an opponent past the finish line: the original raises.
#[test]
fn wrap_stops_the_finish_line_failure() {
    let data = fixture();
    let wp = waypoints();
    for name in ["sequence_3", "sequence_4"] {
        let c = case(&data, name);
        let run = |fix: bool| {
            let mut node = make_sqp(c, &wp.iqp);
            node.params.fix_sqp_wrap = fix;
            let (mut negative, mut indices_at_start) = (0, 0);
            for t in c["ticks"].as_array().unwrap() {
                apply_sqp_tick(&mut node, t);
                match node.step(0.0) {
                    Err(SqpError::NegativeObstacleSpan) => negative += 1,
                    Ok(o) => {
                        if o.solve.is_some_and(|d| d.obs_indices.first() == Some(&0)) {
                            indices_at_start += 1;
                        }
                    }
                    Err(e) => panic!("{name}: {e}"),
                }
            }
            (negative, indices_at_start)
        };
        let (off_neg, _) = run(false);
        let (on_neg, on_start) = run(true);
        assert!(
            off_neg >= 3,
            "{name}: the failing input should fail with the flag off"
        );
        assert_eq!(on_neg, 0, "{name}");
        // The opponent is 4 m ahead, so it must not land on the car's own index.
        assert_eq!(on_start, 0, "{name}");
    }
}

/// An obstacle past the line maps to the first indices, at the car, with the flag off.
#[test]
fn wrap_places_an_obstacle_past_the_line_ahead_of_the_car() {
    let wp = waypoints();
    let max_s = wp.iqp[wp.iqp.len() - 1].s_m;
    let ob = Obstacle {
        id: 1,
        s_start: 1.75,
        s_end: 2.25,
        s_center: 2.0,
        d_left: 0.4,
        d_right: 0.1,
        d_center: 0.25,
        is_static: true,
        ..Default::default()
    };
    let run = |fix: bool| {
        let params = SqpParams {
            avoid_static_obs: true,
            fix_sqp_wrap: fix,
            ..Default::default()
        };
        let mut node = SqpAvoidance::new(params, &wp.iqp).unwrap();
        node.scaled_wpnts_cb(&wp.iqp).unwrap();
        node.updated_wpnts_cb(&wp.iqp).unwrap();
        node.behavior_cb();
        node.state_cartesian_cb(&Odom::default());
        node.state_frenet_cb(&Odom {
            x: max_s - 3.0,
            vx: 3.0,
            ..Default::default()
        });
        node.ot_sections_check_cb(true);
        node.obs_perception_cb(std::slice::from_ref(&ob));
        node.step(0.0).unwrap().solve.unwrap().obs_indices
    };
    let (off, on) = (run(false), run(true));
    assert_eq!(off[0], 0, "off: at the car {off:?}");
    assert!(on[0] >= 2, "on: ahead of the car {on:?}");
}

#[test]
fn obs_alias_stops_the_list_growing() {
    let wp = waypoints();
    let tracked = Obstacle {
        is_static: true,
        s_start: 12.0,
        s_end: 12.5,
        ..Default::default()
    };
    let predicted = Obstacle {
        s_start: 14.0,
        s_end: 14.5,
        ..Default::default()
    };
    let lengths = |fix: bool| {
        let params = SqpParams {
            avoid_static_obs: true,
            fix_sqp_obs_alias: fix,
            ..Default::default()
        };
        let mut node = SqpAvoidance::new(params, &wp.iqp).unwrap();
        node.obs_prediction_cb(std::slice::from_ref(&predicted));
        let mut out = vec![node.obstacle_count()];
        for _ in 0..4 {
            node.obs_perception_cb(std::slice::from_ref(&tracked));
            out.push(node.obstacle_count());
        }
        node.obs_prediction_cb(std::slice::from_ref(&predicted));
        out.push(node.obstacle_count());
        out
    };
    assert_eq!(lengths(false), vec![1, 2, 3, 4, 5, 2]);
    assert_eq!(lengths(true), vec![1, 2, 2, 2, 2, 2]);
}

fn small_problem(desired_dd: f64) -> SqpProblem {
    SqpProblem::new(
        10,
        1.0,
        0.0,
        desired_dd,
        3.0,
        Side::Right,
        vec![4, 5],
        vec![0.3, 0.3],
        vec![0.75, 0.75],
    )
}

/// A car heading right has a negative `desired_dd`. The original demands a move left.
#[test]
fn desired_dd_keeps_the_heading_sign() {
    let heading_right = [-0.1, -0.2, -0.3, -0.3, -0.3, -0.3, -0.3, -0.2, -0.1, 0.0];
    let mut c = small_problem(-0.1);
    let mut out = vec![0.0; c.m()];
    c.constraints(&heading_right, &mut out);
    assert!(
        out[3] < -0.1,
        "off: the true heading violates the row: {}",
        out[3]
    );
    c.signed_desired_dd = true;
    c.constraints(&heading_right, &mut out);
    assert!(
        (out[3] - 0.02).abs() < 1e-12,
        "on: the true heading satisfies it: {}",
        out[3]
    );
}

/// The step has no slope, and the product has one and the same feasible set.
#[test]
fn consecutive_product_has_a_gradient_and_the_same_sign() {
    let mut p = small_problem(0.0);
    let d = |a: f64, b: f64| [0.0, 0.0, 0.0, 0.0, a, b, 0.0, 0.0, 0.0, 0.0];
    let row = 4 + 2;
    let eval = |p: &SqpProblem, x: &[f64; 10]| {
        let mut out = vec![0.0; p.m()];
        p.constraints(x, &mut out);
        out[row]
    };
    // One point on each side of the 0.3 centre.
    assert_eq!(
        eval(&p, &d(1.0, -1.0)),
        eval(&p, &d(1.1, -1.0)),
        "the step is flat"
    );
    p.consecutive = ConsecutiveForm::Product;
    assert!(
        eval(&p, &d(1.1, -1.0)) < eval(&p, &d(1.0, -1.0)),
        "the product has a slope"
    );
    for (a, b) in [
        (1.0, 1.0),
        (-1.0, -1.0),
        (1.0, -1.0),
        (-1.0, 1.0),
        (0.5, 0.31),
        (0.2, 0.29),
    ] {
        p.consecutive = ConsecutiveForm::Step;
        let step = eval(&p, &d(a, b));
        p.consecutive = ConsecutiveForm::Product;
        assert_eq!(step > 0.0, eval(&p, &d(a, b)) > 0.0, "{a} {b}");
    }
}

fn lane_node(wp: &unicorn_core::wpnt::GlobalWaypoints, params: LaneChangeParams) -> LaneChange {
    let mut node = LaneChange::new(params, &wp.iqp).unwrap();
    node.scaled_wpnts_cb(&wp.iqp).unwrap();
    node.center_wpnts_cb(&wp.centerline).unwrap();
    node.map_cb(&occupancy()).unwrap();
    node.behavior_cb();
    node.state_cartesian_cb();
    node.force_trailing_cb(false);
    node
}

fn box_at(s: f64, d: f64, id: i32) -> Obstacle {
    Obstacle {
        id,
        s_start: s - 0.25,
        s_end: s + 0.25,
        s_center: s,
        d_left: d + 0.15,
        d_right: d - 0.15,
        d_center: d,
        ..Default::default()
    }
}

/// The report's input: at s = 20 with one prediction message, `s_end` grew from 22.45 to 24.42 over
/// 5 ticks in the original.
#[test]
fn prediction_mutation_stops_the_elongation_accumulating() {
    let wp = waypoints();
    let merger_ends = |fix: bool| {
        let params = LaneChangeParams {
            fix_lane_prediction_mutation: fix,
            ..Default::default()
        };
        let mut node = lane_node(&wp, params);
        node.state_frenet_cb(20.0, 0.0);
        let pred = box_at(22.0, 0.3, 1);
        node.obs_prediction_cb(std::slice::from_ref(&pred));
        node.obs_perception_cb(std::slice::from_ref(&pred));
        let array = PredictionArray {
            id: 1,
            dt: 0.1,
            predictions: vec![Prediction::default()],
        };
        node.obstacle_prediction_cb(&array, 0.0);
        (0..5)
            .map(|_| node.step(0.1).unwrap().merger.map(|m| m[0]))
            .collect::<Vec<_>>()
    };
    let off = merger_ends(false);
    let on = merger_ends(true);
    println!("off {off:?}\non  {on:?}");
    let off: Vec<f64> = off.into_iter().flatten().collect();
    let on: Vec<f64> = on.into_iter().flatten().collect();
    assert!(
        off.len() >= 2 && off[off.len() - 1] > off[0] + 0.1,
        "off: grows {off:?}"
    );
    assert!(
        on.len() >= 2 && on.iter().all(|v| (v - on[0]).abs() < 1e-12),
        "on: constant {on:?}"
    );
}

/// Two obstacles vote left and one right. Dividing the sum over all three by each side's count makes
/// the single right voter look wide, and the original does not overtake.
#[test]
fn gap_average_uses_only_the_voters_gaps() {
    let wp = waypoints();
    let s0 = 10.0;
    let mut rows = wp.iqp.clone();
    // A constant width, so only the arithmetic differs between the two settings.
    for w in &mut rows {
        w.d_left = 1.0;
        w.d_right = 1.0;
    }
    let width = |left: f64, right: f64, s: f64, id: i32| {
        // left gap = d_left wall - obstacle.d_left; right gap = d_right wall + obstacle.d_right.
        let mut o = box_at(s, 0.0, id);
        o.d_left = 1.0 - left;
        o.d_right = right - 1.0;
        o.d_center = (o.d_left + o.d_right) / 2.0;
        o
    };
    let obstacles = [
        width(0.7, 0.3, s0 + 3.0, 1),
        width(0.7, 0.3, s0 + 3.5, 1),
        width(0.4, 0.6, s0 + 4.0, 1),
    ];
    let run = |fix: bool| {
        let params = LaneChangeParams {
            fix_lane_gap_average: fix,
            ..Default::default()
        };
        let mut node = lane_node(&wp, params);
        node.scaled_wpnts_cb(&rows).unwrap();
        node.state_frenet_cb(s0, 0.0);
        node.obs_prediction_cb(&obstacles);
        node.obs_perception_cb(std::slice::from_ref(&obstacles[0]));
        let array = PredictionArray {
            id: 1,
            dt: 0.1,
            predictions: vec![Prediction::default()],
        };
        node.obstacle_prediction_cb(&array, 0.0);
        let _ = node.step(0.1).unwrap();
        node.committed_side()
    };
    assert_eq!(
        run(false),
        None,
        "off: left 1.8/2 < right 1.2/1, so no side is chosen"
    );
    assert_eq!(run(true), Some(Side::Left), "on: left 0.7 > right 0.6");
}
