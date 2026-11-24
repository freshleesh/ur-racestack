//! Behaviour that the golden scenarios cannot reach: bad input, and configuration loading.

#[path = "../examples/replay/mod.rs"]
mod replay;

use replay::stack_dir;
use std::sync::Arc;
use unicorn_core::msgs::{Odom, OtWpntArray};
use unicorn_core::Wpnt;
use unicorn_state_machine::*;

fn planners() -> PlannerSet {
    PlannerSet::load_dir(stack_dir().join("state_machine/config/planners")).unwrap()
}

fn machine() -> StateMachine {
    StateMachine::new(
        StateMachineParams::default(),
        planners(),
        VehicleParams::default(),
        Sectors::default(),
        None,
    )
    .unwrap()
}

fn line(n: usize) -> Vec<Wpnt> {
    (0..n)
        .map(|i| Wpnt {
            id: i as i32,
            s_m: i as f64 * 0.1,
            x_m: i as f64 * 0.1,
            vx_mps: 2.0,
            ..Wpnt::default()
        })
        .collect()
}

fn ready(n: usize) -> StateMachine {
    let mut sm = machine();
    sm.odom_cb(&Odom::default());
    sm.glb_wpnts_cb(WpntArray {
        stamp: 0.0,
        wpnts: Arc::new(line(n)),
    })
    .unwrap();
    sm.overtake_cb(Vec::new());
    sm
}

#[test]
fn yaml_values_load() {
    let p =
        StateMachineParams::load(stack_dir().join("stack_master/config/state_machine_params.yaml"))
            .unwrap();
    assert_eq!(p.rate, 80);
    assert_eq!(p.racecar_version, "CAR");
    assert_eq!(p.overtake_min_closing_mps, 2.5);
    assert!(!p.ftg_active);
    assert_eq!(StateMachineParams::default().racecar_version, "NUCX");
    let pl = planners();
    assert_eq!(pl.dynamic_avoidance_planner.hyst_timer_sec, 6.0);
    assert_eq!(
        pl.static_avoidance_planner
            .free_scaling_reference_distance_m,
        2.0
    );
    let v =
        VehicleParams::load(stack_dir().join("stack_master/config/CAR/racecar_f110.ini")).unwrap();
    assert_eq!(v.length, 0.535);
}

#[test]
fn real_map_sectors_load() {
    let s = Sectors::load_map_dir(stack_dir().join("stack_master/maps/f")).unwrap();
    assert!(s.only_ftg_zones.is_empty());
    assert!(s.overtake_zones.is_empty());
    assert_eq!(s.ot_begin_margin, 0.5);
    let missing = Sectors::load_map_dir("/nonexistent").unwrap();
    assert!(missing.overtake_zones.is_empty());
}

#[test]
fn missing_inputs_are_errors() {
    let mut sm = machine();
    assert!(matches!(sm.step(0.0), Err(StepError::NotReady(_))));
    sm.odom_cb(&Odom::default());
    assert!(matches!(sm.step(0.0), Err(StepError::NotReady(_))));
    sm.glb_wpnts_cb(WpntArray {
        stamp: 0.0,
        wpnts: Arc::new(line(10)),
    })
    .unwrap();
    assert!(matches!(sm.step(0.0), Err(StepError::NotReady(_))));
    sm.overtake_cb(Vec::new());
    assert!(sm.step(0.0).is_ok());
}

#[test]
fn short_global_waypoints_are_rejected_without_panic() {
    let mut sm = machine();
    for n in 0..3 {
        let r = sm.glb_wpnts_cb(WpntArray {
            stamp: 0.0,
            wpnts: Arc::new(line(n)),
        });
        assert_eq!(r, Err(InputError::TooFewGlobalWaypoints(n)));
    }
}

#[test]
fn smallest_global_path_does_not_panic() {
    let mut sm = ready(3); // 2 after dropping the duplicate; n_loc_wpnts becomes 1
    sm.frenet_pose_cb(&Odom {
        x: -5.0,
        ..Odom::default()
    });
    assert_eq!(sm.step(1.0).unwrap().local_wpnts.len(), 1);
}

#[test]
fn nonfinite_pose_is_an_error_not_a_panic() {
    let mut sm = ready(100);
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        sm.frenet_pose_cb(&Odom {
            x: bad,
            ..Odom::default()
        });
        assert!(matches!(sm.step(1.0), Err(StepError::NonFinitePose(_))));
    }
}

#[test]
fn nan_in_planner_paths_and_odom_does_not_panic() {
    let mut sm = ready(100);
    let mut bad = line(30);
    bad[3].x_m = f64::NAN;
    bad[4].s_m = f64::NAN;
    sm.recovery_wpnts_cb(
        WpntArray {
            stamp: 1.0,
            wpnts: Arc::new(bad.clone()),
        },
        1.0,
    );
    sm.avoidance_cb(OtWpntArray {
        stamp: 1.0,
        wpnts: bad,
        ..OtWpntArray::default()
    });
    sm.odom_cb(&Odom {
        x: f64::NAN,
        ..Odom::default()
    });
    sm.frenet_pose_cb(&Odom {
        x: 1.0,
        y: 1.0,
        ..Odom::default()
    });
    assert!(sm.step(1.0).is_ok());
}

#[test]
fn zero_track_length_and_spacing_do_not_panic() {
    let mut sm = machine();
    sm.odom_cb(&Odom::default());
    let same = vec![Wpnt::default(); 5];
    sm.glb_wpnts_cb(WpntArray {
        stamp: 0.0,
        wpnts: Arc::new(same),
    })
    .unwrap();
    sm.overtake_cb(Vec::new());
    sm.obstacle_perception_cb(vec![Default::default()]);
    assert!(sm.step(1.0).is_ok());
}

#[test]
fn declared_ranges_are_enforced() {
    let mut sm = machine();
    assert!(matches!(
        sm.set_param("rate", ParamValue::Int(0)),
        Err(ParamError::OutOfRange { .. })
    ));
    assert!(matches!(
        sm.set_param("ftg_timer_sec", ParamValue::Double(99.0)),
        Err(ParamError::OutOfRange { .. })
    ));
    assert!(matches!(
        sm.set_param("ftg_active", ParamValue::Double(1.0)),
        Err(ParamError::WrongType(_))
    ));
    assert!(sm
        .set_param("no_such_param", ParamValue::Double(1.0))
        .is_ok());
    let params = StateMachineParams {
        rate: 0,
        ..StateMachineParams::default()
    };
    assert!(StateMachine::new(
        params,
        planners(),
        VehicleParams::default(),
        Sectors::default(),
        None
    )
    .is_err());
}

#[test]
fn attack_uses_trailing_transition_and_lostline_is_not_kept() {
    // No transition returns ATTACK, so the golden scenarios cannot enter it; its table entry is
    // TrailingTransition. Forced here to cover the arm.
    let mut sm = ready(100);
    sm.cur_state = StateType::Attack;
    let out = sm.step(1.0).unwrap();
    assert_eq!(out.state, StateType::GbTrack);
    // The arm the original has no table entry for, also not reachable through step().
    let mut sm = ready(100);
    sm.cur_state = StateType::LostLine;
    assert_eq!(sm.step(1.0).unwrap().state, StateType::GbTrack);
}

#[test]
fn fresh_recovery_beats_a_possible_overtake() {
    // The original's comment says "Overtake takeover always wins", but a fresh, free recovery path
    // returns first. This pins the preserved behaviour; see the report.
    let sectors = Sectors::from_yaml(
        None,
        Some("ot_sector_tuner:\n  ros__parameters:\n    n_sectors: 1\n    Overtaking_sector0: {start: 0, end: 500, ot_flag: true}\n"),
    )
    .unwrap();
    let mut sm = StateMachine::new(
        StateMachineParams::default(),
        planners(),
        VehicleParams::default(),
        sectors,
        None,
    )
    .unwrap();
    sm.odom_cb(&Odom::default());
    sm.glb_wpnts_cb(WpntArray {
        stamp: 0.0,
        wpnts: Arc::new(line(500)),
    })
    .unwrap();
    sm.overtake_cb(Vec::new());
    sm.frenet_pose_cb(&Odom {
        y: 0.2, // off the raceline for this transition (0.05) once it leaves GB_TRACK
        vx: 2.0,
        ..Odom::default()
    });
    sm.cur_state = StateType::Trailing;
    sm.obstacle_perception_cb(vec![unicorn_core::msgs::Obstacle {
        id: 1,
        s_start: 2.0,
        s_center: 2.0,
        d_center: 1.5,
        size: 0.2,
        ..Default::default()
    }]);
    sm.recovery_wpnts_cb(
        WpntArray {
            stamp: 1.0,
            wpnts: Arc::new(line(100)),
        },
        1.0,
    );
    sm.avoidance_cb(OtWpntArray {
        stamp: 1.0,
        wpnts: line(100),
        ..OtWpntArray::default()
    });
    let out = sm.step(1.0).unwrap();
    assert_eq!(out.state, StateType::Recovery);
    assert_eq!(
        out.transition.unwrap().site,
        TransitionSite::ObstacleRecovery
    );
    assert_eq!(out.ot_section_checks, vec![true]); // the overtake checks did run first
    assert!(!sm.static_overtaking_mode);
}

#[test]
fn step_does_not_grow_buffers_on_a_steady_input() {
    let mut sm = ready(200);
    sm.step(1.0).unwrap();
    let cap = sm.step(1.0).unwrap().local_wpnts.capacity();
    for i in 0..100 {
        assert_eq!(
            sm.step(1.0 + f64::from(i) * 0.0125)
                .unwrap()
                .local_wpnts
                .capacity(),
            cap
        );
    }
}

#[test]
fn planner_overrides_take_precedence_and_missing_keys_are_errors() {
    let dir = stack_dir().join("state_machine/config/planners");
    let over: serde_yaml::Value =
        serde_yaml::from_str("global_tracking.max_horizon: 7.5\nrate: 80\n").unwrap();
    let p = PlannerSet::from_dir_and_overrides(Some(&dir), &over).unwrap();
    assert_eq!(p.global_tracking.max_horizon, 7.5);
    assert_eq!(p.recovery_planner, planners().recovery_planner);
    assert!(p
        .entries()
        .contains(&("global_tracking.max_horizon".to_string(), 7.5)));
    assert!(PlannerSet::from_dir_and_overrides(None, &over).is_err());
}

#[test]
fn check_does_not_apply_and_entries_list_every_parameter() {
    let p = StateMachineParams::default();
    assert!(p.check("rate", &ParamValue::Int(0)).is_err());
    assert!(p.check("rate", &ParamValue::Int(40)).is_ok());
    assert_eq!(p.rate, 80);
    assert!(p
        .entries()
        .iter()
        .any(|(n, v)| *n == "force_GBTRACK" && *v == ParamValue::Bool(false)));
}
