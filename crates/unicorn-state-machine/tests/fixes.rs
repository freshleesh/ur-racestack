//! The `fix_*` flags: each failing input with the flag off and on, and what the flag changes on the
//! recorded inputs.

#[path = "../examples/replay/mod.rs"]
mod replay;

use replay::{fixtures_dir, load_gb, load_scenario, num, stack_dir};
use std::f64::consts::PI;
use std::sync::Arc;
use unicorn_core::msgs::{Obstacle, Odom, OtWpntArray};
use unicorn_core::Wpnt;
use unicorn_state_machine::*;

const N: usize = 400;

/// A straight raceline along +x at the given heading field; `psi_rad` is what the check reads.
fn raceline(psi: f64) -> Vec<Wpnt> {
    (0..N)
        .map(|i| Wpnt {
            id: i as i32,
            s_m: i as f64 * 0.1,
            x_m: i as f64 * 0.1,
            psi_rad: psi,
            vx_mps: 2.0,
            ..Wpnt::default()
        })
        .collect()
}

fn machine(fix: bool, psi: f64) -> StateMachine {
    let params = StateMachineParams {
        fix_heading_check: fix,
        ..StateMachineParams::default()
    };
    let planners = PlannerSet::load_dir(stack_dir().join("state_machine/config/planners")).unwrap();
    let mut sm = StateMachine::new(
        params,
        planners,
        VehicleParams::default(),
        Sectors::default(),
        None,
    )
    .unwrap();
    sm.odom_cb(&Odom::default());
    sm.glb_wpnts_cb(WpntArray {
        stamp: 0.0,
        wpnts: Arc::new(raceline(psi)),
    })
    .unwrap();
    sm.overtake_cb(Vec::new());
    sm
}

fn pose(sm: &mut StateMachine, s: f64, d: f64, yaw: f64) {
    sm.odom_cb(&Odom {
        x: s,
        y: d,
        yaw,
        ..Odom::default()
    });
    sm.frenet_pose_cb(&Odom {
        x: s,
        y: d,
        vx: 1.0,
        ..Odom::default()
    });
}

/// In RECOVERY on a live recovery path, at `d`, with this yaw on the next tick.
fn recovery_then(fix: bool, psi: f64, d: f64, yaw: f64) -> StateType {
    let mut sm = machine(fix, psi);
    pose(&mut sm, 1.0, 0.45, psi);
    let path = WpntArray {
        stamp: 1.0,
        wpnts: Arc::new(raceline(psi)[..100].to_vec()),
    };
    sm.recovery_wpnts_cb(path, 1.0);
    assert_eq!(sm.step(1.0).unwrap().state, StateType::Recovery, "setup");
    pose(&mut sm, 1.1, d, yaw);
    sm.step(1.0125).unwrap().state
}

#[test]
fn recovery_does_not_exit_with_the_car_90_degrees_off() {
    // On the raceline, 90 degrees off it, with a valid recovery path.
    assert_eq!(recovery_then(false, 0.0, 0.0, PI / 2.0), StateType::GbTrack);
    assert_eq!(recovery_then(true, 0.0, 0.0, PI / 2.0), StateType::Recovery);
}

#[test]
fn recovery_still_exits_when_aligned() {
    assert_eq!(recovery_then(false, 0.0, 0.0, 0.0), StateType::GbTrack);
    assert_eq!(recovery_then(true, 0.0, 0.0, 0.0), StateType::GbTrack);
    // Not on the line: both stay, whatever the heading.
    assert_eq!(recovery_then(true, 0.0, 0.2, 0.0), StateType::Recovery);
    assert_eq!(
        recovery_then(false, 0.0, 0.2, PI / 2.0),
        StateType::Recovery
    );
}

#[test]
fn threshold_is_20_degrees() {
    let deg = |v: f64| v.to_radians();
    assert_eq!(recovery_then(true, 0.0, 0.0, deg(19.9)), StateType::GbTrack);
    assert_eq!(
        recovery_then(true, 0.0, 0.0, deg(-19.9)),
        StateType::GbTrack
    );
    assert_eq!(
        recovery_then(true, 0.0, 0.0, deg(20.1)),
        StateType::Recovery
    );
    assert_eq!(
        recovery_then(true, 0.0, 0.0, deg(-20.1)),
        StateType::Recovery
    );
}

#[test]
fn heading_error_wraps_around_pi() {
    // Headings 0.2 degrees apart across the +-pi seam, which map f's raceline does cross.
    let a = PI - 0.1_f64.to_radians();
    let b = -PI + 0.1_f64.to_radians();
    assert_eq!(recovery_then(true, a, 0.0, b), StateType::GbTrack);
    // Same with a yaw outside (-pi, pi], as an unwrapped source could give.
    assert_eq!(
        recovery_then(true, a, 0.0, a + 2.0 * PI),
        StateType::GbTrack
    );
    assert_eq!(recovery_then(true, a, 0.0, b + 1.0), StateType::Recovery);
}

#[test]
fn nan_yaw_is_not_close_and_does_not_panic() {
    assert_eq!(recovery_then(true, 0.0, 0.0, f64::NAN), StateType::Recovery);
}

#[test]
fn other_states_read_the_same_check() {
    // TRAILING on the line with the raceline clear: flag off goes to GB_TRACK, and flag on keeps
    // the car out of it while 90 degrees off. This is the fix's known cost: with no recovery path it
    // trails rather than tracks.
    let run = |fix: bool, yaw: f64| {
        let mut sm = machine(fix, 0.0);
        pose(&mut sm, 1.0, 0.0, yaw);
        sm.cur_state = StateType::Trailing;
        sm.obstacle_perception_cb(vec![Obstacle {
            id: 1,
            s_start: 4.0,
            s_center: 4.0,
            d_center: 1.5,
            size: 0.2,
            ..Obstacle::default()
        }]);
        sm.step(1.0).unwrap().state
    };
    assert_eq!(run(false, PI / 2.0), StateType::GbTrack);
    assert_eq!(run(true, PI / 2.0), StateType::Trailing);
    assert_eq!(run(true, 0.0), StateType::GbTrack);
}

#[test]
fn without_a_recovery_path_the_car_still_reaches_gb_track() {
    // The limit of the fix: nothing to recover on, and GB_TRACK itself reads no heading.
    let mut sm = machine(true, 0.0);
    pose(&mut sm, 1.0, 0.45, 0.0);
    sm.recovery_wpnts_cb(
        WpntArray {
            stamp: 1.0,
            wpnts: Arc::new(raceline(0.0)[..100].to_vec()),
        },
        1.0,
    );
    assert_eq!(sm.step(1.0).unwrap().state, StateType::Recovery);
    // 90 degrees off and far from the held path: the path lapses, so RECOVERY cannot hold.
    pose(&mut sm, 1.1, 2.0, PI / 2.0);
    assert_eq!(sm.step(1.0125).unwrap().state, StateType::GbTrack);
    pose(&mut sm, 1.2, 0.0, PI / 2.0);
    assert_eq!(sm.step(1.025).unwrap().state, StateType::GbTrack);
}

#[test]
fn flag_is_read_at_startup_only() {
    let mut sm = machine(false, 0.0);
    assert!(matches!(
        sm.set_param("fix_heading_check", ParamValue::Bool(true)),
        Err(ParamError::ReadOnly(_))
    ));
    assert!(!sm.params.fix_heading_check);
    let yaml = "state_machine:\n  ros__parameters:\n    fix_heading_check: true\n";
    assert!(
        StateMachineParams::from_ros_yaml(yaml)
            .unwrap()
            .fix_heading_check
    );
    assert!(!StateMachineParams::default().fix_heading_check);
}

/// Supports the reason there is no `fix_start_guard`: a START press away from the start path is
/// undone by `StartTransition` on the next tick, without any guard.
#[test]
fn start_press_off_the_start_path_lasts_one_tick() {
    let mut sm = machine(false, 0.0);
    pose(&mut sm, 20.0, 0.0, 0.0);
    sm.start_wpnts_cb(OtWpntArray {
        stamp: 1.0,
        wpnts: raceline(0.0)[..50].to_vec(),
        ..OtWpntArray::default()
    });
    sm.save_start_traj_cb(1.0);
    assert_eq!(sm.cur_state, StateType::Start);
    let out = sm.step(1.0).unwrap();
    assert_eq!(out.previous_state, StateType::Start);
    assert_eq!(out.state, StateType::GbTrack);
    assert_eq!(out.local_wpnts_src, WpntSource::GbTrack);
}

/// Same inputs with the flag off and on. The scripted car always points along the raceline, so this
/// shows what the flag does on aligned input, not on a real heading error.
#[test]
fn measure_flag_on_recorded_scenarios() {
    let (gb, names) = load_gb();
    let (mut ticks, mut state_diff, mut path_diff) = (0usize, 0usize, 0usize);
    for name in &names {
        let sc = load_scenario(name, &gb);
        let (mut off, _) = sc.build();
        let (mut on, _) = sc.build();
        on.params.fix_heading_check = true;
        for tick in &sc.ticks {
            sc.apply(&mut off, tick);
            sc.apply(&mut on, tick);
            let (a, b) = (off.step(tick.now), on.step(tick.now));
            let (Ok(a), Ok(b)) = (a, b) else {
                continue;
            };
            ticks += 1;
            state_diff += usize::from(a.state != b.state);
            path_diff += usize::from(a.local_wpnts != b.local_wpnts);
        }
    }
    println!("{ticks} ticks, flag on vs off: {state_diff} state differences, {path_diff} path differences");
}

/// How often a car driving the raceline counts as misaligned: `closed_loop_golden.json`, the
/// original controller in the original simulator on map f, no obstacles.
#[test]
fn measure_heading_error_on_a_recorded_lap() {
    let (gb, _) = load_gb();
    let path = fixtures_dir().join("../closed_loop_golden.json");
    let doc: serde_json::Value = serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
    let trace = doc["trace"].as_array().unwrap();
    let list = &gb[..gb.len() - 1];
    let mut sm = machine(true, 0.0);
    sm.glb_wpnts_cb(WpntArray {
        stamp: 0.0,
        wpnts: Arc::new(gb.clone()),
    })
    .unwrap();
    // `machine` initialized the cache on no step yet, so this message is the one in use.
    let (mut near_line, mut misaligned, mut worst, mut worst_near) = (0, 0, 0.0f64, 0.0f64);
    for (k, t) in trace.iter().enumerate() {
        let st = t["state"].as_array().unwrap();
        let (x, y, yaw) = (num(&st[0]), num(&st[1]), num(&st[4]));
        let i =
            unicorn_core::math::nearest_point(x, y, list.iter().map(|w| [w.x_m, w.y_m])).unwrap();
        let w = &list[i];
        let d = -(x - w.x_m) * w.psi_rad.sin() + (y - w.y_m) * w.psi_rad.cos();
        sm.odom_cb(&Odom {
            x,
            y,
            yaw,
            ..Odom::default()
        });
        sm.frenet_pose_cb(&Odom {
            x: w.s_m,
            y: d,
            vx: num(&st[3]),
            ..Odom::default()
        });
        let err = unicorn_core::math::wrap_angle(yaw - w.psi_rad)
            .abs()
            .to_degrees();
        worst = worst.max(err);
        let out = sm.step(1.0 + k as f64 * 0.01).unwrap();
        let close = out.debug.as_ref().unwrap().close_to_raceline;
        if d.abs() < 0.05 {
            near_line += 1;
            worst_near = worst_near.max(err);
            misaligned += usize::from(!close);
        }
    }
    println!(
        "{} samples; |d| < 0.05 m on {near_line}; of those the flag calls {misaligned} not close; \
         max heading error {worst:.1} deg overall, {worst_near:.1} deg near the line",
        trace.len()
    );
    assert!(near_line > 0);
}
