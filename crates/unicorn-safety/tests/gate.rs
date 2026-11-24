use unicorn_safety::compare::{run_gate, run_original, Outcome, SCENARIOS};
use unicorn_safety::{
    AutoEngage, DriveGate, GateConfigError, GateParams, JoySource, Mode, StopReason,
};

fn outcome(name: &str) -> (Outcome, Outcome) {
    let s = SCENARIOS
        .iter()
        .find(|s| s.name == name)
        .expect("known scenario");
    (run_original(s), run_gate(s))
}

#[test]
fn every_scenario_was_driving_before_the_hazard() {
    for s in SCENARIOS {
        let (a, b) = (run_original(s), run_gate(s));
        assert!(
            a.before_hazard.speed > 0.0,
            "{}: original was not moving",
            s.name
        );
        assert!(
            b.before_hazard.speed > 0.0,
            "{}: gate was not moving",
            s.name
        );
    }
}

#[test]
fn normal_driving_is_unchanged() {
    let (a, b) = outcome("control_auto_held");
    assert_eq!(a.time_to_stop, None);
    assert_eq!(b.time_to_stop, None);
    assert_eq!(a.before_hazard, b.before_hazard);
    assert_eq!(a.max_speed, b.max_speed);
    assert_eq!(a.max_steering, b.max_steering);
}

/// These pin the original's hazards too: if a port change removed one, the before/after table
/// would silently stop being meaningful.
#[test]
fn releasing_the_button_stops_only_with_the_gate() {
    let (a, b) = outcome("auto_button_released");
    assert_eq!(a.time_to_stop, None);
    assert_eq!(b.time_to_stop, Some(0.0));
}

#[test]
fn radio_loss_stops_only_with_the_gate() {
    let (a, b) = outcome("radio_lost");
    assert_eq!(a.time_to_stop, None);
    let t = b.time_to_stop.expect("gate must stop");
    assert!(t <= 0.5, "{t}");
}

#[test]
fn frozen_controller_stops_sooner() {
    let (a, b) = outcome("controller_frozen");
    assert!(a.time_to_stop.unwrap() > 0.9);
    assert!(b.time_to_stop.unwrap() <= 0.2);
}

#[test]
fn future_stamp_does_not_extend_the_timeout() {
    let (a, b) = outcome("stale_stamp_ahead");
    assert!(
        a.time_to_stop.unwrap() > 1.4,
        "original: {:?}",
        a.time_to_stop
    );
    assert!(b.time_to_stop.unwrap() <= 0.2);
}

#[test]
fn nan_never_reaches_the_output() {
    for name in ["auto_nan", "joy_axis_nan"] {
        let (a, b) = outcome(name);
        assert!(
            a.non_finite_outputs > 0,
            "{name}: original should forward NaN"
        );
        assert_eq!(b.non_finite_outputs, 0, "{name}");
        assert_eq!(b.time_to_stop, Some(0.0), "{name}");
    }
}

#[test]
fn out_of_range_commands_are_limited() {
    let p = GateParams::real_car();
    let (a, b) = outcome("auto_out_of_range");
    assert_eq!((a.max_speed, a.max_steering), (50.0, 2.0));
    assert_eq!(
        (b.max_speed, b.max_steering),
        (p.max_auto_speed, p.max_steering)
    );
    let (a, b) = outcome("joy_axis_out_of_range");
    assert_eq!(a.max_speed, 8.0);
    assert!((a.max_steering - 1.2).abs() < 1e-12);
    assert_eq!(
        (b.max_speed, b.max_steering),
        (p.joy_max_speed, p.joy_max_steer)
    );
}

#[test]
fn releasing_manual_stops_immediately() {
    let (a, b) = outcome("manual_button_released");
    assert!(a.time_to_stop.unwrap() > 0.9);
    assert_eq!(b.time_to_stop, Some(0.0));
}

#[test]
fn estop_fails_closed_on_lost_sensors_and_still_fires() {
    let (a, b) = outcome("estop_scan_lost");
    assert_eq!(a.time_to_stop, None);
    assert!(b.time_to_stop.unwrap() <= 0.2);
    let (a, b) = outcome("estop_wall_ahead");
    assert_eq!(a.time_to_stop, Some(0.0));
    assert_eq!(b.time_to_stop, Some(0.0));
}

fn gate() -> DriveGate {
    DriveGate::new(GateParams::real_car()).unwrap()
}

const HOLD: [i32; 6] = [0, 0, 0, 0, 0, 1];
const AXES: [f64; 4] = [0.0; 4];

#[test]
fn starts_stopped_with_no_input() {
    let out = gate().step(0.0);
    assert_eq!(out.mode, Mode::Stopped);
    assert_eq!(out.reason, Some(StopReason::NotEngaged));
}

#[test]
fn commands_without_a_button_do_nothing() {
    let mut g = gate();
    g.on_auto_cmd(0.0, 3.0, 0.0);
    assert_eq!(g.step(0.0).speed, 0.0);
}

#[test]
fn clock_going_backwards_stops() {
    let mut g = gate();
    g.on_joy(5.0, JoySource::Pad, &AXES, &HOLD);
    g.on_auto_cmd(5.0, 3.0, 0.0);
    assert_eq!(g.step(5.0).mode, Mode::Autonomous);
    assert_eq!(g.step(4.0).mode, Mode::Stopped);
}

#[test]
fn inactive_source_is_ignored_and_switching_disengages() {
    let mut g = gate();
    g.on_joy(0.0, JoySource::Keyboard, &AXES, &HOLD);
    g.on_auto_cmd(0.0, 3.0, 0.0);
    assert_eq!(g.step(0.0).mode, Mode::Stopped);
    g.on_joy(0.0, JoySource::Pad, &AXES, &HOLD);
    assert_eq!(g.step(0.0).mode, Mode::Autonomous);
    g.set_use_keyboard(true);
    assert_eq!(g.step(0.0).mode, Mode::Stopped);
}

#[test]
fn missing_axes_and_buttons_do_not_panic_and_stop() {
    let mut g = gate();
    g.on_joy(0.0, JoySource::Pad, &[], &[0, 0, 0, 0, 1]);
    let out = g.step(0.0);
    assert_eq!(out.reason, Some(StopReason::BadJoystick));
    g.on_joy(0.0, JoySource::Pad, &[], &[]);
    assert_eq!(g.step(0.0).reason, Some(StopReason::NotEngaged));
}

#[test]
fn latch_mode_keeps_simulator_workflow() {
    let mut p = GateParams::simulation();
    assert_eq!(p.engage, AutoEngage::Latch);
    p.ttc_threshold = None;
    let mut g = DriveGate::new(p).unwrap();
    g.on_joy(0.0, JoySource::Pad, &AXES, &HOLD);
    g.on_joy(0.1, JoySource::Pad, &AXES, &[0; 6]);
    g.on_auto_cmd(9.9, 3.0, 0.0);
    // Latched with a silent joystick, as in simulation; commands must still be fresh.
    assert_eq!(g.step(10.0).mode, Mode::Autonomous);
    assert_eq!(g.step(11.0).reason, Some(StopReason::AutoCommandStale));
    // A human press replaces the latch.
    g.on_joy(11.0, JoySource::Pad, &AXES, &[0, 0, 0, 0, 1, 0]);
    g.on_auto_cmd(11.0, 3.0, 0.0);
    g.on_joy(11.0, JoySource::Pad, &AXES, &[0; 6]);
    assert_eq!(g.step(11.0).reason, Some(StopReason::NotEngaged));
}

#[test]
fn bad_limits_are_rejected() {
    for (field, v) in [
        ("max_auto_speed", f64::NAN),
        ("max_auto_speed", -1.0),
        ("joy_timeout", 0.0),
    ] {
        let mut p = GateParams::real_car();
        match field {
            "max_auto_speed" => p.max_auto_speed = v,
            _ => p.joy_timeout = v,
        }
        assert_eq!(
            DriveGate::new(p).unwrap_err(),
            GateConfigError::BadLimit(field)
        );
    }
}
