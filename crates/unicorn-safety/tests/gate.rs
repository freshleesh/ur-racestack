use unicorn_core::msgs::LaserScan;
use unicorn_safety::compare::{run_gate, run_original, Outcome, SCENARIOS};
use unicorn_safety::{
    AutoEngage, DriveGate, GateConfigError, GateParams, JoySource, Mode, SensorCheck, StopReason,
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

/// Localization and scan arriving now, as the real car's default check needs for autodrive.
fn sensors(g: &mut DriveGate, t: f64) {
    g.on_odom(t, 3.0);
    g.on_scan(t, LaserScan::default());
}

const HOLD: [i32; 6] = [0, 0, 0, 0, 0, 1];
const HUMAN: [i32; 6] = [0, 0, 0, 0, 1, 0];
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
    sensors(&mut g, 5.0);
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
    sensors(&mut g, 0.0);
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

/// Runs autodrive at 50 Hz with every input live until `cut`, then stops feeding what `lose`
/// drops. Returns the first time after `cut` the gate stopped, and why.
fn time_to_stop_after_loss(
    p: GateParams,
    lose_odom: bool,
    lose_scan: bool,
) -> Option<(f64, StopReason)> {
    let cut = 1.0;
    let mut g = DriveGate::new(p).unwrap();
    for k in 0..150 {
        let t = k as f64 * 0.02;
        g.on_joy(t, JoySource::Pad, &AXES, &HOLD);
        g.on_auto_cmd(t, 3.0, 0.0);
        if t < cut || !lose_odom {
            g.on_odom(t, 3.0);
        }
        if t < cut || !lose_scan {
            g.on_scan(t, LaserScan::default());
        }
        let out = g.step(t);
        if t < cut {
            assert_eq!(out.mode, Mode::Autonomous, "t={t}");
        } else if out.mode == Mode::Stopped {
            assert_eq!(out.speed, 0.0);
            return Some((t - cut, out.reason.unwrap()));
        }
    }
    None
}

#[test]
fn localization_lost_stops_autodrive_within_the_timeout() {
    let p = GateParams::real_car();
    assert_eq!(
        p.ttc_threshold, None,
        "the check must not depend on the TTC stop"
    );
    let (t, reason) = time_to_stop_after_loss(p, true, false).expect("must stop");
    assert_eq!(reason, StopReason::SensorsStale);
    assert!(t <= 0.2, "{t}");
}

#[test]
fn scan_lost_stops_autodrive_unless_only_odometry_is_checked() {
    let (t, reason) =
        time_to_stop_after_loss(GateParams::real_car(), false, true).expect("must stop");
    assert_eq!(reason, StopReason::SensorsStale);
    assert!(t <= 0.2, "{t}");
    let mut p = GateParams::real_car();
    p.auto_sensors = SensorCheck::Odom;
    assert_eq!(time_to_stop_after_loss(p.clone(), false, true), None);
    p.auto_sensors = SensorCheck::Off;
    assert_eq!(time_to_stop_after_loss(p, true, true), None);
}

#[test]
fn autodrive_never_starts_without_localization() {
    let mut g = gate();
    g.on_joy(0.0, JoySource::Pad, &AXES, &HOLD);
    g.on_auto_cmd(0.0, 3.0, 0.0);
    assert_eq!(g.step(0.0).reason, Some(StopReason::SensorsStale));
    g.on_scan(0.0, LaserScan::default());
    assert_eq!(g.step(0.0).reason, Some(StopReason::SensorsStale));
    g.on_odom(0.0, 0.0);
    assert_eq!(g.step(0.0).mode, Mode::Autonomous);
    // An odometry time ahead of the clock is not trusted.
    g.on_joy(0.5, JoySource::Pad, &AXES, &HOLD);
    g.on_auto_cmd(0.5, 3.0, 0.0);
    g.on_scan(0.5, LaserScan::default());
    g.on_odom(1.0, 0.0);
    assert_eq!(g.step(0.5).reason, Some(StopReason::SensorsStale));
}

#[test]
fn manual_driving_does_not_need_localization() {
    let mut g = gate();
    let axes = [0.0, 0.5, 0.0, 0.0];
    g.on_joy(0.0, JoySource::Pad, &axes, &HUMAN);
    let out = g.step(0.0);
    assert_eq!(out.mode, Mode::Manual);
    assert!(out.speed > 0.0);
    // Sensors that were live and then went stale change nothing either.
    sensors(&mut g, 0.0);
    g.on_joy(5.0, JoySource::Pad, &axes, &HUMAN);
    assert_eq!(g.step(5.0).mode, Mode::Manual);
}

#[test]
fn sensor_timeout_is_checked_when_autodrive_needs_sensors() {
    let mut p = GateParams::real_car();
    p.sensor_timeout = 0.0;
    assert_eq!(
        DriveGate::new(p.clone()).unwrap_err(),
        GateConfigError::BadLimit("sensor_timeout")
    );
    p.auto_sensors = SensorCheck::Off;
    assert!(DriveGate::new(p).is_ok());
}

fn arbiter_gate() -> DriveGate {
    DriveGate::new(GateParams {
        engage: AutoEngage::Arbiter,
        ..GateParams::real_car()
    })
    .unwrap()
}

#[test]
fn arbiter_auto_passes_autodrive_without_a_joystick() {
    let mut g = arbiter_gate();
    sensors(&mut g, 0.0);
    g.on_auto_cmd(0.0, 2.0, 0.1);
    g.on_arbiter(0.0, 2);
    let out = g.step(0.05);
    assert_eq!(out.mode, Mode::Autonomous);
    assert_eq!((out.speed, out.steering), (2.0, 0.1));
}

#[test]
fn arbiter_ignores_the_joystick() {
    let mut g = arbiter_gate();
    sensors(&mut g, 0.0);
    g.on_auto_cmd(0.0, 2.0, 0.0);
    // RB held and LB (manual) held: neither engages anything while the arbiter decides
    g.on_joy(0.0, JoySource::Pad, &[0.0, 1.0, 0.0, 0.0], &[0, 0, 0, 0, 1, 1]);
    g.on_arbiter(0.0, 1);
    let out = g.step(0.05);
    assert_eq!(out.mode, Mode::Stopped);
    assert_eq!(out.reason, Some(StopReason::ArbiterNotAuto));
    assert_eq!((out.speed, out.steering), (0.0, 0.0));
}

#[test]
fn arbiter_stop_manual_or_silence_stops() {
    for mode in [0, 1, 7] {
        let mut g = arbiter_gate();
        sensors(&mut g, 0.0);
        g.on_auto_cmd(0.0, 2.0, 0.0);
        g.on_arbiter(0.0, mode);
        assert_eq!(g.step(0.05).reason, Some(StopReason::ArbiterNotAuto), "mode {mode}");
    }
    let mut g = arbiter_gate();
    sensors(&mut g, 0.0);
    g.on_auto_cmd(0.0, 2.0, 0.0);
    assert_eq!(g.step(0.05).reason, Some(StopReason::ArbiterLost), "no arbiter state yet");
    g.on_arbiter(0.0, 2);
    sensors(&mut g, 0.55);
    g.on_auto_cmd(0.55, 2.0, 0.0);
    assert_eq!(g.step(0.6).reason, Some(StopReason::ArbiterLost), "arbiter state older than joy_timeout");
}

#[test]
fn arbiter_auto_still_needs_a_fresh_command_and_sensors() {
    let mut g = arbiter_gate();
    g.on_arbiter(1.0, 2);
    g.on_auto_cmd(0.0, 2.0, 0.0);
    sensors(&mut g, 1.0);
    assert_eq!(g.step(1.0).reason, Some(StopReason::AutoCommandStale));
    g.on_auto_cmd(1.0, 2.0, 0.0);
    g.on_arbiter(2.0, 2);
    assert_eq!(g.step(2.0).reason, Some(StopReason::AutoCommandStale));
    let mut g = arbiter_gate();
    g.on_arbiter(0.0, 2);
    g.on_auto_cmd(0.0, 2.0, 0.0);
    assert_eq!(g.step(0.05).reason, Some(StopReason::SensorsStale), "no localization / scan");
}

fn toggle_gate() -> DriveGate {
    DriveGate::new(GateParams {
        engage: AutoEngage::Toggle,
        ..GateParams::real_car()
    })
    .unwrap()
}

const NONE: [i32; 6] = [0; 6];

/// Pad messages at 50 Hz with fresh command and sensors, from `t0` for `secs`.
fn feed(g: &mut DriveGate, t0: f64, secs: f64, buttons: &[i32]) -> Mode {
    let mut t = t0;
    let mut mode = Mode::Stopped;
    while t < t0 + secs {
        g.on_joy(t, JoySource::Pad, &AXES, buttons);
        g.on_auto_cmd(t, 3.0, 0.0);
        sensors(g, t);
        mode = g.step(t).mode;
        t += 0.02;
    }
    mode
}

#[test]
fn toggle_press_on_release_stays_press_off() {
    let mut g = toggle_gate();
    assert_eq!(feed(&mut g, 0.0, 0.2, &NONE), Mode::Stopped);
    assert_eq!(feed(&mut g, 0.2, 0.1, &HOLD), Mode::Autonomous);
    assert_eq!(feed(&mut g, 0.3, 1.0, &NONE), Mode::Autonomous, "released: still on");
    assert_eq!(feed(&mut g, 1.3, 0.5, &HOLD), Mode::Stopped, "second press: off (held, no re-toggle)");
    assert_eq!(feed(&mut g, 1.8, 0.5, &NONE), Mode::Stopped);
}

#[test]
fn toggle_cancelled_by_human_and_by_any_stop() {
    let mut g = toggle_gate();
    feed(&mut g, 0.0, 0.1, &HOLD);
    assert_eq!(feed(&mut g, 0.1, 0.2, &NONE), Mode::Autonomous);
    assert_eq!(feed(&mut g, 0.3, 0.1, &HUMAN), Mode::Manual);
    assert_eq!(feed(&mut g, 0.4, 0.2, &NONE), Mode::Stopped, "human cancels the toggle");
    // on again, then the pad goes silent: stop, and it stays off when the pad comes back
    feed(&mut g, 0.6, 0.1, &HOLD);
    assert_eq!(feed(&mut g, 0.7, 0.1, &NONE), Mode::Autonomous);
    g.on_auto_cmd(1.5, 3.0, 0.0);
    sensors(&mut g, 1.5);
    assert_eq!(g.step(1.5).reason, Some(StopReason::JoystickLost));
    assert_eq!(feed(&mut g, 1.6, 0.2, &NONE), Mode::Stopped, "a stop clears the toggle");
    // on again, then the command goes stale: stop, stays off
    feed(&mut g, 2.0, 0.1, &HOLD);
    assert_eq!(feed(&mut g, 2.1, 0.1, &NONE), Mode::Autonomous);
    g.on_joy(2.6, JoySource::Pad, &AXES, &NONE);
    sensors(&mut g, 2.6);
    assert_eq!(g.step(2.6).reason, Some(StopReason::AutoCommandStale));
    assert_eq!(feed(&mut g, 2.7, 0.2, &NONE), Mode::Stopped);
}
