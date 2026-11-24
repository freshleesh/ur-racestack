//! Each `fix_l1_*` flag: the failing input with the flag off, then on. The input is the moment
//! recorded in `docs/reports/unicorn-stack-race.md`, section 7: 7 m/s on the outer lane when the
//! path switches to a recovery spline that bends back to the raceline.

use unicorn_control::l1::{ControlInput, L1Controller, L1Params, LocalWaypoint, State};
use unicorn_core::FrenetConverter;

fn params() -> L1Params {
    let yaml = include_str!("../../../../unicorn-racing-stack/stack_master/config/controller.yaml");
    L1Params::from_ros_yaml(yaml).expect("shipped yaml")
}

fn controller(p: L1Params) -> L1Controller {
    let xs: Vec<f64> = (0..200).map(|i| i as f64 * 0.1).collect();
    let ys = vec![0.0; 200];
    L1Controller::new(p, FrenetConverter::new(&xs, &ys, None).expect("line"))
}

/// A straight along y = `y0`, at `speed`.
fn straight(y0: f64, speed: f64) -> Vec<LocalWaypoint> {
    (0..80)
        .map(|i| LocalWaypoint {
            x: i as f64 * 0.1,
            y: y0,
            speed,
            s: i as f64 * 0.1,
            ..Default::default()
        })
        .collect()
}

/// Bends from the car's lane back towards y = 0, with curvature as a recovery spline has.
fn bend(y0: f64, speed: f64) -> Vec<LocalWaypoint> {
    let (mut x, mut y, mut h) = (0.0, y0, 0.0_f64);
    (0..80)
        .map(|i| {
            let kappa = if i > 3 && i < 25 { -0.7 } else { 0.0 };
            h += kappa * 0.1;
            x += 0.1 * h.cos();
            y += 0.1 * h.sin();
            LocalWaypoint {
                x,
                y,
                speed,
                s: i as f64 * 0.1,
                kappa,
                psi: h,
                d: y,
                ..Default::default()
            }
        })
        .collect()
}

fn step(c: &mut L1Controller, wps: &[LocalWaypoint], speed_now: f64) -> (f64, f64, f64) {
    let out = c
        .step(&ControlInput {
            state: State::Other,
            pose: [0.0, wps[0].y, 0.0],
            waypoints: wps,
            speed_now,
            yaw_rate: 0.0,
            opponent: None,
            frenet: [0.0, wps[0].y, speed_now, 0.0],
            acc_now: [0.0; 10],
            track_length: 19.9,
        })
        .expect("waypoints");
    (out.speed, out.steering_angle, out.l1_distance)
}

#[test]
fn brake_rate_limits_the_fall_of_the_speed_command_only_with_the_flag() {
    let run = |on: bool| {
        let mut p = params();
        p.fix_l1_brake_rate = on;
        let mut c = controller(p);
        step(&mut c, &straight(0.0, 7.0), 7.0);
        step(&mut c, &straight(0.0, 3.0), 7.0).0
    };
    assert!(run(false) < 3.5, "off: the command drops at once");
    let on = run(true);
    assert!((on - (7.0 - 4.0 / 50.0)).abs() < 0.3, "on: {on}");
    assert!(on > 6.5, "on: {on}");
}

#[test]
fn brake_rate_does_not_limit_rising_speed() {
    let mut p = params();
    p.fix_l1_brake_rate = true;
    let mut c = controller(p);
    step(&mut c, &straight(0.0, 3.0), 3.0);
    let (v, _, _) = step(&mut c, &straight(0.0, 7.0), 3.0);
    assert!(v > 6.0, "{v}");
}

#[test]
fn lateral_limit_bounds_steering_at_speed_only_with_the_flag() {
    let ay = |steer: f64, v: f64| v * v * steer.abs().tan() / 0.321;
    let wps = bend(1.2, 3.0);
    let run = |on: bool| {
        let mut p = params();
        p.fix_l1_lateral_limit = on;
        let mut c = controller(p);
        let mut last = 0.0;
        for _ in 0..5 {
            last = step(&mut c, &wps, 7.0).1;
        }
        last
    };
    let off = run(false);
    let on = run(true);
    assert!(ay(off, 7.0) > 10.3, "off asks for {} m/s^2", ay(off, 7.0));
    assert!(
        ay(on, 7.0) <= 10.3 + 1e-9,
        "on asks for {} m/s^2",
        ay(on, 7.0)
    );
}

#[test]
fn min_lookahead_keeps_l1_from_collapsing_only_with_the_flag() {
    let wps = bend(1.2, 3.0);
    let run = |on: bool| {
        let mut p = params();
        p.fix_l1_min_lookahead = on;
        step(&mut controller(p), &wps, 7.0).2
    };
    let (off, on) = (run(false), run(true));
    assert!(
        off < 2.1 - 1e-9,
        "off: the curvature term shortens L1, {off}"
    );
    assert!(on >= 2.1 - 1e-9, "on: {on}");
}

#[test]
fn flags_default_off_and_change_nothing_on_the_shipped_yaml() {
    let p = params();
    assert!(!p.fix_l1_brake_rate && !p.fix_l1_lateral_limit && !p.fix_l1_min_lookahead);
}
