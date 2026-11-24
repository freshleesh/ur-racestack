//! The active calibration, replayed on the virtual clock the generator ran the original under.

mod common;
use common::*;
use serde_json::Value;
use unicorn_tools::pitwall::VecTelemetry;
use unicorn_tools::stack_master::vesc_calibration::*;

fn params(p: &Value) -> VescCalibParams {
    let mut c = VescCalibParams::default();
    if let Some(v) = p.get("cmd_speed") {
        c.cmd_speed = num(v);
    }
    if let Some(v) = p.get("cmd_steer") {
        c.cmd_steer = num(v);
    }
    if let Some(v) = p.get("ramp_time") {
        c.ramp_time = num(v);
    }
    if let Some(v) = p.get("manual_enable") {
        c.manual_enable = v.as_bool().unwrap();
    }
    c
}

fn odom(x: f64, y: f64, yaw: f64, vx: f64, vy: f64, wz: f64) -> CalibOdom {
    CalibOdom {
        stamp_ns: 0,
        x,
        y,
        qz: (yaw / 2.0).sin(),
        qw: (yaw / 2.0).cos(),
        vx,
        vy,
        wz,
        ..CalibOdom::default()
    }
}

fn compare_tele(ours: &[(String, f64, bool)], exp: &[Value], name: &str) -> f64 {
    assert_eq!(ours.len(), exp.len(), "{name}: telemetry count");
    let mut worst = 0.0_f64;
    for (i, (o, e)) in ours.iter().zip(exp).enumerate() {
        if e[0] == "event" {
            assert!(o.2, "{name}[{i}]: expected event {e}");
            assert_eq!(o.0, e[1].as_str().unwrap(), "{name}[{i}]");
        } else {
            assert!(!o.2, "{name}[{i}]: unexpected event {}", o.0);
            assert_eq!(o.0, e[0].as_str().unwrap(), "{name}[{i}]");
            let x = num(&e[1]);
            assert!(close(o.1, x, 1e-7), "{name}[{i}] {}: {} vs {x}", o.0, o.1);
            if !x.is_nan() {
                worst = worst.max((o.1 - x).abs());
            }
        }
    }
    worst
}

/// Telemetry sink that keeps the merged order of logs and events.
#[derive(Default)]
struct Ordered(Vec<(String, f64, bool)>);

impl unicorn_tools::pitwall::Telemetry for Ordered {
    fn log(&mut self, key: &str, value: f64) {
        self.0.push((key.to_string(), value, false));
    }
    fn event(&mut self, name: &str) {
        self.0.push((name.to_string(), 0.0, true));
    }
}

#[test]
fn scenarios_match_the_original() {
    let f = fixture("vesc");
    let mut worst = 0.0_f64;
    for (name, sc) in f["scenarios"].as_object().unwrap() {
        let mut c = VescCalibration::new(params(&sc["params"]));
        let mut tele = Ordered::default();
        let (mut x, mut y, mut yaw) = (0.0_f64, 0.0_f64, 0.0_f64);
        let hold = sc["hold_pose"].as_bool().unwrap();
        let pose_speed = sc["pose_speed"].as_f64();
        let v_list = sc["v"].as_array().unwrap();
        let w_list = sc["w"].as_array().unwrap();
        let w_zero = sc["twist_w_zero"].as_bool().unwrap();
        let no_press = !sc["params"].get("manual_enable").is_none();
        let events = sc["events"].as_array().unwrap();
        let mut trace = Vec::new();
        let mut pressed = no_press;
        let press_t = 1000.05;
        let mut i = 0;
        loop {
            let ev_t = events.get(i).map_or(f64::INFINITY, |e| num(&e[0]));
            let wake = c.next_wake();
            if !pressed && press_t < ev_t && press_t <= wake {
                c.on_joy(&[0, 0, 0, 0, 0, 1], press_t, &mut tele);
                pressed = true;
                continue;
            }
            if ev_t <= wake {
                if ev_t.is_infinite() {
                    break;
                }
                let e = &events[i];
                match e[1].as_str().unwrap() {
                    "odom" => {
                        let k = ((num(&e[2]) - 1000.0) / 0.02).round() as usize;
                        let (v, w) = (num(&v_list[k]), num(&w_list[k]));
                        let dt = 0.02;
                        let sp = pose_speed.unwrap_or(v);
                        if !hold {
                            x += sp * yaw.cos() * dt;
                            y += sp * yaw.sin() * dt;
                        }
                        yaw = ((yaw + w * dt + std::f64::consts::PI)
                            .rem_euclid(std::f64::consts::TAU))
                            - std::f64::consts::PI;
                        c.on_odom(
                            &odom(x, y, yaw, v, 0.05 * v, if w_zero { 0.0 } else { w }),
                            ev_t,
                            &mut tele,
                        );
                        c.on_vesc_odom(&odom(x * 1.1, y, yaw, v, 0.0, 0.0));
                    }
                    "tick" => {
                        let (s, st) = c.cmd_tick(&mut tele);
                        trace.push((ev_t, s, st));
                    }
                    "joy" => c.on_joy(&ints(&e[2]), ev_t, &mut tele),
                    "stop" => c.on_stop(),
                    other => panic!("{other}"),
                }
                i += 1;
            } else {
                c.step(wake, &mut tele);
            }
        }
        let exp_trace = sc["trace"].as_array().unwrap();
        assert_eq!(trace.len(), exp_trace.len(), "{name}: trace");
        for (o, e) in trace.iter().zip(exp_trace) {
            assert_close(o.1, num(&e[1]), 1e-12, &format!("{name} speed at {}", o.0));
            assert_close(o.2, num(&e[2]), 1e-12, &format!("{name} steer at {}", o.0));
        }
        worst = worst.max(compare_tele(&tele.0, sc["tele"].as_array().unwrap(), name));
        let r = c.last_results().unwrap_or_default();
        let opt = |v: &Value| v.as_f64();
        for (label, ours, theirs) in [
            ("speed", r.speed_to_erpm_gain, opt(&sc["result"]["speed"])),
            (
                "offset",
                r.steering_angle_to_servo_offset,
                opt(&sc["result"]["offset"]),
            ),
            (
                "steering",
                r.steering_angle_to_servo_gain,
                opt(&sc["result"]["steering"]),
            ),
        ] {
            match (ours, theirs) {
                (None, None) => {}
                (Some(a), Some(b)) => {
                    assert!(
                        (a - b).abs() <= 1e-6 * b.abs().max(1.0),
                        "{name} {label}: {a} vs {b}"
                    );
                    worst = worst.max((a - b).abs());
                }
                other => panic!("{name} {label}: {other:?}"),
            }
        }
        assert!(!c.running(), "{name} should end idle");
        for (path, exp) in [
            (&c.expected_path, &sc["exp_path"]),
            (&c.estimated_path, &sc["est_path"]),
        ] {
            let e = exp.as_array().unwrap();
            let (poses, len) = e.split_at(e.len() - 1);
            assert_eq!(
                path.poses.len() as u64,
                len[0].as_u64().unwrap(),
                "{name} path len"
            );
            let tail: Vec<_> = path
                .poses
                .iter()
                .skip(path.poses.len().saturating_sub(3))
                .collect();
            for (p, q) in tail.iter().zip(poses) {
                assert_close(p.x, num(&q[0]), 1e-9, "path x");
                assert_close(p.y, num(&q[1]), 1e-9, "path y");
                assert_close(p.qz, num(&q[2]), 1e-9, "path qz");
                assert_close(p.qw, num(&q[3]), 1e-9, "path qw");
            }
        }
    }
    println!("vesc_calibration: worst numeric difference {worst:e}");
}

#[test]
fn apply_fetch_and_yaml_match_the_original() {
    let f = fixture("vesc");
    let mut c = VescCalibration::new(VescCalibParams::default());
    c.set_last_results(Some(CalibResult {
        speed_to_erpm_gain: Some(3200.0),
        steering_angle_to_servo_offset: Some(0.41),
        steering_angle_to_servo_gain: None,
    }));
    let plan = c.apply_plan().unwrap();
    let pushed = f["pushed"].as_object().unwrap();
    assert_eq!(plan.len(), pushed.len());
    for (k, v) in plan {
        assert_eq!(v, num(&pushed[k]), "{k}");
    }
    c.commit_applied();
    let gains = |c: &VescCalibration| {
        let g = c.current_gains();
        vec![
            g.speed_to_erpm_gain,
            g.speed_to_erpm_offset,
            g.steering_angle_to_servo_gain,
            g.steering_angle_to_servo_offset,
        ]
    };
    assert_eq!(gains(&c), nums(&f["after_apply"]));
    c.set_last_results(None);
    assert!(c.apply_plan().is_none());
    assert_eq!(f["apply_msg"], serde_json::json!([true, false]));

    c.apply_fetched_gains(VescGains {
        speed_to_erpm_gain: 0.0,
        speed_to_erpm_offset: 5.0,
        steering_angle_to_servo_gain: 0.0,
        steering_angle_to_servo_offset: 0.0,
    });
    assert_eq!(gains(&c), nums(&f["after_fetch"]));
    c.apply_fetched_gains(VescGains {
        speed_to_erpm_gain: 3000.0,
        speed_to_erpm_offset: 7.5,
        steering_angle_to_servo_gain: -0.9,
        steering_angle_to_servo_offset: 0.55,
    });
    assert_eq!(gains(&c), nums(&f["after_fetch2"]));

    let g = VescGains {
        speed_to_erpm_gain: num(&f["gains"]["speed_to_erpm_gain"]),
        speed_to_erpm_offset: num(&f["gains"]["speed_to_erpm_offset"]),
        steering_angle_to_servo_gain: num(&f["gains"]["steering_angle_to_servo_gain"]),
        steering_angle_to_servo_offset: num(&f["gains"]["steering_angle_to_servo_offset"]),
    };
    for case in f["yaml_cases"].as_array().unwrap() {
        assert_eq!(
            write_yaml_gains(case[0].as_str().unwrap(), &g),
            case[1].as_str().unwrap()
        );
    }
    for row in f["dir"].as_array().unwrap() {
        assert_eq!(
            direction(num(&row[0]), num(&row[1]), num(&row[2])),
            row[3].as_str().unwrap()
        );
    }
    let _ = VecTelemetry::default();
}
