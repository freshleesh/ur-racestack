//! The mux decides what reaches the car, so every input combination is replayed against the
//! original `simple_mux_node.py`, from both stacks. Regenerate with `baseline/gen_tools_fixtures.py mux`.

mod common;
use common::*;
use serde_json::Value;
use unicorn_core::msgs::{LaserScan, Odom};
use unicorn_tools::stack_master::simple_mux::*;

const T0: i64 = 1000 * 1_000_000_000;

fn make(c: &Value) -> SimpleMux {
    let flavor = if c["flavor"] == "unicorn" {
        MuxFlavor::Unicorn
    } else {
        MuxFlavor::CreatingAutonomousCar
    };
    SimpleMux::new(
        flavor,
        SimpleMuxParams {
            sim: c["sim"].as_bool().unwrap(),
            use_keyboard: c["use_keyboard"].as_bool().unwrap(),
            use_estop: c["use_estop"].as_bool().unwrap(),
            estop_ttc_threshold: c["ttc"].as_f64().unwrap_or(0.35),
            ..SimpleMuxParams::default()
        },
    )
    .unwrap()
}

fn drive(stamp_ns: i64, speed: f64, steer: f64) -> DriveStamped {
    DriveStamped {
        stamp_ns,
        frame_id: "auto".into(),
        steering_angle: steer,
        steering_angle_velocity: 0.5,
        speed,
        acceleration: 0.3,
        jerk: 0.4,
    }
}

fn joy(m: &mut SimpleMux, src: &str, buttons: &[i32], axes: &[f64], now: i64) {
    let msg = JoyInput { axes, buttons };
    if src == "joy" {
        m.on_joy(msg, now);
    } else {
        m.on_joy_keyboard(msg, now);
    }
}

fn scan(v: &Value) -> Option<LaserScan> {
    if v.is_null() {
        return None;
    }
    Some(LaserScan {
        angle_min: num(&v["angle_min"]),
        angle_increment: num(&v["angle_increment"]),
        ranges: nums(&v["ranges"]),
        ..LaserScan::default()
    })
}

fn odom(v: f64) -> Odom {
    Odom {
        vx: v,
        ..Odom::default()
    }
}

#[track_caller]
fn check(ours: Option<(DriveStamped, MuxSource)>, exp: &Value, ctx: &str) {
    if exp.is_null() {
        assert!(ours.is_none(), "{ctx}: expected no publish, got {ours:?}");
        return;
    }
    let (o, _) = ours.unwrap_or_else(|| panic!("{ctx}: expected a publish"));
    let e = exp.as_array().unwrap();
    assert_eq!(o.stamp_ns, e[0].as_i64().unwrap(), "{ctx}: stamp");
    assert_eq!(o.frame_id, e[1].as_str().unwrap(), "{ctx}: frame");
    for (name, ours, theirs) in [
        ("steer", o.steering_angle, &e[2]),
        ("steer_vel", o.steering_angle_velocity, &e[3]),
        ("speed", o.speed, &e[4]),
        ("accel", o.acceleration, &e[5]),
        ("jerk", o.jerk, &e[6]),
    ] {
        assert!(
            close(ours, num(theirs), 0.0),
            "{ctx}: {name} {ours} vs {theirs}"
        );
    }
}

#[test]
fn every_input_combination_matches_the_original() {
    let f = fixture("mux");
    let outputs = f["outputs"].as_array().unwrap();
    let configs = f["configs"].as_array().unwrap();

    // Table A: buttons, axes, source, command age and clock, without estop inputs.
    let table_a = f["table_a"].as_array().unwrap();
    let mut k = 0;
    for c in configs
        .iter()
        .filter(|c| !c["use_estop"].as_bool().unwrap())
    {
        for j in f["joys"].as_array().unwrap() {
            for age in f["ages"].as_array().unwrap() {
                for adv in f["advances"].as_array().unwrap() {
                    let mut m = make(c);
                    if let Some(a) = age.as_i64() {
                        m.on_drive(drive(T0 - a, 2.5, 0.2));
                    }
                    if !j.is_null() {
                        joy(
                            &mut m,
                            j["src"].as_str().unwrap(),
                            &ints(&j["buttons"]),
                            &nums(&j["axes"]),
                            T0,
                        );
                    }
                    let exp = &outputs[table_a[k].as_u64().unwrap() as usize];
                    check(
                        m.step(T0 + adv.as_i64().unwrap()),
                        exp,
                        &format!("A{k} {c} joy={j} age={age} adv={adv}"),
                    );
                    k += 1;
                }
            }
        }
    }
    assert_eq!(k, table_a.len());

    // Table B: scan and odometry through the estop.
    let table_b = f["table_b"].as_array().unwrap();
    let mut k = 0;
    for c in configs {
        for j in f["b_joys"].as_array().unwrap() {
            for age in f["b_ages"].as_array().unwrap() {
                for adv in f["b_adv"].as_array().unwrap() {
                    for sc in f["scans"].as_array().unwrap() {
                        for ov in f["odoms"].as_array().unwrap() {
                            let mut m = make(c);
                            if let Some(a) = age.as_i64() {
                                m.on_drive(drive(T0 - a, 2.5, 0.2));
                            }
                            if !j.is_null() {
                                joy(
                                    &mut m,
                                    j["src"].as_str().unwrap(),
                                    &ints(&j["buttons"]),
                                    &nums(&j["axes"]),
                                    T0,
                                );
                            }
                            if let Some(s) = scan(sc) {
                                m.on_scan(s);
                            }
                            if !ov.is_null() {
                                m.on_odom(odom(num(ov)));
                            }
                            let exp = &outputs[table_b[k].as_u64().unwrap() as usize];
                            check(
                                m.step(T0 + adv.as_i64().unwrap()),
                                exp,
                                &format!("B{k} {c} joy={j} age={age} scan={sc} odom={ov}"),
                            );
                            k += 1;
                        }
                    }
                }
            }
        }
    }
    assert_eq!(k, table_b.len());
    println!(
        "mux tables: {} + {} combinations",
        table_a.len(),
        table_b.len()
    );
}

#[test]
fn random_event_sequences_match_the_original() {
    let f = fixture("mux");
    let configs = f["configs"].as_array().unwrap();
    let scans = f["scans"].as_array().unwrap();
    let mut ticks = 0;
    for (si, seq) in f["seqs"].as_array().unwrap().iter().enumerate() {
        let c = &configs[seq["config"].as_u64().unwrap() as usize];
        let mut m = make(c);
        let expected = seq["expected"].as_array().unwrap();
        let mut e = 0;
        let mut now = T0;
        for op in seq["ops"].as_array().unwrap() {
            match op[0].as_str().unwrap() {
                "drive" => m.on_drive(drive(op[1].as_i64().unwrap(), num(&op[2]), num(&op[3]))),
                "joy" => joy(
                    &mut m,
                    op[1].as_str().unwrap(),
                    &ints(&op[2]),
                    &nums(&op[3]),
                    now,
                ),
                "ego" => m.on_ego_control(op[1].as_bool().unwrap()),
                "scan" => {
                    if let Some(s) = scan(&scans[op[1].as_u64().unwrap() as usize]) {
                        m.on_scan(s);
                    }
                }
                "odom" => m.on_odom(odom(num(&op[1]))),
                "tick" => {
                    now = op[1].as_i64().unwrap();
                    check(m.step(now), &expected[e], &format!("seq {si} tick {e}"));
                    e += 1;
                    ticks += 1;
                }
                other => panic!("{other}"),
            }
        }
        assert_eq!(e, expected.len());
    }
    println!("mux sequences: {ticks} ticks");
}

#[test]
fn clip_and_limit_match_the_unused_original_helper() {
    let f = fixture("mux");
    let m = SimpleMux::new(MuxFlavor::Unicorn, SimpleMuxParams::default()).unwrap();
    assert_close(
        m.servo_max_abs(),
        num(&f["servo_max_abs"]),
        0.0,
        "servo_max_abs",
    );
    for row in f["clip"].as_array().unwrap() {
        let d = DriveStamped {
            steering_angle: num(&row[0]),
            ..DriveStamped::default()
        };
        assert_close(m.clip(&d).steering_angle, num(&row[1]), 0.0, "clip");
    }
}

/// Plain statements of the behaviour the report warns about, independent of the fixtures.
#[test]
fn documented_safety_behaviour() {
    let p = SimpleMuxParams::default();
    let press_auto = JoyInput {
        axes: &[],
        buttons: &[0, 0, 0, 0, 0, 1],
    };
    let released = JoyInput {
        axes: &[0.0, 1.0, 0.0, 1.0],
        buttons: &[0, 0, 0, 0, 0, 0],
    };
    let human = JoyInput {
        axes: &[0.0, 1.0, 0.0, 1.0],
        buttons: &[0, 0, 0, 0, 1, 1],
    };

    // Autodrive latches and no later input other than the human button leaves it.
    let mut m = SimpleMux::new(MuxFlavor::Unicorn, p.clone()).unwrap();
    m.on_joy(press_auto, 0);
    m.on_joy(released, 1);
    m.on_drive(drive(10, 3.0, 0.1));
    assert_eq!(m.step(20).unwrap().1, MuxSource::Autodrive);
    assert_eq!(m.current_host(), Some(Host::Autodrive));

    // Human beats auto when both are held.
    m.on_joy(human, 30);
    assert_eq!(m.current_host(), Some(Host::Humandrive));
    assert_eq!(m.step(30).unwrap().0.speed, 4.0);

    // Releasing the human button keeps its last command for under a second, then zero.
    m.on_joy(released, 40);
    assert_eq!(m.step(999_999_000).unwrap().1, MuxSource::Humandrive);
    assert_eq!(m.step(1_000_000_030).unwrap().1, MuxSource::Zero);

    // A stale autodrive command becomes a zero command, not silence, and estop only zeroes speed.
    let mut m = SimpleMux::new(
        MuxFlavor::Unicorn,
        SimpleMuxParams {
            use_estop: true,
            ..p
        },
    )
    .unwrap();
    m.on_joy(press_auto, 0);
    m.on_drive(drive(0, 3.0, 0.3));
    assert_eq!(m.step(2_000_000_000).unwrap().1, MuxSource::Zero);
    m.on_odom(odom(2.0));
    m.on_scan(LaserScan {
        angle_min: 0.0,
        angle_increment: 0.0,
        ranges: vec![0.3],
        ..LaserScan::default()
    });
    let (out, src) = m.step(500_000_000).unwrap();
    assert_eq!(
        (out.speed, out.steering_angle, src),
        (0.0, 0.3, MuxSource::Autodrive)
    );
}
