//! Behavioural tests: the safety filter brakes before a wall and leaves safe commands
//! alone; the lattice passes a slow car when there is room, and stops behind a box when
//! there is not; the registry builds both drivers.

use std::f64::consts::PI;
use unicorn_core::msgs::{AckermannCmd, Odom};
use unicorn_core::Wpnt;
use unicorn_next::filter::SafetyFilter;
use unicorn_next::lattice::Lattice;
use unicorn_next::line::build_raceline;
use unicorn_next::predict::Agent;
use unicorn_next::world::World;
use unicorn_next::{Derived, Knobs, Physical};
use unicorn_sim::{GridMap, VehicleParams};

fn oval(a: f64, b: f64, w: f64) -> Vec<Wpnt> {
    // Stadium: two straights of length 2a joined by half circles of radius b.
    let mut pts = Vec::new();
    let n = 400;
    let per = 4.0 * a + 2.0 * PI * b;
    for i in 0..n {
        let s = per * i as f64 / n as f64;
        let (x, y) = if s < 2.0 * a {
            (-a + s, -b)
        } else if s < 2.0 * a + PI * b {
            let t = (s - 2.0 * a) / b - PI / 2.0;
            (a + b * t.cos(), b * t.sin())
        } else if s < 4.0 * a + PI * b {
            (a - (s - 2.0 * a - PI * b), b)
        } else {
            let t = (s - 4.0 * a - PI * b) / b + PI / 2.0;
            (-a + b * t.cos(), b * t.sin())
        };
        pts.push(Wpnt {
            x_m: x,
            y_m: y,
            d_left: w,
            d_right: w,
            ..Default::default()
        });
    }
    let f = pts[0];
    pts.push(f);
    pts
}

fn setup(knobs: Knobs) -> (Physical, Derived) {
    let p = Physical::new(&VehicleParams::default(), 0.02, 0.27);
    (p, Derived::new(&p, &knobs))
}

/// A free square map with a wall row at `x = wall_x`.
fn wall_map(wall_x: f64) -> GridMap {
    let (w, h, res) = (400usize, 200usize, 0.05);
    let mut grey = vec![255u8; w * h];
    for r in 0..h {
        for c in 0..w {
            let x = c as f64 * res;
            if (x - wall_x).abs() < 0.1 || r == 0 || r == h - 1 {
                grey[r * w + c] = 0;
            }
        }
    }
    // Images are stored top row first: y grows upwards from the origin.
    GridMap::from_grey(&grey, w, h, res, 0.0, -5.0, 0.0).expect("valid map")
}

fn odom(x: f64, y: f64, v: f64) -> Odom {
    Odom {
        x,
        y,
        vx: v,
        ..Default::default()
    }
}

#[test]
fn filter_brakes_before_a_wall_and_passes_safe_commands() {
    let (p, dv) = setup(Knobs::default());
    let cmd = AckermannCmd {
        speed: 6.0,
        ..Default::default()
    };
    // Wall 2.5 m ahead at 6 m/s: stopping takes about 1.9 m plus the reaction; unsafe soon.
    let mut f = SafetyFilter::new(p, dv, Some(std::sync::Arc::new(wall_map(4.0))), None);
    let (out, v) = f.filter(&odom(1.2, 0.0, 6.0), 0.0, &World::default(), cmd);
    assert!(v.intervened && out.speed < 6.0, "{v:?} {out:?}");
    // Same speed with the wall 17 m ahead: untouched.
    let mut f = SafetyFilter::new(p, dv, Some(std::sync::Arc::new(wall_map(19.5))), None);
    let (out, v) = f.filter(&odom(1.2, 0.0, 6.0), 0.0, &World::default(), cmd);
    assert!(!v.intervened && (out.speed - 6.0).abs() < 1e-12, "{v:?}");
}

#[test]
fn lattice_passes_a_slow_car_on_a_wide_straight() {
    let (p, dv) = setup(Knobs::default());
    let line = build_raceline(&oval(15.0, 6.0, 1.5), None, &p, &dv, false).unwrap();
    let dv = dv.with_top_speed(&p, line.v_top());
    let mut lat = Lattice::default();
    // Ego on the first straight at 5 m/s, a car 3 m ahead in lane at 2 m/s.
    let s0 = 2.0;
    let world = World {
        agents: vec![Agent {
            s: s0 + 3.0,
            d: 0.0,
            vs: 2.0,
            vs_low: 2.0,
            half_l: dv.half_l,
            half_w: dv.half_w,
            is_static: false,
            x: 0.0,
            y: 0.0,
            path: Vec::new(),
            times: Vec::new(),
            sd_vd: 0.0,
        }],
        ..Default::default()
    };
    let plan = lat.plan(&line, &p, &dv, 0.15, s0, 0.0, 0.0, 5.0, 0.0, &world);
    assert!(plan.feasible, "{}", plan.label);
    assert!(
        plan.d_target.abs() > 0.3,
        "expected a pass, got {} {}",
        plan.label,
        plan.d_target
    );
}

#[test]
fn lattice_stops_when_the_corridor_is_blocked() {
    let (p, dv) = setup(Knobs::default());
    let line = build_raceline(&oval(15.0, 6.0, 0.45), None, &p, &dv, false).unwrap();
    let dv = dv.with_top_speed(&p, line.v_top());
    let mut lat = Lattice::default();
    let s0 = 2.0;
    let world = World {
        agents: vec![Agent {
            s: s0 + 6.0,
            d: 0.0,
            vs: 0.0,
            vs_low: 0.0,
            half_l: 0.25,
            half_w: 0.3,
            is_static: true,
            x: 0.0,
            y: 0.0,
            path: Vec::new(),
            times: Vec::new(),
            sd_vd: 0.0,
        }],
        ..Default::default()
    };
    let plan = lat.plan(&line, &p, &dv, 0.15, s0, 0.0, 0.0, 3.0, 0.0, &world);
    let last = plan.roll.last().unwrap();
    assert!(
        last.v < 0.05,
        "should stop, ends at {} m/s ({})",
        last.v,
        plan.label
    );
    assert!(
        line.ds_between(s0, last.s) < 6.0 - 0.25 - dv.front,
        "stopped too late at {}",
        last.s
    );
}

#[test]
fn registry_builds_next_and_safe() {
    use unicorn_zoo::{build_driver, DriverSpec};
    let (d, echo) = unicorn_next::build(
        &DriverSpec::parse(r#"next:{"aggressiveness":0.6}"#).unwrap(),
        build_driver,
    )
    .unwrap()
    .unwrap();
    assert_eq!(echo["aggressiveness"], 0.6);
    assert_eq!(d.name(), "next");
    let (d, _) = unicorn_next::build(
        &DriverSpec::parse(r#"safe:{"inner":"pp"}"#).unwrap(),
        build_driver,
    )
    .unwrap()
    .unwrap();
    assert!(d.name().starts_with("safe("));
    assert!(unicorn_next::build(
        &DriverSpec::parse(r#"next:{"bogus":1}"#).unwrap(),
        build_driver
    )
    .unwrap()
    .is_err());
    assert!(unicorn_next::build(&DriverSpec::parse("pp").unwrap(), build_driver).is_none());
}

#[test]
fn filter_brakes_for_scan_points_not_in_the_map() {
    let (p, dv) = setup(Knobs::default());
    let cmd = AckermannCmd {
        speed: 6.0,
        ..Default::default()
    };
    // Free map (wall far away), and a "box" of scan points 2.5 m ahead.
    let mut f = SafetyFilter::new(p, dv, Some(std::sync::Arc::new(wall_map(19.5))), None);
    let world = World {
        pts: (0..12).map(|k| [4.0, -0.3 + 0.05 * k as f64]).collect(),
        ..Default::default()
    };
    let (_, v) = f.filter(&odom(1.2, 0.0, 6.0), 0.0, &world, cmd);
    assert!(v.intervened, "{v:?}");
}

#[test]
fn filter_identifies_a_longer_actuation_delay() {
    use unicorn_sim::dynamics::{integrate, pid};
    use unicorn_sim::Integrator;
    let (p, dv) = setup(Knobs::default());
    let veh = VehicleParams::default();
    let mut f = SafetyFilter::new(p, dv, None, None);
    // True delay: 3 control periods of steering (speed 2), weaving at 4 m/s.
    let true_d = 3usize;
    let mut st = [0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0];
    let mut q: Vec<[f64; 2]> = vec![[0.0, 4.0]; true_d];
    for k in 0..250 {
        let t = k as f64 * p.dt;
        let o = Odom {
            x: st[0],
            y: st[1],
            yaw: st[4],
            vx: st[3] * st[6].cos(),
            vy: st[3] * st[6].sin(),
            yaw_rate: st[5],
            ..Default::default()
        };
        let cmd = AckermannCmd {
            steering_angle: 0.15 * (2.0 * t).sin(),
            speed: 4.0,
            ..Default::default()
        };
        let (out, _) = f.filter(&o, st[2], &World::default(), cmd);
        q.push([out.steering_angle, out.speed]);
        let steer = q[q.len() - 1 - true_d][0];
        let speed = q[q.len() - true_d][1];
        for _ in 0..2 {
            let (acc, sv) = pid(speed, steer, st[3], st[2], &veh);
            st = integrate(&st, [sv, acc], 0.01, &veh, Integrator::Rk4);
        }
    }
    assert!(
        (f.delay() - true_d as f64 * p.dt).abs() < 1e-9,
        "identified {}",
        f.delay()
    );
}

#[test]
fn lattice_crawls_past_a_box_that_blocks_the_full_margin() {
    let (p, dv) = setup(Knobs::default());
    // Corridor ±0.45 m for the reference point; a 0.3 m wide box on the line leaves room
    // only with less than the 0.2 m margin.
    let line = build_raceline(&oval(15.0, 6.0, 0.8), None, &p, &dv, false).unwrap();
    let dv = dv.with_top_speed(&p, line.v_top());
    let mut lat = Lattice::default();
    let s0 = 2.0;
    let mut world = World {
        bin_ds: line.ds,
        ..Default::default()
    };
    for k in 0..7 {
        for j in 0..7 {
            let (s, d) = (s0 + 6.0 + 0.08 * k as f64, -0.15 + 0.05 * j as f64);
            world
                .bins
                .entry((s / line.ds).floor() as i64)
                .or_default()
                .push((s, d));
        }
    }
    let plan = lat.plan(&line, &p, &dv, 0.2, s0, 0.0, 0.0, 3.0, 0.0, &world);
    assert!(
        plan.crawl && !plan.blocked && plan.feasible,
        "crawl {} blocked {} {}",
        plan.crawl,
        plan.blocked,
        plan.label
    );
    let v_crawl = (2.0 * dv.a_brake * (0.2 - lat.tol)).sqrt();
    assert!(plan.path.iter().all(|q| q.v <= v_crawl + 1e-6));
}

#[test]
fn static_points_need_persistence_and_override_a_moving_label() {
    use unicorn_core::msgs::{LaserScan, Obstacle};
    use unicorn_next::world::{Persist, PERSIST_SCANS};
    let map = wall_map(18.0);
    let scan = |stamp: f64, hit: Option<(usize, f64)>| {
        let mut ranges = vec![30.0; 181];
        if let Some((i, r)) = hit {
            for x in &mut ranges[i.saturating_sub(2)..=(i + 2).min(180)] {
                *x = r;
            }
        }
        LaserScan {
            stamp,
            angle_min: -PI / 2.0,
            angle_increment: PI / 180.0,
            range_min: 0.05,
            range_max: 30.0,
            ranges,
        }
    };
    let o = Odom {
        stamp: 0.0,
        ..odom(1.0, 0.0, 0.0)
    };
    let build = |sc: &LaserScan, dets: &[Obstacle], ps: &mut Persist| {
        let o = Odom {
            stamp: sc.stamp,
            ..o
        };
        World::build(
            None,
            Some(&map),
            &o,
            sc,
            0.27,
            dets,
            0.29,
            0.1,
            20.0,
            None,
            0.05,
            Some(ps),
        )
    };
    // A one-scan false return never becomes a static point; a box does after 3 scans.
    let mut ps = Persist::default();
    assert!(build(&scan(0.00, Some((60, 2.0))), &[], &mut ps)
        .pts
        .is_empty());
    for k in 1..=PERSIST_SCANS {
        let w = build(&scan(0.02 * k as f64, Some((90, 3.0))), &[], &mut ps);
        assert_eq!(w.pts.is_empty(), k < PERSIST_SCANS, "scan {k}");
    }
    // The same box labelled "moving" by the tracker: hidden at first, static once it has
    // stayed put for STATIC_SPAN.
    let det = Obstacle {
        x_m: 1.27 + 3.0,
        y_m: 0.0,
        is_static: false,
        vs: 5.0,
        ..Default::default()
    };
    let mut ps = Persist::default();
    let mut first_static = None;
    for k in 0..20 {
        let t = 0.02 * k as f64;
        let w = build(
            &scan(t, Some((90, 3.0))),
            std::slice::from_ref(&det),
            &mut ps,
        );
        if !w.pts.is_empty() && first_static.is_none() {
            first_static = Some(t);
        }
    }
    let t = first_static.expect("static after the span");
    assert!((0.19..0.25).contains(&t), "static at {t}");
}
