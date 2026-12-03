//! Per-call planning cost on the same inputs as `gen_planner_fixtures.py --timing`.
//!
//!     taskset -c 3 target/unicorn-planner/release/examples/planner_timing --repeat 5

use std::time::Instant;
use unicorn_core::msgs::{BehaviorStrategy, LaserScan, Obstacle, OtWpntArray};
use unicorn_core::{FrenetConverter, GlobalWaypoints, Wpnt};
use unicorn_planner::dynamic_avoidance::DynamicParams;
use unicorn_planner::local_planning::{LocalPlanningParams, Track};
use unicorn_planner::recovery::RecoveryParams;
use unicorn_planner::spliner::SplinerParams;
use unicorn_planner::static_avoidance::StaticParams;
use unicorn_planner::{
    DynamicAvoidance, LocalPlanning, ObstacleSpliner, OccupancyGrid, RecoverySpliner,
    StartSplineV2, StaticAvoidance,
};

const ROOT: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../../");

fn occupancy() -> OccupancyGrid {
    let img = image::open(format!(
        "{ROOT}unicorn-rs/stack/stack_master/maps/f/f.png"
    ))
    .unwrap()
    .into_luma8();
    let (w, h) = (img.width() as usize, img.height() as usize);
    let mut data = vec![0i8; w * h];
    for y in 0..h {
        for x in 0..w {
            let occ = (255.0 - f64::from(img.get_pixel(x as u32, (h - 1 - y) as u32).0[0])) / 255.0;
            data[y * w + x] = if occ > 0.65 {
                100
            } else if occ < 0.196 {
                0
            } else {
                -1
            };
        }
    }
    OccupancyGrid {
        width: w,
        height: h,
        resolution: 0.05,
        origin_x: -5.0,
        origin_y: -8.35,
        data,
    }
}

struct Env {
    gb: Vec<Wpnt>,
    sc: Vec<Wpnt>,
    map: OccupancyGrid,
    conv: FrenetConverter,
    max_s: f64,
}

/// `ego()` in the generator: `(s, d, vs, x, y, yaw)`.
fn ego(env: &Env, s: f64, d: f64, yaw_err: f64) -> (f64, f64, f64, f64, f64, f64) {
    let (x, y) = env.conv.get_cartesian(s, d);
    let (dx, dy) = env.conv.derivative(s);
    (s, d, 3.0, x, y, dy.atan2(dx) + yaw_err)
}

fn obstacle(env: &Env, s: f64, d: f64, moving: bool) -> Obstacle {
    let m = |v: f64| unicorn_core::math::py_mod(v, env.max_s);
    Obstacle {
        id: 1,
        s_start: m(s - 0.2),
        s_end: m(s + 0.2),
        s_center: m(s),
        d_center: d,
        d_left: d + 0.2,
        d_right: d - 0.2,
        size: 0.4,
        vs: if moving { 2.0 } else { 0.0 },
        is_static: !moving,
        is_visible: true,
        ..Obstacle::default()
    }
}

fn ot_points_along(env: &Env, s: f64, d: f64) -> Vec<Wpnt> {
    (0..60)
        .map(|i| {
            let si = unicorn_core::math::py_mod(s + f64::from(i) * 0.1, env.max_s);
            let (x, y) = env.conv.get_cartesian(si, d);
            Wpnt {
                x_m: x,
                y_m: y,
                s_m: si,
                d_m: d,
                ..Wpnt::default()
            }
        })
        .collect()
}

fn measure(name: &str, repeat: usize, mut call: impl FnMut() -> usize, out: &mut Vec<String>) {
    let len = call();
    let mut reps = Vec::new();
    for _ in 0..repeat {
        let mut samples: Vec<f64> = (0..100)
            .map(|_| {
                let t0 = Instant::now();
                std::hint::black_box(call());
                t0.elapsed().as_secs_f64() * 1e6
            })
            .collect();
        samples.sort_by(f64::total_cmp);
        let mean = samples.iter().sum::<f64>() / samples.len() as f64;
        reps.push(format!(
            "{{\"median_us\":{:.3},\"p99_us\":{:.3},\"mean_us\":{:.3}}}",
            samples[50], samples[98], mean
        ));
        print!("{:.1} ", samples[50]);
    }
    println!(" <- {name} median us per call ({len} waypoints)");
    out.push(format!("\"{name}\":[{}]", reps.join(",")));
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let repeat = args
        .iter()
        .position(|a| a == "--repeat")
        .and_then(|i| args.get(i + 1))
        .and_then(|v| v.parse().ok())
        .unwrap_or(5);
    let out_path = args
        .iter()
        .position(|a| a == "--out")
        .and_then(|i| args.get(i + 1))
        .cloned();

    let gb = GlobalWaypoints::load(format!(
        "{ROOT}unicorn-rs/stack/stack_master/maps/f/global_waypoints.json"
    ))
    .unwrap()
    .iqp;
    let sc: Vec<Wpnt> = gb
        .iter()
        .map(|w| Wpnt {
            vx_mps: w.vx_mps * 0.8,
            ..*w
        })
        .collect();
    let x: Vec<f64> = gb.iter().map(|w| w.x_m).collect();
    let y: Vec<f64> = gb.iter().map(|w| w.y_m).collect();
    let conv = FrenetConverter::new(&x, &y, None).unwrap();
    let max_s = gb[gb.len() - 1].s_m;
    let env = Env {
        sc,
        map: occupancy(),
        conv,
        max_s,
        gb,
    };
    let mut out = Vec::new();
    let st = ego(&env, 20.0, 0.0, 0.0);

    {
        let mut n = ObstacleSpliner::new(&SplinerParams::default(), 0.0);
        n.on_global_waypoints(&env.gb).unwrap();
        n.on_global_waypoints_scaled(env.sc.clone());
        n.on_odom_frenet(st.0, st.1, st.2);
        let o = obstacle(&env, 26.0, 0.25, false);
        measure(
            "spliner",
            repeat,
            || {
                n.on_obstacles(vec![o.clone()]);
                n.step(0.1).unwrap().wpnts.len()
            },
            &mut out,
        );
    }
    {
        let e = ego(&env, 30.0, 0.0, 0.0);
        let mut n = StaticAvoidance::new(&StaticParams::default()).unwrap();
        n.on_map(&env.map).unwrap();
        n.on_global_waypoints(&env.gb).unwrap();
        n.on_global_waypoints_scaled(env.sc.clone());
        n.on_odom_frenet(e.0);
        n.on_odom(e.3, e.4, e.5);
        n.on_behavior(&BehaviorStrategy {
            overtaking_targets: vec![obstacle(&env, 36.0, 0.35, false)],
            ..BehaviorStrategy::default()
        });
        measure(
            "static_avoidance",
            repeat,
            || n.step(0.1).unwrap().wpnts.len(),
            &mut out,
        );
    }
    {
        let mut n = StartSplineV2::new(1.0).unwrap();
        n.on_map(&env.map).unwrap();
        n.on_global_waypoints(&env.gb).unwrap();
        n.on_global_waypoints_scaled(env.sc.clone());
        n.on_odom_frenet(st.0);
        n.on_odom(st.3, st.4, st.5);
        for s in [24.0, 28.0] {
            let e = ego(&env, s, 0.1, 0.0);
            n.on_goal_pose(e.3, e.4, e.5);
        }
        measure(
            "start_v2",
            repeat,
            || n.step(0.1).unwrap().wpnts.len(),
            &mut out,
        );
    }
    {
        let e = ego(&env, 20.0, 0.3, 0.1);
        let mut n = RecoverySpliner::new(&RecoveryParams::default()).unwrap();
        n.on_map(&env.map).unwrap();
        n.on_global_waypoints(&env.gb).unwrap();
        n.on_global_waypoints_scaled(env.sc.clone());
        n.on_odom_frenet(e.0, e.1);
        n.on_odom(e.3, e.4, e.5);
        measure(
            "recovery",
            repeat,
            || n.step(0.1).unwrap().recovery.len(),
            &mut out,
        );
    }
    {
        let e = ego(&env, 20.2, 0.3, 0.0);
        let mut n = RecoverySpliner::new(&RecoveryParams::default()).unwrap();
        n.on_map(&env.map).unwrap();
        n.on_global_waypoints(&env.gb).unwrap();
        n.on_global_waypoints_scaled(env.sc.clone());
        n.on_odom_frenet(e.0, e.1);
        n.on_odom(e.3, e.4, e.5);
        n.on_ot_wpnts(
            &OtWpntArray {
                wpnts: ot_points_along(&env, 20.0, 0.3),
                ..OtWpntArray::default()
            },
            0.0,
        );
        measure(
            "recovery_blended",
            repeat,
            || {
                let r = n.step(0.1).unwrap();
                assert!(!r.blended.is_empty());
                r.recovery.len() + r.blended.len()
            },
            &mut out,
        );
    }
    {
        let e = ego(&env, 52.25, 0.0, 0.0);
        let mut n = DynamicAvoidance::new(&DynamicParams::default()).unwrap();
        n.on_map(&env.map).unwrap();
        n.on_global_waypoints(&env.gb).unwrap();
        n.on_global_waypoints_scaled(env.sc.clone()).unwrap();
        n.on_updated_waypoints(&env.sc).unwrap();
        n.on_behavior();
        n.on_ot_section_check(true);
        n.on_odom_frenet(e.0, e.1, e.2);
        n.on_odom(e.3, e.4, e.5);
        n.on_obstacles(vec![obstacle(&env, 57.25, 0.5, true)]);
        measure(
            "dynamic_avoidance",
            repeat,
            || n.step(0.1).unwrap().evasion.map_or(0, |o| o.wpnts.len()),
            &mut out,
        );
    }
    {
        let path = format!("{ROOT}unicorn-rs/stack/creating_autonomous_car/stack_master/config/local_planning.yaml");
        let params =
            LocalPlanningParams::from_ros_yaml(&std::fs::read_to_string(path).unwrap()).unwrap();
        let mut n = LocalPlanning::new(&params);
        n.on_global_waypoints(&env.gb).unwrap();
        n.on_odom(st.3, st.4, st.5, st.2);
        let t = ego(&env, 24.0, 0.1, 0.0);
        let scan = LaserScan {
            angle_min: -2.35,
            angle_increment: 0.00435,
            ranges: vec![1.0; 1080],
            ..LaserScan::default()
        };
        let mut now = 0.0;
        measure(
            "local_planning",
            repeat,
            || {
                n = LocalPlanning::new(&params);
                n.on_global_waypoints(&env.gb).unwrap();
                n.on_odom(st.3, st.4, st.5, st.2);
                n.track = Some(Track {
                    state: [t.3, t.4, 0.0, 0.0],
                    misses: 0,
                });
                now += 0.05;
                n.on_scan(&scan, now).unwrap().map_or(0, |o| o.wpnts.len())
            },
            &mut out,
        );
    }
    if let Some(path) = out_path {
        std::fs::write(path, format!("{{{}}}\n", out.join(","))).unwrap();
    }
}
