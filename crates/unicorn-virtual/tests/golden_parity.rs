//! Parity with the original Python nodes. Fixtures come from
//! `baseline/gen_unicorn_virtual_fixtures.py`.

use serde_json::Value;
use std::path::PathBuf;
use unicorn_core::msgs::{Obstacle, Odom};
use unicorn_core::{GlobalWaypoints, Wpnt};
use unicorn_pf::raycaster::{load_map_yaml, RaycastEngine};
use unicorn_pf::ReplayRng;
use unicorn_sim::dynamics::VehicleParams;
use unicorn_virtual::bridge::{BridgeEvent, BridgeParams, GymBridge};
use unicorn_virtual::collision_detector::{collision_check, CollisionDetector};
use unicorn_virtual::dynamic_obstacle_publisher::{
    dummy_centerline, load_csv, DynamicObstacleParams, DynamicObstaclePublisher,
};
use unicorn_virtual::follow_the_gap::FollowTheGap;
use unicorn_virtual::msgs::{MarkerAction, StateMarker};
use unicorn_virtual::obstacle_publisher::{MapGrid, ObstaclePublisher, ObstaclePublisherParams};
use unicorn_virtual::opponent_controller::{OpponentController, OpponentControllerParams};
use unicorn_virtual::opponent_vehicle::{OpponentVehicle, OpponentVehicleParams};
use unicorn_virtual::scan_overlay::{ScanOverlay, ScanOverlayParams, ScanView};
use unicorn_virtual::static_obstacle_manager::{CacStaticObstacleManager, StaticObstacleManager};
use unicorn_virtual::tracking_merger::{TrackingMerger, TrackingMergerParams};

fn project() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .unwrap()
}
fn stack() -> PathBuf {
    project().join("../unicorn-racing-stack")
}
fn map_yaml() -> PathBuf {
    stack().join("stack_master/maps/f/f.yaml")
}
fn golden() -> &'static Value {
    use std::sync::OnceLock;
    static G: OnceLock<Value> = OnceLock::new();
    G.get_or_init(|| {
        serde_json::from_slice(
            &std::fs::read(project().join("baseline/fixtures/virtual_golden.json")).unwrap(),
        )
        .unwrap()
    })
}
fn num(v: &Value) -> f64 {
    match v {
        Value::Number(n) => n.as_f64().unwrap(),
        Value::String(s) => match s.as_str() {
            "nan" => f64::NAN,
            "inf" => f64::INFINITY,
            "-inf" => f64::NEG_INFINITY,
            o => panic!("{o}"),
        },
        o => panic!("{o}"),
    }
}
fn nums(v: &Value) -> Vec<f64> {
    v.as_array().unwrap().iter().map(num).collect()
}
fn raceline() -> Vec<Wpnt> {
    GlobalWaypoints::load(stack().join("stack_master/maps/f/global_waypoints.json"))
        .unwrap()
        .iqp
}
fn dynamics() -> VehicleParams {
    VehicleParams {
        mu: 1.0489,
        c_sf: 4.718,
        c_sr: 5.4562,
        lf: 0.15875,
        lr: 0.17145,
        h: 0.074,
        m: 3.47,
        i: 0.04712,
        s_min: -0.4189,
        s_max: 0.4189,
        sv_min: -3.2,
        sv_max: 3.2,
        v_switch: 7.319,
        a_max: 9.51,
        v_min: -5.0,
        v_max: 20.0,
        width: 0.2032,
        length: 0.58,
    }
}
fn base_params() -> BridgeParams {
    BridgeParams {
        raycaster_scan_noise_std: 0.0,
        gym_scan_noise_std: 0.0,
        vehicle: dynamics(),
        ..Default::default()
    }
}
fn marker(x: f64, y: f64, sx: f64) -> StateMarker {
    StateMarker {
        action: MarkerAction::Add,
        x,
        y,
        qz: 0.0,
        qw: 1.0,
        scale_x: sx,
        scale_y: sx,
        id: 0,
    }
}

/// Runs a scripted bridge case. `script(tick, bridge)` plays the callbacks of the Python script.
fn run_bridge(
    case: &str,
    mut p: BridgeParams,
    script: impl Fn(usize, &mut GymBridge),
) -> (f64, f64, Vec<BridgeEvent>) {
    let g = golden()["bridge"]
        .as_array()
        .unwrap()
        .iter()
        .find(|c| c["name"] == case)
        .unwrap();
    p.scan_beams = 2160;
    let mut b = GymBridge::new(p, &map_yaml()).unwrap();
    let frames = g["frames"].as_array().unwrap();
    let (mut pose_worst, mut scan_worst) = (0.0f64, 0.0f64);
    let mut events = Vec::new();
    for (k, f) in frames.iter().enumerate() {
        script(k, &mut b);
        let t = b.step(k as f64 * 0.0125);
        events.extend(t.events.iter().copied());
        let want = nums(&f["ego"]);
        let got = [
            t.ego.x,
            t.ego.y,
            t.ego.theta,
            t.ego.vx,
            t.ego.vy,
            t.ego.yaw_rate,
        ];
        for (a, w) in got.iter().zip(&want) {
            pose_worst = pose_worst.max((a - w).abs());
        }
        assert_eq!(
            t.ego_collision,
            f["col"].as_bool().unwrap(),
            "{case} tick {k} ego_collision"
        );
        if g["has_opp"].as_bool().unwrap() || t.opp.is_some() {
            let o = nums(&f["opp"]);
            if let Some(op) = t.opp_tf {
                for (a, w) in [op.x, op.y, op.theta].iter().zip(&o) {
                    pose_worst = pose_worst.max((a - w).abs());
                }
            }
        }
        if let Some(want) = f.get("scan") {
            let want = nums(want);
            let got = t
                .ego_scan
                .as_ref()
                .unwrap_or_else(|| panic!("{case} tick {k}: missing scan"));
            for (a, w) in got.iter().zip(&want) {
                assert_eq!(a.is_nan(), w.is_nan(), "{case} tick {k}");
                if !w.is_nan() {
                    scan_worst = scan_worst.max((a - w).abs());
                }
            }
        } else if k % 25 >= 2 && !t.ego_scan.is_some() && k % 2 == 1 && b.ego_lidar_on {
            panic!("{case} tick {k}: scan expected");
        }
        if let Some(sum) = f.get("map_sum") {
            let grid = t
                .map
                .as_ref()
                .unwrap_or_else(|| panic!("{case} tick {k}: missing map"));
            let occ = grid.data.iter().filter(|&&v| v == 100).count() as u64;
            assert_eq!(occ, sum.as_u64().unwrap(), "{case} tick {k} occupied cells");
        }
    }
    println!("{case}: max pose/speed difference {pose_worst:e}, max scan difference {scan_worst:e}, events {events:?} (python {})", g["events"]);
    (pose_worst, scan_worst, events)
}

/// Straight of the raceline used by the scripted runs (`START` in the fixture generator).
struct Start {
    x: f64,
    y: f64,
    yaw: f64,
}

impl Start {
    fn new() -> Self {
        let w = raceline()[75];
        Self {
            x: w.x_m,
            y: w.y_m,
            yaw: w.psi_rad,
        }
    }
    fn ahead(&self, d: f64, left: f64) -> (f64, f64) {
        let (n, c) = self.yaw.sin_cos();
        (self.x + d * c - left * n, self.y + d * n + left * c)
    }
    fn params(&self) -> BridgeParams {
        BridgeParams {
            sx: self.x,
            sy: self.y,
            stheta: self.yaw,
            ..base_params()
        }
    }
}

#[test]
fn bridge_spawn_and_overlay_matches() {
    let st = Start::new();
    let (p1, p2, opp) = (st.ahead(3.0, 1.2), st.ahead(4.0, 0.8), st.ahead(2.5, 0.8));
    let yaw = st.yaw;
    let (pose, scan, _) = run_bridge("spawn_and_overlay", st.params(), |k, b| match k {
        0 => b.drive_cb(2.0, 0.0),
        40 => b.opp_reset_cb(opp.0, opp.1, yaw),
        45 => b.opp_speed_delta_cb(1.0),
        60 => b.opp_drive_cb(1.0, 0.0),
        90 => b.static_obstacles_cb(&[marker(p1.0, p1.1, 0.5), marker(p2.0, p2.1, 0.0)]),
        110 => b.ego_lidar_cb(false),
        114 => b.ego_lidar_cb(true),
        130 => b.remove_opponent_cb(),
        140 => b.static_obstacles_cb(&[StateMarker {
            action: MarkerAction::DeleteAll,
            ..Default::default()
        }]),
        _ => {}
    });
    assert!(pose < 1e-9, "{pose}");
    assert!(scan < 1e-5, "{scan}");
}

#[test]
fn bridge_virtual_stop_and_respawn_matches() {
    let st = Start::new();
    let block = st.ahead(1.5, 0.0);
    let (pose, scan, events) = run_bridge("virtual_stop_respawn", st.params(), |k, b| match k {
        0 => b.drive_cb(2.0, 0.0),
        1 => b.raceline_cb(&raceline()),
        2 => b.stat_obs_cb(&[Obstacle {
            x_m: block.0,
            y_m: block.1,
            size: 0.3,
            ..Default::default()
        }]),
        300 => b.stat_obs_cb(&[]),
        301 => b.drive_cb(1.0, 0.0),
        _ => {}
    });
    assert!(pose < 1e-9, "{pose}");
    assert!(scan < 1e-5, "{scan}");
    assert!(events
        .iter()
        .any(|e| matches!(e, BridgeEvent::Respawn { .. })));
    assert!(events.contains(&BridgeEvent::VirtualObstacleStop));
}

#[test]
fn bridge_two_agents_reset_matches() {
    let st = Start::new();
    let o0 = st.ahead(3.0, 1.0);
    let p = BridgeParams {
        num_agent: 2,
        sx1: o0.0,
        sy1: o0.1,
        stheta1: st.yaw,
        ..st.params()
    };
    let (x, y, yaw) = (st.x, st.y, st.yaw);
    let (pose, scan, _) = run_bridge("two_agents_reset", p, |k, b| match k {
        0 => {
            b.drive_cb(1.5, 0.0);
            b.opp_drive_cb(1.0, 0.0);
        }
        60 => b.ego_reset_cb(x, y, yaw + 0.05),
        80 => b.opp_lidar_cb(false),
        _ => {}
    });
    assert!(pose < 1e-9, "{pose}");
    assert!(scan < 1e-5, "{scan}");
}

/// A wall hit depends on the gym's internal scan, which is `range_libc` in the Python bridge and
/// f110_gym's marcher in `unicorn_sim`. Measured here; the report states the outcome.
#[test]
fn bridge_wall_hit_is_reported_near_the_same_tick() {
    let g = golden()["bridge"]
        .as_array()
        .unwrap()
        .iter()
        .find(|c| c["name"] == "external_wall_hit")
        .unwrap();
    let frames = g["frames"].as_array().unwrap();
    let python_stop = frames.iter().position(|f| {
        nums(&f["sim"])[3] == 0.0
            && nums(&f["ego"])[3] == 0.0
            && num(&f["sim"][0]) != frames[0]["sim"][0].as_f64().unwrap()
    });
    let p = BridgeParams {
        use_external_opponent: true,
        stheta: 2.4,
        ..base_params()
    };
    let mut b = GymBridge::new(p, &map_yaml()).unwrap();
    b.drive_cb(3.0, 0.0);
    let mut rust_stop = None;
    let mut worst_before = 0.0f64;
    let mut events = Vec::new();
    for (k, f) in frames.iter().enumerate() {
        let t = b.step(k as f64 * 0.0125);
        events.extend(t.events.iter().copied());
        if rust_stop.is_none() && t.ego.vx == 0.0 && k > 5 {
            rust_stop = Some(k);
        }
        if rust_stop.is_none() {
            worst_before = worst_before.max((t.ego.x - nums(&f["ego"])[0]).abs());
        }
    }
    println!("wall hit: python stop tick {python_stop:?}, rust stop tick {rust_stop:?}, max x difference before the stop {worst_before:e}, events {events:?}");
    assert!(events.contains(&BridgeEvent::WallCollision));
    let (a, b) = (python_stop.unwrap() as i64, rust_stop.unwrap() as i64);
    assert!((a - b).abs() <= 4, "{a} vs {b}");
}

#[test]
fn map_rendering_matches_opencv() {
    let p = BridgeParams {
        use_raycaster: false,
        ..base_params()
    };
    let mut b = GymBridge::new(p, &map_yaml()).unwrap();
    let base = b.current_map().clone();
    let (mut total, mut mismatch_cases, mut mismatch_px) = (0usize, 0usize, 0usize);
    for (i, c) in golden()["render"]["cases"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
    {
        let statics: Vec<StateMarker> = c["statics"]
            .as_array()
            .unwrap()
            .iter()
            .map(|s| {
                let v = nums(s);
                marker(v[0], v[1], v[2] * 2.0)
            })
            .collect();
        b.static_obstacles_cb(&statics);
        let marker = if c["dyn"].is_null() {
            StateMarker {
                action: MarkerAction::Delete,
                ..Default::default()
            }
        } else {
            let d = &c["dyn"];
            let yaw = num(&d["yaw"]);
            StateMarker {
                action: MarkerAction::Add,
                id: 0,
                x: num(&d["x"]),
                y: num(&d["y"]),
                qz: (yaw / 2.0).sin(),
                qw: (yaw / 2.0).cos(),
                scale_x: num(&d["sx"]),
                scale_y: num(&d["sy"]),
            }
        };
        b.dynamic_obstacle_cb(&marker);
        b.render_obstacles_on_map();
        let img = b.current_map();
        let mut want = vec![false; img.data.len()];
        for px in c["painted"].as_array().unwrap() {
            let (r, col) = (
                px[0].as_u64().unwrap() as usize,
                px[1].as_u64().unwrap() as usize,
            );
            want[r * img.width + col] = true;
        }
        let mut bad = 0;
        for (j, w) in want.iter().enumerate() {
            if (img.data[j] != base.data[j]) != *w {
                bad += 1;
            }
        }
        total += want.iter().filter(|&&v| v).count();
        if bad > 0 {
            mismatch_cases += 1;
            mismatch_px += bad;
            println!("render case {i}: {bad} pixels differ");
        }
    }
    println!("render: {total} painted pixels over 40 cases, {mismatch_cases} cases differ, {mismatch_px} pixels differ");
    assert!(mismatch_px * 200 < total, "{mismatch_px} of {total}");
}

#[test]
fn follow_the_gap_matches() {
    let mut worst = 0.0f64;
    for c in golden()["ftg"].as_array().unwrap() {
        let mut f = FollowTheGap::new(
            c["safety"].as_u64().unwrap() as usize,
            num(&c["max_dist"]),
            c["offset"].as_u64().unwrap() as usize,
            2.0,
        );
        f.set_vel(num(&c["vel"]));
        let (speed, steer) = f.process(
            &nums(&c["ranges"]),
            -2.35,
            num(&c["inc"]),
            num(&c["max_speed"]),
        );
        worst = worst
            .max((speed - num(&c["speed"])).abs())
            .max((steer - num(&c["steer"])).abs());
    }
    println!("ftg: max difference {worst:e}");
    assert!(worst < 1e-12, "{worst}");
}

#[test]
fn opponent_controller_matches() {
    let mut worst = 0.0f64;
    for c in golden()["controller"].as_array().unwrap() {
        let mode = c["mode"].as_str().unwrap();
        let mut ctl = OpponentController::new(OpponentControllerParams {
            mode: mode.into(),
            ..Default::default()
        });
        ctl.wp_cb(&raceline());
        ctl.speed_cb(1.5);
        for s in c["steps"].as_array().unwrap() {
            let p = nums(&s["pose"]);
            ctl.odom_cb(Odom {
                x: p[0],
                y: p[1],
                yaw: p[2],
                vx: 1.0,
                ..Default::default()
            });
            ctl.teleop_cb(num(&s["lin"]), num(&s["ang"]));
            let out = ctl.step().unwrap();
            let want = nums(&s["out"]);
            worst = worst
                .max((out.0 - want[0]).abs())
                .max((out.1 - want[1]).abs());
        }
    }
    println!("opponent controller: max difference {worst:e}");
    assert!(worst < 1e-12, "{worst}");
}

#[test]
fn opponent_controller_loads_map_files() {
    let p = OpponentControllerParams {
        map_path: map_yaml().display().to_string(),
        mode: "path".into(),
        ..Default::default()
    };
    let c = OpponentController::new(p);
    // Map f in this stack has no centerline.csv, so the JSON raceline with speeds is used.
    assert_eq!(c.path_pts.as_ref().map(Vec::len), Some(raceline().len()));
    assert!(c.path_speeds.is_some());
}

#[test]
fn opponent_vehicle_matches() {
    let g = &golden()["vehicle"];
    let map = load_map_yaml(map_yaml()).unwrap();
    let eng = RaycastEngine::new(&map, 10.0).unwrap();
    let mut v = OpponentVehicle::new(
        OpponentVehicleParams {
            scan_beams: 361,
            ..Default::default()
        },
        Some(eng),
    );
    v.spawn_cb(0.5, 1.25, -0.7);
    v.static_cb(&[
        Obstacle {
            x_m: 3.0,
            y_m: -1.0,
            size: 0.02,
            ..Default::default()
        },
        Obstacle {
            x_m: 9.0,
            y_m: 9.0,
            size: 0.3,
            ..Default::default()
        },
    ]);
    v.ego_cb([-1.0, 2.0, 0.2]);
    let (mut worst, mut scan_worst) = (0.0f64, 0.0f64);
    for (k, s) in g["steps"].as_array().unwrap().iter().enumerate() {
        match k {
            0 => v.drive_cb(2.0, 0.1),
            60 => v.drive_cb(3.0, -0.2),
            120 => v.drive_cb(0.0, 0.0),
            130 => v.drive_cb(1.0, 0.3),
            150 => v.lidar_cb(false),
            155 => v.lidar_cb(true),
            _ => {}
        }
        let t = v.step(0.0);
        for (a, w) in [v.x, v.y, v.th, v.v].iter().zip([
            num(&s["x"]),
            num(&s["y"]),
            num(&s["th"]),
            num(&s["v"]),
        ]) {
            worst = worst.max((a - w).abs());
        }
        assert_eq!(v.in_collision, s["col"].as_bool().unwrap(), "tick {k}");
        if let Some(want) = s.get("scan") {
            let got = t
                .scan
                .as_ref()
                .unwrap_or_else(|| panic!("tick {k}: no scan"));
            for (a, w) in got.iter().zip(nums(want)) {
                scan_worst = scan_worst.max((*a as f64 - w).abs());
            }
        }
        if s.get("noscan").is_some() {
            assert!(t.scan.is_none(), "tick {k}");
        }
    }
    v.remove_cb();
    let t = v.step(0.0);
    let a = g["after_remove"].as_array().unwrap();
    assert_eq!(v.x, num(&a[0]));
    assert_eq!(v.has_opp, a[2].as_bool().unwrap());
    assert!(t.obstacles.is_empty() && t.scan.is_none());
    println!(
        "opponent vehicle: max state difference {worst:e}, max scan difference {scan_worst:e}"
    );
    assert!(worst < 1e-10 && scan_worst < 1e-6);
}

#[test]
fn scan_overlay_matches() {
    let mut node = ScanOverlay::new(ScanOverlayParams::default());
    let mut worst = 0.0f64;
    let mut hits = 0;
    let n_cases = golden()["overlay"].as_array().unwrap().len();
    for c in golden()["overlay"].as_array().unwrap() {
        let t = num(&c["t"]);
        let ego = nums(&c["ego"]);
        node.ego_cb([ego[0], ego[1], ego[2]]);
        if !c["obs"].is_null() {
            let obs: Vec<Obstacle> = c["obs"]
                .as_array()
                .unwrap()
                .iter()
                .map(|o| Obstacle {
                    x_m: num(&o["x_m"]),
                    y_m: num(&o["y_m"]),
                    theta: num(&o["theta"]),
                    size: num(&o["size"]),
                    ..Default::default()
                })
                .collect();
            node.obs_cb("/sim/dynamic_obstacles", &obs, t);
        }
        node.mode_cb(if c["merge"].as_bool().unwrap() {
            "merge"
        } else {
            " Overlay "
        });
        let ranges: Vec<f32> = nums(&c["ranges"]).iter().map(|&v| v as f32).collect();
        let view = ScanView {
            angle_min: -2.35,
            angle_increment: 4.7 / 719.0,
            range_max: 30.0,
            ranges: &ranges,
        };
        let out = node.scan_cb(&view, None, t);
        assert_eq!(out.is_none(), c["passthrough"].as_bool().unwrap(), "t {t}");
        if let Some(out) = out {
            hits += 1;
            for (a, w) in out.iter().zip(nums(&c["out"])) {
                assert_eq!(a.is_nan(), w.is_nan());
                if !w.is_nan() && !w.is_infinite() {
                    worst = worst.max((*a as f64 - w).abs());
                } else if w.is_infinite() {
                    assert!(a.is_infinite());
                }
            }
        }
    }
    println!("overlay: {hits} of {n_cases} scans overlaid, max difference {worst:e}");
    assert!(worst < 1e-5, "{worst}");
}

#[test]
fn tracking_merger_matches() {
    let wp = raceline();
    let mut m = TrackingMerger::new(TrackingMergerParams::default());
    m.gb_cb(&wp);
    m.mode_cb("merge");
    let t0 = 0.0;
    m.real_cb(
        &[
            Obstacle {
                id: 1,
                s_center: 12.0,
                d_center: 0.2,
                x_m: 1.0,
                y_m: 1.0,
                size: 0.3,
                ..Default::default()
            },
            Obstacle {
                id: 2,
                s_center: 30.0,
                d_center: 1.5,
                x_m: 2.0,
                y_m: 2.0,
                size: 0.3,
                ..Default::default()
            },
        ],
        t0,
    );
    let w = wp[40];
    m.virt_cb(
        "/sim/dynamic_obstacles",
        &[Obstacle {
            id: 3,
            x_m: w.x_m,
            y_m: w.y_m,
            size: 0.2,
            ..Default::default()
        }],
        t0,
    );
    m.virt_cb(
        "/sim/static_obstacles",
        &[
            Obstacle {
                id: 4,
                x_m: w.x_m + 4.0,
                y_m: w.y_m + 4.0,
                size: 0.02,
                ..Default::default()
            },
            Obstacle {
                id: 5,
                x_m: wp[80].x_m + 0.1,
                y_m: wp[80].y_m,
                size: 0.3,
                ..Default::default()
            },
        ],
        t0,
    );
    let mut worst = 0.0f64;
    for f in golden()["merger"]["frames"].as_array().unwrap() {
        m.mode_cb(f["mode"].as_str().unwrap());
        let out = m.tick(num(&f["t"]));
        let want = f["obstacles"].as_array().unwrap();
        assert_eq!(out.len(), want.len(), "t {}", f["t"]);
        for (o, w) in out.iter().zip(want) {
            assert_eq!(o.id as i64, w["id"].as_i64().unwrap());
            for (a, k) in [
                (o.s_center, "s_center"),
                (o.d_center, "d_center"),
                (o.s_start, "s_start"),
                (o.s_end, "s_end"),
                (o.d_left, "d_left"),
                (o.d_right, "d_right"),
            ] {
                worst = worst.max((a - num(&w[k])).abs());
            }
        }
    }
    println!("tracking merger: max difference {worst:e}");
    assert!(worst < 1e-9, "{worst}");
}

#[test]
fn collision_detector_matches() {
    let g = &golden()["detector"];
    let track = num(&g["track"]);
    let mut hits = 0;
    for c in g["checks"].as_array().unwrap() {
        let car = nums(&c["car"]);
        let obs: Vec<Obstacle> = c["obs"]
            .as_array()
            .unwrap()
            .iter()
            .map(|o| Obstacle {
                s_center: num(&o["s_center"]),
                d_center: num(&o["d_center"]),
                ..Default::default()
            })
            .collect();
        let (hit, ds, dd) = collision_check(&obs, car[0], car[1], track);
        let w = c["out"].as_array().unwrap();
        assert_eq!(hit, w[0].as_bool().unwrap());
        assert!((ds - num(&w[1])).abs() < 1e-12 && (dd - num(&w[2])).abs() < 1e-12);
        hits += usize::from(hit);
    }
    println!("collision detector: 300 checks, {hits} collisions");
    assert!(hits > 20);
    let mut d = CollisionDetector::new();
    assert!(d.step().is_none(), "no waypoints yet");
    d.glb_wpnts_cb(&[0.0, track, track + 1.0]);
    d.od_cb(&[Obstacle {
        s_center: 5.0,
        d_center: 0.0,
        ..Default::default()
    }]);
    let mut clears = 0;
    for (i, row) in g["timer"].as_array().unwrap().iter().enumerate() {
        d.odom_cb(if i < 3 { 5.1 } else { 50.0 }, 0.0);
        let t = d.step().unwrap();
        assert_eq!(t.collision, row[0].as_bool().unwrap(), "tick {i}");
        assert!((t.distance as f64 - num(&row[1])).abs() < 1e-5, "tick {i}");
        clears += usize::from(t.clear_marker);
    }
    assert_eq!(clears, 1);
}

#[test]
fn obstacle_publisher_matches() {
    let global = raceline();
    let grid = unicorn_pf::OccupancyGrid::from_map_yaml(map_yaml()).unwrap();
    let mut worst = 0.0f64;
    for c in golden()["obstacle_publisher"].as_array().unwrap() {
        let pr = &c["params"];
        let params = ObstaclePublisherParams {
            speed_scaler: num(&pr["speed_scaler"]),
            constant_speed: pr
                .get("constant_speed")
                .and_then(Value::as_bool)
                .unwrap_or(false),
            trajectory: "min_curv".into(),
            start_s: num(&pr["start_s"]),
            opp_type: pr["type"].as_str().unwrap().into(),
        };
        let map = MapGrid {
            width: grid.width as i64,
            info: grid.info,
            data: grid.data.clone(),
        };
        let mut pb = ObstaclePublisher::new(params, &global, &global, Some(map)).unwrap();
        for (o, w) in pb
            .opponent
            .oppwpnts
            .iter()
            .zip(c["opp_pts"].as_array().unwrap())
        {
            let w = nums(w);
            for (a, b) in [o.x_m, o.y_m, o.s_m, o.d_m, o.proj_vs_mps].iter().zip(&w) {
                worst = worst.max((a - b).abs());
            }
        }
        for f in c["frames"].as_array().unwrap() {
            let t = pb.step();
            assert_eq!(t.map_publishes as u64, f["maps"].as_u64().unwrap());
            assert_eq!(u64::from(t.obstacle.is_some()), f["pub"].as_u64().unwrap());
            assert_eq!(
                u64::from(t.trajectory.is_some()),
                f["traj"].as_u64().unwrap()
            );
            if let Some(o) = &t.obstacle {
                for (a, k) in [
                    (o.s_center, "s"),
                    (o.d_center, "d"),
                    (o.s_start, "s0"),
                    (o.s_end, "s1"),
                    (o.d_left, "dl"),
                    (o.d_right, "dr"),
                    (o.vs, "vs"),
                ] {
                    worst = worst.max((a - num(&f[k])).abs());
                }
            }
            if let Some(ch) = f.get("changed") {
                let m = pb.map().unwrap();
                let got: Vec<u64> = m
                    .data
                    .iter()
                    .zip(&grid.data)
                    .enumerate()
                    .filter(|(_, (a, b))| a != b)
                    .map(|(i, _)| i as u64)
                    .collect();
                let want: Vec<u64> = ch
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|v| v.as_u64().unwrap())
                    .collect();
                assert_eq!(got, want);
            }
        }
    }
    println!("obstacle publisher: max difference {worst:e}");
    assert!(worst < 1e-8, "{worst}");
}

#[test]
fn dynamic_obstacle_publisher_matches() {
    let g = &golden()["dynamic"];
    let mut worst = 0.0f64;
    for c in g["cases"].as_array().unwrap() {
        let o = &c["over"];
        let params = DynamicObstacleParams {
            speed_scaler: o.get("speed_scaler").map_or(1.0, num),
            constant_speed: o
                .get("constant_speed")
                .and_then(Value::as_bool)
                .unwrap_or(false),
            starting_s: o.get("starting_s").map_or(0.0, num),
            reactive: o.get("reactive").and_then(Value::as_bool).unwrap_or(false),
            reactive_freq: o.get("reactive_freq").map_or(0.3, num),
            ..Default::default()
        };
        let wps = if c["label"].as_str().unwrap().starts_with("csv") {
            load_csv(g["text"].as_str().unwrap(), &params)
        } else {
            dummy_centerline(&params)
        };
        assert_eq!(wps.len() as u64, c["n"].as_u64().unwrap());
        let mut pb = DynamicObstaclePublisher::with_waypoints(params, wps, ReplayRng::new(55));
        for f in c["frames"].as_array().unwrap() {
            let m = pb.step().unwrap();
            let w = nums(f);
            for (a, b) in [m.x, m.y, m.qz, m.qw, pb.current_s].iter().zip(&w) {
                worst = worst.max((a - b).abs());
            }
        }
        assert_eq!(pb.shutdown_marker().action, MarkerAction::Delete);
    }
    println!("dynamic obstacle publisher: max difference {worst:e}");
    assert!(worst < 1e-9, "{worst}");
}

#[test]
fn static_managers_match() {
    let g = &golden()["static"];
    let mut m = StaticObstacleManager::default();
    m.click_cb(1.0, 2.0);
    m.click_cb(-1.5, 0.5);
    let out = m.publish();
    for (o, w) in out.iter().zip(g["unicorn"].as_array().unwrap()) {
        assert_eq!(o.id as f64, num(&w[0]));
        assert_eq!(o.x_m, num(&w[1]));
        assert_eq!(o.y_m, num(&w[2]));
        assert_eq!(o.size, num(&w[3]));
        assert_eq!(o.is_static, w[4].as_bool().unwrap());
    }
    m.clear_cb();
    assert_eq!(
        m.publish().len() as u64,
        g["unicorn_after_clear"].as_u64().unwrap()
    );
    let mut c = CacStaticObstacleManager::new(0.4);
    c.clicked_point_cb(1.0, 2.0);
    c.clicked_point_cb(3.0, 4.0);
    let out = c.publish_obstacles();
    for (o, w) in out.iter().zip(g["cac"].as_array().unwrap()) {
        assert_eq!(o.id as f64, num(&w[0]));
        assert_eq!(o.x, num(&w[1]));
        assert_eq!(o.y, num(&w[2]));
        assert_eq!(o.scale_x, num(&w[3]));
    }
    c.clear();
    assert_eq!(c.publish_obstacles()[0].action, MarkerAction::DeleteAll);
    assert_eq!(g["cac_clear"].as_array().unwrap().len(), 1);
}
