//! Each bridge `fix_*` flag: the defect with the flag off, correct behaviour with it on.

use std::path::PathBuf;
use unicorn_core::msgs::Obstacle;
use unicorn_core::GlobalWaypoints;
use unicorn_sim::dynamics::VehicleParams;
use unicorn_virtual::bridge::{BridgeParams, GymBridge};
use unicorn_virtual::msgs::{MarkerAction, StateMarker};
use unicorn_virtual::scan_overlay::{ScanOverlay, ScanOverlayParams, ScanView};

fn stack() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../unicorn-racing-stack")
}

fn yaml() -> PathBuf {
    stack().join("stack_master/maps/f/f.yaml")
}

fn base() -> BridgeParams {
    let w = GlobalWaypoints::load(stack().join("stack_master/maps/f/global_waypoints.json"))
        .unwrap()
        .iqp[75];
    let vehicle: VehicleParams = serde_yaml::from_str(
        &std::fs::read_to_string(stack().join("stack_master/config/SIM/dynamics.yaml")).unwrap(),
    )
    .unwrap();
    BridgeParams {
        sx: w.x_m,
        sy: w.y_m,
        stheta: w.psi_rad,
        vehicle,
        raycaster_scan_noise_std: 0.0,
        gym_scan_noise_std: 0.0,
        ..Default::default()
    }
}

fn ego_scan(b: &mut GymBridge) -> Vec<f64> {
    (0..2).find_map(|k| b.step(k as f64).ego_scan).unwrap()
}

#[test]
fn publish_tf_is_honoured_only_with_the_flag() {
    let run = |fix: bool, publish_tf: bool| {
        let mut b = GymBridge::new(
            BridgeParams {
                fix_publish_tf: fix,
                publish_tf,
                ..base()
            },
            &yaml(),
        )
        .unwrap();
        b.step(0.0).publish_ego_tf
    };
    assert!(run(false, false), "off: the parameter is ignored");
    assert!(run(false, true));
    assert!(!run(true, false));
    assert!(run(true, true));
}

#[test]
fn dynamic_obstacle_reaches_the_lidar_only_with_the_flag() {
    let p = base();
    let (s, c) = p.stheta.sin_cos();
    let (x, y) = (p.sx + 3.0 * c, p.sy + 3.0 * s);
    let half = p.stheta / 2.0;
    let marker = StateMarker {
        action: MarkerAction::Add,
        id: 0,
        x,
        y,
        qz: half.sin(),
        qw: half.cos(),
        scale_x: 0.6,
        scale_y: 0.3,
    };
    let centre = |fix: bool| {
        let mut b = GymBridge::new(
            BridgeParams {
                fix_dynamic_obstacle_lidar: fix,
                ..base()
            },
            &yaml(),
        )
        .unwrap();
        b.dynamic_obstacle_cb(&marker);
        let scan = ego_scan(&mut b);
        (scan[scan.len() / 2], b.current_map().clone())
    };
    let (off, map_off) = centre(false);
    let (on, map_on) = centre(true);
    // Laser 0.27 m ahead of base_link, box end 0.3 m before its centre.
    assert!(off > 8.0 || off.is_nan(), "off: invisible, got {off}");
    assert!((on - (3.0 - 0.27 - 0.3)).abs() < 1e-4, "{on}");
    assert_eq!(
        map_off.data, map_on.data,
        "the map rendering does not depend on this flag"
    );
}

#[test]
fn removing_the_obstacle_clears_it_from_the_scan() {
    let p = base();
    let (s, c) = p.stheta.sin_cos();
    let mut b = GymBridge::new(
        BridgeParams {
            fix_dynamic_obstacle_lidar: true,
            ..base()
        },
        &yaml(),
    )
    .unwrap();
    let m = StateMarker {
        action: MarkerAction::Add,
        x: p.sx + 3.0 * c,
        y: p.sy + 3.0 * s,
        qw: 1.0,
        scale_x: 0.6,
        scale_y: 0.3,
        ..Default::default()
    };
    b.dynamic_obstacle_cb(&m);
    assert!(ego_scan(&mut b)[1080] < 3.5);
    b.dynamic_obstacle_cb(&StateMarker {
        action: MarkerAction::Delete,
        ..Default::default()
    });
    let r = ego_scan(&mut b)[1080];
    assert!(r > 8.0 || r.is_nan(), "{r}");
}

#[test]
fn scan_range_max_stops_virtual_obstacles_beyond_the_lidar_range() {
    let range_max = |fix: bool| {
        let mut b = GymBridge::new(
            BridgeParams {
                fix_scan_range_max: fix,
                ..base()
            },
            &yaml(),
        )
        .unwrap();
        b.step(0.0).scan_range_max
    };
    assert_eq!(range_max(false), 30.0);
    assert_eq!(range_max(true), 10.0);
    // The failing input from the report: an obstacle 15 m away on a no-return beam.
    let hit = |range_max: f64| {
        let mut o = ScanOverlay::new(ScanOverlayParams::default());
        o.obs_cb(
            "/sim/static_obstacles",
            &[Obstacle {
                x_m: 15.0,
                y_m: 0.0,
                size: 0.3,
                ..Default::default()
            }],
            0.0,
        );
        let ranges = [f32::NAN; 3];
        let v = ScanView {
            angle_min: -0.001,
            angle_increment: 0.001,
            range_max,
            ranges: &ranges,
        };
        o.scan_cb(&v, Some([0.0; 3]), 0.0).unwrap()[1]
    };
    assert!(hit(30.0) < 15.0, "off: seen at 15 m by a 10 m lidar");
    assert!(hit(10.0).is_nan(), "on: stays a no-return");
    // Without the raycaster the scan is the gym's own, 30 m range.
    let mut b = GymBridge::new(
        BridgeParams {
            fix_scan_range_max: true,
            use_raycaster: false,
            ..base()
        },
        &yaml(),
    )
    .unwrap();
    assert_eq!(b.step(0.0).scan_range_max, 30.0);
}

/// Mean signed world-y error of the painted pixels' centroid, in cells, over obstacle positions spread
/// inside one cell. Image row i covers world rows from `(H - 1 - i)` to `(H - i)` cells.
fn row_error(fix: bool, dynamic: bool) -> f64 {
    let mut b = GymBridge::new(
        BridgeParams {
            fix_obstacle_row: fix,
            ..base()
        },
        &yaml(),
    )
    .unwrap();
    let base_img = b.current_map().clone();
    let (ox, oy, res) = (-5.0, -8.35, 0.05);
    let (w, h) = (base_img.width, base_img.height);
    // On the free straight: 0.5 m left of waypoint 75, which leaves room for the 1 m footprint.
    let p = base();
    let (px, py) = (p.sx - 0.5 * p.stheta.sin(), p.sy + 0.5 * p.stheta.cos());
    let (cell_x, cell_y) = (((px - ox) / res).floor(), ((py - oy) / res).floor());
    let mut total = 0.0;
    let n = 40;
    for k in 0..n {
        let y = oy + res * (cell_y + (k as f64 + 0.5) / n as f64);
        let x = ox + res * (cell_x + ((k * 7 % n) as f64 + 0.5) / n as f64);
        if dynamic {
            b.static_obstacles_cb(&[]);
            b.dynamic_obstacle_cb(&StateMarker {
                action: MarkerAction::Add,
                x,
                y,
                qz: 0.0,
                qw: 1.0,
                scale_x: 1.0,
                scale_y: 1.0,
                ..Default::default()
            });
        } else {
            b.dynamic_obstacle_cb(&StateMarker {
                action: MarkerAction::Delete,
                ..Default::default()
            });
            b.static_obstacles_cb(&[StateMarker {
                action: MarkerAction::Add,
                x,
                y,
                qw: 1.0,
                scale_x: 1.0,
                scale_y: 1.0,
                ..Default::default()
            }]);
        }
        b.render_obstacles_on_map();
        let img = b.current_map();
        let (mut sum, mut count) = (0.0, 0usize);
        for r in 0..h {
            for c in 0..w {
                if img.data[r * w + c] != base_img.data[r * w + c] {
                    sum += oy + res * ((h - 1 - r) as f64 + 0.5);
                    count += 1;
                }
            }
        }
        assert!(
            count > 100,
            "the footprint must be on free space, painted {count}"
        );
        total += (sum / count as f64 - y) / res;
    }
    total / n as f64
}

#[test]
fn obstacle_row_centres_the_polygon_and_leaves_the_rectangle() {
    let (poly_off, poly_on) = (row_error(false, true), row_error(true, true));
    let (rect_off, rect_on) = (row_error(false, false), row_error(true, false));
    println!("mean footprint y error in cells: polygon {poly_off:.3} off, {poly_on:.3} on; rectangle {rect_off:.3} off, {rect_on:.3} on");
    assert!(poly_on.abs() < poly_off.abs(), "{poly_on} vs {poly_off}");
    assert!(poly_on.abs() < 0.2, "{poly_on}");
    assert_eq!(rect_off, rect_on);
}

#[test]
fn flags_default_to_off() {
    let p = BridgeParams::default();
    assert!(
        !(p.fix_publish_tf
            || p.fix_dynamic_obstacle_lidar
            || p.fix_scan_range_max
            || p.fix_obstacle_row)
    );
}

/// `respawn_after_wall_crash`: off, a car driven into the wall stays there (f110 semantics);
/// on, it is put back on the raceline after `RESPAWN_TICKS` stopped ticks.
#[test]
fn respawn_after_wall_crash_is_opt_in() {
    let gw =
        GlobalWaypoints::load(stack().join("stack_master/maps/f/global_waypoints.json")).unwrap();
    let run = |on: bool| {
        let p = base();
        // Face the left wall and drive into it.
        let p = BridgeParams {
            stheta: p.stheta + std::f64::consts::FRAC_PI_2,
            respawn_after_wall_crash: on,
            ..p
        };
        let mut b = GymBridge::new(p, &yaml()).unwrap();
        b.raceline_cb(&gw.iqp);
        let (mut wall, mut respawn) = (false, false);
        for k in 0..1500 {
            b.drive_cb(2.0, 0.0);
            let t = b.step(k as f64 * 0.01);
            for e in &t.events {
                match e {
                    unicorn_virtual::bridge::BridgeEvent::WallCollision => wall = true,
                    unicorn_virtual::bridge::BridgeEvent::Respawn { .. } => respawn = true,
                    _ => {}
                }
            }
            if respawn {
                break;
            }
        }
        (wall, respawn)
    };
    assert_eq!(run(false), (true, false), "off: crash, no respawn");
    assert_eq!(run(true), (true, true), "on: crash, then respawn");
}

/// A stationary external opponent at the ego's spot: the original contact recovery respawns
/// the ego next to it again and again (every `RESPAWN_TICKS`). With the opt-in flag the ego
/// respawns on a raceline point clear of the opponent (≥ 3 m behind it), so the loop ends
/// and the opponent can drive on (it freezes while the ego overlaps its next pose).
#[test]
fn respawn_next_to_a_stopped_opponent_does_not_loop_with_the_flag() {
    use unicorn_virtual::bridge::BridgeEvent;
    let gw =
        GlobalWaypoints::load(stack().join("stack_master/maps/f/global_waypoints.json")).unwrap();
    let run = |on: bool| {
        let p = BridgeParams {
            respawn_after_wall_crash: on,
            ..base()
        };
        let (ox, oy) = (p.sx, p.sy);
        let mut b = GymBridge::new(p, &yaml()).unwrap();
        b.raceline_cb(&gw.iqp);
        let mut opp = (ox, oy);
        let (mut respawns, mut last) = (0, (0.0, 0.0));
        for k in 0..1000 {
            // The opponent's node republishes its (unmoving) circle every tick.
            b.dyn_obs_cb(&[Obstacle {
                x_m: opp.0,
                y_m: opp.1,
                size: 0.6,
                ..Default::default()
            }]);
            let t = b.step(k as f64 * 0.0125);
            for e in &t.events {
                match e {
                    BridgeEvent::Respawn { x, y } => {
                        respawns += 1;
                        last = (*x, *y);
                    }
                    BridgeEvent::MoveOpponent { x, y, .. } => opp = (*x, *y),
                    _ => {}
                }
            }
        }
        (respawns, (last.0 - opp.0).hypot(last.1 - opp.1))
    };
    let (n_off, _) = run(false);
    assert!(n_off >= 4, "off: the original respawn loop ({n_off})");
    let (n_on, gap) = run(true);
    assert_eq!(n_on, 1, "on: a single respawn");
    assert!(
        gap > 1.0,
        "on: respawned clear of the opponent ({gap:.2} m)"
    );
}

/// Loop guard: an obstacle that keeps landing on the ego forces respawn after respawn; the
/// fourth within 30 s escalates with `RespawnLoop`.
#[test]
fn respawn_loop_is_detected_and_escalated() {
    use unicorn_virtual::bridge::BridgeEvent;
    let gw =
        GlobalWaypoints::load(stack().join("stack_master/maps/f/global_waypoints.json")).unwrap();
    let mut b = GymBridge::new(
        BridgeParams {
            respawn_after_wall_crash: true,
            ..base()
        },
        &yaml(),
    )
    .unwrap();
    b.raceline_cb(&gw.iqp);
    let (mut respawns, mut looped) = (0, false);
    for k in 0..1200 {
        let e = b.simulator().agents[0].state;
        b.dyn_obs_cb(&[Obstacle {
            x_m: e[0],
            y_m: e[1],
            size: 0.6,
            ..Default::default()
        }]);
        for ev in &b.step(k as f64 * 0.0125).events {
            match ev {
                BridgeEvent::Respawn { .. } => respawns += 1,
                BridgeEvent::RespawnLoop => looped = true,
                _ => {}
            }
        }
        if looped {
            break;
        }
    }
    assert!(looped, "RespawnLoop after {respawns} respawns");
    assert_eq!(respawns, 4);
}
