//! `pitwall_bridge`: runs on the car (or in the sim container) and serves the live race to
//! UR Pitwall viewers (`crates/ur-pitwall`) over TCP, using `ur_telemetry::server`
//! (postcard frames, per-viewer latest-wins slots, rate limits, recording).
//!
//! Read-only on ROS except one guarded command: with `allow_commands: [initial_pose]` and a
//! `token`, an authenticated viewer may send `SetInitialPose`, published on `/initialpose`
//! (`geometry_msgs/PoseWithCovarianceStamped`, frame `map`, what RViz's "2D Pose Estimate"
//! publishes and the particle filter listens to). It is refused while the car moves faster
//! than `initial_pose_max_speed`. No publisher exists unless the command is enabled.
//!
//! | topic | used for |
//! |---|---|
//! | `/car_state/odom`, `/car_state/odom_frenet` | ego pose, velocities, `s`/`d` |
//! | `/opp_racecar/odom`, `/opp_drive` | opponent pose and command (`s`/`d` from the raceline) |
//! | `/vesc/high_level/ackermann_cmd`, `/vesc/ackermann_cmd` | controller command, applied command |
//! | `/behavior_strategy` | state, local path (target speed at the car) |
//! | `/planner/avoidance/otwpnts`, `/planner/avoidance/static_otwpnts` | avoidance splines |
//! | `/planner/recovery/wpnts` | recovery spline |
//! | `/tracking/obstacles`, `/opponent_prediction/obstacles_pred` | detections, prediction |
//! | `/lap_data`, `/pitwall/events` | laps, collisions |
//! | `/global_waypoints` + `ot_sectors_yaml` | track and OT sectors (static) |
//! | `/map` | occupancy map (static) |
//! | `/scan` (`scan_hz` > 0 only), `/tf_static` | scan in the base frame, `scan_beams` sectors over 360° |
//!
//! g-forces: body-frame `ax = dvx/dt − vy·r`, `ay = dvy/dt + vx·r` from odometry, low-pass
//! filtered (τ = 0.1 s). Timestamps are this machine's ROS clock (system time unless
//! `use_sim_time`), which the viewer maps to its own clock with pings.
//!
//! Parameters: `bind` (`0.0.0.0:7400`), `car`, `token`, `telemetry_needs_token`,
//! `allow_commands` (list or comma string), `initial_pose_max_speed` (0.3 m/s),
//! `max_clients`, `car_hz` (50), `stack_hz` (10), `obstacles_hz` (10), `scan_hz` (0 = off),
//! `scan_beams` (360), `scan_topic`, `base_frame` (base_link), `record` (`.urtel` path, empty = off),
//! `ot_sectors_yaml`, `map`.

use futures::executor::LocalPool;
use r2r::ackermann_msgs::msg::AckermannDriveStamped;
use r2r::geometry_msgs::msg::PoseWithCovarianceStamped;
use r2r::nav_msgs::msg::{OccupancyGrid, Odometry};
use r2r::sensor_msgs::msg::LaserScan;
use r2r::std_msgs::msg::Header;
use r2r::std_msgs::msg::String as StringMsg;
use r2r::ur_msgs::msg::{
    BehaviorStrategy, LapData, OTWpntArray, ObstacleArray, PredictionArray, WpntArray,
};
use r2r::QosProfile;
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_core::{FrenetConverter, Wpnt};
use unicorn_nodes::node_util::{bool_or, f64_or, i64_or, on_msg, on_timer, str_or};
use unicorn_nodes::{
    convert, latched_qos, params_to_yaml, quat_from_yaw, spin, yaw_from_quat, NodeResult,
};
use ur_telemetry::server::{Rates, Server, ServerConfig};
use ur_telemetry::{
    decimate, sector, AccelEstimator, CarState, Command, Event, MapImage, Meta, Msg, Obstacles,
    Scan, Sector, StackState, Track,
};

#[derive(Default)]
struct Car {
    odom: Option<(f64, f64, f64, f64, f64, f64)>,
    s: f64,
    d: f64,
    cmd: (f64, f64),
    /// Arrival of the last controller command: an old one is shown as 0 (no command), not held.
    cmd_at: Option<std::time::Instant>,
    applied_steer: f64,
    accel: AccelEstimator,
}

struct State {
    map: String,
    ot_yaml: Option<String>,
    raceline: Vec<Wpnt>,
    conv: Option<FrenetConverter>,
    ego: Car,
    opp: Car,
    state: String,
    local: Vec<Wpnt>,
    avoid: Vec<[f32; 2]>,
    avoid_static: Vec<[f32; 2]>,
    recovery: Vec<[f32; 2]>,
    dets: Vec<[f32; 4]>,
    pred: Vec<[f32; 2]>,
    /// Planned roll-out of a zoo driver (`/pitwall/ego_pred`, `zoo_driver` only).
    ego_pred: Vec<[f32; 2]>,
}

impl State {
    fn target_speed(&self, x: f64, y: f64) -> f32 {
        self.local
            .iter()
            .min_by(|a, b| {
                let da = (a.x_m - x).powi(2) + (a.y_m - y).powi(2);
                let db = (b.x_m - x).powi(2) + (b.y_m - y).powi(2);
                da.total_cmp(&db)
            })
            .map_or(f32::NAN, |w| w.vx_mps as f32)
    }

    fn track(&self) -> Option<Track> {
        let w = &self.raceline;
        if w.len() < 4 {
            return None;
        }
        let raceline: Vec<[f32; 4]> = w
            .iter()
            .map(|p| [p.x_m as f32, p.y_m as f32, p.s_m as f32, p.vx_mps as f32])
            .collect();
        let side = |left: bool| -> Vec<[f32; 2]> {
            w.iter()
                .map(|p| {
                    let (s, c) = p.psi_rad.sin_cos();
                    let dd = if left { p.d_left } else { -p.d_right };
                    [(p.x_m - s * dd) as f32, (p.y_m + c * dd) as f32]
                })
                .collect()
        };
        let mut sectors = Vec::new();
        if let Some(text) = self
            .ot_yaml
            .as_ref()
            .and_then(|p| std::fs::read_to_string(p).ok())
        {
            if let Ok(doc) = serde_yaml::from_str::<serde_yaml::Value>(&text) {
                if let Some(m) = doc
                    .get("ot_sector_tuner")
                    .and_then(|n| n.get("ros__parameters"))
                    .and_then(|n| n.as_mapping())
                {
                    for (k, v) in m {
                        if !k
                            .as_str()
                            .is_some_and(|k| k.starts_with("Overtaking_sector"))
                        {
                            continue;
                        }
                        let (Some(a), Some(b)) = (
                            v.get("start").and_then(|x| x.as_i64()),
                            v.get("end").and_then(|x| x.as_i64()),
                        ) else {
                            continue;
                        };
                        let s = |i: i64| w[(i.max(0) as usize).min(w.len() - 1)].s_m as f32;
                        let flag = v.get("ot_flag").and_then(|x| x.as_bool()).unwrap_or(false);
                        sectors.push(Sector {
                            s0: s(a),
                            s1: s(b),
                            kind: sector::OVERTAKE,
                            flag,
                        });
                    }
                }
            }
        }
        sectors.sort_by(|a, b| a.s0.total_cmp(&b.s0));
        Some(Track {
            name: self.map.clone(),
            raceline: decimate(&raceline, 1000),
            left: decimate(&side(true), 600),
            right: decimate(&side(false), 600),
            length: w[w.len() - 1].s_m as f32,
            sectors,
            boxes: Vec::new(),
        })
    }

    fn car_msg(&mut self, opp: bool, t: f64) -> Option<Msg> {
        let (x, y, yaw, vx, vy, r) = if opp { self.opp.odom? } else { self.ego.odom? };
        let tgt = if opp {
            f32::NAN
        } else {
            self.target_speed(x, y)
        };
        let (s, d) = if opp {
            self.conv
                .as_ref()
                .map_or((0.0, 0.0), |c| c.get_frenet(x, y))
        } else {
            (self.ego.s, self.ego.d)
        };
        let c = if opp { &mut self.opp } else { &mut self.ego };
        let (ax, ay) = c.accel.update(t, vx, vy, r);
        let stale = !opp && c.cmd_at.map_or(true, |at| at.elapsed().as_secs_f64() > 0.5);
        let cmd = if stale { (0.0, 0.0) } else { c.cmd };
        Some(Msg::Car(CarState {
            t,
            car: if opp { "opp".into() } else { "ego".into() },
            x: x as f32,
            y: y as f32,
            yaw: yaw as f32,
            vx: vx as f32,
            vy: vy as f32,
            r: r as f32,
            ax: ax as f32,
            ay: ay as f32,
            steer: c.applied_steer as f32,
            cmd_steer: cmd.0 as f32,
            cmd_speed: cmd.1 as f32,
            target_speed: tgt,
            s: s as f32,
            d: d as f32,
        }))
    }
}

fn xy(w: &[r2r::ur_msgs::msg::Wpnt]) -> Vec<[f32; 2]> {
    decimate(
        &w.iter()
            .map(|p| [p.x_m as f32, p.y_m as f32])
            .collect::<Vec<_>>(),
        60,
    )
}

fn odom_tuple(m: &Odometry) -> (f64, f64, f64, f64, f64, f64) {
    let p = &m.pose.pose;
    let v = &m.twist.twist;
    (
        p.position.x,
        p.position.y,
        yaw_from_quat(&p.orientation),
        v.linear.x,
        v.linear.y,
        v.angular.z,
    )
}

/// `allow_commands` as a YAML list or a comma-separated string.
fn str_list(y: &serde_yaml::Value, key: &str) -> Vec<String> {
    match y.get(key) {
        Some(serde_yaml::Value::Sequence(v)) => v
            .iter()
            .filter_map(|x| x.as_str().map(str::to_string))
            .collect(),
        Some(serde_yaml::Value::String(s)) => s
            .split(',')
            .map(|x| x.trim().to_string())
            .filter(|x| !x.is_empty())
            .collect(),
        _ => Vec::new(),
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "pitwall_bridge", "")?;
    let y = params_to_yaml(&node);
    let map = str_or(&y, "map", "");
    let allow = str_list(&y, "allow_commands");
    let max_v = f64_or(&y, "initial_pose_max_speed", 0.3);
    let scan_hz = f64_or(&y, "scan_hz", 0.0);
    let scan_beams = i64_or(&y, "scan_beams", 360).max(8) as usize;
    let record = Some(str_or(&y, "record", ""))
        .filter(|s| !s.is_empty())
        .map(std::path::PathBuf::from);
    let cfg = ServerConfig {
        bind: str_or(
            &y,
            "bind",
            &format!("0.0.0.0:{}", ur_telemetry::DEFAULT_PORT),
        ),
        car: str_or(&y, "car", "ego"),
        token: str_or(&y, "token", ""),
        telemetry_needs_token: bool_or(&y, "telemetry_needs_token", false),
        allow_commands: allow.clone(),
        max_clients: i64_or(&y, "max_clients", 8).max(1) as usize,
        rates: Rates {
            car: f64_or(&y, "car_hz", 50.0),
            stack: f64_or(&y, "stack_hz", 10.0),
            obstacles: f64_or(&y, "obstacles_hz", 10.0),
            scan: scan_hz,
        },
        record: record.clone(),
        ..Default::default()
    };
    eprintln!(
        "[pitwall] serving on {} (commands: {}, token {}, telemetry {}, record {})",
        cfg.bind,
        if allow.is_empty() {
            "off".to_string()
        } else {
            allow.join(",")
        },
        if cfg.token.is_empty() { "unset" } else { "set" },
        if cfg.telemetry_needs_token {
            "token only"
        } else {
            "open"
        },
        record
            .as_ref()
            .map_or("off".to_string(), |p| p.display().to_string()),
    );
    let (server, cmd_rx) = Server::start(cfg.clone())?;
    let server = Rc::new(server);
    server.publish(&Msg::Meta(Meta {
        source: "ros".into(),
        label: format!("live · {} · {}", cfg.car, map),
        info: serde_json::json!({"map": map, "bind": cfg.bind, "commands": allow}).to_string(),
    }));
    // The only publisher of this node, and only when the command is enabled.
    let pose_pub = if allow.iter().any(|c| c == "initial_pose") {
        Some(node.create_publisher::<PoseWithCovarianceStamped>(
            "/initialpose",
            QosProfile::default().keep_last(1),
        )?)
    } else {
        None
    };
    let st = Rc::new(RefCell::new(State {
        map,
        ot_yaml: Some(str_or(&y, "ot_sectors_yaml", "")).filter(|s| !s.is_empty()),
        raceline: Vec::new(),
        conv: None,
        ego: Car {
            accel: AccelEstimator::new(0.1),
            ..Default::default()
        },
        opp: Car {
            accel: AccelEstimator::new(0.1),
            ..Default::default()
        },
        state: String::new(),
        local: Vec::new(),
        avoid: Vec::new(),
        avoid_static: Vec::new(),
        recovery: Vec::new(),
        dets: Vec::new(),
        pred: Vec::new(),
        ego_pred: Vec::new(),
    }));
    let clock = Rc::new(RefCell::new(r2r::Clock::create(r2r::ClockType::RosTime)?));
    let now = {
        let c = clock.clone();
        move || c.borrow_mut().get_now().map_or(0.0, |d| d.as_secs_f64())
    };
    let q = QosProfile::default;
    let pool = LocalPool::new();
    let sp = pool.spawner();

    for (topic, opp) in [("/car_state/odom", false), ("/opp_racecar/odom", true)] {
        let (s, now, srv) = (st.clone(), now.clone(), server.clone());
        on_msg::<Odometry, _>(&mut node, &sp, topic, q(), move |m| {
            let mut s = s.borrow_mut();
            let t = now();
            let c = if opp { &mut s.opp } else { &mut s.ego };
            c.odom = Some(odom_tuple(&m));
            // Every message feeds the g estimate; the server rate-limits what is sent.
            if let Some(msg) = s.car_msg(opp, t) {
                srv.publish(&msg);
            }
        })?;
    }
    let s = st.clone();
    on_msg::<Odometry, _>(&mut node, &sp, "/car_state/odom_frenet", q(), move |m| {
        let mut s = s.borrow_mut();
        s.ego.s = m.pose.pose.position.x;
        s.ego.d = m.pose.pose.position.y;
    })?;
    for (topic, which) in [
        ("/vesc/high_level/ackermann_cmd", 0),
        ("/vesc/ackermann_cmd", 1),
        ("/opp_drive", 2),
    ] {
        let s = st.clone();
        on_msg::<AckermannDriveStamped, _>(&mut node, &sp, topic, q(), move |m| {
            let mut s = s.borrow_mut();
            let (a, v) = (f64::from(m.drive.steering_angle), f64::from(m.drive.speed));
            match which {
                0 => {
                    s.ego.cmd = (a, v);
                    s.ego.cmd_at = Some(std::time::Instant::now());
                }
                1 => s.ego.applied_steer = a,
                _ => {
                    s.opp.cmd = (a, v);
                    s.opp.applied_steer = a;
                }
            }
        })?;
    }
    let s = st.clone();
    on_msg::<BehaviorStrategy, _>(&mut node, &sp, "/behavior_strategy", q(), move |m| {
        let mut s = s.borrow_mut();
        s.state = m.state.clone();
        s.local = convert::wpnts_from(&m.local_wpnts);
    })?;
    for (topic, which) in [
        ("/planner/avoidance/otwpnts", 0),
        ("/planner/avoidance/static_otwpnts", 1),
    ] {
        let s = st.clone();
        on_msg::<OTWpntArray, _>(&mut node, &sp, topic, q(), move |m| {
            let mut s = s.borrow_mut();
            if which == 0 {
                s.avoid = xy(&m.wpnts);
            } else {
                s.avoid_static = xy(&m.wpnts);
            }
        })?;
    }
    let s = st.clone();
    on_msg::<WpntArray, _>(&mut node, &sp, "/planner/recovery/wpnts", q(), move |m| {
        s.borrow_mut().recovery = xy(&m.wpnts);
    })?;
    let s = st.clone();
    on_msg::<ObstacleArray, _>(&mut node, &sp, "/tracking/obstacles", q(), move |m| {
        s.borrow_mut().dets = m
            .obstacles
            .iter()
            .map(|o| {
                [
                    o.x_m as f32,
                    o.y_m as f32,
                    o.size as f32,
                    if o.is_static { 1.0 } else { 0.0 },
                ]
            })
            .collect();
    })?;
    let s = st.clone();
    on_msg::<PredictionArray, _>(
        &mut node,
        &sp,
        "/opponent_prediction/obstacles_pred",
        q(),
        move |m| {
            s.borrow_mut().pred = m
                .predictions
                .iter()
                .map(|p| [p.pred_x as f32, p.pred_y as f32])
                .collect();
        },
    )?;
    let (s, srv) = (st.clone(), server.clone());
    on_msg::<WpntArray, _>(&mut node, &sp, "/global_waypoints", q(), move |m| {
        let mut s = s.borrow_mut();
        let same = s.raceline.len() == m.wpnts.len()
            && s.raceline
                .last()
                .zip(m.wpnts.last())
                .is_some_and(|(a, b)| a.s_m == b.s_m);
        if same {
            return;
        }
        s.raceline = convert::wpnts_from(&m.wpnts);
        let xs: Vec<f64> = s.raceline.iter().map(|w| w.x_m).collect();
        let ys: Vec<f64> = s.raceline.iter().map(|w| w.y_m).collect();
        s.conv = FrenetConverter::new(&xs, &ys, None).ok();
        if let Some(t) = s.track() {
            srv.publish(&Msg::Track(t));
        }
    })?;
    let srv = server.clone();
    on_msg::<OccupancyGrid, _>(&mut node, &sp, "/map", latched_qos(), move |m| {
        let cells: Vec<u8> = m
            .data
            .iter()
            .map(|&v| if v < 0 { 255 } else { v.min(100) as u8 })
            .collect();
        let o = &m.info.origin;
        let img = MapImage::encode(
            m.info.resolution,
            [
                o.position.x as f32,
                o.position.y as f32,
                yaw_from_quat(&o.orientation) as f32,
            ],
            m.info.width,
            m.info.height,
            &cells,
        );
        eprintln!(
            "[pitwall] map {}x{} → {} runs",
            m.info.width,
            m.info.height,
            img.rle.len()
        );
        srv.publish(&Msg::Map(img));
    })?;
    if scan_hz > 0.0 {
        // The scan is sent in the car's base frame (what the viewer draws at the car's pose):
        // each point is moved by the static TF base_frame -> scan frame (one hop, from
        // /tf_static), then binned into `scan_beams` equal sectors over 360° (nearest point).
        let topic = str_or(&y, "scan_topic", "/scan");
        let base = str_or(&y, "base_frame", "base_link");
        let mounts: Rc<RefCell<std::collections::HashMap<String, (f32, f32, f32)>>> = Rc::default();
        let mt = mounts.clone();
        let b = base.clone();
        on_msg::<r2r::tf2_msgs::msg::TFMessage, _>(&mut node, &sp, "/tf_static", latched_qos(), move |m| {
            for t in &m.transforms {
                if t.header.frame_id.trim_start_matches('/') == b {
                    let q = &t.transform.rotation;
                    let yaw = (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                    let v = &t.transform.translation;
                    mt.borrow_mut().insert(t.child_frame_id.trim_start_matches('/').to_string(), (v.x as f32, v.y as f32, yaw as f32));
                }
            }
        })?;
        let (srv, nw) = (server.clone(), now.clone());
        let warned = Rc::new(std::cell::Cell::new(false));
        on_msg::<LaserScan, _>(
            &mut node,
            &sp,
            &topic,
            unicorn_nodes::sensor_qos(),
            move |m| {
                if m.ranges.is_empty() {
                    return;
                }
                let frame = m.header.frame_id.trim_start_matches('/');
                let (ox, oy, oyaw) = if frame == base || frame.is_empty() {
                    (0.0, 0.0, 0.0)
                } else if let Some(&o) = mounts.borrow().get(frame) {
                    o
                } else {
                    if !warned.replace(true) {
                        eprintln!("[pitwall] no static TF {base} -> {frame} yet: scan drawn as if the laser were at {base}");
                    }
                    (0.0, 0.0, 0.0)
                };
                let inc = std::f32::consts::TAU / scan_beams as f32;
                let mut bins = vec![u16::MAX; scan_beams];
                let (c, s) = (oyaw.cos(), oyaw.sin());
                for (i, &r) in m.ranges.iter().enumerate() {
                    if !(r.is_finite() && r > m.range_min.max(0.01) && r < m.range_max) {
                        continue;
                    }
                    let a = m.angle_min + i as f32 * m.angle_increment;
                    let (lx, ly) = (r * a.cos(), r * a.sin());
                    let (bx, by) = (ox + c * lx - s * ly, oy + s * lx + c * ly);
                    let k = (((by.atan2(bx) + std::f32::consts::PI) / inc) as usize).min(scan_beams - 1);
                    let mm = (bx.hypot(by) * 1000.0).min(65534.0) as u16;
                    bins[k] = bins[k].min(mm);
                }
                let ranges_mm = bins.into_iter().map(|v| if v == u16::MAX { 0 } else { v }).collect();
                srv.publish(&Msg::Scan(Scan {
                    t: nw(),
                    car: "ego".into(),
                    angle_min: -std::f32::consts::PI + inc / 2.0,
                    angle_inc: inc,
                    ranges_mm,
                }));
            },
        )?;
    }
    // Zoo drivers (`zoo_driver`): planned roll-out and metrics.
    let s = st.clone();
    on_msg::<WpntArray, _>(&mut node, &sp, "/pitwall/ego_pred", q(), move |m| {
        s.borrow_mut().ego_pred = xy(&m.wpnts);
    })?;
    let (srv, nw) = (server.clone(), now.clone());
    on_msg::<StringMsg, _>(
        &mut node,
        &sp,
        "/pitwall/metrics",
        QosProfile::default().keep_last(20),
        move |m| {
            if let Ok(values) = serde_json::from_str::<Vec<(String, f32)>>(&m.data) {
                srv.publish(&Msg::Metrics(ur_telemetry::Metrics {
                    t: nw(),
                    car: "ego".into(),
                    values,
                }));
            }
        },
    )?;
    let (srv, nw) = (server.clone(), now.clone());
    on_msg::<LapData, _>(&mut node, &sp, "/lap_data", q(), move |m| {
        srv.publish(&Msg::Event(Event {
            t: nw(),
            car: "ego".into(),
            kind: "lap".into(),
            text: format!("lap {}", m.lap_count),
            value: Some(m.lap_time),
        }));
    })?;
    let (srv, nw) = (server.clone(), now.clone());
    on_msg::<StringMsg, _>(
        &mut node,
        &sp,
        "/pitwall/events",
        QosProfile::default().keep_last(50),
        move |m| {
            let low = m.data.to_lowercase();
            let kind = if low.starts_with("safety filter") {
                "filter"
            } else if low.contains("collision") {
                "collision"
            } else if low.contains("respawn") {
                "respawn"
            } else {
                "info"
            };
            srv.publish(&Msg::Event(Event {
                t: nw(),
                car: "ego".into(),
                kind: kind.into(),
                text: m.data.clone(),
                value: None,
            }));
        },
    )?;

    // Stack and obstacle frames at 10 Hz (the server rate-limits again), commands at 20 Hz,
    // a log line every 30 s.
    let (s, nw, srv) = (st.clone(), now.clone(), server.clone());
    let mut tick = 0u64;
    on_timer(&mut node, &sp, Duration::from_millis(50), move || {
        tick += 1;
        let t = nw();
        while let Ok(c) = cmd_rx.try_recv() {
            let s = s.borrow();
            let speed = s.ego.odom.map(|o| o.3.hypot(o.4));
            let (ok, msg) = match (&c.cmd, &pose_pub) {
                (_, None) => (false, "initial_pose is not enabled on the car".to_string()),
                (Command::SetInitialPose { .. }, _) if speed.is_none() => (
                    false,
                    "no odometry yet: cannot check that the car is stopped".to_string(),
                ),
                (Command::SetInitialPose { .. }, _) if speed.unwrap_or(0.0) > max_v => (
                    false,
                    format!(
                        "car is moving ({:.2} m/s > {max_v:.2} m/s): stop it first",
                        speed.unwrap_or(0.0)
                    ),
                ),
                (Command::SetInitialPose { x, y, yaw, cov }, Some(p)) => {
                    let mut m = PoseWithCovarianceStamped {
                        header: Header {
                            stamp: convert::stamp_of(t),
                            frame_id: "map".into(),
                        },
                        ..Default::default()
                    };
                    m.pose.pose.position.x = f64::from(*x);
                    m.pose.pose.position.y = f64::from(*y);
                    m.pose.pose.orientation = quat_from_yaw(f64::from(*yaw));
                    m.pose.covariance = vec![0.0; 36];
                    m.pose.covariance[0] = f64::from(cov[0]);
                    m.pose.covariance[7] = f64::from(cov[1]);
                    m.pose.covariance[35] = f64::from(cov[2]);
                    match p.publish(&m) {
                        Ok(()) => (
                            true,
                            format!(
                                "published /initialpose x={x:.2} y={y:.2} yaw={:.1}°",
                                yaw.to_degrees()
                            ),
                        ),
                        Err(e) => (false, format!("publish failed: {e}")),
                    }
                }
                // ur-pit v2 commands (channels, car-side recording) belong to ur_pit_bridge; this v1 bridge refuses them.
                (_, Some(_)) => (false, "not supported by this bridge (use ur-pit's ur_pit_bridge)".to_string()),
            };
            srv.ack(&c, ok, &msg);
        }
        if tick % 2 != 0 {
            return;
        }
        let s = s.borrow();
        if tick % 600 == 0 {
            let x = srv.stats();
            eprintln!(
                "[pitwall] viewers {} · published {} · rate-limited {} · per viewer (sent, dropped) {:?}",
                x.clients, x.published, x.rate_limited, x.per_client
            );
        }
        if s.ego.odom.is_none() {
            return;
        }
        let local = decimate(
            &s.local
                .iter()
                .map(|w| [w.x_m as f32, w.y_m as f32, w.vx_mps as f32])
                .collect::<Vec<_>>(),
            60,
        );
        let avoid = if s.avoid.is_empty() {
            s.avoid_static.clone()
        } else {
            s.avoid.clone()
        };
        srv.publish(&Msg::Stack(StackState {
            t,
            car: "ego".into(),
            state: s.state.clone(),
            local,
            avoid,
            recovery: s.recovery.clone(),
            pred: decimate(&s.pred, 40),
            ego_pred: s.ego_pred.clone(),
        }));
        srv.publish(&Msg::Obstacles(Obstacles {
            t,
            car: "ego".into(),
            dets: s.dets.clone(),
        }));
    })?;
    spin(node, pool)
}
