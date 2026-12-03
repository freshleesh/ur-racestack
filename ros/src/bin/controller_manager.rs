//! ROS 2 node for `unicorn_control`. Replaces `controller/controller_manager.py`:
//! same topics, same parameter file, same 50 Hz loop.
//!
//! Input freshness: if `/car_state/odom`, `/car_state/odom_frenet` or `/behavior_strategy` (and `/scan` in
//! FTGONLY) has not arrived for `max_input_age` seconds (default 0.2; 0 disables), it publishes a zero
//! command instead of steering on the last message, and logs once when that starts and when it ends.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::ackermann_msgs::msg::AckermannDriveStamped;
use r2r::geometry_msgs::msg::Point;
use r2r::nav_msgs::msg::Odometry;
use r2r::sensor_msgs::msg::{Imu, LaserScan};
use r2r::std_msgs::msg::{Bool as BoolMsg, Header};
use r2r::ur_msgs::msg::{BehaviorStrategy, WpntArray};
use r2r::visualization_msgs::msg::Marker;
use r2r::{Clock, ClockType, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_control::l1::{ControlInput, L1Controller, L1Params, LocalWaypoint, Opponent, State};
use unicorn_control::freshness::{Freshness, Input, Transition, REQUIRED_FTG, REQUIRED_TRACKING};
use unicorn_control::{Ftg, FtgParams};
use unicorn_core::FrenetConverter;
use unicorn_nodes::{
    params_arc_to_yaml, params_to_yaml, sensor_qos, spin, stamp_from, wpnt_from_msg, yaw_from_quat, NodeResult,
};

const LOOP_RATE: f64 = 50.0;
const DEFAULT_MAX_INPUT_AGE: f64 = 0.2;

fn max_input_age(y: &serde_yaml::Value) -> f64 {
    y.get("max_input_age")
        .and_then(serde_yaml::Value::as_f64)
        .unwrap_or(DEFAULT_MAX_INPUT_AGE)
}

/// Seconds on the node's clock (ROS time, so it follows the simulator clock).
fn now_s(clock: &mut Clock) -> Option<f64> {
    clock.get_now().ok().map(|d| d.as_secs_f64())
}

/// Records the receive time of `input` on its own clock.
fn mark(fresh: &RefCell<Freshness>, clock: &mut Clock, input: Input) {
    if let Some(t) = now_s(clock) {
        fresh.borrow_mut().mark(input, t);
    }
}

#[derive(Default)]
struct Inputs {
    speed_now: f64,
    yaw_rate: f64,
    pose: Option<[f64; 3]>,
    frenet: Option<[f64; 4]>,
    acc_now: [f64; 10],
    waypoints: Option<Vec<LocalWaypoint>>,
    state: String,
    opponent: Option<Opponent>,
    scan: Option<LaserScan>,
}

struct Controller {
    l1: L1Controller,
    track_length: f64,
}

fn ftg_params(y: &serde_yaml::Value) -> FtgParams {
    let f = |key: &str, default: f64| {
        y.get(key)
            .and_then(serde_yaml::Value::as_f64)
            .unwrap_or(default)
    };
    let d = FtgParams::default();
    FtgParams {
        max_lidar_dist: f("ftg_max_lidar_dist", d.max_lidar_dist),
        max_speed: f("ftg_max_speed", d.max_speed),
        track_width: f("ftg_track_width", d.track_width),
        front_fov_deg: f("ftg_front_fov_deg", d.front_fov_deg),
        smooth_deg: f("ftg_smooth_deg", d.smooth_deg),
        disp_thresh: f("ftg_disp_thresh", d.disp_thresh),
        bubble_m: f("ftg_bubble_m", d.bubble_m),
        steer_ema: f("ftg_steer_ema", d.steer_ema),
        max_steer: f("ftg_max_steer", d.max_steer),
        speed_scale: d.speed_scale,
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "controller_manager", "")?;
    let yaml = params_to_yaml(&node);
    let params: L1Params = serde_yaml::from_value(yaml.clone())?;
    let drive_topic = yaml
        .get("drive_topic")
        .and_then(serde_yaml::Value::as_str)
        .unwrap_or("/vesc/high_level/ackermann_cmd")
        .to_owned();
    let logger = node.logger().to_owned();

    let inputs = Rc::new(RefCell::new(Inputs::default()));
    let controller: Rc<RefCell<Option<Controller>>> = Rc::new(RefCell::new(None));
    let ftg = Rc::new(RefCell::new(Ftg::new(ftg_params(&yaml))));
    // Live tuning (ur-pit Params, `ros2 param set`): every accepted change re-reads all parameters and
    // replaces the L1 and FTG parameters; the controllers keep their internal state.
    let live_params = Rc::new(RefCell::new(params));
    let node_params = node.params.clone();
    let fresh = Rc::new(RefCell::new(Freshness::new(max_input_age(&yaml))));
    r2r::log_info!(&logger, "max_input_age {} s (0 = no input freshness check)", fresh.borrow().max_age);

    let drive_pub =
        node.create_publisher::<AckermannDriveStamped>(&drive_topic, QosProfile::default())?;
    let lookahead_pub =
        node.create_publisher::<Marker>("lookahead_point", QosProfile::default())?;
    let l1_pub = node.create_publisher::<Point>("l1_distance", QosProfile::default())?;

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let (param_future, mut param_events) = node.make_parameter_handler()?;
    spawner.spawn_local(param_future)?;
    let (lp, c, f, log) = (live_params.clone(), controller.clone(), ftg.clone(), logger.clone());
    let fr = fresh.clone();
    spawner.spawn_local(async move {
        while let Some((name, _)) = param_events.next().await {
            let yaml = params_arc_to_yaml(&node_params);
            match serde_yaml::from_value::<L1Params>(yaml.clone()) {
                Ok(p) => {
                    if let Some(ctl) = c.borrow_mut().as_mut() {
                        ctl.l1.params = p.clone();
                    }
                    *lp.borrow_mut() = p;
                    f.borrow_mut().params = ftg_params(&yaml);
                    fr.borrow_mut().max_age = max_input_age(&yaml);
                    r2r::log_info!(&log, "parameter {name} applied");
                }
                Err(e) => r2r::log_error!(&log, "parameter {name} not applied: {e}"),
            }
        }
    })?;

    let mut sub =
        node.subscribe::<BehaviorStrategy>("/behavior_strategy", QosProfile::default())?;
    let (i, fr) = (inputs.clone(), fresh.clone());
    let mut clk = Clock::create(ClockType::RosTime)?;
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            mark(&fr, &mut clk, Input::Behavior);
            let mut s = i.borrow_mut();
            s.opponent = m.trailing_targets.first().map(|o| Opponent {
                s: o.s_center,
                d: o.d_center,
                vs: o.vs,
                is_static: o.is_static,
                is_visible: o.is_visible,
            });
            s.waypoints = Some(
                m.local_wpnts
                    .iter()
                    .map(|w| LocalWaypoint::from(&wpnt_from_msg(w)))
                    .collect(),
            );
            s.state = m.state;
        }
    })?;

    let mut sub = node.subscribe::<Odometry>("/car_state/odom", QosProfile::default())?;
    let (i, fr) = (inputs.clone(), fresh.clone());
    let mut clk = Clock::create(ClockType::RosTime)?;
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            mark(&fr, &mut clk, Input::Odom);
            let mut s = i.borrow_mut();
            s.speed_now = m.twist.twist.linear.x;
            let p = &m.pose.pose;
            s.pose = Some([p.position.x, p.position.y, yaw_from_quat(&p.orientation)]);
        }
    })?;

    let mut sub = node.subscribe::<Imu>("/imu/data", QosProfile::default())?;
    let i = inputs.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let mut s = i.borrow_mut();
            s.acc_now.copy_within(0..9, 1);
            // The VESC IMU is mounted rotated by 90 degrees, as noted in the original.
            s.acc_now[0] = -m.linear_acceleration.x;
            s.yaw_rate = -m.angular_velocity.z;
        }
    })?;

    let mut sub = node.subscribe::<Odometry>("/car_state/odom_frenet", QosProfile::default())?;
    let (i, fr) = (inputs.clone(), fresh.clone());
    let mut clk = Clock::create(ClockType::RosTime)?;
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            mark(&fr, &mut clk, Input::Frenet);
            let (p, t) = (&m.pose.pose.position, &m.twist.twist.linear);
            i.borrow_mut().frenet = Some([p.x, p.y, t.x, t.y]);
        }
    })?;

    let mut sub = node.subscribe::<LaserScan>("/scan", sensor_qos())?;
    let (i, fr) = (inputs.clone(), fresh.clone());
    let mut clk = Clock::create(ClockType::RosTime)?;
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            mark(&fr, &mut clk, Input::Scan);
            i.borrow_mut().scan = Some(m);
        }
    })?;

    let mut sub = node.subscribe::<BoolMsg>("/save_start_traj", QosProfile::default())?;
    let c = controller.clone();
    spawner.spawn_local(async move {
        while sub.next().await.is_some() {
            if let Some(ctl) = c.borrow_mut().as_mut() {
                ctl.l1.request_boost();
            }
        }
    })?;

    // Must stay volatile: `global_republisher` publishes volatile every 2 s, and a
    // transient-local subscription would not match it, so waypoints would never arrive.
    let mut sub = node.subscribe::<WpntArray>("/global_waypoints", QosProfile::default())?;
    let (c, lp) = (controller.clone(), live_params.clone());
    let log = logger.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let mut slot = c.borrow_mut();
            if slot.is_some() || m.wpnts.len() < 2 {
                continue;
            }
            let xs: Vec<f64> = m.wpnts.iter().map(|w| w.x_m).collect();
            let ys: Vec<f64> = m.wpnts.iter().map(|w| w.y_m).collect();
            match FrenetConverter::new(&xs, &ys, None) {
                Ok(conv) => {
                    *slot = Some(Controller {
                        l1: L1Controller::new(lp.borrow().clone(), conv),
                        track_length: m.wpnts[m.wpnts.len() - 1].s_m,
                    });
                    r2r::log_info!(&log, "initialized FrenetConverter + Controller. Ready!");
                }
                Err(e) => r2r::log_error!(&log, "rejected /global_waypoints: {e}"),
            }
        }
    })?;

    let mut timer = node.create_wall_timer(Duration::from_secs_f64(1.0 / LOOP_RATE))?;
    let (i, c, fresh) = (inputs, controller, fresh);
    let mut clock = Clock::create(ClockType::RosTime)?;
    spawner.spawn_local(async move {
        while timer.tick().await.is_ok() {
            let now = match clock.get_now() {
                Ok(d) => d,
                Err(e) => {
                    r2r::log_error!(&logger, "clock read failed: {e}");
                    continue;
                }
            };
            let stamp = stamp_from(now);
            let s = i.borrow_mut();
            let mut c = c.borrow_mut();
            let (Some(ctl), Some(wps), Some(pose), Some(frenet)) =
                (c.as_mut(), s.waypoints.clone(), s.pose, s.frenet)
            else {
                continue;
            };

            let ftg_only = s.state == "FTGONLY";
            let required = if ftg_only { REQUIRED_FTG } else { REQUIRED_TRACKING };
            let (stale, transition) = fresh.borrow_mut().check(required, now.as_secs_f64());
            match transition {
                Transition::BecameStale(st) => {
                    r2r::log_error!(&logger, "{st}: commanding zero until it is back. STOPPING!!")
                }
                Transition::Recovered => r2r::log_warn!(&logger, "inputs fresh again: control resumes"),
                Transition::None => {}
            }

            let (speed, steering) = if stale.is_some() {
                (0.0, 0.0)
            } else if !ftg_only {
                let input = ControlInput {
                    state: State::from_name(&s.state),
                    pose,
                    waypoints: &wps,
                    speed_now: s.speed_now,
                    yaw_rate: s.yaw_rate,
                    opponent: s.opponent,
                    frenet,
                    acc_now: s.acc_now,
                    track_length: ctl.track_length,
                };
                let out = match ctl.l1.step(&input) {
                    Ok(out) => out,
                    Err(e) => {
                        r2r::log_warn!(&logger, "{e}");
                        continue;
                    }
                };
                let w = ctl.l1.warnings;
                if w.non_finite_speed || w.non_finite_steer {
                    r2r::log_warn!(
                        &logger,
                        "non-finite command held at last valid value: {w:?}"
                    );
                }
                let mut marker = Marker {
                    header: Header {
                        stamp: stamp.clone(),
                        frame_id: "map".into(),
                    },
                    type_: 2,
                    id: 100,
                    ..Default::default()
                };
                marker.scale.x = 0.35;
                marker.scale.y = 0.35;
                marker.scale.z = 0.35;
                marker.color.r = 1.0;
                marker.color.a = 1.0;
                marker.pose.position.x = out.l1_point[0];
                marker.pose.position.y = out.l1_point[1];
                marker.pose.orientation.w = 1.0;
                let _ = lookahead_pub.publish(&marker);
                let _ = l1_pub.publish(&Point {
                    x: out.idx_nearest_waypoint as f64,
                    y: out.l1_distance,
                    z: out.curvature_waypoints,
                });

                (out.speed, out.steering_angle)
            } else {
                let Some(scan) = s.scan.as_ref() else {
                    continue;
                };
                let ranges: Vec<f64> = scan.ranges.iter().map(|&r| f64::from(r)).collect();
                let (v, steer) = ftg.borrow_mut().process(
                    &ranges,
                    f64::from(scan.angle_min),
                    f64::from(scan.angle_increment),
                );
                r2r::log_warn!(&logger, "FTGONLY!!!");
                (v, steer)
            };

            let mut msg = AckermannDriveStamped {
                header: Header {
                    stamp,
                    frame_id: "base_link".into(),
                },
                ..Default::default()
            };
            msg.drive.steering_angle = steering as f32;
            msg.drive.speed = speed as f32;
            if let Err(e) = drive_pub.publish(&msg) {
                r2r::log_error!(&logger, "publish failed: {e}");
            }
        }
    })?;

    spin(node, pool)
}
