//! ROS 2 node for `unicorn_virtual::bridge::GymBridge`. Replaces `f1tenth_gym_ros/gym_bridge.py`:
//! one timer at `sim_step_hz` steps physics, publishes odometry and TF, and every `scan_decim` ticks
//! the scan with the same stamp.
//!
//! As in the original, the launch argument `publish_tf` is not read unless `fix_publish_tf` is set:
//! by default `map -> base_link` is always published (docs/reports/unicorn-virtual.md, section 5).

use futures::executor::LocalPool;
use r2r::ackermann_msgs::msg::AckermannDriveStamped;
use r2r::geometry_msgs::msg::{PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist};
use r2r::nav_msgs::msg::{OccupancyGrid, Odometry};
use r2r::sensor_msgs::msg::LaserScan;
use r2r::std_msgs::msg::{Bool as BoolMsg, Empty, Float32, Header, String as StringMsg};
use r2r::tf2_msgs::msg::TFMessage;
use r2r::ur_msgs::msg::{ObstacleArray, WpntArray};
use r2r::visualization_msgs::msg::{Marker, MarkerArray};
use r2r::{Clock, ClockType, QosProfile};
use serde_yaml::Value;
use std::cell::RefCell;
use std::path::Path;
use std::rc::Rc;
use std::time::Duration;
use unicorn_nodes::node_util::{bool_or, f64_or, i64_or, now, on_msg, on_timer, str_or};
use unicorn_nodes::{
    convert, latched_qos, params_to_yaml, quat_from_yaw, spin, tf, yaw_from_quat, NodeResult,
};
use unicorn_sim::dynamics::VehicleParams;
use unicorn_virtual::bridge::{AgentObs, BridgeEvent, BridgeParams, GridOut, GymBridge};
use unicorn_virtual::msgs::{MarkerAction, StateMarker};

fn required<'a>(y: &'a Value, key: &str) -> Result<&'a Value, String> {
    y.get(key)
        .ok_or_else(|| format!("missing required parameter '{key}'"))
}

fn required_str(y: &Value, key: &str) -> Result<String, String> {
    required(y, key)?
        .as_str()
        .map(str::to_owned)
        .ok_or_else(|| format!("parameter '{key}' must be a string"))
}

fn required_f64(y: &Value, key: &str) -> Result<f64, String> {
    required(y, key)?
        .as_f64()
        .ok_or_else(|| format!("parameter '{key}' must be a number"))
}

fn state_marker(m: &Marker) -> StateMarker {
    let action = match m.action {
        0 => MarkerAction::Add,
        2 => MarkerAction::Delete,
        3 => MarkerAction::DeleteAll,
        // `Marker.MODIFY` is 0 too. Other values are not defined by the message.
        _ => MarkerAction::Delete,
    };
    StateMarker {
        action,
        id: m.id,
        x: m.pose.position.x,
        y: m.pose.position.y,
        qz: m.pose.orientation.z,
        qw: m.pose.orientation.w,
        scale_x: m.scale.x,
        scale_y: m.scale.y,
    }
}

fn odom_msg(stamp: &r2r::builtin_interfaces::msg::Time, child: &str, o: &AgentObs) -> Odometry {
    let mut m = Odometry {
        header: Header {
            stamp: stamp.clone(),
            frame_id: "map".into(),
        },
        child_frame_id: child.to_owned(),
        ..Default::default()
    };
    m.pose.pose.position.x = o.x;
    m.pose.pose.position.y = o.y;
    m.pose.pose.orientation = quat_from_yaw(o.theta);
    m.twist.twist.linear.x = o.vx;
    m.twist.twist.linear.y = o.vy;
    m.twist.twist.angular.z = o.yaw_rate;
    m
}

fn grid_msg(stamp: &r2r::builtin_interfaces::msg::Time, g: &GridOut) -> OccupancyGrid {
    let mut m = OccupancyGrid {
        header: Header {
            stamp: stamp.clone(),
            frame_id: "map".into(),
        },
        data: g.data.clone(),
        ..Default::default()
    };
    m.info.resolution = g.resolution as f32;
    m.info.width = g.width as u32;
    m.info.height = g.height as u32;
    m.info.origin.position.x = g.origin.0;
    m.info.origin.position.y = g.origin.1;
    m.info.origin.orientation.w = 1.0;
    m
}

fn ns_frame(ns: &str, frame: &str) -> String {
    if ns.is_empty() {
        frame.to_owned()
    } else {
        format!("{ns}/{frame}")
    }
}

fn wheel_tfs(
    out: &mut Vec<TransformStamped>,
    stamp: &r2r::builtin_interfaces::msg::Time,
    ns: &str,
    steer: f64,
) {
    for side in ["left", "right"] {
        out.push(tf::stamped(
            stamp,
            &ns_frame(ns, &format!("front_{side}_hinge")),
            &ns_frame(ns, &format!("front_{side}_wheel")),
            0.0,
            0.0,
            steer,
        ));
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "gym_bridge", "")?;
    let y = params_to_yaml(&node);
    let logger = node.logger().to_owned();

    let num_agent = i64_or(&y, "num_agent", 0);
    let map_path = required_str(&y, "map_path")?;
    let dynamics = required_str(&y, "dynamics")?;
    let text = std::fs::read_to_string(&dynamics)
        .map_err(|e| format!("cannot read dynamics file {dynamics}: {e}"))?;
    let vehicle: VehicleParams =
        serde_yaml::from_str(&text).map_err(|e| format!("bad dynamics file {dynamics}: {e}"))?;
    let backend = str_or(&y, "raycaster_backend", "rm");
    if backend != "rm" {
        return Err(format!("raycaster_backend '{backend}' is not ported; only 'rm' is").into());
    }

    let ego_ns = required_str(&y, "ego_namespace")?;
    let opp_ns = required_str(&y, "opp_namespace")?;
    let scan_fov = required_f64(&y, "scan_fov")?;
    let scan_beams = required(&y, "scan_beams")?
        .as_i64()
        .ok_or("parameter 'scan_beams' must be an integer")?;
    let sim_step_hz = f64_or(&y, "sim_step_hz", 80.0);
    let params = BridgeParams {
        scan_distance_to_base_link: required_f64(&y, "scan_distance_to_base_link")?,
        scan_fov,
        scan_beams: scan_beams as usize,
        map_img_ext: required_str(&y, "map_img_ext")?,
        num_agent,
        sx: required_f64(&y, "sx")?,
        sy: required_f64(&y, "sy")?,
        stheta: required_f64(&y, "stheta")?,
        sx1: required_f64(&y, "sx1")?,
        sy1: required_f64(&y, "sy1")?,
        stheta1: required_f64(&y, "stheta1")?,
        kb_teleop: bool_or(&y, "kb_teleop", false),
        sim_step_hz,
        scan_hz: f64_or(&y, "scan_hz", 40.0),
        use_external_opponent: bool_or(&y, "use_external_opponent", false),
        use_raycaster: bool_or(&y, "use_raycaster", true),
        raycaster_max_range: f64_or(&y, "raycaster_max_range", 10.0),
        raycaster_nan_on_miss: bool_or(&y, "raycaster_nan_on_miss", true),
        raycaster_scan_noise_std: f64_or(&y, "raycaster_scan_noise_std", 0.01),
        gym_scan_noise_std: f64_or(&y, "gym_scan_noise_std", 0.01),
        seed: i64_or(&y, "seed", 12345) as u64,
        vehicle,
        // A launch argument can arrive as the string 'true' or 'false'.
        publish_tf: y
            .get("publish_tf")
            .map_or(true, |v| v.as_bool().unwrap_or(v.as_str() != Some("false"))),
        fix_publish_tf: bool_or(&y, "fix_publish_tf", false),
        fix_dynamic_obstacle_lidar: bool_or(&y, "fix_dynamic_obstacle_lidar", false),
        fix_scan_range_max: bool_or(&y, "fix_scan_range_max", false),
        fix_obstacle_row: bool_or(&y, "fix_obstacle_row", false),
        respawn_after_wall_crash: bool_or(&y, "respawn_after_wall_crash", false),
    };
    let kb_teleop = params.kb_teleop;
    let external = params.use_external_opponent;
    let requested_scan_hz = params.scan_hz;
    let bridge = GymBridge::new(params, Path::new(&map_path))?;
    if (bridge.effective_scan_hz - requested_scan_hz).abs() > 1e-6 {
        r2r::log_warn!(
            &logger,
            "[GymBridge] scan_hz {requested_scan_hz} is not an integer divisor of sim_step_hz {sim_step_hz}; using {:.3} Hz (scan every {} physics steps) to stay phase-locked.",
            bridge.effective_scan_hz,
            bridge.scan_decim
        );
    }
    let bridge = Rc::new(RefCell::new(bridge));

    // Topic names as the original builds them: a namespace of '' gives an absolute name.
    let ego_scan_topic = required_str(&y, "ego_scan_topic")?;
    let ego_odom_topic = format!("{ego_ns}/{}", required_str(&y, "ego_odom_topic")?);
    let ego_drive_topic = required_str(&y, "ego_drive_topic")?;
    let opp_scan_topic = required_str(&y, "opp_scan_topic")?;
    let opp_odom_topic = format!("{opp_ns}/{}", required_str(&y, "opp_odom_topic")?);
    let opp_drive_topic = required_str(&y, "opp_drive_topic")?;
    let ego_opp_odom_topic = format!("{ego_ns}/{}", required_str(&y, "ego_opp_odom_topic")?);
    let opp_ego_odom_topic = format!("{opp_ns}/{}", required_str(&y, "opp_ego_odom_topic")?);

    let q = QosProfile::default;
    let ego_scan_pub = node.create_publisher::<LaserScan>(&ego_scan_topic, q())?;
    let ego_odom_pub = node.create_publisher::<Odometry>(&ego_odom_topic, q())?;
    let vesc_odom_pub = node.create_publisher::<Odometry>("/vesc/odom", q())?;
    let map_pub = node.create_publisher::<OccupancyGrid>("/map", latched_qos())?;
    let tf_pub = node.create_publisher::<TFMessage>("/tf", tf::dynamic_qos())?;
    let event_pub = node.create_publisher::<StringMsg>("/pitwall/events", q().keep_last(50))?;
    // Opt-in wall-crash recovery (demos): moves the external opponent out of the way.
    let respawn_wall = bool_or(&y, "respawn_after_wall_crash", false);
    let goal_pub = if respawn_wall {
        Some(node.create_publisher::<PoseStamped>("/goal_pose", q())?)
    } else {
        None
    };
    // Opponent publishers exist only when the bridge owns the opponent.
    let opp_pubs = if external {
        None
    } else {
        Some((
            node.create_publisher::<LaserScan>(&opp_scan_topic, q())?,
            node.create_publisher::<Odometry>(&ego_opp_odom_topic, q())?,
            node.create_publisher::<Odometry>(&opp_odom_topic, q())?,
            node.create_publisher::<Odometry>(&opp_ego_odom_topic, q())?,
        ))
    };

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let b = bridge.clone();
    on_msg::<AckermannDriveStamped, _>(&mut node, &spawner, &ego_drive_topic, q(), move |m| {
        b.borrow_mut()
            .drive_cb(f64::from(m.drive.speed), f64::from(m.drive.steering_angle));
    })?;
    let b = bridge.clone();
    on_msg::<PoseWithCovarianceStamped, _>(
        &mut node,
        &spawner,
        "/initialpose",
        q().best_effort().volatile(),
        move |m| {
            let p = &m.pose.pose;
            b.borrow_mut()
                .ego_reset_cb(p.position.x, p.position.y, yaw_from_quat(&p.orientation));
        },
    )?;
    // Volatile, as the original: `/global_waypoints` is republished by a volatile publisher.
    let b = bridge.clone();
    on_msg::<WpntArray, _>(&mut node, &spawner, "/global_waypoints", q(), move |m| {
        b.borrow_mut().raceline_cb(&convert::wpnts_from(&m.wpnts));
    })?;
    let b = bridge.clone();
    on_msg::<BoolMsg, _>(
        &mut node,
        &spawner,
        "/sim/ego_lidar_enable",
        q(),
        move |m| b.borrow_mut().ego_lidar_cb(m.data),
    )?;
    let b = bridge.clone();
    on_msg::<ObstacleArray, _>(
        &mut node,
        &spawner,
        "/sim/dynamic_obstacles",
        q(),
        move |m| {
            b.borrow_mut()
                .dyn_obs_cb(&convert::obstacles_from(&m.obstacles));
        },
    )?;
    let b = bridge.clone();
    on_msg::<ObstacleArray, _>(
        &mut node,
        &spawner,
        "/sim/static_obstacles",
        q(),
        move |m| {
            b.borrow_mut()
                .stat_obs_cb(&convert::obstacles_from(&m.obstacles));
        },
    )?;
    let b = bridge.clone();
    on_msg::<MarkerArray, _>(&mut node, &spawner, "/static_obstacles", q(), move |m| {
        let markers: Vec<StateMarker> = m.markers.iter().map(state_marker).collect();
        b.borrow_mut().static_obstacles_cb(&markers);
    })?;
    let b = bridge.clone();
    on_msg::<Marker, _>(
        &mut node,
        &spawner,
        "/dynamic_obstacle_state",
        q(),
        move |m| {
            b.borrow_mut().dynamic_obstacle_cb(&state_marker(&m));
        },
    )?;
    if !external {
        let b = bridge.clone();
        on_msg::<AckermannDriveStamped, _>(&mut node, &spawner, &opp_drive_topic, q(), move |m| {
            b.borrow_mut()
                .opp_drive_cb(f64::from(m.drive.speed), f64::from(m.drive.steering_angle));
        })?;
        let b = bridge.clone();
        on_msg::<PoseStamped, _>(&mut node, &spawner, "/goal_pose", q(), move |m| {
            b.borrow_mut().opp_reset_cb(
                m.pose.position.x,
                m.pose.position.y,
                yaw_from_quat(&m.pose.orientation),
            );
        })?;
        let b = bridge.clone();
        on_msg::<Empty, _>(
            &mut node,
            &spawner,
            "/sim/remove_opponent",
            q(),
            move |_| b.borrow_mut().remove_opponent_cb(),
        )?;
        let b = bridge.clone();
        on_msg::<Float32, _>(&mut node, &spawner, "/sim/opp_speed_delta", q(), move |m| {
            b.borrow_mut().opp_speed_delta_cb(f64::from(m.data));
        })?;
        let b = bridge.clone();
        on_msg::<BoolMsg, _>(
            &mut node,
            &spawner,
            "/sim/opp_lidar_enable",
            q(),
            move |m| b.borrow_mut().opp_lidar_cb(m.data),
        )?;
    }
    if kb_teleop {
        let b = bridge.clone();
        on_msg::<Twist, _>(&mut node, &spawner, "/cmd_vel", q(), move |m| {
            b.borrow_mut().teleop_cb(m.linear.x, m.angular.z)
        })?;
    }

    let angle_min = (-scan_fov / 2.0) as f32;
    let angle_max = (scan_fov / 2.0) as f32;
    let angle_increment = (scan_fov / (scan_beams - 1) as f64) as f32;
    let scan_msg = move |stamp: &r2r::builtin_interfaces::msg::Time,
                         frame: String,
                         ranges: &[f64],
                         intensities: bool,
                         range_max: f64| {
        let ranges: Vec<f32> = ranges.iter().map(|&r| r as f32).collect();
        LaserScan {
            header: Header {
                stamp: stamp.clone(),
                frame_id: frame,
            },
            angle_min,
            angle_max,
            angle_increment,
            range_min: 0.0,
            range_max: range_max as f32,
            intensities: if intensities {
                ranges.clone()
            } else {
                Vec::new()
            },
            ranges,
            ..Default::default()
        }
    };

    let ego_base = ns_frame(&ego_ns, "base_link");
    let opp_base = format!("{opp_ns}/base_link");
    let mut clock = Clock::create(ClockType::RosTime)?;
    let log = logger.clone();
    on_timer(
        &mut node,
        &spawner,
        Duration::from_secs_f64(1.0 / sim_step_hz),
        move || {
            let mut tick = bridge.borrow_mut().step(0.0);
            let (_, stamp) = now(&mut clock);
            let publish_failed = |e: r2r::Error| r2r::log_error!(&log, "publish failed: {e}");

            if let Some(g) = &tick.map {
                map_pub
                    .publish(&grid_msg(&stamp, g))
                    .unwrap_or_else(publish_failed);
            }
            let ego_odom = odom_msg(&stamp, &ego_base, &tick.ego);
            ego_odom_pub
                .publish(&ego_odom)
                .unwrap_or_else(publish_failed);
            vesc_odom_pub
                .publish(&ego_odom)
                .unwrap_or_else(publish_failed);
            if let (Some(o), Some((_, ego_opp, opp, opp_ego))) = (&tick.opp, &opp_pubs) {
                let opp_odom = odom_msg(&stamp, &opp_base, o);
                opp.publish(&opp_odom).unwrap_or_else(publish_failed);
                opp_ego.publish(&ego_odom).unwrap_or_else(publish_failed);
                ego_opp.publish(&opp_odom).unwrap_or_else(publish_failed);
            }

            let mut transforms = Vec::with_capacity(6);
            if tick.publish_ego_tf {
                transforms.push(tf::stamped(
                    &stamp,
                    "map",
                    &ego_base,
                    tick.ego.x,
                    tick.ego.y,
                    tick.ego.theta,
                ));
            }
            if let Some(o) = &tick.opp_tf {
                transforms.push(tf::stamped(&stamp, "map", &opp_base, o.x, o.y, o.theta));
            }
            wheel_tfs(&mut transforms, &stamp, &ego_ns, tick.ego_steer);
            if tick.opp.is_some() {
                wheel_tfs(&mut transforms, &stamp, &opp_ns, tick.opp_steer);
            }
            tf_pub
                .publish(&TFMessage { transforms })
                .unwrap_or_else(publish_failed);

            if let Some(r) = tick.ego_scan.take() {
                let msg = scan_msg(
                    &stamp,
                    ns_frame(&ego_ns, "laser"),
                    &r,
                    true,
                    tick.scan_range_max,
                );
                ego_scan_pub.publish(&msg).unwrap_or_else(publish_failed);
            }
            if let (Some(r), Some((scan_pub, ..))) = (tick.opp_scan.take(), &opp_pubs) {
                let msg = scan_msg(
                    &stamp,
                    format!("{opp_ns}/laser"),
                    &r,
                    false,
                    tick.scan_range_max,
                );
                scan_pub.publish(&msg).unwrap_or_else(publish_failed);
            }

            for e in &tick.events {
                let text = match e {
                    BridgeEvent::WallCollision => Some("ego: WALL collision"),
                    BridgeEvent::OpponentCollision => Some("ego: OPPONENT collision"),
                    BridgeEvent::VirtualObstacleStop => {
                        r2r::log_warn!(
                            &log,
                            "[GymBridge] ego collision with virtual obstacle -> stopped"
                        );
                        None
                    }
                    BridgeEvent::Respawn { x, y } => {
                        r2r::log_warn!(
                            &log,
                            "[GymBridge] crash recovery -> respawn on raceline at ({x:.1}, {y:.1})"
                        );
                        // Only reported with the opt-in recovery, so default runs publish as before.
                        respawn_wall.then_some("ego: RESPAWNED on the raceline")
                    }
                    BridgeEvent::MoveOpponent { x, y, yaw } => {
                        if let Some(p) = &goal_pub {
                            let mut m = PoseStamped {
                                header: Header {
                                    stamp: stamp.clone(),
                                    frame_id: "map".into(),
                                },
                                ..Default::default()
                            };
                            m.pose.position.x = *x;
                            m.pose.position.y = *y;
                            m.pose.orientation = quat_from_yaw(*yaw);
                            p.publish(&m).unwrap_or_else(publish_failed);
                            r2r::log_warn!(&log, "[GymBridge] crash recovery -> opponent moved ahead to ({x:.1}, {y:.1})");
                        }
                        Some("opponent moved ahead after the respawn")
                    }
                    BridgeEvent::RespawnLoop => {
                        r2r::log_warn!(&log, "[GymBridge] RESPAWN LOOP: more than 3 respawns in 30 s -> opponent moved ahead");
                        Some("ego: RESPAWN LOOP (more than 3 respawns in 30 s); opponent moved ahead")
                    }
                };
                if let Some(text) = text {
                    event_pub
                        .publish(&StringMsg { data: text.into() })
                        .unwrap_or_else(publish_failed);
                }
            }
        },
    )?;
    r2r::log_info!(&logger, "[GymBridge] running at {sim_step_hz} Hz");
    spin(node, pool)
}
