//! ROS 2 node for `unicorn_virtual::opponent_vehicle`. Replaces `virtual_perception/opponent_vehicle.py`.
//! `raycaster_dir` is accepted and ignored: the raycaster is linked in.

use futures::executor::LocalPool;
use r2r::ackermann_msgs::msg::AckermannDriveStamped;
use r2r::geometry_msgs::msg::PoseStamped;
use r2r::nav_msgs::msg::Odometry;
use r2r::sensor_msgs::msg::LaserScan;
use r2r::std_msgs::msg::{Bool as BoolMsg, Empty, Header};
use r2r::tf2_msgs::msg::TFMessage;
use r2r::ur_msgs::msg::ObstacleArray;
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{Clock, ClockType, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_nodes::node_util::{bool_or, f64_or, i64_or, now, on_msg, on_timer, str_or};
use unicorn_nodes::{
    convert, markers, params_to_yaml, quat_from_yaw, sensor_qos, spin, tf, yaw_from_quat,
    NodeResult,
};
use unicorn_pf::raycaster::{load_map_yaml, RaycastEngine};
use unicorn_virtual::opponent_vehicle::{OpponentVehicle, OpponentVehicleParams};

const CUBE: i32 = 1;
const DELETE: i32 = 2;

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "opponent_vehicle", "")?;
    let y = params_to_yaml(&node);
    let d = OpponentVehicleParams::default();
    let params = OpponentVehicleParams {
        map_path: str_or(&y, "map_path", &d.map_path),
        ego_odom_topic: str_or(&y, "ego_odom_topic", &d.ego_odom_topic),
        opp_drive_topic: str_or(&y, "opp_drive_topic", &d.opp_drive_topic),
        opp_scan_topic: str_or(&y, "opp_scan_topic", &d.opp_scan_topic),
        opp_odom_topic: str_or(&y, "opp_odom_topic", &d.opp_odom_topic),
        opp_frame: str_or(&y, "opp_frame", &d.opp_frame),
        opp_laser_frame: str_or(&y, "opp_laser_frame", &d.opp_laser_frame),
        wheelbase: f64_or(&y, "wheelbase", d.wheelbase),
        length: f64_or(&y, "length", d.length),
        width: f64_or(&y, "width", d.width),
        box_size: f64_or(&y, "box_size", d.box_size),
        dynamic_obstacles_topic: str_or(&y, "dynamic_obstacles_topic", &d.dynamic_obstacles_topic),
        opp_lidar_default_on: bool_or(&y, "opp_lidar_default_on", d.opp_lidar_default_on),
        scan_beams: i64_or(&y, "scan_beams", d.scan_beams as i64).max(0) as usize,
        scan_fov: f64_or(&y, "scan_fov", d.scan_fov),
        max_range: f64_or(&y, "max_range", d.max_range),
        scan_distance_to_base_link: f64_or(
            &y,
            "scan_distance_to_base_link",
            d.scan_distance_to_base_link,
        ),
        rate_hz: f64_or(&y, "rate_hz", d.rate_hz),
        start_with_opp: bool_or(&y, "start_with_opp", d.start_with_opp),
    };
    if !(params.rate_hz > 0.0) {
        return Err("rate_hz must be positive".into());
    }
    let logger = node.logger().to_owned();
    let engine = if params.map_path.is_empty() {
        r2r::log_warn!(
            &logger,
            "[opponent_vehicle] no map_path -> opp self-lidar disabled"
        );
        None
    } else {
        match load_map_yaml(&params.map_path).and_then(|m| RaycastEngine::new(&m, params.max_range))
        {
            Ok(e) => {
                r2r::log_info!(
                    &logger,
                    "[opponent_vehicle] opp lidar map loaded from {}",
                    params.map_path
                );
                Some(e)
            }
            Err(e) => {
                r2r::log_warn!(
                    &logger,
                    "[opponent_vehicle] opp lidar disabled (map load failed: {e})"
                );
                None
            }
        }
    };
    let dt = 1.0 / params.rate_hz;
    let (drive_t, ego_t, scan_t, odom_t, obs_t) = (
        params.opp_drive_topic.clone(),
        params.ego_odom_topic.clone(),
        params.opp_scan_topic.clone(),
        params.opp_odom_topic.clone(),
        params.dynamic_obstacles_topic.clone(),
    );
    let (opp_frame, laser_frame) = (params.opp_frame.clone(), params.opp_laser_frame.clone());
    let opp_ns = opp_frame
        .rsplit_once('/')
        .map_or(opp_frame.as_str(), |(a, _)| a)
        .to_owned();
    let (fov, beams, max_range, box_size) = (
        params.scan_fov,
        params.scan_beams,
        params.max_range,
        params.box_size,
    );
    let vehicle = OpponentVehicle::new(params, engine);
    r2r::log_info!(
        &logger,
        "[opponent_vehicle] up (has_opp={}). Spawn with RViz 2D Goal Pose.",
        vehicle.has_opp
    );
    let vehicle = Rc::new(RefCell::new(vehicle));

    let q = QosProfile::default;
    let obs_pub = node.create_publisher::<ObstacleArray>(&obs_t, q())?;
    let viz_pub = node.create_publisher::<MarkerArray>("/vil/opponents_viz", q().keep_last(1))?;
    let odom_pub = node.create_publisher::<Odometry>(&odom_t, q())?;
    let scan_pub = node.create_publisher::<LaserScan>(&scan_t, sensor_qos())?;
    let tf_pub = node.create_publisher::<TFMessage>("/tf", tf::dynamic_qos())?;
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let v = vehicle.clone();
    on_msg::<AckermannDriveStamped, _>(&mut node, &spawner, &drive_t, q(), move |m| {
        v.borrow_mut()
            .drive_cb(f64::from(m.drive.speed), f64::from(m.drive.steering_angle));
    })?;
    let v = vehicle.clone();
    on_msg::<PoseStamped, _>(&mut node, &spawner, "/goal_pose", q(), move |m| {
        v.borrow_mut().spawn_cb(
            m.pose.position.x,
            m.pose.position.y,
            yaw_from_quat(&m.pose.orientation),
        );
    })?;
    let v = vehicle.clone();
    on_msg::<Empty, _>(
        &mut node,
        &spawner,
        "/sim/remove_opponent",
        q(),
        move |_| v.borrow_mut().remove_cb(),
    )?;
    let v = vehicle.clone();
    on_msg::<Odometry, _>(&mut node, &spawner, &ego_t, q(), move |m| {
        let p = &m.pose.pose;
        v.borrow_mut()
            .ego_cb([p.position.x, p.position.y, yaw_from_quat(&p.orientation)]);
    })?;
    let v = vehicle.clone();
    on_msg::<BoolMsg, _>(
        &mut node,
        &spawner,
        "/sim/opp_lidar_enable",
        q(),
        move |m| v.borrow_mut().lidar_cb(m.data),
    )?;
    let v = vehicle.clone();
    on_msg::<ObstacleArray, _>(
        &mut node,
        &spawner,
        "/sim/static_obstacles",
        q(),
        move |m| {
            v.borrow_mut()
                .static_cb(&convert::obstacles_from(&m.obstacles));
        },
    )?;

    let markers_on = markers::enabled(&y);
    let mut clock = Clock::create(ClockType::RosTime)?;
    on_timer(
        &mut node,
        &spawner,
        Duration::from_secs_f64(dt),
        move || {
            let (t_now, stamp) = now(&mut clock);
            let tick = vehicle.borrow_mut().step(t_now);
            let header = |frame: &str| Header {
                stamp: stamp.clone(),
                frame_id: frame.to_owned(),
            };

            let _ = obs_pub.publish(&ObstacleArray {
                header: header("map"),
                obstacles: convert::obstacles_to(&tick.obstacles),
            });
            if markers_on {
                // In the opponent's own frame with stamp 0, so RViz uses the latest TF.
                let frame = format!("{opp_ns}/base_link");
                let mut m = markers::at(&frame, 0, CUBE, 0.0, 0.0, box_size, [1.0, 0.1, 0.1, 0.85]);
                m.ns = "opp_box".into();
                m.action = if tick.odom.is_some() { 0 } else { DELETE };
                m.pose.position.z = 0.1;
                m.scale.z = 0.2;
                let _ = viz_pub.publish(&MarkerArray { markers: vec![m] });
            }
            if let Some(o) = &tick.odom {
                let mut msg = Odometry {
                    header: header("map"),
                    child_frame_id: opp_frame.clone(),
                    ..Default::default()
                };
                msg.pose.pose.position.x = o.x;
                msg.pose.pose.position.y = o.y;
                msg.pose.pose.orientation = quat_from_yaw(o.yaw);
                msg.twist.twist.linear.x = o.vx;
                let _ = odom_pub.publish(&msg);
                let mut transforms = vec![tf::stamped(&stamp, "map", &opp_frame, o.x, o.y, o.yaw)];
                if let Some(steer) = tick.wheel_steer {
                    for side in ["left", "right"] {
                        transforms.push(tf::stamped(
                            &stamp,
                            &format!("{opp_ns}/front_{side}_hinge"),
                            &format!("{opp_ns}/front_{side}_wheel"),
                            0.0,
                            0.0,
                            steer,
                        ));
                    }
                }
                let _ = tf_pub.publish(&TFMessage { transforms });
            }
            if let Some(ranges) = tick.scan {
                let msg = LaserScan {
                    header: header(&laser_frame),
                    angle_min: (-fov / 2.0) as f32,
                    angle_max: (fov / 2.0) as f32,
                    angle_increment: (fov / (beams.max(2) - 1) as f64) as f32,
                    range_min: 0.0,
                    range_max: max_range as f32,
                    ranges,
                    ..Default::default()
                };
                let _ = scan_pub.publish(&msg);
            }
        },
    )?;
    spin(node, pool)
}
