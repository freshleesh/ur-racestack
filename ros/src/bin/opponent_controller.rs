//! ROS 2 node for `unicorn_virtual::opponent_controller`. Replaces
//! `virtual_perception/opponent_controller.py`: same topics, same 40 Hz loop.

use futures::executor::LocalPool;
use r2r::ackermann_msgs::msg::AckermannDriveStamped;
use r2r::geometry_msgs::msg::Twist;
use r2r::nav_msgs::msg::Odometry;
use r2r::sensor_msgs::msg::LaserScan;
use r2r::std_msgs::msg::{Bool as BoolMsg, Float32, Header, String as StringMsg};
use r2r::ur_msgs::msg::WpntArray;
use r2r::{Clock, ClockType, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_nodes::node_util::{f64_or, i64_or, now, on_msg, on_timer, str_or};
use unicorn_nodes::{convert, params_to_yaml, sensor_qos, spin, NodeResult};
use unicorn_virtual::opponent_controller::{OpponentController, OpponentControllerParams};

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "opponent_controller", "")?;
    let y = params_to_yaml(&node);
    let d = OpponentControllerParams::default();
    let params = OpponentControllerParams {
        opp_scan_topic: str_or(&y, "opp_scan_topic", &d.opp_scan_topic),
        opp_odom_topic: str_or(&y, "opp_odom_topic", &d.opp_odom_topic),
        opp_drive_topic: str_or(&y, "opp_drive_topic", &d.opp_drive_topic),
        global_wpnts_topic: str_or(&y, "global_wpnts_topic", &d.global_wpnts_topic),
        map_path: str_or(&y, "map_path", &d.map_path),
        centerline_csv: str_or(&y, "centerline_csv", &d.centerline_csv),
        mode: str_or(&y, "mode", &d.mode),
        max_speed: f64_or(&y, "max_speed", d.max_speed),
        wheelbase: f64_or(&y, "wheelbase", d.wheelbase),
        lookahead: f64_or(&y, "lookahead", d.lookahead),
        track_width: f64_or(&y, "track_width", d.track_width),
        teleop_steer_gain: f64_or(&y, "teleop_steer_gain", d.teleop_steer_gain),
        ftg_safety_radius: i64_or(&y, "ftg_safety_radius", d.ftg_safety_radius as i64).max(0)
            as usize,
        ftg_max_lidar_dist: f64_or(&y, "ftg_max_lidar_dist", d.ftg_max_lidar_dist),
        ftg_range_offset: i64_or(&y, "ftg_range_offset", d.ftg_range_offset as i64).max(0) as usize,
    };
    let logger = node.logger().to_owned();
    let (scan_t, odom_t, drive_t, wp_t) = (
        params.opp_scan_topic.clone(),
        params.opp_odom_topic.clone(),
        params.opp_drive_topic.clone(),
        params.global_wpnts_topic.clone(),
    );
    let ctl = OpponentController::new(params);
    if ctl.path_pts.is_none() {
        r2r::log_warn!(&logger, "[OpponentController] no centerline.csv / global_waypoints.json -> path mode needs /global_waypoints");
    }
    let at_start = ctl.needs_lidar_at_start();
    r2r::log_info!(&logger, "[OpponentController] up (mode={:?}, max_speed={:.1}). Pick Path/FTG from the RViz Sim Control panel.", ctl.mode, ctl.max_speed);
    let ctl = Rc::new(RefCell::new(ctl));

    let q = QosProfile::default;
    let drive_pub = node.create_publisher::<AckermannDriveStamped>(&drive_t, q())?;
    // Volatile to match the panel's publisher on this topic, as the original notes.
    let lidar_pub = Rc::new(node.create_publisher::<BoolMsg>("/sim/opp_lidar_enable", q())?);
    if at_start {
        let _ = lidar_pub.publish(&BoolMsg { data: true });
    }
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    // Matches the lidar publisher's sensor-data QoS, as in the original.
    let c = ctl.clone();
    on_msg::<LaserScan, _>(&mut node, &spawner, &scan_t, sensor_qos(), move |m| {
        let r: Vec<f64> = m.ranges.iter().map(|&v| f64::from(v)).collect();
        c.borrow_mut()
            .scan_cb(&r, f64::from(m.angle_min), f64::from(m.angle_increment));
    })?;
    let c = ctl.clone();
    on_msg::<Odometry, _>(&mut node, &spawner, &odom_t, q(), move |m| {
        c.borrow_mut().odom_cb(convert::odom_from(&m))
    })?;
    let c = ctl.clone();
    on_msg::<WpntArray, _>(&mut node, &spawner, &wp_t, q(), move |m| {
        c.borrow_mut().wp_cb(&convert::wpnts_from(&m.wpnts))
    })?;
    let (c, lp) = (ctl.clone(), lidar_pub.clone());
    on_msg::<StringMsg, _>(&mut node, &spawner, "/sim/opp_mode", q(), move |m| {
        if c.borrow_mut().mode_cb(&m.data) {
            let _ = lp.publish(&BoolMsg { data: true });
        }
    })?;
    let c = ctl.clone();
    on_msg::<Float32, _>(&mut node, &spawner, "/sim/opp_speed_delta", q(), move |m| {
        c.borrow_mut().speed_cb(f64::from(m.data))
    })?;
    let c = ctl.clone();
    on_msg::<Twist, _>(&mut node, &spawner, "/opp_cmd_vel", q(), move |m| {
        c.borrow_mut().teleop_cb(m.linear.x, m.angular.z)
    })?;

    let mut clock = Clock::create(ClockType::RosTime)?;
    on_timer(&mut node, &spawner, Duration::from_millis(25), move || {
        let Some((speed, steer)) = ctl.borrow_mut().step() else {
            return;
        };
        let (_, stamp) = now(&mut clock);
        let mut msg = AckermannDriveStamped {
            header: Header {
                stamp,
                frame_id: String::new(),
            },
            ..Default::default()
        };
        msg.drive.speed = speed as f32;
        msg.drive.steering_angle = steer as f32;
        if let Err(e) = drive_pub.publish(&msg) {
            r2r::log_error!(&logger, "publish failed: {e}");
        }
    })?;
    spin(node, pool)
}
