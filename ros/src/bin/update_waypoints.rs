//! ROS 2 node for `unicorn_planner::UpdateWaypoints`. Replaces `update_waypoints.py`, of which
//! `spliner_planner`, `lane_change_planner` and `sqp_planner` hold byte-identical copies.

use futures::executor::LocalPool;
use r2r::nav_msgs::msg::Odometry;
use r2r::std_msgs::msg::String as StringMsg;
use r2r::ur_msgs::msg::WpntArray;
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{ParameterValue as V, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use unicorn_nodes::planner_node::{
    bool_of, every, load_params, now_secs, num_in, on_msg, path_markers, watch_params, wpnt_array,
};
use unicorn_nodes::{convert, markers, params_to_yaml, spin, NodeResult};
use unicorn_planner::update_waypoints::UpdateWaypointsParams;
use unicorn_planner::UpdateWaypoints;

fn set(p: &mut UpdateWaypointsParams, name: &str, v: &V) -> Result<(), String> {
    match name {
        "fix_waypoint_sync" => p.fix_waypoint_sync = bool_of(v)?,
        "update_waypoints" => p.update_waypoints = bool_of(v)?,
        "speed_offset" => p.speed_offset = num_in(v, f64::NEG_INFINITY, f64::INFINITY)?,
        _ => {}
    }
    Ok(())
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "waypoint_updater", "")?;
    let mut params = UpdateWaypointsParams::default();
    let d = params.clone();
    load_params(
        &node,
        |n, v| set(&mut params, n, v),
        &[
            ("fix_waypoint_sync", V::Bool(false)),
            ("update_waypoints", V::Bool(d.update_waypoints)),
            ("speed_offset", V::Double(d.speed_offset)),
        ],
    )?;
    let show_markers = markers::enabled(&params_to_yaml(&node));
    let logger = node.logger().to_owned();
    let planner = Rc::new(RefCell::new(UpdateWaypoints::new(&params)));
    // `wpnts_updated_msg` is the first scaled message, so its frame carries over.
    let frame = Rc::new(RefCell::new(None::<String>));

    let updated_pub =
        node.create_publisher::<WpntArray>("/global_waypoints_updated", QosProfile::default())?;
    let marker_pub =
        node.create_publisher::<MarkerArray>("/updated_waypoints_marker", QosProfile::default())?;

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let (pl, log) = (planner.clone(), logger.clone());
    watch_params(&mut node, &spawner, move |name, value| {
        if name.starts_with("fix_") {
            r2r::log_warn!(
                &log,
                "ignored parameter {name}: fix flags are read at startup"
            );
            return;
        }
        match set(&mut params, name, value) {
            Ok(()) => pl.borrow_mut().set_params(&params),
            Err(e) => r2r::log_warn!(&log, "ignored parameter {name}: {e}"),
        }
    })?;

    let pl = planner.clone();
    on_msg::<Odometry>(
        &mut node,
        &spawner,
        "/car_state/odom_frenet",
        QosProfile::default(),
        move |m| {
            pl.borrow_mut().on_odom_frenet(
                m.pose.pose.position.x,
                m.twist.twist.linear.x,
                now_secs(),
            );
        },
    )?;
    let pl = planner.clone();
    on_msg::<StringMsg>(
        &mut node,
        &spawner,
        "/state_machine",
        QosProfile::default(),
        move |m| {
            pl.borrow_mut().on_state_machine(&m.data, now_secs());
        },
    )?;
    let (pl, fr) = (planner.clone(), frame.clone());
    on_msg::<WpntArray>(
        &mut node,
        &spawner,
        "/global_waypoints_scaled",
        QosProfile::default(),
        move |m| {
            fr.borrow_mut()
                .get_or_insert_with(|| m.header.frame_id.clone());
            pl.borrow_mut()
                .on_global_waypoints_scaled(convert::wpnts_from(&m.wpnts));
        },
    )?;
    let pl = planner.clone();
    on_msg::<WpntArray>(
        &mut node,
        &spawner,
        "/global_waypoints",
        QosProfile::default(),
        move |m| {
            pl.borrow_mut()
                .on_global_waypoints(&convert::wpnts_from(&m.wpnts));
        },
    )?;

    every(&mut node, &spawner, 1.0, move || {
        let pl = planner.borrow();
        // Err here only means the first messages have not arrived.
        let Ok(wpnts) = pl.step() else {
            return;
        };
        let fr = frame.borrow();
        let msg = wpnt_array(now_secs(), fr.as_deref().unwrap_or(""), wpnts);
        if let Err(e) = updated_pub.publish(&msg) {
            r2r::log_error!(&logger, "publish failed: {e}");
        }
        if show_markers {
            let _ = marker_pub.publish(&path_markers(wpnts, [0.0, 1.0, 0.0, 1.0]));
        }
    })?;

    spin(node, pool)
}
