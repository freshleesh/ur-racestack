//! ROS 2 node for `unicorn_planner::StartSplineV2`. Replaces `spliner/start_spline_node_v2.py`. `race.launch.xml` runs it as `start_planner`.

use futures::executor::LocalPool;
use r2r::geometry_msgs::msg::PoseStamped;
use r2r::nav_msgs::msg::{OccupancyGrid, Odometry};
use r2r::std_msgs::msg::Bool as BoolMsg;
use r2r::ur_msgs::msg::{BehaviorStrategy, OTWpntArray, WpntArray};
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{ParameterValue as V, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use unicorn_nodes::planner_node::{
    bool_of, every, load_params, now_secs, num_in, occupancy_from, on_msg, path_markers,
    watch_params, Throttle,
};
use unicorn_nodes::{convert, latched_qos, markers, params_to_yaml, spin, NodeResult};
use unicorn_planner::{quat2euler_yaw, PlannerError, StartSplineV2};

fn parse_target(name: &str, v: &V, target: &mut f64) -> Result<(), String> {
    match name {
        "start_target_m" => *target = num_in(v, 0.0, 20.0)?,
        "from_bag" | "measure" => {
            bool_of(v)?;
        }
        _ => {}
    }
    Ok(())
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "start_spline_node_v2", "")?;
    let mut target = 1.0;
    load_params(
        &node,
        |n, v| parse_target(n, v, &mut target),
        &[
            ("from_bag", V::Bool(false)),
            ("measure", V::Bool(false)),
            ("start_target_m", V::Double(1.0)),
        ],
    )?;
    let show_markers = markers::enabled(&params_to_yaml(&node));
    let logger = node.logger().to_owned();
    let planner = Rc::new(RefCell::new(StartSplineV2::new(target)?));

    let evasion_pub =
        node.create_publisher::<OTWpntArray>("/planner/start_wpnts", QosProfile::default())?;
    let markers_pub = node
        .create_publisher::<MarkerArray>("/planner/start_wpnts/markers", QosProfile::default())?;

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let (pl, log) = (planner.clone(), logger.clone());
    watch_params(&mut node, &spawner, move |name, value| {
        let mut t = target;
        match parse_target(name, value, &mut t) {
            Ok(()) => {
                target = t;
                pl.borrow_mut().set_start_target_m(t);
            }
            Err(e) => r2r::log_warn!(&log, "ignored parameter {name}: {e}"),
        }
    })?;

    let (pl, log) = (planner.clone(), logger.clone());
    on_msg::<OccupancyGrid>(&mut node, &spawner, "/map", latched_qos(), move |m| {
        if let Err(e) = pl.borrow_mut().on_map(&occupancy_from(&m)) {
            r2r::log_error!(&log, "rejected /map: {e}");
        }
    })?;
    // The original subscribes and stores the target, but its planner never reads it.
    on_msg::<BehaviorStrategy>(
        &mut node,
        &spawner,
        "/behavior_strategy",
        QosProfile::default(),
        |_| {},
    )?;
    let pl = planner.clone();
    on_msg::<Odometry>(
        &mut node,
        &spawner,
        "/car_state/odom_frenet",
        QosProfile::default(),
        move |m| {
            pl.borrow_mut().on_odom_frenet(m.pose.pose.position.x);
        },
    )?;
    let pl = planner.clone();
    on_msg::<Odometry>(
        &mut node,
        &spawner,
        "/car_state/odom",
        QosProfile::default(),
        move |m| {
            let (p, q) = (&m.pose.pose.position, &m.pose.pose.orientation);
            pl.borrow_mut()
                .on_odom(p.x, p.y, quat2euler_yaw(q.w, q.x, q.y, q.z));
        },
    )?;
    let (pl, log) = (planner.clone(), logger.clone());
    on_msg::<WpntArray>(
        &mut node,
        &spawner,
        "/global_waypoints",
        QosProfile::default(),
        move |m| {
            if let Err(e) = pl
                .borrow_mut()
                .on_global_waypoints(&convert::wpnts_from(&m.wpnts))
            {
                r2r::log_error!(&log, "rejected /global_waypoints: {e}");
            }
        },
    )?;
    let pl = planner.clone();
    on_msg::<WpntArray>(
        &mut node,
        &spawner,
        "/global_waypoints_scaled",
        QosProfile::default(),
        move |m| {
            pl.borrow_mut()
                .on_global_waypoints_scaled(convert::wpnts_from(&m.wpnts));
        },
    )?;
    let pl = planner.clone();
    on_msg::<PoseStamped>(
        &mut node,
        &spawner,
        "/move_base_simple/goal",
        QosProfile::default(),
        move |m| {
            let (p, q) = (&m.pose.position, &m.pose.orientation);
            pl.borrow_mut()
                .on_goal_pose(p.x, p.y, quat2euler_yaw(q.w, q.x, q.y, q.z));
        },
    )?;
    let pl = planner.clone();
    on_msg::<BoolMsg>(
        &mut node,
        &spawner,
        "/save_start_traj",
        QosProfile::default(),
        move |_| {
            pl.borrow_mut().on_save_start_traj();
        },
    )?;

    let mut throttle = Throttle::new();
    every(&mut node, &spawner, 20.0, move || {
        match planner.borrow_mut().step(now_secs()) {
            Ok(out) => {
                if let Err(e) = evasion_pub.publish(&convert::ot_wpnts_to(&out, "map")) {
                    r2r::log_error!(&logger, "publish failed: {e}");
                }
                if show_markers {
                    let _ = markers_pub.publish(&path_markers(&out.wpnts, [0.75, 0.0, 0.75, 1.0]));
                }
            }
            Err(PlannerError::NotReady(_)) => {}
            Err(e) => {
                if throttle.ready() {
                    r2r::log_error!(&logger, "planning failed: {e}");
                }
            }
        }
    })?;

    spin(node, pool)
}
