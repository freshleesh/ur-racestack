//! ROS 2 node for `unicorn_planner::DynamicAvoidance`. Replaces
//! `spliner_planner/dynamic_avoidance_node.py`. The original crashes at startup in
//! `wait_for_messages`; this node starts, and skips ticks until its inputs have arrived.

use futures::executor::LocalPool;
use r2r::nav_msgs::msg::{OccupancyGrid, Odometry};
use r2r::std_msgs::msg::{Bool as BoolMsg, Float32MultiArray};
use r2r::ur_msgs::msg::{
    BehaviorStrategy, OTWpntArray, ObstacleArray, OpponentTrajectory, PredictionArray, WpntArray,
};
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{ParameterValue as V, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use unicorn_nodes::planner_node::{
    bool_of, every, load_params, now_secs, num_in, occupancy_from, on_msg, path_markers,
    watch_params, Throttle,
};
use unicorn_nodes::{convert, latched_qos, markers, params_to_yaml, spin, NodeResult};
use unicorn_planner::dynamic_avoidance::DynamicParams;
use unicorn_planner::{quat2euler_yaw, DynamicAvoidance, PlannerError};

fn set(p: &mut DynamicParams, name: &str, v: &V) -> Result<(), String> {
    match name {
        "fix_dynamic_index" => p.fix_dynamic_index = bool_of(v)?,
        "fix_dynamic_wrap" => p.fix_dynamic_wrap = bool_of(v)?,
        "evasion_dist" => p.evasion_dist = num_in(v, 0.0, 1.25)?,
        "obs_traj_tresh" => p.obs_traj_tresh = num_in(v, 0.1, 2.0)?,
        "spline_bound_mindist" => p.spline_bound_mindist = num_in(v, 0.05, 1.0)?,
        "lookahead_dist" => p.lookahead_dist = num_in(v, 1.0, 50.0)?,
        "back_to_raceline_after" => p.back_to_raceline_after = num_in(v, 0.5, 10.0)?,
        "measure" => {
            bool_of(v)?;
        }
        _ => {}
    }
    Ok(())
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "dynamic_avoidance_node", "")?;
    let mut params = DynamicParams::default();
    let d = params.clone();
    load_params(
        &node,
        |n, v| set(&mut params, n, v),
        &[
            ("fix_dynamic_index", V::Bool(false)),
            ("fix_dynamic_wrap", V::Bool(false)),
            ("measure", V::Bool(false)),
            ("evasion_dist", V::Double(d.evasion_dist)),
            ("obs_traj_tresh", V::Double(d.obs_traj_tresh)),
            ("spline_bound_mindist", V::Double(d.spline_bound_mindist)),
            ("lookahead_dist", V::Double(d.lookahead_dist)),
            (
                "back_to_raceline_after",
                V::Double(d.back_to_raceline_after),
            ),
        ],
    )?;
    let show_markers = markers::enabled(&params_to_yaml(&node));
    let logger = node.logger().to_owned();
    let planner = Rc::new(RefCell::new(DynamicAvoidance::new(&params)?));

    let markers_pub = node
        .create_publisher::<MarkerArray>("/planner/avoidance/markers_sqp", QosProfile::default())?;
    let evasion_pub =
        node.create_publisher::<OTWpntArray>("/planner/avoidance/otwpnts", QosProfile::default())?;
    let merger_pub = node.create_publisher::<Float32MultiArray>(
        "/planner/avoidance/merger",
        QosProfile::default(),
    )?;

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

    let (pl, log) = (planner.clone(), logger.clone());
    on_msg::<OccupancyGrid>(&mut node, &spawner, "/map", latched_qos(), move |m| {
        if let Err(e) = pl.borrow_mut().on_map(&occupancy_from(&m)) {
            r2r::log_error!(&log, "rejected /map: {e}");
        }
    })?;
    let pl = planner.clone();
    on_msg::<ObstacleArray>(
        &mut node,
        &spawner,
        "/tracking/obstacles",
        QosProfile::default(),
        move |m| {
            pl.borrow_mut()
                .on_obstacles(convert::obstacles_from(&m.obstacles));
        },
    )?;
    let pl = planner.clone();
    on_msg::<ObstacleArray>(
        &mut node,
        &spawner,
        "/opponent_prediction/obstacles",
        QosProfile::default(),
        move |m| {
            pl.borrow_mut()
                .on_obstacle_prediction(convert::obstacles_from(&m.obstacles));
        },
    )?;
    let pl = planner.clone();
    on_msg::<PredictionArray>(
        &mut node,
        &spawner,
        "/opponent_prediction/obstacles_pred",
        QosProfile::default(),
        move |m| {
            pl.borrow_mut().on_prediction_id(m.id);
        },
    )?;
    // The original stores these two and never reads them.
    on_msg::<PredictionArray>(
        &mut node,
        &spawner,
        "/mpc_controller/ego_prediction",
        QosProfile::default(),
        |_| {},
    )?;
    on_msg::<OpponentTrajectory>(
        &mut node,
        &spawner,
        "/opponent_trajectory",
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
            let p = &m.pose.pose.position;
            pl.borrow_mut()
                .on_odom_frenet(p.x, p.y, m.twist.twist.linear.x);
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
        "/global_waypoints_scaled",
        QosProfile::default(),
        move |m| {
            if let Err(e) = pl
                .borrow_mut()
                .on_global_waypoints_scaled(convert::wpnts_from(&m.wpnts))
            {
                r2r::log_error!(&log, "rejected /global_waypoints_scaled: {e}");
            }
        },
    )?;
    let pl = planner.clone();
    on_msg::<BehaviorStrategy>(
        &mut node,
        &spawner,
        "/behavior_strategy",
        QosProfile::default(),
        move |_| {
            pl.borrow_mut().on_behavior();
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
    let (pl, log) = (planner.clone(), logger.clone());
    on_msg::<WpntArray>(
        &mut node,
        &spawner,
        "/global_waypoints_updated",
        QosProfile::default(),
        move |m| {
            if let Err(e) = pl
                .borrow_mut()
                .on_updated_waypoints(&convert::wpnts_from(&m.wpnts))
            {
                r2r::log_error!(&log, "rejected /global_waypoints_updated: {e}");
            }
        },
    )?;
    let pl = planner.clone();
    on_msg::<BoolMsg>(
        &mut node,
        &spawner,
        "/ot_section_check",
        QosProfile::default(),
        move |m| {
            pl.borrow_mut().on_ot_section_check(m.data);
        },
    )?;

    let mut throttle = Throttle::new();
    every(&mut node, &spawner, 20.0, move || {
        match planner.borrow_mut().step(now_secs()) {
            Ok(out) => {
                if let Some(ot) = &out.evasion {
                    if let Err(e) = evasion_pub.publish(&convert::ot_wpnts_to(ot, "map")) {
                        r2r::log_error!(&logger, "publish failed: {e}");
                    }
                }
                if let Some(m) = out.merger {
                    let msg = Float32MultiArray {
                        data: vec![m[0] as f32, m[1] as f32],
                        ..Default::default()
                    };
                    if let Err(e) = merger_pub.publish(&msg) {
                        r2r::log_error!(&logger, "publish failed: {e}");
                    }
                }
                if show_markers {
                    let empty = Vec::new();
                    let path = out.evasion.as_ref().map_or(&empty, |o| &o.wpnts);
                    let _ = markers_pub.publish(&path_markers(path, [0.63, 0.13, 0.94, 1.0]));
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
