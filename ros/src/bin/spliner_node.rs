//! ROS 2 node for `unicorn_planner::ObstacleSpliner`. Replaces `spliner/spliner_node.py`.

use futures::executor::LocalPool;
use r2r::nav_msgs::msg::Odometry;
use r2r::ur_msgs::msg::{OTWpntArray, ObstacleArray, WpntArray};
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{ParameterValue as V, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use unicorn_nodes::planner_node::{
    bool_of, every, int_in, load_params, now_secs, num_in, on_msg, path_markers, watch_params,
    Throttle,
};
use unicorn_nodes::{convert, markers, params_to_yaml, spin, NodeResult};
use unicorn_planner::spliner::SplinerParams;
use unicorn_planner::{ObstacleSpliner, PlannerError};

fn set(p: &mut SplinerParams, name: &str, v: &V) -> Result<(), String> {
    match name {
        "fix_spliner_obs_propagation" => p.fix_spliner_obs_propagation = bool_of(v)?,
        "fix_spliner_pre_apex" => p.fix_spliner_pre_apex = bool_of(v)?,
        "kernel_size" => p.kernel_size = int_in(v, 1, 20)?,
        "post_sampling_dist" => p.post_sampling_dist = num_in(v, 0.5, 20.0)?,
        "post_min_dist" => p.post_min_dist = num_in(v, 0.5, 3.0)?,
        "post_max_dist" => p.post_max_dist = num_in(v, 3.0, 20.0)?,
        "spline_scale" => p.spline_scale = num_in(v, 0.5, 2.0)?,
        "evasion_dist" => p.evasion_dist = num_in(v, 0.25, 1.25)?,
        "obs_traj_tresh" => p.obs_traj_tresh = num_in(v, 0.1, 1.5)?,
        "spline_bound_mindist" => p.spline_bound_mindist = num_in(v, 0.05, 1.0)?,
        "pre_apex_dist0" => p.pre_apex_dist0 = num_in(v, 0.5, 8.0)?,
        "pre_apex_dist1" => p.pre_apex_dist1 = num_in(v, 0.5, 8.0)?,
        "pre_apex_dist2" => p.pre_apex_dist2 = num_in(v, 0.5, 8.0)?,
        "post_apex_dist0" => p.post_apex_dist0 = num_in(v, 0.5, 12.0)?,
        "post_apex_dist1" => p.post_apex_dist1 = num_in(v, 0.5, 12.0)?,
        "post_apex_dist2" => p.post_apex_dist2 = num_in(v, 0.5, 12.0)?,
        "kd_obs_pred" => p.kd_obs_pred = num_in(v, 0.1, 10.0)?,
        "fixed_pred_time" => p.fixed_pred_time = num_in(v, 0.0, 1.0)?,
        "save_params" | "from_bag" | "measure" => {
            bool_of(v)?;
        }
        _ => {}
    }
    Ok(())
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "spliner_node", "")?;
    let mut params = SplinerParams::default();
    let d = params.clone();
    load_params(
        &node,
        |n, v| set(&mut params, n, v),
        &[
            ("fix_spliner_obs_propagation", V::Bool(false)),
            ("fix_spliner_pre_apex", V::Bool(false)),
            ("from_bag", V::Bool(false)),
            ("measure", V::Bool(false)),
            ("save_params", V::Bool(false)),
            ("kernel_size", V::Integer(d.kernel_size)),
            ("post_sampling_dist", V::Double(d.post_sampling_dist)),
            ("post_min_dist", V::Double(d.post_min_dist)),
            ("post_max_dist", V::Double(d.post_max_dist)),
            ("spline_scale", V::Double(d.spline_scale)),
            ("evasion_dist", V::Double(d.evasion_dist)),
            ("obs_traj_tresh", V::Double(d.obs_traj_tresh)),
            ("spline_bound_mindist", V::Double(d.spline_bound_mindist)),
            ("pre_apex_dist0", V::Double(d.pre_apex_dist0)),
            ("pre_apex_dist1", V::Double(d.pre_apex_dist1)),
            ("pre_apex_dist2", V::Double(d.pre_apex_dist2)),
            ("post_apex_dist0", V::Double(d.post_apex_dist0)),
            ("post_apex_dist1", V::Double(d.post_apex_dist1)),
            ("post_apex_dist2", V::Double(d.post_apex_dist2)),
            ("kd_obs_pred", V::Double(d.kd_obs_pred)),
            ("fixed_pred_time", V::Double(d.fixed_pred_time)),
        ],
    )?;
    let show_markers = markers::enabled(&params_to_yaml(&node));
    let logger = node.logger().to_owned();

    let planner = ObstacleSpliner::new(&params, now_secs());
    params.rebase_on(planner.tuning());
    let planner = Rc::new(RefCell::new(planner));

    let evasion_pub =
        node.create_publisher::<OTWpntArray>("/planner/avoidance/otwpnts", QosProfile::default())?;
    let markers_pub =
        node.create_publisher::<MarkerArray>("/planner/avoidance/markers", QosProfile::default())?;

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
        if let Err(e) = set(&mut params, name, value) {
            r2r::log_warn!(&log, "ignored parameter {name}: {e}");
            return;
        }
        let mut n = pl.borrow_mut();
        n.set_params(&params);
        params.rebase_on(n.tuning());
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

    let mut throttle = Throttle::new();
    every(&mut node, &spawner, 20.0, move || {
        match planner.borrow_mut().step(now_secs()) {
            Ok(out) => {
                let frame = if out.stamp != 0.0 { "map" } else { "" };
                if let Err(e) = evasion_pub.publish(&convert::ot_wpnts_to(&out, frame)) {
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
