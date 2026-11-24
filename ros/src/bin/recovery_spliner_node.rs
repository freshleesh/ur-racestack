//! ROS 2 node for `unicorn_planner::RecoverySpliner`. Replaces
//! `recovery_spliner/recovery_spliner_node.py`.

use futures::executor::LocalPool;
use r2r::nav_msgs::msg::{OccupancyGrid, Odometry};
use r2r::ur_msgs::msg::{OTWpntArray, WpntArray};
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{ParameterValue as V, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use unicorn_nodes::planner_node::{
    bool_of, every, int_in, load_params, now_secs, num_in, occupancy_from, on_msg, path_markers,
    watch_params, wpnt_array, Throttle,
};
use unicorn_nodes::{convert, latched_qos, markers, params_to_yaml, spin, NodeResult};
use unicorn_planner::recovery::RecoveryParams;
use unicorn_planner::{quat2euler_yaw, PlannerError, RecoverySpliner};

/// `n_loc_wpnts`, `blend_start_dist_m` and `blend_hold_max_sec` have no range in the original, and
/// it reads them only at startup, so `dynamic` rejects later changes to them.
fn set(p: &mut RecoveryParams, name: &str, v: &V, dynamic: bool) -> Result<(), String> {
    match name {
        "fix_recovery_smooth" => p.fix_recovery_smooth = bool_of(v)?,
        "n_loc_wpnts" | "blend_start_dist_m" | "blend_hold_max_sec" if dynamic => {
            return Err("read only at startup in the original".to_owned());
        }
        "n_loc_wpnts" => p.n_loc_wpnts = int_in(v, i64::MIN, i64::MAX)?,
        "blend_start_dist_m" => p.blend_start_dist_m = num_in(v, f64::NEG_INFINITY, f64::INFINITY)?,
        "blend_hold_max_sec" => p.blend_hold_max_sec = num_in(v, f64::NEG_INFINITY, f64::INFINITY)?,
        "min_candidates_lookahead_n" => p.min_candidates_lookahead_n = int_in(v, 10, 100)?,
        "num_kappas" => p.num_kappas = int_in(v, 10, 50)?,
        "spline_scale" => p.spline_scale = num_in(v, 0.5, 2.0)?,
        "kernel_size" => p.kernel_size = int_in(v, 1, 20)?,
        "smooth_len" => p.smooth_len = num_in(v, 0.0, 3.0)?,
        "save_params" | "from_bag" | "measure" => {
            bool_of(v)?;
        }
        _ => {}
    }
    Ok(())
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "recovery_spliner_node", "")?;
    let mut params = RecoveryParams::default();
    let d = params.clone();
    load_params(
        &node,
        |n, v| set(&mut params, n, v, false),
        &[
            ("fix_recovery_smooth", V::Bool(false)),
            ("from_bag", V::Bool(false)),
            ("measure", V::Bool(false)),
            ("save_params", V::Bool(false)),
            ("n_loc_wpnts", V::Integer(d.n_loc_wpnts)),
            ("blend_start_dist_m", V::Double(d.blend_start_dist_m)),
            ("blend_hold_max_sec", V::Double(d.blend_hold_max_sec)),
            (
                "min_candidates_lookahead_n",
                V::Integer(d.min_candidates_lookahead_n),
            ),
            ("num_kappas", V::Integer(d.num_kappas)),
            ("spline_scale", V::Double(d.spline_scale)),
            ("kernel_size", V::Integer(d.kernel_size)),
            ("smooth_len", V::Double(d.smooth_len)),
        ],
    )?;
    let show_markers = markers::enabled(&params_to_yaml(&node));
    let logger = node.logger().to_owned();
    let planner = Rc::new(RefCell::new(RecoverySpliner::new(&params)?));

    let recovery_pub =
        node.create_publisher::<WpntArray>("/planner/recovery/wpnts", QosProfile::default())?;
    let markers_pub =
        node.create_publisher::<MarkerArray>("/planner/recovery/markers", QosProfile::default())?;
    let blended_pub = node.create_publisher::<WpntArray>(
        "/planner/ot_blended_recovery/wpnts",
        QosProfile::default(),
    )?;
    let blended_markers_pub = node.create_publisher::<MarkerArray>(
        "/planner/ot_blended_recovery/markers",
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
        if let Err(e) = set(&mut params, name, value, true) {
            r2r::log_warn!(&log, "ignored parameter {name}: {e}");
        } else if let Err(e) = pl.borrow_mut().set_params(&params) {
            r2r::log_warn!(&log, "parameter {name}: {e}");
        }
    })?;

    let (pl, log) = (planner.clone(), logger.clone());
    on_msg::<OccupancyGrid>(&mut node, &spawner, "/map", latched_qos(), move |m| {
        if let Err(e) = pl.borrow_mut().on_map(&occupancy_from(&m)) {
            r2r::log_error!(&log, "rejected /map: {e}");
        }
    })?;
    let pl = planner.clone();
    on_msg::<Odometry>(
        &mut node,
        &spawner,
        "/car_state/odom_frenet",
        QosProfile::default(),
        move |m| {
            let p = &m.pose.pose.position;
            pl.borrow_mut().on_odom_frenet(p.x, p.y);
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
    on_msg::<OTWpntArray>(
        &mut node,
        &spawner,
        "/planner/avoidance/otwpnts",
        QosProfile::default(),
        move |m| {
            pl.borrow_mut()
                .on_ot_wpnts(&convert::ot_wpnts_from(&m), now_secs());
        },
    )?;

    let mut throttle = Throttle::new();
    every(&mut node, &spawner, 40.0, move || {
        match planner.borrow_mut().step(now_secs()) {
            Ok(out) => {
                if let Err(e) = recovery_pub.publish(&wpnt_array(out.stamp, "map", &out.recovery)) {
                    r2r::log_error!(&logger, "publish failed: {e}");
                }
                if let Err(e) = blended_pub.publish(&wpnt_array(out.stamp, "map", &out.blended)) {
                    r2r::log_error!(&logger, "publish failed: {e}");
                }
                if show_markers {
                    let _ =
                        markers_pub.publish(&path_markers(&out.recovery, [0.75, 0.0, 0.75, 1.0]));
                    let _ = blended_markers_pub
                        .publish(&path_markers(&out.blended, [0.0, 0.0, 1.0, 1.0]));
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
