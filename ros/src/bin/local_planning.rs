//! ROS 2 node for `unicorn_planner::LocalPlanning`. Replaces
//! `creating_autonomous_car/planner/planner/local_planning.py`. Its perception is the original's
//! empty student TODO (`SkeletonPerception`), so on real scans this never sees an obstacle.

use futures::executor::LocalPool;
use r2r::nav_msgs::msg::Odometry;
use r2r::sensor_msgs::msg::LaserScan;
use r2r::ur_msgs::msg::WpntArray;
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::QosProfile;
use std::cell::RefCell;
use std::rc::Rc;
use unicorn_nodes::planner_node::{now_secs, on_msg, path_markers, wpnt_array, Throttle};
use unicorn_nodes::{convert, latched_qos, markers, params_to_yaml, spin, NodeResult};
use unicorn_planner::local_planning::{quaternion_to_yaw, LocalPlanningParams};
use unicorn_planner::LocalPlanning;

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "local_planning", "")?;
    let yaml = params_to_yaml(&node);
    let params: LocalPlanningParams = serde_yaml::from_value(yaml.clone())
        .map_err(|e| format!("bad local_planning parameters: {e}"))?;
    let topic = |key: &str, default: &str| {
        yaml.get(key)
            .and_then(serde_yaml::Value::as_str)
            .unwrap_or(default)
            .to_owned()
    };
    let (scan_topic, odom_topic) = (
        topic("scan_topic", "/scan"),
        topic("odom_topic", "/vesc/odom"),
    );
    let (global_topic, local_topic) = (
        topic("global_topic", "/global_waypoints"),
        topic("local_topic", "/local_waypoints"),
    );
    let show_markers = markers::enabled(&yaml);
    let logger = node.logger().to_owned();
    if !matches!(params.mode.as_str(), "free" | "trailing" | "spline_avoid") {
        r2r::log_warn!(&logger, "unknown mode '{}' -> free", params.mode);
    }
    let planner = Rc::new(RefCell::new(LocalPlanning::new(&params)));

    // Transient-local as in the original: it matches a latched raceline publisher, not a volatile one.
    let local_pub = node.create_publisher::<WpntArray>(&local_topic, latched_qos())?;
    let marker_pub =
        node.create_publisher::<MarkerArray>("/local_waypoints/markers", QosProfile::default())?;

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let (pl, log) = (planner.clone(), logger.clone());
    on_msg::<WpntArray>(
        &mut node,
        &spawner,
        &global_topic,
        latched_qos(),
        move |m| {
            if let Err(e) = pl
                .borrow_mut()
                .on_global_waypoints(&convert::wpnts_from(&m.wpnts))
            {
                r2r::log_error!(&log, "rejected {} waypoints: {e}", m.wpnts.len());
            }
        },
    )?;
    let pl = planner.clone();
    on_msg::<Odometry>(
        &mut node,
        &spawner,
        &odom_topic,
        QosProfile::default(),
        move |m| {
            let (p, q) = (&m.pose.pose.position, &m.pose.pose.orientation);
            pl.borrow_mut().on_odom(
                p.x,
                p.y,
                quaternion_to_yaw(q.x, q.y, q.z, q.w),
                m.twist.twist.linear.x,
            );
        },
    )?;
    let mut throttle = Throttle::new();
    on_msg::<LaserScan>(
        &mut node,
        &spawner,
        &scan_topic,
        QosProfile::default(),
        move |m| {
            let now = now_secs();
            match planner.borrow_mut().on_scan(&convert::scan_from(&m), now) {
                Ok(Some(out)) => {
                    if let Err(e) = local_pub.publish(&wpnt_array(now, "map", &out.wpnts)) {
                        r2r::log_error!(&logger, "publish failed: {e}");
                    }
                    if show_markers {
                        let _ = marker_pub.publish(&path_markers(&out.wpnts, [0.3, 0.8, 1.0, 1.0]));
                    }
                }
                Ok(None) => {}
                Err(e) => {
                    if throttle.ready() {
                        r2r::log_error!(&logger, "planning failed: {e}");
                    }
                }
            }
        },
    )?;

    spin(node, pool)
}
