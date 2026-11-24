//! ROS 2 node for `unicorn_tools::frenet_odom_republisher`.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::geometry_msgs::msg::PoseStamped;
use r2r::nav_msgs::msg::Odometry;
use r2r::ur_msgs::msg::WpntArray;
use r2r::QosProfile;
use std::cell::RefCell;
use std::rc::Rc;
use unicorn_nodes::{convert, spin, NodeResult};
use unicorn_tools::frenet_odom_republisher::{FrenetOdomRepublisher, OdomInput};

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "frenet_odom_republisher", "")?;
    let logger = node.logger().to_owned();
    let odom_pub =
        node.create_publisher::<Odometry>("/car_state/frenet/odom", QosProfile::default())?;
    let pose_pub =
        node.create_publisher::<PoseStamped>("/car_state/frenet/pose", QosProfile::default())?;
    let state = Rc::new(RefCell::new(FrenetOdomRepublisher::new()));
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let mut sub = node.subscribe::<WpntArray>("/global_waypoints", QosProfile::default())?;
    let (s, log) = (state.clone(), logger.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            if let Err(e) = s
                .borrow_mut()
                .on_global_waypoints(&convert::wpnts_from(&m.wpnts))
            {
                r2r::log_error!(&log, "rejected /global_waypoints: {e}");
            }
        }
    })?;

    let mut sub = node.subscribe::<Odometry>("car_state/odom", QosProfile::default())?;
    spawner.spawn_local(async move {
        while let Some(mut m) = sub.next().await {
            let (p, q, v) = (
                &m.pose.pose.position,
                &m.pose.pose.orientation,
                &m.twist.twist.linear,
            );
            let input = OdomInput {
                x: p.x,
                y: p.y,
                qx: q.x,
                qy: q.y,
                qz: q.z,
                qw: q.w,
                vx: v.x,
                vy: v.y,
            };
            let Some(out) = state.borrow().on_odom(&input) else {
                continue;
            };
            m.child_frame_id = out.closest_index.to_string();
            m.pose.pose.position.x = out.s;
            m.pose.pose.position.y = out.d;
            m.twist.twist.linear.x = out.s_dot;
            m.twist.twist.linear.y = out.d_dot;
            let mut pose = PoseStamped {
                header: m.header.clone(),
                ..Default::default()
            };
            pose.pose.position.x = out.s;
            pose.pose.position.y = out.d;
            if let Err(e) = pose_pub.publish(&pose).and_then(|()| odom_pub.publish(&m)) {
                r2r::log_error!(&logger, "publish failed: {e}");
            }
        }
    })?;

    spin(node, pool)
}
