//! Replaces `stack_master/scripts/pose_to_odom_node.py`: `PoseStamped` to `Odometry` for
//! robot_localization, with a usable covariance (all zeros makes the EKF go NaN).

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::geometry_msgs::msg::PoseStamped;
use r2r::nav_msgs::msg::Odometry;
use r2r::QosProfile;
use unicorn_nodes::tools::Params;
use unicorn_nodes::{spin, NodeResult};

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "pose_to_odom_node", "")?;
    let child_frame_id = Params::of(&node).string("child_frame_id", "base_link");
    let logger = node.logger().to_owned();
    let publisher = node.create_publisher::<Odometry>("odom_out", QosProfile::default())?;
    let pool = LocalPool::new();
    let mut sub = node.subscribe::<PoseStamped>("pose_in", QosProfile::default())?;
    pool.spawner().spawn_local(async move {
        while let Some(m) = sub.next().await {
            let mut odom = Odometry {
                header: m.header,
                child_frame_id: child_frame_id.clone(),
                ..Default::default()
            };
            odom.pose.pose = m.pose;
            odom.pose.covariance = vec![0.0; 36];
            for (i, v) in [
                (0, 0.01),
                (7, 0.01),
                (14, 1e6),
                (21, 1e6),
                (28, 1e6),
                (35, 0.01),
            ] {
                odom.pose.covariance[i] = v;
            }
            odom.twist.covariance = vec![0.0; 36];
            if let Err(e) = publisher.publish(&odom) {
                r2r::log_error!(&logger, "publish failed: {e}");
            }
        }
    })?;
    spin(node, pool)
}
