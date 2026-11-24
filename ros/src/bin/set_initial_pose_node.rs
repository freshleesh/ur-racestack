//! Replaces `stack_master/scripts/set_initial_pose_node.py`: an RViz "2D Pose Estimate" finishes the
//! current cartographer trajectory and, 0.5 s later, starts a new one at that pose.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::cartographer_ros_msgs::srv::{FinishTrajectory, StartTrajectory};
use r2r::geometry_msgs::msg::PoseWithCovarianceStamped;
use r2r::QosProfile;
use std::cell::Cell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_nodes::tools::{delay, Params};
use unicorn_nodes::{spin, NodeResult};

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "set_initial_pose_node", "")?;
    let p = Params::of(&node);
    let config_dir = p.string("config_dir", "");
    let config_base = p.string("config_base", "localization_2d.lua");
    let logger = node.logger().to_owned();
    r2r::log_info!(&logger, "Config directory: {config_dir}");
    r2r::log_info!(&logger, "Config basename: {config_base}");

    let finish =
        Rc::new(node.create_client::<FinishTrajectory::Service>(
            "/finish_trajectory",
            QosProfile::default(),
        )?);
    let start = Rc::new(
        node.create_client::<StartTrajectory::Service>("/start_trajectory", QosProfile::default())?,
    );

    // RViz publishes /initialpose as best effort; a reliable subscriber would receive nothing.
    let qos = QosProfile::default().keep_last(10).best_effort();
    let mut sub = node.subscribe::<PoseWithCovarianceStamped>("/initialpose", qos)?;

    // 0 is the trajectory saved during mapping, so localization starts with trajectory 1.
    let trajectory_num = Rc::new(Cell::new(1));
    let pool = LocalPool::new();
    let spawner = pool.spawner();
    let inner = spawner.clone();
    spawner.spawn_local(async move {
        r2r::log_info!(
            &logger,
            "Click the '2D Pose Estimate' button in RViz to set the robot's pose..."
        );
        while let Some(msg) = sub.next().await {
            let num = trajectory_num.get();
            r2r::log_info!(&logger, "Finishing trajectory {num}");
            let req = FinishTrajectory::Request {
                trajectory_id: num,
                ..Default::default()
            };
            let finished = match finish.request(&req) {
                Ok(f) => f,
                Err(e) => {
                    r2r::log_error!(&logger, "Error finishing trajectory: {e}");
                    continue;
                }
            };
            let (start, config_dir, config_base, log, counter) = (
                start.clone(),
                config_dir.clone(),
                config_base.clone(),
                logger.clone(),
                trajectory_num.clone(),
            );
            // Each click runs on its own task so that a slow service does not hold up the next.
            let spawned = inner.spawn_local(async move {
                if let Err(e) = finished.await {
                    r2r::log_error!(&log, "Error finishing trajectory: {e}");
                    return;
                }
                r2r::log_info!(&log, "Trajectory finished successfully");
                delay(Duration::from_millis(500)).await;
                let req = StartTrajectory::Request {
                    configuration_directory: config_dir,
                    configuration_basename: config_base,
                    use_initial_pose: true,
                    initial_pose: msg.pose.pose,
                    relative_to_trajectory_id: 0,
                };
                let done = match start.request(&req) {
                    Ok(f) => f.await,
                    Err(e) => Err(e),
                };
                match done {
                    Ok(r) => {
                        r2r::log_info!(&log, "New trajectory started with ID: {}", r.trajectory_id);
                        counter.set(counter.get() + 1);
                    }
                    Err(e) => r2r::log_error!(&log, "Error starting new trajectory: {e}"),
                }
            });
            if spawned.is_err() {
                r2r::log_error!(&logger, "could not schedule the trajectory restart");
            }
        }
    })?;
    spin(node, pool)
}
