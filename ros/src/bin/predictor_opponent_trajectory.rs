//! ROS 2 node for `predictor_opponent_trajectory.py`, which `race.launch.xml` does not start:
//! predicts how an off-trajectory opponent rejoins `/opponent_trajectory`.
//!
//! Fits here use at most 30 points and take well under a millisecond, so they run in the callback.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::ur_msgs::msg::{OpponentTrajectory, ProjOppTraj, WpntArray};
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{Clock, ClockType, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_nodes::prediction::{opp_traj_from, opp_traj_to, proj_traj_from, Throttle};
use unicorn_nodes::{convert, markers, params_to_yaml, spin, NodeResult};
use unicorn_prediction::predictor_opponent_trajectory::PredictorNode;

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "predictor_opponent_trajectory", "")?;
    let markers_on = markers::enabled(&params_to_yaml(&node));
    let logger = node.logger().to_owned();

    let traj_pub =
        node.create_publisher::<OpponentTrajectory>("/opponent_trajectory", QosProfile::default())?;
    let marker_pub =
        node.create_publisher::<MarkerArray>("/opponent_traj_markerarray", QosProfile::default())?;

    let predictor: Rc<RefCell<Option<PredictorNode>>> = Rc::new(RefCell::new(None));
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    // Parameter services, which rclpy nodes always have.
    let (handler, mut events) = node.make_parameter_handler()?;
    spawner.spawn_local(handler)?;
    spawner.spawn_local(async move { while events.next().await.is_some() {} })?;

    let mut sub = node.subscribe::<WpntArray>("/global_waypoints", QosProfile::default())?;
    let (slot, log) = (predictor.clone(), logger.clone());
    spawner.spawn_local(async move {
        let mut throttle = Throttle::default();
        while let Some(m) = sub.next().await {
            let mut slot = slot.borrow_mut();
            if slot.is_some() {
                continue;
            }
            match PredictorNode::new(&convert::wpnts_from(&m.wpnts)) {
                Ok(p) => *slot = Some(p),
                Err(e) => {
                    if throttle.ready() {
                        r2r::log_error!(&log, "rejected /global_waypoints: {e}");
                    }
                }
            }
        }
    })?;

    let mut sub =
        node.subscribe::<OpponentTrajectory>("/opponent_trajectory", QosProfile::default())?;
    let slot = predictor.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            if let Some(p) = slot.borrow_mut().as_mut() {
                p.on_opponent_trajectory(opp_traj_from(&m));
            }
        }
    })?;

    let mut sub =
        node.subscribe::<ProjOppTraj>("/proj_opponent_trajectory", QosProfile::default())?;
    let mut clock = Clock::create(ClockType::RosTime)?;
    spawner.spawn_local(async move {
        let mut throttle = Throttle::default();
        while let Some(m) = sub.next().await {
            let mut slot = predictor.borrow_mut();
            let Some(p) = slot.as_mut() else { continue };
            let traj = match p.on_proj_opp_traj(&proj_traj_from(&m)) {
                Ok(Some(t)) => t,
                Ok(None) => continue,
                Err(e) => {
                    // The original's process would die here.
                    if throttle.ready() {
                        r2r::log_error!(&logger, "prediction failed: {e}");
                    }
                    continue;
                }
            };
            let stamp = clock.get_now().unwrap_or(Duration::ZERO);
            if let Err(e) = traj_pub.publish(&opp_traj_to(&traj, stamp)) {
                if throttle.ready() {
                    r2r::log_error!(&logger, "publish failed: {e}");
                }
            }
            if markers_on {
                let points = traj.oppwpnts.iter().map(|w| [w.x_m, w.y_m]);
                let line = markers::line("map", 0, 0.07, [1.0, 0.0, 0.0, 0.8], points);
                let _ = marker_pub.publish(&MarkerArray {
                    markers: vec![line],
                });
            }
        }
    })?;

    spin(node, pool)
}
