//! ROS 2 node for `gaussian_process_opp_traj.py` (launched as `GP_trajectory`, with
//! `taskset -c 1`): fits half laps from `/proj_opponent_trajectory` onto `/opponent_trajectory`.
//!
//! A fit takes about 100 ms, so it runs on one worker thread and the executor keeps spinning. A
//! message that arrives during a fit is dropped, which is what the original does: it waits with a
//! subscription that exists only between fits. A queue here would change which data gets fitted.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::ur_msgs::msg::{OpponentTrajectory, ProjOppTraj, WpntArray};
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{Clock, ClockType, Publisher, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::mpsc::{sync_channel, Receiver, SyncSender, TrySendError};
use std::time::Duration;
use unicorn_core::msgs as core_msgs;
use unicorn_nodes::prediction::{flag, opp_traj_to, proj_traj_from, Throttle};
use unicorn_nodes::{convert, markers, params_to_yaml, spin, NodeResult};
use unicorn_prediction::gaussian_process_opp_traj::{GpOppTrajNode, Params};

struct Worker {
    gp: GpOppTrajNode,
    rx: Receiver<core_msgs::ProjOppTraj>,
    traj_pub: Publisher<OpponentTrajectory>,
    marker_pub: Publisher<MarkerArray>,
    markers_on: bool,
    logger: String,
}

impl Worker {
    fn run(mut self) {
        let mut clock = match Clock::create(ClockType::RosTime) {
            Ok(c) => Some(c),
            Err(e) => {
                r2r::log_error!(&self.logger, "no clock, stamps will be zero: {e}");
                None
            }
        };
        let mut throttle = Throttle::default();
        while let Ok(msg) = self.rx.recv() {
            let out = match self.gp.on_proj_opp_traj(&msg) {
                Ok(out) => out,
                Err(e) => {
                    // The original's process would die here. Later messages can still be used.
                    if throttle.ready() {
                        r2r::log_error!(&self.logger, "GP update failed: {e}");
                    }
                    continue;
                }
            };
            let stamp = clock
                .as_mut()
                .and_then(|c| c.get_now().ok())
                .unwrap_or(Duration::ZERO);
            for t in &out {
                if let Err(e) = self.traj_pub.publish(&opp_traj_to(t, stamp)) {
                    if throttle.ready() {
                        r2r::log_error!(&self.logger, "publish failed: {e}");
                    }
                }
                if self.markers_on {
                    let points = t.oppwpnts.iter().map(|w| [w.x_m, w.y_m]);
                    let line = markers::line("map", 0, 0.07, [1.0, 1.0, 0.0, 1.0], points);
                    let _ = self.marker_pub.publish(&MarkerArray {
                        markers: vec![line],
                    });
                }
            }
        }
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "gaussian_process_opp_traj", "")?;
    let yaml = params_to_yaml(&node);
    let markers_on = markers::enabled(&yaml);
    let params = Params {
        fix_gp_sanity: flag(&node, &yaml, "fix_gp_sanity")?,
        fix_gp_var_align: flag(&node, &yaml, "fix_gp_var_align")?,
        fix_gp_prune: flag(&node, &yaml, "fix_gp_prune")?,
    };
    let logger = node.logger().to_owned();

    let traj_pub =
        node.create_publisher::<OpponentTrajectory>("/opponent_trajectory", QosProfile::default())?;
    let marker_pub =
        node.create_publisher::<MarkerArray>("/opponent_traj_markerarray", QosProfile::default())?;

    // Capacity 0: `try_send` succeeds only while the worker is waiting in `recv`, that is, not fitting.
    let to_worker: Rc<RefCell<Option<SyncSender<core_msgs::ProjOppTraj>>>> =
        Rc::new(RefCell::new(None));

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    // Parameter services, which rclpy nodes always have.
    let (handler, mut events) = node.make_parameter_handler()?;
    spawner.spawn_local(handler)?;
    spawner.spawn_local(async move { while events.next().await.is_some() {} })?;

    let mut sub = node.subscribe::<WpntArray>("/global_waypoints", QosProfile::default())?;
    let (slot, log) = (to_worker.clone(), logger.clone());
    spawner.spawn_local(async move {
        let mut throttle = Throttle::default();
        let mut publishers = Some((traj_pub, marker_pub));
        while let Some(m) = sub.next().await {
            if slot.borrow().is_some() {
                continue;
            }
            let gp = match GpOppTrajNode::with_params(&convert::wpnts_from(&m.wpnts), params) {
                Ok(gp) => gp,
                Err(e) => {
                    if throttle.ready() {
                        r2r::log_error!(&log, "rejected /global_waypoints: {e}");
                    }
                    continue;
                }
            };
            let Some((traj_pub, marker_pub)) = publishers.take() else {
                continue;
            };
            let (tx, rx) = sync_channel(0);
            let worker = Worker {
                gp,
                rx,
                traj_pub,
                marker_pub,
                markers_on,
                logger: log.clone(),
            };
            match std::thread::Builder::new()
                .name("gp_fit".to_owned())
                .spawn(move || worker.run())
            {
                Ok(_) => *slot.borrow_mut() = Some(tx),
                Err(e) => r2r::log_error!(&log, "cannot start the GP thread: {e}"),
            }
        }
    })?;

    let mut sub =
        node.subscribe::<ProjOppTraj>("/proj_opponent_trajectory", QosProfile::default())?;
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let Some(tx) = to_worker.borrow().clone() else {
                continue;
            };
            let msg = proj_traj_from(&m);
            let on_trajectory = msg.opp_is_on_trajectory;
            match tx.try_send(msg) {
                Ok(()) => {}
                Err(TrySendError::Full(_)) if on_trajectory => {
                    r2r::log_warn!(
                        &logger,
                        "dropped /proj_opponent_trajectory that arrived during a GP fit"
                    );
                }
                Err(TrySendError::Full(_)) => {}
                Err(TrySendError::Disconnected(_)) => {
                    r2r::log_error!(&logger, "the GP thread has stopped")
                }
            }
        }
    })?;

    spin(node, pool)
}
