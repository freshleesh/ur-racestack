//! Replaces `stack_master/scripts/map_relay_node.py`: republishes `/map` periodically so that remote
//! subscribers joining late still receive it.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::nav_msgs::msg::OccupancyGrid;
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_nodes::tools::Params;
use unicorn_nodes::{latched_qos, spin, NodeResult};

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "map_relay_node", "")?;
    let period = Params::of(&node).f64("period", 3.0);
    if !(period > 0.0) {
        return Err(format!("period must be positive, got {period}").into());
    }
    let logger = node.logger().to_owned();
    let publisher = Rc::new(node.create_publisher::<OccupancyGrid>("/map_relay", latched_qos())?);
    let latest: Rc<RefCell<Option<OccupancyGrid>>> = Rc::new(RefCell::new(None));
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let mut sub = node.subscribe::<OccupancyGrid>("/map", latched_qos())?;
    let (l, p, log) = (latest.clone(), publisher.clone(), logger.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            if l.borrow().is_none() {
                r2r::log_info!(&log, "Map received, relaying...");
            }
            if let Err(e) = p.publish(&m) {
                r2r::log_error!(&log, "publish failed: {e}");
            }
            *l.borrow_mut() = Some(m);
        }
    })?;

    let mut timer = node.create_timer(Duration::from_secs_f64(period))?;
    spawner.spawn_local(async move {
        while timer.tick().await.is_ok() {
            if let Some(m) = latest.borrow().as_ref() {
                if let Err(e) = publisher.publish(m) {
                    r2r::log_error!(&logger, "publish failed: {e}");
                }
            }
        }
    })?;
    r2r::log_info!(node.logger(), "Map relay node started (period={period}s)");
    spin(node, pool)
}
