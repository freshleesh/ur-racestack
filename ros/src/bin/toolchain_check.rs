//! Publishes and receives one `ur_msgs/WpntArray` to prove the toolchain works end to end.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::ur_msgs::msg::{Wpnt, WpntArray};
use r2r::QosProfile;
use std::cell::Cell;
use std::rc::Rc;
use std::time::{Duration, Instant};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "toolchain_check", "")?;
    let publisher =
        node.create_publisher::<WpntArray>("/toolchain_check", QosProfile::default())?;
    let mut sub = node.subscribe::<WpntArray>("/toolchain_check", QosProfile::default())?;
    let got = Rc::new(Cell::new(0usize));
    let got2 = got.clone();
    let mut pool = LocalPool::new();
    pool.spawner().spawn_local(async move {
        if let Some(m) = sub.next().await {
            got2.set(m.wpnts.len());
        }
    })?;
    let start = Instant::now();
    while got.get() == 0 && start.elapsed() < Duration::from_secs(10) {
        let mut msg = WpntArray::default();
        msg.wpnts.push(Wpnt {
            id: 7,
            x_m: 1.5,
            ..Default::default()
        });
        publisher.publish(&msg)?;
        node.spin_once(Duration::from_millis(50));
        pool.run_until_stalled();
    }
    assert_eq!(got.get(), 1, "no message received within 10 s");
    println!(
        "OK: received a WpntArray over {}",
        std::env::var("RMW_IMPLEMENTATION").unwrap_or_default()
    );
    Ok(())
}
