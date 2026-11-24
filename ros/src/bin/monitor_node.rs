//! ROS 2 node for `pitwall/scripts/monitor_node.py`: recorder CPU and memory, logged through pitwall.

use futures::{executor::LocalPool, task::LocalSpawnExt};
use std::time::{Duration, Instant};
use unicorn_nodes::tools::{Params, Pitwall};
use unicorn_nodes::{spin, NodeResult};
use unicorn_tools::pitwall::{find_pids, load1, read_proc, RecorderMonitor, Telemetry};

/// `os.sysconf`, through `getconf` since this node has no libc binding.
fn getconf(name: &str, default: f64) -> f64 {
    std::process::Command::new("getconf")
        .arg(name)
        .output()
        .ok()
        .and_then(|o| String::from_utf8_lossy(&o.stdout).trim().parse().ok())
        .unwrap_or(default)
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "pitwall_monitor", "")?;
    let needle = Params::of(&node).string("watch_cmdline", "bag record");
    let mut pitwall = Pitwall::new(
        &mut node,
        &[
            "monitor/recorder_cpu_percent",
            "monitor/recorder_rss_mb",
            "monitor/system_load1",
        ],
    )?;
    let clk = getconf("CLK_TCK", 100.0);
    let page_mb = getconf("PAGESIZE", 4096.0) / (1024.0 * 1024.0);
    r2r::log_info!(
        node.logger(),
        "pitwall_monitor: watching processes matching '{needle}'"
    );
    let pool = LocalPool::new();
    let mut timer = node.create_wall_timer(Duration::from_secs(1))?;
    let start = Instant::now();
    pool.spawner().spawn_local(async move {
        let mut monitor = RecorderMonitor::default();
        while timer.tick().await.is_ok() {
            let samples: Vec<(i32, u64, f64)> = find_pids(&needle)
                .into_iter()
                .filter_map(|pid| read_proc(pid).map(|(cpu, rss)| (pid, cpu, rss as f64 * page_mb)))
                .collect();
            let (cpu, rss) = monitor.tick(start.elapsed().as_secs_f64(), clk, &samples);
            pitwall.log("monitor/recorder_cpu_percent", cpu);
            pitwall.log("monitor/recorder_rss_mb", rss);
            if let Some(l) = load1() {
                pitwall.log("monitor/system_load1", l);
            }
        }
    })?;
    spin(node, pool)
}
