//! ROS 2 node for `unicorn_globalplan::GlobalPlanner`. Replaces `gb_optimizer/global_planner_node.py` for
//! what `raceline_generator.launch.xml` starts (`create_map=false`): read the saved map, compute, publish
//! once, write `global_waypoints.json`, exit. Launched as `global_planner`.
//!
//! The computation blocks the single thread. The original does the same, and this mode has no callbacks
//! to keep responsive. `create_map=true` (live `/map`, keyboard prompt) is not ported and is refused at
//! startup, as is `enable_mintime=true`.

use r2r::std_msgs::msg::{Bool as BoolMsg, Float32, String as StringMsg};
use r2r::ur_msgs::msg::WpntArray;
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{Publisher, QosProfile};
use std::path::Path;
use std::time::{Duration, Instant};
use unicorn_globalplan::output::{package_share_dir, resolve_source_map_dir, waypoints_path};
use unicorn_globalplan::{GlobalPlanner, PlannerParams};
use unicorn_nodes::globalplan::{markers_to_msg, wpnts_to_msg};
use unicorn_nodes::{markers, params_to_yaml, NodeResult};

/// The topics are volatile and this node publishes once. The original took 30 s or more to get here, so its
/// peers from the same launch were up long before; this port takes a few seconds, so it waits for them.
const WAIT_FOR_SUBSCRIBERS: Duration = Duration::from_secs(10);
/// Time for a second late subscriber after the first shows up, and for reliable delivery before exit.
const SETTLE: Duration = Duration::from_secs(2);

/// Waits until every topic has a subscriber, or until the deadline. Sector slicers need all three.
fn wait_for_subscribers(
    topics: &[&Publisher<WpntArray>],
    bounds: &Publisher<MarkerArray>,
    deadline: Instant,
) -> bool {
    loop {
        let ready = bounds
            .get_inter_process_subscription_count()
            .is_ok_and(|n| n > 0)
            && topics.iter().all(|t| {
                t.get_inter_process_subscription_count()
                    .is_ok_and(|n| n > 0)
            });
        if ready {
            return true;
        }
        if Instant::now() >= deadline {
            return false;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "global_planner_node", "")?;
    let yaml = params_to_yaml(&node);
    let with_markers = markers::enabled(&yaml);
    let logger = node.logger().to_owned();
    let params: PlannerParams = serde_yaml::from_value(yaml)?;

    let qos = QosProfile::default;
    let iqp_pub = node.create_publisher::<WpntArray>("global_waypoints", qos())?;
    let center_pub = node.create_publisher::<WpntArray>("centerline_waypoints", qos())?;
    let center_markers_pub =
        node.create_publisher::<MarkerArray>("centerline_waypoints/markers", qos())?;
    let iqp_markers_pub =
        node.create_publisher::<MarkerArray>("global_waypoints/markers", qos())?;
    let bounds_pub = node.create_publisher::<MarkerArray>("trackbounds/markers", qos())?;
    let sp_pub = node.create_publisher::<WpntArray>("global_waypoints/shortest_path", qos())?;
    let sp_markers_pub =
        node.create_publisher::<MarkerArray>("global_waypoints/shortest_path/markers", qos())?;
    let map_info_pub = node.create_publisher::<StringMsg>("map_infos", qos())?;
    // The original only publishes this in create_map mode. Kept so the topic exists with its type.
    let _map_ready_pub = node.create_publisher::<BoolMsg>("map_ready", qos())?;
    let lap_time_pub = node.create_publisher::<Float32>("estimated_lap_time", qos())?;

    // Bad configuration: exit with a clear error, as the rules ask for at startup.
    let share = package_share_dir("stack_master")
        .ok_or("package stack_master not found in AMENT_PREFIX_PATH")?;
    let input_path = share.join("config").join(&params.racecar_version);
    let map_name = params.map.clone();
    let map_dir = resolve_source_map_dir(Path::new(&params.map_dir), &map_name);
    let mut planner = GlobalPlanner::new(params, &input_path, &map_dir)?;

    let start = Instant::now();
    let result = match planner.global_plan_loop() {
        Ok(r) => r,
        Err(e) => {
            // Offline and one-shot, so there is nothing to keep running for. The original also ends here,
            // by returning for the IOError and ValueError cases and by raising for the rest.
            r2r::log_error!(&logger, "[GB Planner]: {e}");
            return Err(e.into());
        }
    };
    for w in &result.warnings {
        r2r::log_warn!(&logger, "[GB Planner]: {w}");
    }
    let f = &result.file;
    r2r::log_info!(
        &logger,
        "[GB Planner]: {} ({:.2} s)",
        f.map_info_str.data,
        start.elapsed().as_secs_f64()
    );

    if wait_for_subscribers(
        &[&iqp_pub, &sp_pub],
        &bounds_pub,
        Instant::now() + WAIT_FOR_SUBSCRIBERS,
    ) {
        std::thread::sleep(SETTLE);
    } else {
        r2r::log_info!(&logger, "[GB Planner]: not every subscriber is up after {WAIT_FOR_SUBSCRIBERS:?}; publishing anyway");
    }

    // In the original's order. Track bounds go out whatever `markers` says: the slicers read them as data.
    if with_markers {
        center_markers_pub.publish(&markers_to_msg(&f.centerline_markers))?;
    }
    bounds_pub.publish(&markers_to_msg(&f.trackbounds_markers))?;
    center_pub.publish(&wpnts_to_msg(&f.centerline_waypoints))?;
    iqp_pub.publish(&wpnts_to_msg(&f.global_traj_wpnts_iqp))?;
    if with_markers {
        iqp_markers_pub.publish(&markers_to_msg(&f.global_traj_markers_iqp))?;
    }
    lap_time_pub.publish(&Float32 {
        data: f.est_lap_time.data as f32,
    })?;
    if with_markers {
        sp_markers_pub.publish(&markers_to_msg(&f.global_traj_markers_sp))?;
    }
    sp_pub.publish(&wpnts_to_msg(&f.global_traj_wpnts_sp))?;
    map_info_pub.publish(&StringMsg {
        data: f.map_info_str.data.clone(),
    })?;

    let path = waypoints_path(&share, &map_name);
    r2r::log_info!(
        &logger,
        "[INFO] WRITE_GLOBAL_WAYPOINTS: Writing global waypoints to {}",
        path.display()
    );
    f.write(&path)?;
    r2r::log_info!(
        &logger,
        "[GB Planner]: Successfully created map! Killing nodes..."
    );

    // Reliable delivery continues in the middleware's threads; give it time before the process exits.
    std::thread::sleep(SETTLE);
    Ok(())
}
