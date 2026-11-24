//! ROS 2 node for `unicorn_virtual::dynamic_obstacle_publisher`. Replaces `creating_autonomous_car/
//! simulator/obstacle_publisher/dynamic_obstacle_publisher.py`.
//!
//! `/dynamic_obstacle_state` is a marker topic used as data: `gym_bridge` reads it.
//!
//! The original derives `<stack_master>/maps/<map_name>` from its own file path. A binary cannot, so
//! the new parameter `maps_dir` (default `stack_master/maps`) gives the parent directory.
//!
//! Left out: the DELETE marker on shutdown. `spin` has no shutdown hook and no signal handling is
//! available without a new dependency, so `gym_bridge` keeps the last obstacle after this node exits.

use futures::executor::LocalPool;
use r2r::std_msgs::msg::Header;
use r2r::visualization_msgs::msg::{Marker, MarkerArray};
use r2r::{Clock, ClockType, QosProfile};
use std::path::Path;
use std::time::Duration;
use unicorn_nodes::node_util::{bool_or, f64_or, i64_or, now, on_timer, str_or};
use unicorn_nodes::{markers, params_to_yaml, spin, NodeResult};
use unicorn_pf::ChaChaPfRng;
use unicorn_virtual::dynamic_obstacle_publisher::{
    DynamicObstacleParams, DynamicObstaclePublisher,
};

const CUBE: i32 = 1;

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "dynamic_obstacle_publisher", "")?;
    let y = params_to_yaml(&node);
    let d = DynamicObstacleParams::default();
    let params = DynamicObstacleParams {
        update_rate: f64_or(&y, "update_rate", d.update_rate),
        speed_scaler: f64_or(&y, "speed_scaler", d.speed_scaler),
        constant_speed: bool_or(&y, "constant_speed", d.constant_speed),
        starting_s: f64_or(&y, "starting_s", d.starting_s),
        obstacle_length_m: f64_or(&y, "obstacle_length_m", d.obstacle_length_m),
        obstacle_width_m: f64_or(&y, "obstacle_width_m", d.obstacle_width_m),
        map_name: str_or(&y, "map_name", &d.map_name),
        trajectory_csv: str_or(&y, "trajectory_csv", &d.trajectory_csv),
        reactive: bool_or(&y, "reactive", d.reactive),
        reactive_freq: f64_or(&y, "reactive_freq", d.reactive_freq),
    };
    if !(params.update_rate > 0.0) {
        return Err("update_rate must be positive".into());
    }
    let logger = node.logger().to_owned();
    let map_dir = Path::new(&str_or(&y, "maps_dir", "stack_master/maps")).join(&params.map_name);
    let csv = map_dir.join(&params.trajectory_csv);
    if !csv.exists() {
        r2r::log_warn!(&logger, "Centerline not found: {}", csv.display());
    }
    let looptime = 1.0 / params.update_rate;
    let rng = ChaChaPfRng::seed(i64_or(&y, "seed", 0) as u64);
    let mut publisher = DynamicObstaclePublisher::new(params, &map_dir, rng);
    if publisher.waypoints.is_empty() {
        r2r::log_error!(&logger, "Empty centerline CSV");
    }
    r2r::log_info!(&logger, "[DynamicObstaclePublisher] Loaded {} waypoints; publishing state to /dynamic_obstacle_state", publisher.waypoints.len());

    let q = QosProfile::default;
    let state_pub = node.create_publisher::<Marker>("/dynamic_obstacle_state", q())?;
    let marker_pub =
        node.create_publisher::<MarkerArray>("/dynamic_obstacle_marker", q().keep_last(1))?;
    let pool = LocalPool::new();
    let spawner = pool.spawner();
    let markers_on = markers::enabled(&y);
    let mut clock = Clock::create(ClockType::RosTime)?;
    on_timer(
        &mut node,
        &spawner,
        Duration::from_secs_f64(looptime),
        move || {
            let Some(s) = publisher.step() else {
                return;
            };
            let (_, stamp) = now(&mut clock);
            let mut m = Marker {
                header: Header {
                    stamp,
                    frame_id: "map".into(),
                },
                id: s.id,
                type_: CUBE,
                ..Default::default()
            };
            m.pose.position.x = s.x;
            m.pose.position.y = s.y;
            m.pose.orientation.z = s.qz;
            m.pose.orientation.w = s.qw;
            m.scale.x = s.scale_x;
            m.scale.y = s.scale_y;
            m.scale.z = 0.5;
            m.color.r = 1.0;
            m.color.a = 1.0;
            let _ = state_pub.publish(&m);
            if markers_on {
                m.color.a = 0.8;
                let _ = marker_pub.publish(&MarkerArray { markers: vec![m] });
            }
        },
    )?;
    spin(node, pool)
}
