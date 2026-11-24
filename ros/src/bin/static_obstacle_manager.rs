//! ROS 2 node for `StaticObstacleManager`. Replaces `virtual_perception/static_obstacle_manager.py`.
//! The `creating_autonomous_car` node of the same name is `cac_static_obstacle_manager`.

use futures::executor::LocalPool;
use r2r::geometry_msgs::msg::PointStamped;
use r2r::std_msgs::msg::{Empty, Header};
use r2r::ur_msgs::msg::ObstacleArray;
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{Clock, ClockType, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_nodes::node_util::{f64_or, now, on_msg, on_timer, point_from, str_or};
use unicorn_nodes::{convert, markers, params_to_yaml, spin, NodeResult};
use unicorn_virtual::static_obstacle_manager::StaticObstacleManager;

const CUBE: i32 = 1;
const DELETE: i32 = 2;

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "static_obstacle_manager", "")?;
    let y = params_to_yaml(&node);
    let topic = str_or(&y, "topic", "/sim/static_obstacles");
    let size = f64_or(&y, "size", 0.3);
    let manager = Rc::new(RefCell::new(StaticObstacleManager::new(size, &topic)));
    let logger = node.logger().to_owned();
    r2r::log_info!(
        &logger,
        "[static_obstacle_manager] RViz \"Publish Point\" to add; /sim/clear_obstacles to clear"
    );

    let q = QosProfile::default;
    let publisher = node.create_publisher::<ObstacleArray>(&topic, q())?;
    let viz = node.create_publisher::<MarkerArray>("/vil/opponents_viz", q().keep_last(1))?;
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let (m, log) = (manager.clone(), logger.clone());
    on_msg::<PointStamped, _>(&mut node, &spawner, "/clicked_point", q(), move |msg| {
        let (x, y) = point_from(&msg);
        let mut m = m.borrow_mut();
        m.click_cb(x, y);
        r2r::log_info!(
            &log,
            "[static_obstacle_manager] added @ ({x:.2}, {y:.2}) (total {})",
            m.obstacles.len()
        );
    })?;
    let m = manager.clone();
    on_msg::<Empty, _>(
        &mut node,
        &spawner,
        "/sim/clear_obstacles",
        q(),
        move |_| m.borrow_mut().clear_cb(),
    )?;

    let markers_on = markers::enabled(&y);
    let mut clock = Clock::create(ClockType::RosTime)?;
    let mut prev_n = 0usize;
    on_timer(&mut node, &spawner, Duration::from_millis(100), move || {
        let (_, stamp) = now(&mut clock);
        let m = manager.borrow();
        let header = Header {
            stamp: stamp.clone(),
            frame_id: "map".into(),
        };
        let _ = publisher.publish(&ObstacleArray {
            header,
            obstacles: convert::obstacles_to(&m.publish()),
        });
        if markers_on {
            let mut out = Vec::new();
            for (i, &(x, y)) in m.obstacles.iter().enumerate() {
                let mut mk = markers::at("map", i as i32, CUBE, x, y, m.size, [0.0, 0.0, 1.0, 0.8]);
                mk.header.stamp = stamp.clone();
                mk.ns = "static_obs".into();
                mk.pose.position.z = 0.1;
                mk.scale.z = 0.2;
                mk.lifetime.nanosec = 300_000_000;
                out.push(mk);
            }
            // Per-id DELETE: this topic is shared with the opponent box.
            for i in m.obstacles.len()..prev_n {
                let mut mk = markers::at("map", i as i32, CUBE, 0.0, 0.0, 0.0, [0.0; 4]);
                mk.ns = "static_obs".into();
                mk.action = DELETE;
                out.push(mk);
            }
            let _ = viz.publish(&MarkerArray { markers: out });
        }
        prev_n = m.obstacles.len();
    })?;
    spin(node, pool)
}
