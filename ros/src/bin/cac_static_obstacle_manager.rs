//! ROS 2 node for `CacStaticObstacleManager`. Replaces `creating_autonomous_car/simulator/
//! obstacle_publisher/static_obstacle_manager.py`; the node name stays `static_obstacle_manager`.
//!
//! `/static_obstacles` is a marker topic used as data: `gym_bridge` reads obstacle positions from it.
//!
//! r2r has no interactive marker server, so the RViz "Clear Obstacles" button is left out.
//! `/sim/clear_obstacles` (`std_msgs/Empty`) is added to do the same thing.

use futures::executor::LocalPool;
use r2r::geometry_msgs::msg::PointStamped;
use r2r::std_msgs::msg::{Empty, Header};
use r2r::visualization_msgs::msg::{Marker, MarkerArray};
use r2r::{Clock, ClockType, Publisher, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_nodes::node_util::{f64_or, now, on_msg, on_timer, point_from};
use unicorn_nodes::{markers, params_to_yaml, spin, NodeResult};
use unicorn_virtual::msgs::MarkerAction;
use unicorn_virtual::static_obstacle_manager::CacStaticObstacleManager;

const SPHERE: i32 = 2;
const DELETEALL: i32 = 3;

struct Out {
    manager: CacStaticObstacleManager,
    clock: Clock,
    positions: Publisher<MarkerArray>,
    visual: Publisher<MarkerArray>,
    markers_on: bool,
}

impl Out {
    /// `publish_obstacles`: invisible flat spheres carrying positions.
    fn publish_obstacles(&mut self) {
        let (_, stamp) = now(&mut self.clock);
        let header = Header {
            stamp,
            frame_id: "map".into(),
        };
        let list = self
            .manager
            .publish_obstacles()
            .iter()
            .map(|s| {
                let mut m = Marker {
                    header: header.clone(),
                    id: s.id,
                    type_: SPHERE,
                    ..Default::default()
                };
                if s.action == MarkerAction::DeleteAll {
                    m.action = DELETEALL;
                }
                m.pose.position.x = s.x;
                m.pose.position.y = s.y;
                m.pose.orientation.w = 1.0;
                m.scale.x = s.scale_x;
                m.scale.y = s.scale_y;
                m.scale.z = 0.01;
                m
            })
            .collect();
        let _ = self.positions.publish(&MarkerArray { markers: list });
    }

    /// `publish_markers`: blue cylinders, on a click or clear only.
    fn publish_markers(&mut self) {
        if !self.markers_on {
            return;
        }
        let d = self.manager.obstacle_diameter_m;
        let mut list: Vec<Marker> = self
            .manager
            .static_obstacles
            .iter()
            .enumerate()
            .map(|(i, &(x, y))| {
                let mut m = markers::at(
                    "map",
                    i as i32,
                    markers::CYLINDER,
                    x,
                    y,
                    d,
                    [0.0, 0.0, 1.0, 0.8],
                );
                m.pose.position.z = 0.25;
                m
            })
            .collect();
        if list.is_empty() {
            let mut m = Marker::default();
            m.header.frame_id = "map".into();
            m.action = DELETEALL;
            list.push(m);
        }
        let _ = self.visual.publish(&MarkerArray { markers: list });
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "static_obstacle_manager", "")?;
    let y = params_to_yaml(&node);
    let q = QosProfile::default;
    let out = Rc::new(RefCell::new(Out {
        manager: CacStaticObstacleManager::new(f64_or(&y, "obstacle_diameter_m", 0.5)),
        clock: Clock::create(ClockType::RosTime)?,
        positions: node.create_publisher::<MarkerArray>("/static_obstacles", q())?,
        visual: node
            .create_publisher::<MarkerArray>("/static_obstacle_markers", q().keep_last(1))?,
        markers_on: markers::enabled(&y),
    }));
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let o = out.clone();
    on_msg::<PointStamped, _>(&mut node, &spawner, "/clicked_point", q(), move |msg| {
        let (x, y) = point_from(&msg);
        let mut o = o.borrow_mut();
        o.manager.clicked_point_cb(x, y);
        o.publish_obstacles();
        o.publish_markers();
    })?;
    let o = out.clone();
    on_msg::<Empty, _>(
        &mut node,
        &spawner,
        "/sim/clear_obstacles",
        q(),
        move |_| {
            let mut o = o.borrow_mut();
            o.manager.clear();
            o.publish_obstacles();
            o.publish_markers();
        },
    )?;
    on_timer(&mut node, &spawner, Duration::from_millis(100), move || {
        out.borrow_mut().publish_obstacles()
    })?;
    spin(node, pool)
}
