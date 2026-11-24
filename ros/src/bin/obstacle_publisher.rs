//! ROS 2 node for `unicorn_virtual::obstacle_publisher`. Replaces `f1tenth_gym_ros/obstacle_publisher.py`.
//!
//! The original waits inside its constructor for the first messages; here the timer does nothing until
//! they have arrived. In `lidar` mode the original publishes `/map` after the clear and after the paint
//! within one tick; `step()` paints both before returning, so the two publishes carry the final map.

use futures::executor::LocalPool;
use r2r::nav_msgs::msg::{OccupancyGrid, Odometry};
use r2r::std_msgs::msg::Header;
use r2r::ur_msgs::msg::{ObstacleArray, OppWpnt, OpponentTrajectory, WpntArray};
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{Clock, ClockType, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_core::Wpnt;
use unicorn_nodes::node_util::{bool_or, f64_or, now, on_msg, on_timer, str_or};
use unicorn_nodes::{convert, latched_qos, markers, params_to_yaml, spin, NodeResult};
use unicorn_pf::utils::MapInfo;
use unicorn_virtual::obstacle_publisher::{
    MapGrid, ObstaclePublisher, ObstaclePublisherParams, LOOPTIME,
};

#[derive(Default)]
struct Waiting {
    global: Option<Vec<Wpnt>>,
    trajectory: Option<Vec<Wpnt>>,
    map: Option<OccupancyGrid>,
}

fn grid(m: &OccupancyGrid) -> MapGrid {
    MapGrid {
        width: i64::from(m.info.width),
        info: MapInfo {
            resolution: f64::from(m.info.resolution),
            origin_x: m.info.origin.position.x,
            origin_y: m.info.origin.position.y,
            origin_yaw: unicorn_nodes::yaw_from_quat(&m.info.origin.orientation),
        },
        data: m.data.clone(),
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "obstacle_publisher", "")?;
    let y = params_to_yaml(&node);
    let d = ObstaclePublisherParams::default();
    let params = ObstaclePublisherParams {
        speed_scaler: f64_or(&y, "speed_scaler", d.speed_scaler),
        constant_speed: bool_or(&y, "constant_speed", d.constant_speed),
        trajectory: str_or(&y, "trajectory", &d.trajectory),
        start_s: f64_or(&y, "start_s", d.start_s),
        opp_type: str_or(&y, "type", &d.opp_type),
    };
    let topic = params
        .waypoints_topic()
        .ok_or_else(|| format!("Invalid trajectory type '{}'", params.trajectory))?;
    let is_lidar = params.opp_type == "lidar";
    let logger = node.logger().to_owned();

    let waiting = Rc::new(RefCell::new(Waiting::default()));
    let publisher: Rc<RefCell<Option<ObstaclePublisher>>> = Rc::new(RefCell::new(None));
    let q = QosProfile::default;
    let obstacle_pub = node.create_publisher::<ObstacleArray>("/perception/obstacles", q())?;
    let marker_pub = node.create_publisher::<MarkerArray>("/dummy_obstacle_markers", q())?;
    let traj_pub = node.create_publisher::<OpponentTrajectory>("/opponent_waypoints", q())?;
    let map_pub = node.create_publisher::<OccupancyGrid>("/map", latched_qos())?;
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    // Stored but unused by the original as well.
    on_msg::<Odometry, _>(&mut node, &spawner, "/car_state/odom_frenet", q(), |_| {})?;
    let w = waiting.clone();
    on_msg::<WpntArray, _>(&mut node, &spawner, "/global_waypoints", q(), move |m| {
        let mut w = w.borrow_mut();
        if w.global.is_none() {
            w.global = Some(convert::wpnts_from(&m.wpnts));
        }
    })?;
    let w = waiting.clone();
    on_msg::<WpntArray, _>(&mut node, &spawner, topic, q(), move |m| {
        w.borrow_mut().trajectory = Some(convert::wpnts_from(&m.wpnts));
    })?;
    let (w, p) = (waiting.clone(), publisher.clone());
    on_msg::<OccupancyGrid, _>(&mut node, &spawner, "/map", latched_qos(), move |m| {
        if let Some(pb) = p.borrow_mut().as_mut() {
            pb.map_cb(&m.data);
        } else {
            w.borrow_mut().map.get_or_insert(m);
        }
    })?;

    let markers_on = markers::enabled(&y);
    let mut clock = Clock::create(ClockType::RosTime)?;
    let mut map_template: Option<OccupancyGrid> = None;
    let mut failures = 0u32;
    on_timer(
        &mut node,
        &spawner,
        Duration::from_secs_f64(LOOPTIME),
        move || {
            let mut slot = publisher.borrow_mut();
            if slot.is_none() {
                let mut w = waiting.borrow_mut();
                let ready =
                    w.global.is_some() && w.trajectory.is_some() && (!is_lidar || w.map.is_some());
                if !ready {
                    return;
                }
                let map = w.map.as_ref().map(grid);
                let (g, t) = (
                    w.global.as_deref().unwrap_or_default(),
                    w.trajectory.as_deref().unwrap_or_default(),
                );
                match ObstaclePublisher::new(params.clone(), g, t, map) {
                    Ok(pb) => {
                        *slot = Some(pb);
                        map_template = w.map.take();
                        r2r::log_info!(&logger, "Obstacle Publisher Ready");
                    }
                    Err(e) => {
                        if failures % 50 == 0 {
                            r2r::log_error!(&logger, "cannot start: {e}");
                        }
                        failures += 1;
                        w.global = None;
                        w.trajectory = None;
                    }
                }
                return;
            }
            let Some(pb) = slot.as_mut() else {
                return;
            };
            let tick = pb.step();
            let (_, stamp) = now(&mut clock);
            let frenet = Header {
                stamp,
                frame_id: "frenet".into(),
            };
            if let Some(o) = &tick.obstacle {
                let msg = ObstacleArray {
                    header: frenet.clone(),
                    obstacles: convert::obstacles_to(std::slice::from_ref(o)),
                };
                let _ = obstacle_pub.publish(&msg);
                if markers_on {
                    let (x, y) = pb.cartesian(o.s_center, o.d_center);
                    let m = markers::at(
                        "map",
                        o.id,
                        markers::SPHERE,
                        x,
                        y,
                        0.5,
                        [1.0, 0.0, 0.0, 1.0],
                    );
                    let _ = marker_pub.publish(&MarkerArray { markers: vec![m] });
                }
            }
            if tick.map_publishes > 0 {
                if let (Some(t), Some(g)) = (map_template.as_mut(), pb.map()) {
                    t.data.clone_from(&g.data);
                    for _ in 0..tick.map_publishes {
                        let _ = map_pub.publish(t);
                    }
                }
            }
            if let Some(t) = &tick.trajectory {
                let oppwpnts: Vec<OppWpnt> = t.oppwpnts.iter().map(convert::opp_wpnt_to).collect();
                let msg = OpponentTrajectory {
                    header: frenet,
                    lap_count: t.lap_count,
                    opp_is_on_trajectory: t.opp_is_on_trajectory,
                    oppwpnts,
                };
                let _ = traj_pub.publish(&msg);
            }
        },
    )?;
    spin(node, pool)
}
