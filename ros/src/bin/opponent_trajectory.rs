//! ROS 2 node for `opponent_trajectory.py` (launched as `OpponentHalflap`): collects the nearest
//! dynamic obstacle into half laps on `/proj_opponent_trajectory`.
//!
//! The original's loop is blocking. Here a fast timer calls `step` at the period the library asks
//! for: `loop_rate`, or 50 Hz while it waits for a new trajectory after an off-trajectory message.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::nav_msgs::msg::Odometry;
use r2r::std_msgs::msg::{Header, String as StringMsg};
use r2r::ur_msgs::msg::{ObstacleArray, OpponentTrajectory, ProjOppTraj, WpntArray};
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{Clock, ClockType, ParameterValue, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::{Duration, Instant};
use unicorn_core::FrenetConverter;
use unicorn_nodes::prediction::{
    declare, flag, number, obstacle_array_from, opp_traj_from, proj_traj_to, Throttle,
};
use unicorn_nodes::{convert, markers, params_to_yaml, spin, stamp_from, NodeResult};
use unicorn_prediction::opponent_trajectory::{OpponentTrajectoryNode, Params};

/// How often the timer checks whether a step is due. `period()` is 20 ms or longer at the defaults.
const POLL: Duration = Duration::from_millis(5);

#[derive(Default)]
struct State {
    /// `None` until the first `/global_waypoints`.
    collector: Option<OpponentTrajectoryNode>,
    /// The original's loop starts after the first `/tracking/obstacles`.
    obstacles_seen: bool,
    /// Only used for the marker position.
    converter: Option<FrenetConverter>,
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "opponent_trajectory", "")?;
    declare(&node, "loop_rate", ParameterValue::Integer(25));
    declare(&node, "max_opponent_distance", ParameterValue::Double(30.0));
    let yaml = params_to_yaml(&node);
    let params = Params {
        loop_rate: number(&yaml, "loop_rate")?,
        max_opponent_distance: number(&yaml, "max_opponent_distance")?,
        fix_lap_count_gap: flag(&node, &yaml, "fix_lap_count_gap")?,
    };
    if !(params.loop_rate > 0.0) {
        return Err(format!(
            "parameter `loop_rate` must be positive, got {}",
            params.loop_rate
        )
        .into());
    }
    let markers_on = markers::enabled(&yaml);
    let logger = node.logger().to_owned();

    let proj_pub =
        node.create_publisher::<ProjOppTraj>("/proj_opponent_trajectory", QosProfile::default())?;
    let marker_pub =
        node.create_publisher::<MarkerArray>("/opponent_marker", QosProfile::default())?;

    let state = Rc::new(RefCell::new(State::default()));
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    // Parameter services, which rclpy nodes always have.
    let (handler, mut events) = node.make_parameter_handler()?;
    spawner.spawn_local(handler)?;
    spawner.spawn_local(async move { while events.next().await.is_some() {} })?;

    let mut sub = node.subscribe::<WpntArray>("/global_waypoints", QosProfile::default())?;
    let (st, log) = (state.clone(), logger.clone());
    spawner.spawn_local(async move {
        let mut throttle = Throttle::default();
        while let Some(m) = sub.next().await {
            let mut s = st.borrow_mut();
            if s.collector.is_some() {
                continue;
            }
            let wpnts = convert::wpnts_from(&m.wpnts);
            match OpponentTrajectoryNode::new(&wpnts, params) {
                Ok(c) => s.collector = Some(c),
                Err(e) => {
                    if throttle.ready() {
                        r2r::log_error!(&log, "rejected /global_waypoints: {e}");
                    }
                    continue;
                }
            }
            if markers_on {
                let xs: Vec<f64> = wpnts.iter().map(|w| w.x_m).collect();
                let ys: Vec<f64> = wpnts.iter().map(|w| w.y_m).collect();
                match FrenetConverter::new(&xs, &ys, None) {
                    Ok(conv) => s.converter = Some(conv),
                    Err(e) => {
                        r2r::log_warn!(&log, "no /opponent_marker, cannot convert waypoints: {e}")
                    }
                }
            }
        }
    })?;

    let mut sub = node.subscribe::<ObstacleArray>("/tracking/obstacles", QosProfile::default())?;
    let st = state.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let mut s = st.borrow_mut();
            if let Some(c) = s.collector.as_mut() {
                c.on_obstacles(obstacle_array_from(&m));
                s.obstacles_seen = true;
            }
        }
    })?;

    let mut sub = node.subscribe::<Odometry>("/car_state/odom_frenet", QosProfile::default())?;
    let st = state.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            if let Some(c) = st.borrow_mut().collector.as_mut() {
                let (p, t) = (&m.pose.pose.position, &m.twist.twist.linear);
                c.on_odom_frenet(p.x, p.y, t.x, t.y);
            }
        }
    })?;

    let mut sub =
        node.subscribe::<OpponentTrajectory>("/opponent_trajectory", QosProfile::default())?;
    let st = state.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            if let Some(c) = st.borrow_mut().collector.as_mut() {
                c.on_opponent_trajectory(&opp_traj_from(&m));
            }
        }
    })?;

    let mut sub = node.subscribe::<StringMsg>("/state_machine", QosProfile::default())?;
    let st = state.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            if let Some(c) = st.borrow_mut().collector.as_mut() {
                c.on_state_machine(&m.data);
            }
        }
    })?;

    let mut timer = node.create_wall_timer(POLL)?;
    let mut clock = Clock::create(ClockType::RosTime)?;
    spawner.spawn_local(async move {
        let mut due = Instant::now();
        let mut throttle = Throttle::default();
        let mut last_marked = f64::NAN;
        while timer.tick().await.is_ok() {
            let wall = Instant::now();
            if wall < due {
                continue;
            }
            let mut s = state.borrow_mut();
            let s = &mut *s;
            let Some(collector) = s.collector.as_mut() else {
                continue;
            };
            if !s.obstacles_seen {
                continue;
            }
            let now = match clock.get_now() {
                Ok(d) => d,
                Err(e) => {
                    if throttle.ready() {
                        r2r::log_error!(&logger, "clock read failed: {e}");
                    }
                    continue;
                }
            };
            for m in collector.step(now.as_secs_f64()) {
                if let Err(e) = proj_pub.publish(&proj_traj_to(&m)) {
                    if throttle.ready() {
                        r2r::log_error!(&logger, "publish failed: {e}");
                    }
                }
            }
            due = wall + Duration::from_secs_f64(collector.period());

            // RViz only: the newest detection, in place of the original's rolling set of cylinders.
            if let (Some(conv), Some(d)) = (s.converter.as_ref(), collector.last_detection()) {
                if d.time != last_marked {
                    last_marked = d.time;
                    let (x, y) = conv.get_cartesian(d.s, d.d);
                    let mut marker =
                        markers::at("map", 0, markers::CYLINDER, x, y, 0.3, [0.0, 1.0, 1.0, 1.0]);
                    marker.header = Header {
                        stamp: stamp_from(now),
                        frame_id: "map".to_owned(),
                    };
                    marker.scale.z = 1.0;
                    let _ = marker_pub.publish(&MarkerArray {
                        markers: vec![marker],
                    });
                }
            }
        }
    })?;

    spin(node, pool)
}
