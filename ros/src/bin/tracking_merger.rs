//! ROS 2 node for `unicorn_virtual::tracking_merger`. Replaces `virtual_perception/tracking_merger.py`.

use futures::executor::LocalPool;
use r2r::std_msgs::msg::{Header, String as StringMsg};
use r2r::ur_msgs::msg::{ObstacleArray, WpntArray};
use r2r::{Clock, ClockType, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_nodes::node_util::{f64_or, now, on_msg, on_timer, str_or, string_array_or};
use unicorn_nodes::{convert, params_to_yaml, spin, NodeResult};
use unicorn_virtual::tracking_merger::{TrackingMerger, TrackingMergerParams};

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "tracking_merger", "")?;
    let y = params_to_yaml(&node);
    let d = TrackingMergerParams::default();
    let params = TrackingMergerParams {
        in_topic: str_or(&y, "in_topic", &d.in_topic),
        out_topic: str_or(&y, "out_topic", &d.out_topic),
        virtual_topics: string_array_or(
            &node,
            "virtual_topics",
            &["/sim/dynamic_obstacles", "/sim/static_obstacles"],
        ),
        rate_hz: f64_or(&y, "rate_hz", d.rate_hz),
        watchdog_sec: f64_or(&y, "watchdog_sec", d.watchdog_sec),
        max_obstacle_d: f64_or(&y, "max_obstacle_d", d.max_obstacle_d),
        inject_mode: str_or(&y, "inject_mode", &d.inject_mode),
    };
    if !(params.rate_hz > 0.0) {
        return Err("rate_hz must be positive".into());
    }
    let logger = node.logger().to_owned();
    r2r::log_info!(
        &logger,
        "[tracking_merger] {} + virtual -> {}",
        params.in_topic,
        params.out_topic
    );
    let (in_topic, out_topic, topics, rate) = (
        params.in_topic.clone(),
        params.out_topic.clone(),
        params.virtual_topics.clone(),
        params.rate_hz,
    );
    let merger = Rc::new(RefCell::new(TrackingMerger::new(params)));
    let clock = Rc::new(RefCell::new(Clock::create(ClockType::RosTime)?));
    let publisher = node.create_publisher::<ObstacleArray>(&out_topic, QosProfile::default())?;
    let pool = LocalPool::new();
    let spawner = pool.spawner();
    let q = QosProfile::default;

    for topic in topics {
        let (m, c, t) = (merger.clone(), clock.clone(), topic.clone());
        on_msg::<ObstacleArray, _>(&mut node, &spawner, &topic, q(), move |msg| {
            let (t_now, _) = now(&mut c.borrow_mut());
            m.borrow_mut()
                .virt_cb(&t, &convert::obstacles_from(&msg.obstacles), t_now);
        })?;
    }
    let (m, c) = (merger.clone(), clock.clone());
    on_msg::<ObstacleArray, _>(&mut node, &spawner, &in_topic, q(), move |msg| {
        let (t_now, _) = now(&mut c.borrow_mut());
        m.borrow_mut()
            .real_cb(&convert::obstacles_from(&msg.obstacles), t_now);
    })?;
    let m = merger.clone();
    on_msg::<StringMsg, _>(&mut node, &spawner, "/vp/inject_mode", q(), move |msg| {
        m.borrow_mut().mode_cb(&msg.data)
    })?;
    let m = merger.clone();
    on_msg::<WpntArray, _>(&mut node, &spawner, "/global_waypoints", q(), move |msg| {
        m.borrow_mut().gb_cb(&convert::wpnts_from(&msg.wpnts));
    })?;
    on_timer(
        &mut node,
        &spawner,
        Duration::from_secs_f64(1.0 / rate),
        move || {
            let (t_now, stamp) = now(&mut clock.borrow_mut());
            let obstacles = convert::obstacles_to(&merger.borrow_mut().tick(t_now));
            let msg = ObstacleArray {
                header: Header {
                    stamp,
                    frame_id: "map".into(),
                },
                obstacles,
            };
            if let Err(e) = publisher.publish(&msg) {
                r2r::log_error!(&logger, "publish failed: {e}");
            }
        },
    )?;
    spin(node, pool)
}
