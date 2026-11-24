//! ROS 2 node for `unicorn_virtual::scan_overlay`. Replaces `virtual_perception/scan_overlay.py`.
//!
//! The original blocks up to 5 ms in `lookup_transform` at the scan's stamp, on a multi-threaded
//! executor so TF keeps arriving. Here a scan waiting for its transform stays in a queue that a 1 ms
//! timer retries, so nothing blocks, and scans leave in arrival order. After 5 ms the latest odometry
//! is used, as in the original.

use futures::executor::LocalPool;
use r2r::nav_msgs::msg::Odometry;
use r2r::sensor_msgs::msg::LaserScan;
use r2r::std_msgs::msg::String as StringMsg;
use r2r::tf2_msgs::msg::TFMessage;
use r2r::ur_msgs::msg::ObstacleArray;
use r2r::{Clock, ClockType, Publisher, QosProfile};
use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;
use std::time::Duration;
use unicorn_nodes::node_util::{f64_or, now, on_msg, on_timer, str_or, string_array_or};
use unicorn_nodes::{convert, params_to_yaml, sensor_qos, spin, tf, yaw_from_quat, NodeResult};
use unicorn_virtual::scan_overlay::{ScanOverlay, ScanOverlayParams, ScanView};

const TF_TIMEOUT: f64 = 0.005;

struct State {
    overlay: ScanOverlay,
    buffer: tf::Buffer,
    pending: VecDeque<(LaserScan, f64)>,
}

impl State {
    /// Processes a queued scan once its transform exists or the timeout passed. False to wait.
    fn try_finish(
        &mut self,
        scan: &LaserScan,
        arrived: f64,
        now_s: f64,
        publisher: &Publisher<LaserScan>,
    ) -> bool {
        let laser_tf = self.buffer.lookup(
            "map",
            &scan.header.frame_id,
            Some(convert::stamp_secs(&scan.header.stamp)),
        );
        if laser_tf.is_none() && now_s - arrived < TF_TIMEOUT {
            return false;
        }
        let view = ScanView {
            angle_min: f64::from(scan.angle_min),
            angle_increment: f64::from(scan.angle_increment),
            range_max: f64::from(scan.range_max),
            ranges: &scan.ranges,
        };
        let result = match self.overlay.scan_cb(&view, laser_tf, now_s) {
            Some(ranges) => publisher.publish(&LaserScan {
                ranges,
                ..scan.clone()
            }),
            None => publisher.publish(scan),
        };
        let _ = result;
        true
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "scan_overlay", "")?;
    let y = params_to_yaml(&node);
    let d = ScanOverlayParams::default();
    let params = ScanOverlayParams {
        in_topic: str_or(&y, "in_topic", &d.in_topic),
        out_topic: str_or(&y, "out_topic", &d.out_topic),
        obstacle_topics: string_array_or(
            &node,
            "obstacle_topics",
            &["/sim/dynamic_obstacles", "/sim/static_obstacles"],
        ),
        ego_odom_topic: str_or(&y, "ego_odom_topic", &d.ego_odom_topic),
        scan_distance_to_base_link: f64_or(
            &y,
            "scan_distance_to_base_link",
            d.scan_distance_to_base_link,
        ),
        watchdog_sec: f64_or(&y, "watchdog_sec", d.watchdog_sec),
        inject_mode: str_or(&y, "inject_mode", &d.inject_mode),
    };
    let logger = node.logger().to_owned();
    r2r::log_info!(
        &logger,
        "[scan_overlay] {} -> {} (ur_msgs obstacles; passthrough until obstacles arrive)",
        params.in_topic,
        params.out_topic
    );
    let (in_topic, out_topic, ego_topic, obstacle_topics) = (
        params.in_topic.clone(),
        params.out_topic.clone(),
        params.ego_odom_topic.clone(),
        params.obstacle_topics.clone(),
    );

    let state = Rc::new(RefCell::new(State {
        overlay: ScanOverlay::new(params),
        buffer: tf::Buffer::default(),
        pending: VecDeque::new(),
    }));
    let publisher = Rc::new(node.create_publisher::<LaserScan>(&out_topic, sensor_qos())?);
    let clock = Rc::new(RefCell::new(Clock::create(ClockType::RosTime)?));
    let pool = LocalPool::new();
    let spawner = pool.spawner();
    let q = QosProfile::default;

    for topic in obstacle_topics {
        let (s, c, t) = (state.clone(), clock.clone(), topic.clone());
        on_msg::<ObstacleArray, _>(&mut node, &spawner, &topic, q(), move |m| {
            let (t_now, _) = now(&mut c.borrow_mut());
            s.borrow_mut()
                .overlay
                .obs_cb(&t, &convert::obstacles_from(&m.obstacles), t_now);
        })?;
    }
    let s = state.clone();
    on_msg::<Odometry, _>(&mut node, &spawner, &ego_topic, q(), move |m| {
        let p = &m.pose.pose;
        s.borrow_mut()
            .overlay
            .ego_cb([p.position.x, p.position.y, yaw_from_quat(&p.orientation)]);
    })?;
    let s = state.clone();
    on_msg::<StringMsg, _>(&mut node, &spawner, "/vp/inject_mode", q(), move |m| {
        s.borrow_mut().overlay.mode_cb(&m.data)
    })?;
    let s = state.clone();
    on_msg::<TFMessage, _>(&mut node, &spawner, "/tf", tf::dynamic_qos(), move |m| {
        s.borrow_mut().buffer.add(&m.transforms, false)
    })?;
    let s = state.clone();
    on_msg::<TFMessage, _>(
        &mut node,
        &spawner,
        "/tf_static",
        tf::static_qos(),
        move |m| s.borrow_mut().buffer.add(&m.transforms, true),
    )?;

    let (s, c, p) = (state.clone(), clock.clone(), publisher.clone());
    on_msg::<LaserScan, _>(&mut node, &spawner, &in_topic, sensor_qos(), move |m| {
        let (t_now, _) = now(&mut c.borrow_mut());
        let mut st = s.borrow_mut();
        if st.pending.is_empty() && !st.overlay.has_fresh_obstacles(t_now) {
            let _ = p.publish(&m);
        } else {
            st.pending.push_back((m, t_now));
        }
    })?;
    on_timer(&mut node, &spawner, Duration::from_millis(1), move || {
        let mut st = state.borrow_mut();
        if st.pending.is_empty() {
            return;
        }
        let (t_now, _) = now(&mut clock.borrow_mut());
        while let Some((scan, arrived)) = st.pending.pop_front() {
            if !st.try_finish(&scan, arrived, t_now, &publisher) {
                st.pending.push_front((scan, arrived));
                break;
            }
        }
    })?;
    spin(node, pool)
}
