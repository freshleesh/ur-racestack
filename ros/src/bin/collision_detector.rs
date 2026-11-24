//! ROS 2 node for `unicorn_virtual::collision_detector`. Replaces `f1tenth_gym_ros/collision_detector.py`.
//! The node name is the original's, including its spelling (`collisiond_detector`); launch files
//! override it with `collision_detector`.

use futures::executor::LocalPool;
use r2r::nav_msgs::msg::Odometry;
use r2r::std_msgs::msg::{Bool as BoolMsg, Float32};
use r2r::ur_msgs::msg::{ObstacleArray, WpntArray};
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::QosProfile;
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_core::Wpnt;
use unicorn_nodes::node_util::{on_msg, on_timer};
use unicorn_nodes::{convert, markers, params_to_yaml, quat_from_yaw, spin, NodeResult};
use unicorn_virtual::collision_detector::CollisionDetector;

#[derive(Default)]
struct State {
    detector: CollisionDetector,
    wpnts: Vec<Wpnt>,
    /// Text pose `(x, y, yaw)`, fixed at the first collision as in `viz_collision`.
    viz: Option<(f64, f64, f64)>,
}

fn viz_pose(w: &[Wpnt]) -> Option<(f64, f64, f64)> {
    let idx = w.len() / 4;
    let (a, b) = (w.get(idx)?, w.get(idx + 1)?);
    let (nx, ny) = (b.y_m - a.y_m, a.x_m - b.x_m);
    let n = nx.hypot(ny);
    if n == 0.0 {
        return None;
    }
    let k = -1.75 * a.d_left / n;
    let (x, y) = (nx * k, ny * k);
    Some((a.x_m + x, a.y_m + y, y.atan2(x)))
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "collisiond_detector", "")?;
    let y = params_to_yaml(&node);
    let state = Rc::new(RefCell::new(State::default()));
    let q = QosProfile::default;
    let collision_pub = node.create_publisher::<BoolMsg>("/opponent_collision", q())?;
    let distance_pub = node.create_publisher::<Float32>("/opponent_dist", q())?;
    let marker_pub = node.create_publisher::<MarkerArray>("/collision_marker", q())?;
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let s = state.clone();
    on_msg::<ObstacleArray, _>(
        &mut node,
        &spawner,
        "/perception/obstacles",
        q(),
        move |m| {
            s.borrow_mut()
                .detector
                .od_cb(&convert::obstacles_from(&m.obstacles));
        },
    )?;
    let s = state.clone();
    on_msg::<Odometry, _>(
        &mut node,
        &spawner,
        "/car_state/odom_frenet",
        q(),
        move |m| {
            let p = &m.pose.pose.position;
            s.borrow_mut().detector.odom_cb(p.x, p.y);
        },
    )?;
    let s = state.clone();
    on_msg::<WpntArray, _>(&mut node, &spawner, "/global_waypoints", q(), move |m| {
        let mut st = s.borrow_mut();
        st.wpnts = convert::wpnts_from(&m.wpnts);
        let track: Vec<f64> = st.wpnts.iter().map(|w| w.s_m).collect();
        st.detector.glb_wpnts_cb(&track);
    })?;

    let markers_on = markers::enabled(&y);
    let logger = node.logger().to_owned();
    on_timer(&mut node, &spawner, Duration::from_millis(20), move || {
        let mut st = state.borrow_mut();
        let Some(t) = st.detector.step() else {
            return;
        };
        if let Err(e) = collision_pub.publish(&BoolMsg { data: t.collision }) {
            r2r::log_error!(&logger, "publish failed: {e}");
        }
        let _ = distance_pub.publish(&Float32 { data: t.distance });
        if markers_on && (t.collision || t.clear_marker) {
            if st.viz.is_none() && t.collision {
                st.viz = viz_pose(&st.wpnts);
            }
            let (x, yv, yaw) = st.viz.unwrap_or_default();
            let mut m = markers::at("map", 0, markers::TEXT, x, yv, 1.0, [1.0, 0.0, 0.0, 1.0]);
            m.pose.orientation = quat_from_yaw(yaw);
            m.text = if t.collision {
                format!(
                    "COLLISION: dist_s :{:.1}, dist_d :{:.1}m",
                    t.dist_s, t.dist_d
                )
            } else {
                String::new()
            };
            let _ = marker_pub.publish(&MarkerArray { markers: vec![m] });
        }
    })?;
    spin(node, pool)
}
