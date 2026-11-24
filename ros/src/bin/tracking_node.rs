//! ROS 2 node for `unicorn_perception::StaticDynamic`. Replaces `perception/scripts/multi_tracking.py`:
//! same node name (`tracking`), executable name (`tracking_node`), topics and parameter file.
//!
//! The original creates its timer when the first path arrives. This one always ticks and does
//! nothing until the tracker is ready, which only changes the timer's phase.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::builtin_interfaces::msg::{Duration as DurationMsg, Time};
use r2r::nav_msgs::msg::Odometry;
use r2r::sensor_msgs::msg::LaserScan;
use r2r::std_msgs::msg::{Float32, Header};
use r2r::ur_msgs::msg::{ObstacleArray, WpntArray};
use r2r::visualization_msgs::msg::{Marker, MarkerArray};
use r2r::{Parameter, ParameterValue, QosProfile};
use std::cell::RefCell;
use std::collections::HashSet;
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use unicorn_core::math::py_mod;
use unicorn_nodes::{convert, markers, params_to_yaml, sensor_qos, spin, NodeResult};
use unicorn_perception::tracking::{yaw_from_quaternion, DynParams, StaticDynamic, TrackerParams};

const DELETE_ACTION: i32 = 2;
const RED: [f32; 4] = [1.0, 0.0, 0.0, 0.5];
const GREEN: [f32; 4] = [0.0, 1.0, 0.0, 0.5];
const BLUE: [f32; 4] = [0.0, 0.0, 1.0, 0.5];

type NodeParams = Arc<Mutex<r2r::indexmap::IndexMap<String, Parameter>>>;

/// `publish_Marker`, including the explicit DELETE for tracks drawn last frame but not this one.
fn track_markers(
    tracker: &StaticDynamic,
    stamp: &Time,
    lifetime: &DurationMsg,
    previous: &mut HashSet<i32>,
) -> MarkerArray {
    let (Some(conv), Some(length)) = (tracker.converter(), tracker.track_length()) else {
        return MarkerArray::default();
    };
    let publish_static = tracker.params.publish_static;
    let mut out = Vec::new();
    for obs in tracker.tracked_obstacles() {
        let front_scale = if obs.is_in_front { 0.5 } else { 0.25 };
        let (position, scale, color) = match obs.static_flag {
            None if publish_static => {
                let (s, d) = (obs.measurments_s.last(), obs.measurments_d.last());
                let (Some(&s), Some(&d)) = (s, d) else {
                    continue;
                };
                (conv.get_cartesian(s, d), front_scale, RED)
            }
            Some(true) if publish_static => (
                conv.get_cartesian(obs.mean[0], obs.mean[1]),
                front_scale,
                GREEN,
            ),
            Some(false) if obs.dynamic_state.is_initialised => {
                let ds = &obs.dynamic_state;
                let scale = if ds.p[0][0] < tracker.params.var_pub {
                    0.5
                } else {
                    0.25
                };
                (
                    conv.get_cartesian(py_mod(ds.x[0], length), ds.x[2]),
                    scale,
                    BLUE,
                )
            }
            _ => continue,
        };
        let mut m = markers::at(
            "map",
            obs.id,
            markers::SPHERE,
            position.0,
            position.1,
            scale,
            color,
        );
        m.header.stamp = stamp.clone();
        m.lifetime = lifetime.clone();
        out.push(m);
    }
    let current: HashSet<i32> = out.iter().map(|m| m.id).collect();
    for &old in previous.difference(&current) {
        out.push(Marker {
            id: old,
            action: DELETE_ACTION,
            ..Default::default()
        });
    }
    *previous = current;
    MarkerArray { markers: out }
}

/// Re-reads what `dyn_param_cb` re-reads. A value of the wrong type keeps the running value, where
/// the original would fail on first use.
fn read_dyn_params(params: &NodeParams, current: &TrackerParams) -> DynParams {
    let map = params.lock().expect("parameter mutex is not poisoned");
    let num = |k: &str, d: f64| match map.get(k).map(|p| &p.value) {
        Some(ParameterValue::Double(v)) => *v,
        Some(ParameterValue::Integer(v)) => *v as f64,
        _ => d,
    };
    let int = |k: &str, d: i64| match map.get(k).map(|p| &p.value) {
        Some(ParameterValue::Integer(v)) => *v,
        _ => d,
    };
    let flag = |k: &str, d: bool| match map.get(k).map(|p| &p.value) {
        Some(ParameterValue::Bool(v)) => *v,
        _ => d,
    };
    DynParams {
        ttl_dynamic: int("ttl_dynamic", current.ttl_dynamic),
        ratio_to_glob_path: num("ratio_to_glob_path", current.ratio_to_glob_path),
        ttl_static: int("ttl_static", current.ttl_static),
        min_nb_meas: int("min_nb_meas", current.min_nb_meas),
        dist_deletion: num("dist_deletion", current.dist_deletion),
        dist_infront: num("dist_infront", current.dist_infront),
        min_std: num("min_std", current.min_std),
        max_std: num("max_std", current.max_std),
        vs_reset: num("vs_reset", current.vs_reset),
        aggro_multi: num("aggro_multi", current.aggro_multi),
        debug_mode: flag("debug_mode", current.debug_mode),
        publish_static: flag("publish_static", current.publish_static),
        noMemoryMode: flag("noMemoryMode", current.noMemoryMode),
    }
}

/// `get_package_share_directory`, for the default `save_yaml_path`.
fn default_yaml_path() -> Option<PathBuf> {
    let prefixes = std::env::var("AMENT_PREFIX_PATH").ok()?;
    prefixes.split(':').map(PathBuf::from).find_map(|prefix| {
        prefix
            .join("share/ament_index/resource_index/packages/stack_master")
            .exists()
            .then(|| prefix.join("share/stack_master/config/opponent_tracker_params.yaml"))
    })
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "tracking", "")?;
    let yaml = params_to_yaml(&node);
    let params = TrackerParams::from_block(&yaml)?;
    let save_yaml_path = yaml
        .get("save_yaml_path")
        .and_then(serde_yaml::Value::as_str)
        .map(PathBuf::from)
        .or_else(default_yaml_path);
    let logger = node.logger().to_owned();
    let draw_markers = markers::enabled(&yaml);
    let measuring = params.measure;
    let from_bag = params.from_bag;
    let rate = params.rate_tracking;
    let lifetime = Duration::from_secs_f64(3.0 / rate);
    let lifetime = DurationMsg {
        sec: lifetime.as_secs() as i32,
        nanosec: lifetime.subsec_nanos(),
    };
    let tracker = Rc::new(RefCell::new(StaticDynamic::new(params)));
    let stamp: Rc<RefCell<Time>> = Rc::default();

    let publisher_qos = QosProfile::default().keep_last(5);
    let marker_pub = node.create_publisher::<MarkerArray>(
        "/tracking/static_dynamic_marker_pub",
        publisher_qos.clone(),
    )?;
    let estimated_pub =
        node.create_publisher::<ObstacleArray>("/tracking/obstacles", publisher_qos.clone())?;
    let raw_pub =
        node.create_publisher::<ObstacleArray>("/tracking/raw_obstacles", publisher_qos)?;
    let latency_pub = if measuring {
        Some(node.create_publisher::<Float32>("/tracking/latency", QosProfile::default())?)
    } else {
        None
    };

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let mut sub =
        node.subscribe::<ObstacleArray>("/detect/raw_obstacles", QosProfile::default())?;
    let (t, st) = (tracker.clone(), stamp.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let obstacles = convert::obstacles_from(&m.obstacles);
            t.borrow_mut()
                .obstacle_callback(convert::stamp_secs(&m.header.stamp), &obstacles);
            *st.borrow_mut() = m.header.stamp;
        }
    })?;

    let mut sub = node.subscribe::<WpntArray>("/global_waypoints_scaled", QosProfile::default())?;
    let (t, log) = (tracker.clone(), logger.clone());
    spawner.spawn_local(async move {
        let mut warned = false;
        while let Some(m) = sub.next().await {
            match t.borrow_mut().path_callback(&convert::wpnts_from(&m.wpnts)) {
                Ok(()) => warned = false,
                Err(e) if !warned => {
                    warned = true;
                    r2r::log_error!(&log, "rejected /global_waypoints_scaled: {e}");
                }
                Err(_) => {}
            }
        }
    })?;

    let mut sub = node.subscribe::<Odometry>("/car_state/odom_frenet", QosProfile::default())?;
    let t = tracker.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            t.borrow_mut().car_state_callback(m.pose.pose.position.x);
        }
    })?;

    let mut sub = node.subscribe::<Odometry>("/car_state/odom", QosProfile::default())?;
    let t = tracker.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let (p, q) = (&m.pose.pose.position, &m.pose.pose.orientation);
            t.borrow_mut().car_state_glob_callback(
                p.x,
                p.y,
                yaw_from_quaternion(q.w, q.x, q.y, q.z),
            );
        }
    })?;

    let mut sub = node.subscribe::<LaserScan>("/scan", sensor_qos())?;
    let t = tracker.clone();
    spawner.spawn_local(async move {
        let mut ranges: Vec<f64> = Vec::new();
        while let Some(m) = sub.next().await {
            ranges.clear();
            ranges.extend(m.ranges.iter().map(|&r| f64::from(r)));
            t.borrow_mut().scans_callback(&ranges);
        }
    })?;

    let node_params: NodeParams = node.params.clone();
    let (param_future, mut param_events) = node.make_parameter_handler()?;
    spawner.spawn_local(param_future)?;
    let (t, log) = (tracker.clone(), logger.clone());
    spawner.spawn_local(async move {
        while param_events.next().await.is_some() {
            if from_bag {
                continue; // The original installs no parameter event handler in this mode.
            }
            let mut tracker = t.borrow_mut();
            let save = matches!(
                node_params
                    .lock()
                    .expect("parameter mutex is not poisoned")
                    .get("save_params")
                    .map(|p| &p.value),
                Some(ParameterValue::Bool(true))
            );
            if save {
                match &save_yaml_path {
                    Some(path) => match tracker.save_yaml(path) {
                        Ok(()) => {
                            r2r::log_info!(&log, "Tracking params saved to: {}", path.display())
                        }
                        Err(e) => r2r::log_error!(&log, "Failed to save tracking params: {e}"),
                    },
                    None => r2r::log_warn!(&log, "No save_yaml_path configured; skipping save."),
                }
                if let Some(p) = node_params
                    .lock()
                    .expect("parameter mutex is not poisoned")
                    .get_mut("save_params")
                {
                    p.value = ParameterValue::Bool(false);
                }
            }
            let dynamic = read_dyn_params(&node_params, &tracker.params);
            tracker.dyn_param_cb(dynamic);
        }
    })?;

    let mut timer = node.create_wall_timer(Duration::from_secs_f64(1.0 / rate))?;
    let (t, st) = (tracker, stamp);
    spawner.spawn_local(async move {
        let mut previous_markers = HashSet::new();
        while timer.tick().await.is_ok() {
            let mut tracker = t.borrow_mut();
            if !tracker.ready() {
                continue;
            }
            let started = Instant::now();
            tracker.opponents_predict();
            tracker.update();
            if let Some(latency_pub) = &latency_pub {
                let data = (1.0 / started.elapsed().as_secs_f64()) as f32;
                let _ = latency_pub.publish(&Float32 { data });
            }
            tracker.publish_obstacles();
            let stamp = st.borrow().clone();
            let header = Header {
                stamp: stamp.clone(),
                frame_id: "map".into(),
            };
            let output = tracker.output();
            let estimated = ObstacleArray {
                header: header.clone(),
                obstacles: convert::obstacles_to(&output.obstacles),
            };
            let raw = ObstacleArray {
                header,
                obstacles: convert::obstacles_to(&output.raw_obstacles),
            };
            if let Err(e) = estimated_pub.publish(&estimated) {
                r2r::log_error!(&logger, "publish failed: {e}");
            }
            if let Err(e) = raw_pub.publish(&raw) {
                r2r::log_error!(&logger, "publish failed: {e}");
            }
            if draw_markers {
                let _ = marker_pub.publish(&track_markers(
                    &tracker,
                    &stamp,
                    &lifetime,
                    &mut previous_markers,
                ));
            }
        }
    })?;

    spin(node, pool)
}
