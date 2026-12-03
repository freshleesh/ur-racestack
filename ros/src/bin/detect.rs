//! ROS 2 node for `unicorn_perception::Detect`. Replaces `perception/src/detect.cpp`: same node
//! name, topics, parameter file and timer.
//!
//! r2r has no tf2 buffer, so this subscribes to `/tf` and `/tf_static` with the QoS of
//! `tf2_ros::TransformListener` and keeps them in a `TfTree`, which gives the same answers as a
//! `TimePointZero` lookup. The original waits up to 1 s inside its timer for a missing transform;
//! this reports the lookup failure at once, so the timer never blocks.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::builtin_interfaces::msg::{Duration as DurationMsg, Time};
use r2r::nav_msgs::msg::Odometry;
use r2r::sensor_msgs::msg::{LaserScan, PointCloud2, PointField};
use r2r::std_msgs::msg::{Float32, Header};
use r2r::tf2_msgs::msg::TFMessage;
use r2r::ur_msgs::msg::{ObstacleArray, WpntArray};
use r2r::visualization_msgs::msg::{Marker, MarkerArray};
use r2r::{Clock, ClockType, ParameterValue, QosProfile};
use std::cell::RefCell;
use std::path::PathBuf;
use std::rc::Rc;
use std::time::{Duration, Instant};
use unicorn_nodes::{
    convert, markers, params_to_yaml, quat_from_yaw, sensor_qos, spin, stamp_from, NodeResult,
};
use unicorn_perception::{Detect, DetectParams, GridFilter, LShapeObstacle, Point2D, TfTree};

const CUBE: i32 = 1;
const DELETEALL_ACTION: i32 = 3;
const FLOAT32_FIELD: u8 = 7;
const TF_DEPTH: usize = 100;
/// Three frames at 40 Hz, as in the original.
const MARKER_LIFETIME: DurationMsg = DurationMsg {
    sec: 0,
    nanosec: 75_000_000,
};

/// `ament_index_cpp::get_package_share_directory`.
fn package_share(package: &str) -> Option<PathBuf> {
    let prefixes = std::env::var("AMENT_PREFIX_PATH").ok()?;
    prefixes.split(':').map(PathBuf::from).find_map(|prefix| {
        let marker = prefix
            .join("share/ament_index/resource_index/packages")
            .join(package);
        marker.exists().then(|| prefix.join("share").join(package))
    })
}

fn clear_markers() -> MarkerArray {
    MarkerArray {
        markers: vec![Marker {
            header: Header {
                frame_id: "map".into(),
                ..Default::default()
            },
            action: DELETEALL_ACTION,
            ..Default::default()
        }],
    }
}

fn breakpoint_markers(clusters: &[Vec<Point2D>], stamp: &Time) -> MarkerArray {
    let n = clusters.len();
    let mut out = Vec::with_capacity(2 * n);
    for (idx, cluster) in clusters.iter().enumerate() {
        let (Some(first), Some(last)) = (cluster.first(), cluster.last()) else {
            continue;
        };
        let color = [0.0, 1.0, idx as f32 / n as f32, 0.5];
        for (id, p) in [(idx * 10, first), (idx * 10 + 2, last)] {
            let mut m = markers::at("map", id as i32, markers::SPHERE, p.0, p.1, 0.1, color);
            m.header.stamp = stamp.clone();
            m.lifetime = MARKER_LIFETIME;
            out.push(m);
        }
    }
    MarkerArray { markers: out }
}

fn obstacle_markers(obstacles: &[LShapeObstacle], stamp: &Time) -> MarkerArray {
    let build = |o: &LShapeObstacle| {
        let mut m = markers::at(
            "map",
            o.id,
            CUBE,
            o.center_x,
            o.center_y,
            o.size,
            [1.0, 0.0, 0.0, 0.8],
        );
        m.header.stamp = stamp.clone();
        m.lifetime = MARKER_LIFETIME;
        m.pose.orientation = quat_from_yaw(o.theta);
        m
    };
    MarkerArray {
        markers: obstacles.iter().map(build).collect(),
    }
}

/// `publishOnTrackPointCloud`. "xyz" through `PointCloud2Modifier` has a 4-byte padding per point.
fn on_track_cloud(points: &[Point2D], stamp: &Time) -> PointCloud2 {
    const POINT_STEP: u32 = 16;
    let field = |name: &str, offset| PointField {
        name: name.into(),
        offset,
        datatype: FLOAT32_FIELD,
        count: 1,
    };
    let mut data = Vec::with_capacity(points.len() * POINT_STEP as usize);
    for p in points {
        data.extend_from_slice(&(p.0 as f32).to_le_bytes());
        data.extend_from_slice(&(p.1 as f32).to_le_bytes());
        data.extend_from_slice(&[0u8; 8]);
    }
    PointCloud2 {
        header: Header {
            stamp: stamp.clone(),
            frame_id: "map".into(),
        },
        height: 1,
        width: points.len() as u32,
        fields: vec![field("x", 0), field("y", 4), field("z", 8)],
        is_bigendian: false,
        point_step: POINT_STEP,
        row_step: POINT_STEP * points.len() as u32,
        data,
        is_dense: false,
    }
}

fn add_transforms(tree: &mut TfTree, msg: &TFMessage, is_static: bool, logger: &str) {
    for t in &msg.transforms {
        let stamp =
            i64::from(t.header.stamp.sec) * 1_000_000_000 + i64::from(t.header.stamp.nanosec);
        let (v, q) = (&t.transform.translation, &t.transform.rotation);
        let result = tree.set_transform(
            &t.header.frame_id,
            &t.child_frame_id,
            stamp,
            [v.x, v.y, v.z],
            [q.x, q.y, q.z, q.w],
            is_static,
        );
        if let Err(e) = result {
            r2r::log_warn!(logger, "{} -> {}: {e}", t.header.frame_id, t.child_frame_id);
        }
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "detect", "")?;
    let yaml = params_to_yaml(&node);
    let params = DetectParams::from_block(&yaml)?;
    if params.rate_detect.is_nan() || params.rate_detect <= 0.0 {
        return Err(format!("rate_detect must be positive, got {}", params.rate_detect).into());
    }
    let map_name = yaml
        .get("map")
        .and_then(serde_yaml::Value::as_str)
        .unwrap_or("default_map")
        .to_owned();
    let share =
        package_share("stack_master").ok_or("package stack_master is not in AMENT_PREFIX_PATH")?;
    let save_yaml_path = yaml
        .get("save_yaml_path")
        .and_then(serde_yaml::Value::as_str)
        .map_or_else(
            || share.join("config/opponent_tracker_params.yaml"),
            PathBuf::from,
        );
    let map_dir = unicorn_globalplan::output::maps_root(&share).join(&map_name);
    let grid = GridFilter::load_map_from_yaml(
        map_dir.join(format!("{map_name}.yaml")),
        map_dir.join(format!("{map_name}.png")),
    )?;

    let logger = node.logger().to_owned();
    let draw_markers = markers::enabled(&yaml);
    let measuring = params.measure;
    let from_bag = params.from_bag;
    let period = Duration::from_secs_f64(1.0 / params.rate_detect);
    let ticks_per_second = params.rate_detect.round().max(1.0) as u64;
    let detect = Rc::new(RefCell::new(Detect::new(params, grid)));
    let tree = Rc::new(RefCell::new(TfTree::new()));

    let publisher_qos = QosProfile::default().keep_last(5);
    let breakpoints_pub =
        node.create_publisher::<MarkerArray>("/detect/breakpoints_markers", publisher_qos.clone())?;
    let obstacles_pub =
        node.create_publisher::<ObstacleArray>("/detect/raw_obstacles", publisher_qos.clone())?;
    let obstacle_markers_pub = node
        .create_publisher::<MarkerArray>("/detect/obstacles_markers_new", publisher_qos.clone())?;
    let measure_pubs = if measuring {
        Some((
            node.create_publisher::<Float32>("/detect/latency", publisher_qos.clone())?,
            node.create_publisher::<PointCloud2>("/detect/on_track_points", publisher_qos)?,
        ))
    } else {
        None
    };

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let mut sub = node.subscribe::<TFMessage>("/tf", QosProfile::default().keep_last(TF_DEPTH))?;
    let (t, log) = (tree.clone(), logger.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            add_transforms(&mut t.borrow_mut(), &m, false, &log);
        }
    })?;

    let static_qos = QosProfile::default().keep_last(TF_DEPTH).transient_local();
    let mut sub = node.subscribe::<TFMessage>("/tf_static", static_qos)?;
    let (t, log) = (tree.clone(), logger.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            add_transforms(&mut t.borrow_mut(), &m, true, &log);
        }
    })?;

    let mut sub = node.subscribe::<WpntArray>("/global_waypoints_scaled", QosProfile::default())?;
    let (d, log) = (detect.clone(), logger.clone());
    spawner.spawn_local(async move {
        let mut warned = false;
        while let Some(m) = sub.next().await {
            match d.borrow_mut().path_cb(&convert::wpnts_from(&m.wpnts)) {
                Ok(()) => warned = false,
                Err(e) if !warned => {
                    warned = true;
                    r2r::log_error!(&log, "rejected /global_waypoints_scaled: {e}");
                }
                Err(_) => {}
            }
        }
    })?;

    let mut sub = node.subscribe::<LaserScan>("/scan", sensor_qos())?;
    let d = detect.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            d.borrow_mut().laser_cb(convert::scan_from(&m));
        }
    })?;

    // `carStateCb` ignores its message; kept so the node's graph matches the original.
    let mut sub = node.subscribe::<Odometry>("/car_state/odom_frenet", QosProfile::default())?;
    spawner.spawn_local(async move { while sub.next().await.is_some() {} })?;

    let (param_future, mut param_events) = node.make_parameter_handler()?;
    spawner.spawn_local(param_future)?;
    let (d, log) = (detect.clone(), logger.clone());
    spawner.spawn_local(async move {
        while let Some((name, value)) = param_events.next().await {
            if from_bag {
                continue; // The original installs no callback in this mode.
            }
            let mut det = d.borrow_mut();
            match value {
                ParameterValue::Integer(v) => {
                    det.dyn_param_cb(&name, v as f64);
                }
                ParameterValue::Double(v) => {
                    det.dyn_param_cb(&name, v);
                }
                ParameterValue::Bool(true) if name == "save_params" => match det
                    .save_yaml(&save_yaml_path)
                {
                    Ok(()) => {
                        r2r::log_info!(&log, "detect params saved to: {}", save_yaml_path.display())
                    }
                    Err(e) => r2r::log_error!(&log, "failed to save yaml: {e}"),
                },
                _ => {}
            }
        }
    })?;

    let mut timer = node.create_wall_timer(period)?;
    let (d, t) = (detect, tree);
    let mut clock = Clock::create(ClockType::RosTime)?;
    spawner.spawn_local(async move {
        let mut tick: u64 = 0;
        while timer.tick().await.is_ok() {
            tick += 1;
            let stamp = match clock.get_now() {
                Ok(now) => stamp_from(now),
                Err(e) => {
                    r2r::log_error!(&logger, "clock read failed: {e}");
                    continue;
                }
            };
            let mut det = d.borrow_mut();
            if !det.ready() {
                continue; // The original looks up the transform only after this guard.
            }
            let transform = match t.borrow().lookup_latest("map", "laser") {
                Ok(tf) => Some(tf),
                Err(e) => {
                    if tick % ticks_per_second == 1 {
                        r2r::log_error!(
                            &logger,
                            "lookup Transform between map and laser not possible: {e}"
                        );
                    }
                    None
                }
            };
            let started = Instant::now();
            let Some(output) = det.timer_callback(transform.as_ref()) else {
                continue;
            };
            let elapsed = started.elapsed().as_secs_f64();
            let obstacles = convert::obstacles_to(&output.raw_obstacles);
            if let Some((latency_pub, cloud_pub)) = &measure_pubs {
                let _ = cloud_pub.publish(&on_track_cloud(&output.on_track_points, &stamp));
                let _ = latency_pub.publish(&Float32 {
                    data: (1.0 / elapsed) as f32,
                });
            }
            if draw_markers {
                let _ = breakpoints_pub.publish(&clear_markers());
                let _ = breakpoints_pub.publish(&breakpoint_markers(det.clusters(), &stamp));
            }
            let msg = ObstacleArray {
                header: Header {
                    stamp: stamp.clone(),
                    frame_id: "map".into(),
                },
                obstacles,
            };
            if let Err(e) = obstacles_pub.publish(&msg) {
                r2r::log_error!(&logger, "publish failed: {e}");
            }
            if draw_markers {
                let _ = obstacle_markers_pub.publish(&clear_markers());
                let _ = obstacle_markers_pub
                    .publish(&obstacle_markers(det.tracked_obstacles(), &stamp));
            }
        }
    })?;

    spin(node, pool)
}
