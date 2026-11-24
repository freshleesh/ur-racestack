//! ROS 2 node for `unicorn_tools::lap_analyser`. Replaces `lap_analyser/lap_analyser.py`.
//! Reads `/state_marker` only for where to place the lap text, as the original does.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::geometry_msgs::msg::Pose;
use r2r::nav_msgs::msg::Odometry;
use r2r::std_msgs::msg::{Empty, Float32, Header};
use r2r::ur_msgs::msg::{LapData, WpntArray};
use r2r::visualization_msgs::msg::Marker;
use r2r::QosProfile;
use std::cell::RefCell;
use std::io::Write;
use std::path::PathBuf;
use std::rc::Rc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use unicorn_nodes::tools::{now_of, package_share, ros_clock, Params, Pitwall, Throttle};
use unicorn_nodes::{convert, markers, params_to_yaml, spin, stamp_from, NodeResult};
use unicorn_tools::lap_analyser::{LapAnalyser, LapAnalyserParams, LapEvent, OdomPoint};

/// `(month, day, hour, minute, second)` in UTC. The original uses local time; no time zone
/// database is available here without a new dependency.
fn utc_now() -> (u32, u32, u64, u64, u64) {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    // Howard Hinnant's civil_from_days.
    let z = (secs / 86400) as i64 + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let month = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let _ = era;
    (month, day, secs / 3600 % 24, secs / 60 % 60, secs % 60)
}

fn open_log(dir: PathBuf) -> std::io::Result<(PathBuf, std::fs::File)> {
    const MONTHS: [&str; 12] = [
        "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
    ];
    std::fs::create_dir_all(&dir)?;
    let (mo, d, h, mi, s) = utc_now();
    let path = dir.join(format!("lap_analyzer_{d:02}{mo:02}_{h:02}{mi:02}.txt"));
    let mut f = std::fs::File::create(&path)?;
    writeln!(
        f,
        "Laps done on {d:02} {} {h:02}:{mi:02}:{s:02}",
        MONTHS[(mo as usize - 1).min(11)]
    )?;
    Ok((path, f))
}

fn text_marker(
    ns: &str,
    id: i32,
    x: f64,
    y: f64,
    text: String,
    stamp: &r2r::builtin_interfaces::msg::Time,
) -> Marker {
    let mut m = markers::at("map", id, markers::TEXT, x, y, 0.5, [0.2, 0.2, 0.2, 1.0]);
    m.header.stamp = stamp.clone();
    m.ns = ns.to_owned();
    m.text = text;
    m
}

fn lap_markers(ev: &LapEvent, stamp: &r2r::builtin_interfaces::msg::Time) -> Vec<Marker> {
    let Some(mk) = &ev.markers else {
        return Vec::new();
    };
    let mut line = markers::line(
        "map",
        10,
        0.05,
        [0.0, 0.5, 1.0, 1.0],
        mk.trajectory.iter().map(|p: &OdomPoint| [p.x, p.y]),
    );
    line.header.stamp = stamp.clone();
    line.ns = "lap_trajectory".into();
    let mut out = vec![line];
    if let Some(p) = mk.min_boundary {
        let mut s = markers::at(
            "map",
            11,
            markers::SPHERE,
            p.x,
            p.y,
            0.3,
            [1.0, 0.0, 0.0, 1.0],
        );
        s.header.stamp = stamp.clone();
        s.ns = "lap_min_dist".into();
        out.push(s);
        out.push(text_marker(
            "lap_min_dist_text",
            13,
            p.x,
            p.y + 0.5,
            format!("Min boundary: {:.2}m", p.dist_to_boundary),
            stamp,
        ));
    }
    if let Some(p) = mk.max_d {
        let mut s = markers::at(
            "map",
            12,
            markers::SPHERE,
            p.x,
            p.y,
            0.3,
            [0.0, 1.0, 0.0, 1.0],
        );
        s.header.stamp = stamp.clone();
        s.ns = "lap_max_d".into();
        out.push(s);
        out.push(text_marker(
            "lap_max_d_text",
            14,
            p.x,
            p.y + 0.5,
            format!("Max d: {:.2}m", p.d),
            stamp,
        ));
    }
    out
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "lap_analyser", "")?;
    let p = Params::of(&node);
    let draw = markers::enabled(&params_to_yaml(&node));
    let logger = node.logger().to_owned();
    let clock = ros_clock(&mut node);
    let start = now_of(&clock).map_or(0, |d| d.as_nanos() as i64);
    let analyser = Rc::new(RefCell::new(LapAnalyser::with_params(
        start,
        LapAnalyserParams {
            fix_lap_accumulators: p.bool("fix_lap_accumulators", false),
        },
    )));
    let vis_pose: Rc<RefCell<Option<Pose>>> = Rc::new(RefCell::new(None));
    let mut pitwall = Pitwall::new(
        &mut node,
        &[
            "lap/time",
            "lap/count",
            "lap/avg_lateral_error",
            "lap/max_lateral_error",
            "lap/min_dist_to_boundary",
        ],
    )?;

    // The original writes next to its source. A Rust binary has none, so this is a parameter.
    let data_dir = match p.0.get("data_dir") {
        Some(_) => PathBuf::from(p.string("data_dir", "")),
        None => {
            package_share("lap_analyser").map_or_else(|| PathBuf::from("data"), |s| s.join("data"))
        }
    };
    r2r::log_info!(&logger, "lap_analyser data dir: {}", data_dir.display());
    let mut logfile = match open_log(data_dir) {
        Ok((_, f)) => Some(f),
        Err(e) => {
            r2r::log_error!(&logger, "cannot open lap log, continuing without it: {e}");
            None
        }
    };

    let lap_pub = node.create_publisher::<LapData>("lap_data", QosProfile::default())?;
    let min_pub =
        node.create_publisher::<Float32>("min_car_distance_to_boundary", QosProfile::default())?;
    let vis_pub =
        node.create_publisher::<Marker>("lap_data_vis", QosProfile::default().keep_last(5))?;
    let marker_pub =
        node.create_publisher::<Marker>("lap_marker", QosProfile::default().keep_last(5))?;

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let mut sub = node.subscribe::<Marker>("/state_marker", QosProfile::default())?;
    let (a, v) = (analyser.clone(), vis_pose.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            a.borrow_mut().on_state_marker();
            let mut v = v.borrow_mut();
            if v.is_none() {
                let mut pose = m.pose;
                pose.position.z += 1.5;
                *v = Some(pose);
            }
        }
    })?;

    let mut sub = node.subscribe::<WpntArray>("/global_waypoints", QosProfile::default())?;
    let a = analyser.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            a.borrow_mut().on_waypoints(&convert::wpnts_from(&m.wpnts));
        }
    })?;

    let mut sub = node.subscribe::<Empty>("/lap_analyser/start", QosProfile::default())?;
    let a = analyser.clone();
    spawner.spawn_local(async move {
        while sub.next().await.is_some() {
            a.borrow_mut().on_start_log();
        }
    })?;

    let mut sub = node.subscribe::<Odometry>("/car_state/odom", QosProfile::default())?;
    let a = analyser.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let q = &m.pose.pose.position;
            a.borrow_mut().on_odom_xy(q.x, q.y);
        }
    })?;

    let mut sub = node.subscribe::<Odometry>("/car_state/odom_frenet", QosProfile::default())?;
    spawner.spawn_local(async move {
        let mut throttle = Throttle::every(Duration::from_secs(1));
        while let Some(m) = sub.next().await {
            let Some(now) = now_of(&clock) else {
                continue;
            };
            let q = &m.pose.pose.position;
            let result =
                analyser
                    .borrow_mut()
                    .on_frenet_odom(q.x, q.y, now.as_nanos() as i64, &mut pitwall);
            let ev = match result {
                Ok(Some(ev)) => ev,
                Ok(None) => continue,
                Err(e) => {
                    if throttle.ready() {
                        r2r::log_error!(&logger, "{e}");
                    }
                    continue;
                }
            };
            let stamp = stamp_from(now);
            r2r::log_info!(
                &logger,
                "LapAnalyser: completed lap #{} in {}",
                ev.lap.lap_count,
                ev.lap.lap_time
            );
            if let Some(f) = logfile.as_mut() {
                for line in &ev.log_lines {
                    if let Err(e) = writeln!(f, "{line}") {
                        r2r::log_error!(&logger, "lap log write failed: {e}");
                    }
                }
            }
            for line in ev.log_lines.iter().skip(1) {
                r2r::log_warn!(&logger, "{line}");
            }
            let msg = LapData {
                header: Header {
                    stamp: stamp.clone(),
                    frame_id: String::new(),
                },
                lap_count: ev.lap.lap_count,
                lap_time: ev.lap.lap_time,
                average_lateral_error_to_global_waypoints: ev
                    .lap
                    .average_lateral_error_to_global_waypoints,
                max_lateral_error_to_global_waypoints: ev.lap.max_lateral_error_to_global_waypoints,
            };
            let _ = lap_pub.publish(&msg);
            if let Some(d) = ev.min_distance {
                let _ = min_pub.publish(&Float32 { data: d as f32 });
            }
            if draw {
                if let (Some(text), Some(pose)) = (&ev.text_marker, vis_pose.borrow().as_ref()) {
                    let mut mark = text_marker("lap_info", 0, 0.0, 0.0, text.clone(), &stamp);
                    mark.pose = pose.clone();
                    mark.scale.x = 0.0;
                    mark.scale.y = 0.0;
                    let _ = vis_pub.publish(&mark);
                }
                for m in lap_markers(&ev, &stamp) {
                    let _ = marker_pub.publish(&m);
                }
            }
        }
    })?;

    r2r::log_info!(node.logger(), "Lap_analyser node started");
    spin(node, pool)
}
