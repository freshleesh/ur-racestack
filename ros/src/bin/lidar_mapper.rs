//! UNICORN Racing's 2D mapper, live (team/crates/unicorn-mapper, the Rust port of tools/loc_data/locest/mapper.py,
//! 2026-12-09): builds a map while the car drives, no localization needed.
//!
//! In : `/scan`, `/imu/data_raw` (yaw rate about base z through the static TF base_link -> imu_link), `/vesc/odom`
//!      (wheel speed), `/tf_static` (laser pose, IMU mount), `/mapper/save` (std_msgs/String: save now; the text is
//!      the name, empty = a time stamp).
//! Out: `map_topic` (`/mapper/map` by default; `/map` in ur-pit for the Race panel: OccupancyGrid at `grid_res`,
//!      occupied 100, the rest 0; every `publish_s`), `pose_topic` (`/mapper/pose` by default; `/car_state/odom` in
//!      ur-pit: Odometry in the map frame = the start pose), optional `/tf` `map -> base_link` (`publish_tf`),
//!      `/mapper/state` (JSON: keyframes, loops, wheel scale, gyro bias, backlog, last render ms).
//! On exit (SIGINT, ur-pit stop) the map is finished (last optimization) and saved to `out_dir`/<name>/ as a map
//! folder locest can use: locest/curves.npz (track boundaries: unicorn-curvemap extract -> refine -> deloop),
//! locest/map.npz (cells, res, nodes, scale), grid/<name>.pgm/yaml (walls from the curves) and grid/trajectory.txt;
//! plus map.pgm/yaml (the raw cells at `grid_res`) for a look.
//! The mapping runs in its own thread: sensor callbacks only queue data, so a loop search or an optimization
//! (up to ~0.3 s on the laptop) never drops IMU or wheel samples.
//! Parameters: `out_dir`, `grid_res` (0.05), `publish_s` (2.0), `min_range` (0.15; 0.3 on nuc14's 12-07 bag), `mask`
//! ("lo:hi,..." deg in the laser frame), `bias_deg` (instead of the still start; the car must stand still for the
//! first second otherwise), and the mapper's `kf_dist`, `kf_yaw`, `loop_dist`, `loop_every`, `max_range`, `res`,
//! `min_hits`.

use futures::executor::LocalPool;
use r2r::geometry_msgs::msg::{Pose as PoseMsg, PoseWithCovariance, Twist, TwistWithCovariance};
use r2r::nav_msgs::msg::{MapMetaData, OccupancyGrid, Odometry};
use r2r::sensor_msgs::msg::{Imu, LaserScan};
use r2r::std_msgs::msg::{Header, String as StringMsg};
use r2r::tf2_msgs::msg::TFMessage;
use r2r::QosProfile;
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use unicorn_mapper::{npz, Mapper, Params, Scan};
use unicorn_nodes::node_util::{f64_or, i64_or, on_msg, on_timer, str_or};
use unicorn_nodes::{convert, install_shutdown_handler, latched_qos, params_to_yaml, quat_from_yaw, sensor_qos, shutdown_requested, tf, NodeResult};

enum Msg {
    /// the laser pose in base_link: the mapping starts (data before it is kept and fed first)
    Start([f64; 3]),
    Imu(f64, f64),
    Odom(f64, f64),
    Scan(Scan),
    Save(String),
    Finish,
}

/// What the mapping thread hands to the node: the latest grid, pose and state.
#[derive(Default)]
struct Out {
    grid: Option<(f64, f64, f64, usize, usize, Vec<i8>)>, // res, ox, oy, w, h, data
    pose: Option<(f64, [f64; 3])>,
    state: String,
    fresh_grid: bool,
}

fn grid_of(cells: &[(f64, f64)], res: f64) -> Option<(f64, f64, f64, usize, usize, Vec<i8>)> {
    if cells.is_empty() {
        return None;
    }
    let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for &(x, y) in cells {
        (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
    }
    let (ox, oy) = (x0 - 1.0, y0 - 1.0);
    let (w, h) = (((x1 + 1.0 - ox) / res).ceil() as usize, ((y1 + 1.0 - oy) / res).ceil() as usize);
    let mut d = vec![0i8; w * h];
    for &(x, y) in cells {
        let (c, r) = (((x - ox) / res) as usize, ((y - oy) / res) as usize);
        if c < w && r < h {
            d[r * w + c] = 100;
        }
    }
    Some((res, ox, oy, w, h, d))
}

fn save(m: &Mapper, dir: &std::path::Path, grid_res: f64) -> std::io::Result<String> {
    let loc = dir.join("locest");
    std::fs::create_dir_all(&loc)?;
    let cells = m.render();
    let st = m.stats();
    let nodes: Vec<f64> = m.nodes.iter().flat_map(|x| x.iter().copied()).collect();
    npz::write(
        &loc.join("map.npz"),
        &[
            npz::Arr { name: "cells", shape: vec![cells.len(), 2], data: cells.iter().flat_map(|c| [c.0, c.1]).collect() },
            npz::Arr { name: "res", shape: vec![], data: vec![m.p.res] },
            npz::Arr { name: "nodes", shape: vec![m.nodes.len(), 3], data: nodes },
            npz::Arr { name: "scale", shape: vec![], data: vec![st.scale] },
        ],
    )?;
    let traj = m.trajectory();
    let grid = dir.join("grid");
    std::fs::create_dir_all(&grid)?;
    let ts: String = traj.iter().map(|(t, x)| format!("{t:.6} {:.4} {:.4} {:.5}\n", x[0], x[1], x[2])).collect();
    std::fs::write(grid.join("trajectory.txt"), ts)?;
    if let Some((res, ox, oy, w, h, d)) = grid_of(&cells, grid_res) {
        // the raw cells: occupied 0 (black), the rest 254
        let mut img = format!("P5\n{w} {h}\n255\n").into_bytes();
        for r in (0..h).rev() {
            img.extend(d[r * w..(r + 1) * w].iter().map(|&v| if v >= 50 { 0u8 } else { 254u8 }));
        }
        std::fs::write(dir.join("map.pgm"), img)?;
        std::fs::write(
            dir.join("map.yaml"),
            format!("image: map.pgm\nresolution: {res}\norigin: [{ox:.4}, {oy:.4}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"),
        )?;
    }
    // locest's curves
    let tr: Vec<(f64, f64)> = traj.iter().step_by(20).map(|(_, x)| (x[0], x[1])).collect();
    let mpts = m.placed_points(2);
    let mut lines = vec![];
    let curves = unicorn_curvemap::curves_of(&cells, m.p.res, &tr, &mpts, &Default::default(), &Default::default(), &mut |s| lines.push(s));
    unicorn_curvemap::io::save_curves(&loc.join("curves.npz"), &curves)?;
    let name = dir.file_name().map_or("map".to_string(), |n| n.to_string_lossy().to_string());
    unicorn_curvemap::io::write_grid(&grid, &name, &curves, 0.05)?;
    Ok(format!(
        "saved {}: {} cells, {} keyframes, {} loops, wheel scale {:.4}, gyro bias {:+.3} deg/s; curves {} ({})",
        dir.display(),
        cells.len(),
        st.keyframes,
        st.loops,
        st.scale,
        st.bias.to_degrees(),
        curves.iter().map(|c| format!("{:.1} m", c.len() as f64 * 0.01)).collect::<Vec<_>>().join(", "),
        lines.iter().filter(|l| l.starts_with("track region") || l.starts_with("deloop")).cloned().collect::<Vec<_>>().join("; ")
    ))
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "lidar_mapper", "")?;
    let y = params_to_yaml(&node);
    let d = Params::default();
    let mut p = Params {
        kf_dist: f64_or(&y, "kf_dist", d.kf_dist),
        kf_yaw: f64_or(&y, "kf_yaw", d.kf_yaw),
        loop_dist: f64_or(&y, "loop_dist", d.loop_dist),
        loop_every: i64_or(&y, "loop_every", d.loop_every as i64).max(1) as usize,
        min_range: f64_or(&y, "min_range", d.min_range),
        max_range: f64_or(&y, "max_range", d.max_range),
        res: f64_or(&y, "res", d.res),
        min_hits: i64_or(&y, "min_hits", i64::from(d.min_hits)).max(1) as u32,
        ..d
    };
    let bias_deg = f64_or(&y, "bias_deg", f64::NAN);
    if bias_deg.is_finite() {
        p.bias = Some(bias_deg.to_radians());
    }
    p.mask_deg = str_or(&y, "mask", "")
        .split(',')
        .filter_map(|s| s.split_once(':'))
        .filter_map(|(a, b)| Some((a.trim().parse().ok()?, b.trim().parse().ok()?)))
        .collect();
    let out_dir = std::path::PathBuf::from(str_or(&y, "out_dir", "/work/unicorn-rs/cars/nuc14/runs/maps"));
    let grid_res = f64_or(&y, "grid_res", 0.05);
    let publish_s = f64_or(&y, "publish_s", 2.0).max(0.2);
    let map_topic = str_or(&y, "map_topic", "/mapper/map");
    let pose_topic = str_or(&y, "pose_topic", "/mapper/pose");
    let publish_tf = y.get("publish_tf").and_then(serde_yaml::Value::as_bool).unwrap_or(false);
    let logger = node.logger().to_owned();
    r2r::log_info!(
        &logger,
        "lidar_mapper: /scan + /imu/data_raw + /vesc/odom -> map:{map_topic} pose:{pose_topic} tf:{publish_tf}; saves to {}; {p:?}",
        out_dir.display()
    );

    // the mapping thread
    let (tx, rx) = mpsc::channel::<Msg>();
    let out = Arc::new(Mutex::new(Out::default()));
    let worker = {
        let (out, lg, out_dir, p0) = (out.clone(), logger.clone(), out_dir.clone(), p.clone());
        std::thread::spawn(move || {
            let mut m: Option<Mapper> = None;
            let mut early: Vec<Msg> = vec![];
            let mut last_pub = Instant::now() - Duration::from_secs_f64(publish_s);
            let stamp_name = || format!("live_{}", std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs()));
            let feed = |mm: &mut Mapper, msg: Msg| match msg {
                Msg::Imu(t, w) => mm.push_imu(t, w),
                Msg::Odom(t, v) => mm.push_odom(t, v),
                Msg::Scan(s) => mm.push_scan(s),
                _ => {}
            };
            for msg in rx {
                match msg {
                    Msg::Finish => break,
                    Msg::Start(laser) => {
                        if m.is_none() {
                            let mut mm = Mapper::new(Params { laser, ..p0.clone() });
                            for x in early.drain(..) {
                                feed(&mut mm, x);
                            }
                            r2r::log_info!(&lg, "mapping started, laser at {laser:?}");
                            m = Some(mm);
                        }
                    }
                    Msg::Save(name) => {
                        let name = if name.trim().is_empty() { stamp_name() } else { name.trim().to_string() };
                        match m.as_ref().map(|mm| save(mm, &out_dir.join(&name), grid_res)) {
                            Some(Ok(s)) => r2r::log_info!(&lg, "{s}"),
                            Some(Err(e)) => r2r::log_error!(&lg, "save {name}: {e}"),
                            None => r2r::log_warn!(&lg, "save {name}: not mapping yet"),
                        }
                    }
                    other => match m.as_mut() {
                        Some(mm) => feed(mm, other),
                        None => early.push(other),
                    },
                }
                let Some(mm) = m.as_ref() else { continue };
                if let (Some(pose), Ok(mut o)) = (mm.pose_now(), out.lock()) {
                    o.pose = Some(pose);
                }
                if last_pub.elapsed().as_secs_f64() >= publish_s {
                    last_pub = Instant::now();
                    let t0 = Instant::now();
                    let grid = grid_of(&mm.render(), grid_res);
                    let ms = t0.elapsed().as_secs_f64() * 1e3;
                    let st = mm.stats();
                    if let Ok(mut o) = out.lock() {
                        o.grid = grid;
                        o.fresh_grid = true;
                        o.state = format!(
                            "{{\"keyframes\":{},\"loops\":{},\"wheel_scale\":{:.4},\"gyro_bias_deg_s\":{:.3},\"optimizations\":{},\"backlog\":{},\"render_ms\":{ms:.0}}}",
                            st.keyframes,
                            st.loops,
                            st.scale,
                            st.bias.to_degrees(),
                            st.optimizations,
                            mm.backlog()
                        );
                    }
                }
            }
            // end of mapping: the last optimization, then save
            if let Some(mut mm) = m {
                mm.finish();
                match save(&mm, &out_dir.join(stamp_name()), grid_res) {
                    Ok(s) => r2r::log_info!(&lg, "{s}"),
                    Err(e) => r2r::log_error!(&lg, "save on exit: {e}"),
                }
            }
        })
    };

    let pool = LocalPool::new();
    let spawner = pool.spawner();
    // mounts from /tf_static: laser (x, y, yaw) and the IMU's z row (base z in the IMU frame)
    let mounts: Rc<RefCell<(Option<[f64; 3]>, Option<[f64; 3]>, bool)>> = Rc::new(RefCell::new((None, None, false)));
    let twist_now: Rc<RefCell<(f64, f64)>> = Rc::new(RefCell::new((0.0, 0.0)));
    let (mt, txc, lgt) = (mounts.clone(), tx.clone(), logger.clone());
    on_msg::<TFMessage, _>(&mut node, &spawner, "/tf_static", tf::static_qos(), move |m| {
        let mut st = mt.borrow_mut();
        for t in &m.transforms {
            let parent = t.header.frame_id.trim_start_matches('/');
            let child = t.child_frame_id.trim_start_matches('/');
            let q = &t.transform.rotation;
            if parent == "base_link" && child == "imu_link" {
                st.1 = Some([2.0 * (q.x * q.z - q.y * q.w), 2.0 * (q.y * q.z + q.x * q.w), 1.0 - 2.0 * (q.x * q.x + q.y * q.y)]);
            }
            if parent == "base_link" && (child == "laser" || child == "gl5_laser") {
                let yaw = (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                st.0 = Some([t.transform.translation.x, t.transform.translation.y, yaw]);
            }
        }
        if let (Some(l), Some(row), false) = (st.0, st.1, st.2) {
            st.2 = true;
            r2r::log_info!(&lgt, "mounts from /tf_static: laser {l:?}, IMU z row {row:?}");
            txc.send(Msg::Start(l)).ok();
        }
    })?;
    let (mt, txc, tw) = (mounts.clone(), tx.clone(), twist_now.clone());
    on_msg::<Imu, _>(&mut node, &spawner, &str_or(&y, "imu_topic", "/imu/data_raw"), sensor_qos().keep_last(100), move |m| {
        let Some(row) = mt.borrow().1 else { return };
        let w = &m.angular_velocity;
        let wz = row[0] * w.x + row[1] * w.y + row[2] * w.z;
        tw.borrow_mut().1 = wz;
        txc.send(Msg::Imu(convert::stamp_secs(&m.header.stamp), wz)).ok();
    })?;
    let (txc, tw) = (tx.clone(), twist_now.clone());
    on_msg::<Odometry, _>(&mut node, &spawner, &str_or(&y, "odom_topic", "/vesc/odom"), sensor_qos().keep_last(100), move |m| {
        let v = m.twist.twist.linear.x;
        tw.borrow_mut().0 = v;
        txc.send(Msg::Odom(convert::stamp_secs(&m.header.stamp), v)).ok();
    })?;
    let txc = tx.clone();
    on_msg::<LaserScan, _>(&mut node, &spawner, &str_or(&y, "scan_topic", "/scan"), sensor_qos(), move |m| {
        txc.send(Msg::Scan(Scan {
            t0: convert::stamp_secs(&m.header.stamp),
            dt_beam: f64::from(m.time_increment),
            angle_min: f64::from(m.angle_min),
            angle_inc: f64::from(m.angle_increment),
            ranges: m.ranges,
        }))
        .ok();
    })?;
    let txc = tx.clone();
    on_msg::<StringMsg, _>(&mut node, &spawner, "/mapper/save", QosProfile::default(), move |m| {
        txc.send(Msg::Save(m.data)).ok();
    })?;
    let pub_map = node.create_publisher::<OccupancyGrid>(&map_topic, latched_qos())?;
    let pub_pose = node.create_publisher::<Odometry>(&pose_topic, QosProfile::default())?;
    let pub_tf = if publish_tf { Some(node.create_publisher::<TFMessage>("/tf", tf::dynamic_qos())?) } else { None };
    let pub_state = node.create_publisher::<StringMsg>("/mapper/state", QosProfile::default())?;
    let (o, tw) = (out.clone(), twist_now.clone());
    on_timer(&mut node, &spawner, Duration::from_millis(50), move || {
        let Ok(mut o) = o.lock() else { return };
        if let Some((t, x)) = o.pose {
            let stamp = convert::stamp_of(t);
            let mut pose = PoseMsg::default();
            pose.position.x = x[0];
            pose.position.y = x[1];
            pose.orientation = quat_from_yaw(x[2]);
            let (vx, wz) = *tw.borrow();
            let mut twist = Twist::default();
            twist.linear.x = vx;
            twist.angular.z = wz;
            pub_pose
                .publish(&Odometry {
                    header: Header { stamp: stamp.clone(), frame_id: "map".into() },
                    child_frame_id: "base_link".into(),
                    pose: PoseWithCovariance { pose, ..Default::default() },
                    twist: TwistWithCovariance { twist, ..Default::default() },
                })
                .ok();
            if let Some(tf_pub) = pub_tf.as_ref() {
                tf_pub.publish(&TFMessage { transforms: vec![tf::stamped(&stamp, "map", "base_link", x[0], x[1], x[2])] }).ok();
            }
        }
        if o.fresh_grid {
            o.fresh_grid = false;
            if let Some((res, ox, oy, w, h, data)) = o.grid.clone() {
                let mut info = MapMetaData { resolution: res as f32, width: w as u32, height: h as u32, ..Default::default() };
                info.origin.position.x = ox;
                info.origin.position.y = oy;
                info.origin.orientation.w = 1.0;
                let stamp = o.pose.map_or_else(|| convert::stamp_of(0.0), |p| convert::stamp_of(p.0));
                pub_map.publish(&OccupancyGrid { header: Header { stamp, frame_id: "map".into() }, info, data }).ok();
            }
            pub_state.publish(&StringMsg { data: o.state.clone() }).ok();
        }
    })?;

    // spin until SIGINT / SIGTERM, then let the mapping thread finish and save before exiting
    install_shutdown_handler();
    let mut node = node;
    let mut pool = pool;
    while !shutdown_requested() {
        node.spin_once(Duration::from_millis(5));
        pool.run_until_stalled();
    }
    r2r::log_info!(&logger, "stopping: last optimization and save");
    tx.send(Msg::Finish).ok();
    worker.join().ok();
    drop(pool);
    drop(node);
    std::process::exit(0)
}
