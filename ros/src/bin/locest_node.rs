//! locest_node: live 2D localization of UNICORN Racing (GL-5 + IMU yaw rate + wheel speed / lidar odometry on the
//! track-boundary curves). Rust port of team/ros/locest_ros/locest_ros/node.py (2026-12-09) on team/crates/unicorn-locest
//! (checked on bags against the Python estimator: simple mode to 0.02 cm, two-stage the same map fit).
//!
//!     ros2 run unicorn_nodes locest_node --ros-args -p map:=<map> -p maps_root:=<dir>
//!         -p child_frame:=base_link -p imu_topic:=/imu/data_raw -p grid_topic:=/map [-p est.<name>:=<value> ...]
//!
//! Two-stage only (lidar-odometry local map matched to the curves every scan; the `simple` mode was removed
//! 2026-12-18). Defaults as the launch file: est.min_range 0.3, est.max_range 12, est.two_sub_T 5, est.two_sub_L 7.
//! Every est.* is live (`ros2 param set /locest est.two_sub_L 10`). The estimate itself is
//! `unicorn_locest::Pipeline`, the same code `locreplay` runs on bags; this file only wires it to ROS.
//! In : scan_topic (/scan), imu_topic (/microstrain/imu/data_raw), wheel_topic (/vesc/odom), core_topic
//!      (/vesc/sensors/core: motor current), /initialpose, init_from ('' = off: take the first pose of that odometry).
//! Out: odom_topic (/car_state/odom, IMU rate, twist = the speed used + yaw rate) + TF map -> child_frame,
//!      /locest/curves (latched markers), grid_topic (maps/<map>/grid/<map>.yaml as a latched OccupancyGrid; '' = off),
//!      /locest/scan (the beams used), /locest/path_current + /locest/path_previous (laps), /locest/submap (5 Hz).
//! Start: car still >= 1 s (gyro bias), then /initialpose or init_from.

use futures::executor::LocalPool;
use r2r::geometry_msgs::msg::{Point, PoseStamped, PoseWithCovarianceStamped};
use r2r::nav_msgs::msg::{MapMetaData, OccupancyGrid, Odometry, Path};
use r2r::sensor_msgs::msg::{Imu, LaserScan, PointCloud2, PointField};
use r2r::std_msgs::msg::{ColorRGBA, Header};
use r2r::tf2_msgs::msg::TFMessage;
use r2r::vesc_msgs::msg::VescStateStamped;
use r2r::visualization_msgs::msg::{Marker, MarkerArray};
use r2r::{ParameterValue, QosProfile};
use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;
use std::sync::Arc;
use std::time::{Duration, Instant};
use unicorn_locest::deskew::Scan;
use unicorn_locest::laps::Laps;
use unicorn_locest::{CurveField, Params, Pipeline, Val};
use unicorn_nodes::node_util::{f64_or, on_msg, on_timer, str_or};
use unicorn_nodes::planner_node::watch_params;
use unicorn_nodes::{convert, latched_qos, params_to_yaml, quat_from_yaw, sensor_qos, spin, tf, yaw_from_quat, NodeResult};

struct State {
    pl: Pipeline,
    laser_frame: Option<String>,
    imu_frame: Option<String>,
    /// every /tf_static transform seen: (parent, child, translation, rotation)
    statics: Vec<(String, String, [f64; 3], [f64; 4])>,
    n_upd: usize,
    n_rej: usize,
    t_upd: VecDeque<f64>,
    laps: Laps,
    t_path: f64,
    t_sub: f64,
}

impl State {
    /// The lidar's mount and the IMU's z row in base_frame, once their frames and the static TFs are known.
    fn resolve_mounts(&mut self, base: &str) -> Option<String> {
        let find = |child: &str| self.statics.iter().find(|e| e.0 == base && e.1 == child).cloned();
        let mut msg = None;
        if self.pl.laser.is_none() {
            if let Some((_, _, t, q)) = self.laser_frame.as_deref().and_then(find) {
                let yaw = (2.0 * (q[3] * q[2] + q[0] * q[1])).atan2(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
                self.pl.laser = Some([t[0], t[1], yaw]);
                msg = Some(format!("{} in {base}: [{:.3}, {:.3}, {:.4}]", self.laser_frame.as_deref().unwrap_or(""), t[0], t[1], yaw));
            }
        }
        if self.pl.rz.is_none() {
            if let Some((_, _, _, q)) = self.imu_frame.as_deref().and_then(find) {
                let [x, y, z, w] = q;
                self.pl.rz = Some([2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)]);
                self.pl.rx = Some([1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)]);
            }
        }
        msg
    }
}

fn val_of(v: &ParameterValue) -> Option<Val> {
    match v {
        ParameterValue::Double(x) => Some(Val::F(*x)),
        ParameterValue::Integer(i) => Some(Val::F(*i as f64)),
        ParameterValue::Bool(b) => Some(Val::B(*b)),
        _ => None,
    }
}

/// map_server yaml + P5 pgm -> OccupancyGrid (occupied 100, free 0, else -1).
fn grid(yaml: &std::path::Path, frame: &str) -> Result<OccupancyGrid, String> {
    let y = std::fs::read_to_string(yaml).map_err(|e| format!("{}: {e}", yaml.display()))?;
    let get = |k: &str| y.lines().find(|l| l.trim_start().starts_with(k)).and_then(|l| l.split_once(':')).map(|x| x.1.trim().to_string());
    let image = get("image").ok_or("no image")?;
    let res: f64 = get("resolution").ok_or("no resolution")?.parse().map_err(|_| "resolution")?;
    let origin: Vec<f64> = get("origin").ok_or("no origin")?.trim_matches(|c| c == '[' || c == ']').split(',').filter_map(|v| v.trim().parse().ok()).collect();
    let negate = get("negate").is_some_and(|v| v == "1");
    let occ_t: f64 = get("occupied_thresh").and_then(|v| v.parse().ok()).unwrap_or(0.65);
    let free_t: f64 = get("free_thresh").and_then(|v| v.parse().ok()).unwrap_or(0.196);
    let raw = std::fs::read(yaml.parent().unwrap().join(&image)).map_err(|e| format!("{image}: {e}"))?;
    let mut tok = vec![];
    let mut pos = 0;
    while tok.len() < 4 {
        while raw[pos].is_ascii_whitespace() {
            pos += 1;
        }
        if raw[pos] == b'#' {
            while raw[pos] != b'\n' {
                pos += 1;
            }
            continue;
        }
        let st = pos;
        while !raw[pos].is_ascii_whitespace() {
            pos += 1;
        }
        tok.push(String::from_utf8_lossy(&raw[st..pos]).to_string());
    }
    if tok[0] != "P5" {
        return Err(format!("{image}: not a binary pgm"));
    }
    let (w, h, mx): (usize, usize, f64) = (tok[1].parse().unwrap(), tok[2].parse().unwrap(), tok[3].parse().unwrap());
    let px = &raw[pos + 1..pos + 1 + w * h];
    let mut data = vec![-1i8; w * h];
    for r in 0..h {
        for c in 0..w {
            let v = f64::from(px[(h - 1 - r) * w + c]) / mx; // pgm row 0 = top
            let occ = if negate { v } else { 1.0 - v };
            data[r * w + c] = if occ > occ_t { 100 } else if occ < free_t { 0 } else { -1 };
        }
    }
    let mut info = MapMetaData { resolution: res as f32, width: w as u32, height: h as u32, ..Default::default() };
    info.origin.position.x = origin.first().copied().unwrap_or(0.0);
    info.origin.position.y = origin.get(1).copied().unwrap_or(0.0);
    info.origin.orientation = quat_from_yaw(origin.get(2).copied().unwrap_or(0.0));
    Ok(OccupancyGrid { header: Header { frame_id: frame.into(), ..Default::default() }, info, data })
}

fn path_msg(pts: &[(f64, f64, f64)], stamp: &r2r::builtin_interfaces::msg::Time, frame: &str) -> Path {
    let header = Header { stamp: stamp.clone(), frame_id: frame.into() };
    Path {
        header: header.clone(),
        poses: pts
            .iter()
            .map(|&(x, y, yaw)| {
                let mut p = PoseStamped { header: header.clone(), ..Default::default() };
                p.pose.position.x = x;
                p.pose.position.y = y;
                p.pose.orientation = quat_from_yaw(yaw);
                p
            })
            .collect(),
    }
}

/// Points in the map frame as a PointCloud2 (x, y, z float32).
fn cloud(pts: impl ExactSizeIterator<Item = (f64, f64)>, header: Header) -> PointCloud2 {
    let n = pts.len() as u32;
    let mut data = Vec::with_capacity(n as usize * 12);
    for (x, y) in pts {
        data.extend_from_slice(&(x as f32).to_le_bytes());
        data.extend_from_slice(&(y as f32).to_le_bytes());
        data.extend_from_slice(&0f32.to_le_bytes());
    }
    let field = |n: &str, off| PointField { name: n.into(), offset: off, datatype: 7, count: 1 };
    PointCloud2 { header, height: 1, width: n, fields: vec![field("x", 0), field("y", 4), field("z", 8)], is_bigendian: false, point_step: 12, row_step: 12 * n, data, is_dense: true }
}

fn curve_markers(f: &CurveField, frame: &str) -> MarkerArray {
    MarkerArray {
        markers: f
            .curves
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let mut m = Marker { header: Header { frame_id: frame.into(), ..Default::default() }, ns: "locest_curves".into(), id: i as i32, type_: 4, action: 0, ..Default::default() };
                m.pose.orientation.w = 1.0;
                m.scale.x = 0.03;
                m.color = ColorRGBA { r: 1.0, g: 0.85, b: 0.1, a: 1.0 };
                m.points = c.iter().step_by(2).chain(c.first()).map(|&(x, y)| Point { x, y, z: 0.02 }).collect();
                m
            })
            .collect(),
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "locest", "")?;
    let y = params_to_yaml(&node);
    let logger = node.logger().to_owned();
    let map_name = str_or(&y, "map", "map_1121_1425");
    let home = std::env::var("HOME").unwrap_or_default();
    let maps_root = str_or(&y, "maps_root", "~/unicorn_ws/maps").replacen('~', &home, 1);
    let map_frame = str_or(&y, "map_frame", "map");
    let base_frame = str_or(&y, "base_frame", "base_link");
    let out_frame = str_or(&y, "child_frame", "locest_base_link");
    let publish_tf = y.get("publish_tf").and_then(serde_yaml::Value::as_bool).unwrap_or(true);
    let bias_s = f64_or(&y, "bias_still_s", 1.0);
    let mode = str_or(&y, "estimator", "two");
    if mode != "two" {
        return Err(format!("estimator:={mode}: only the two-stage estimator is left (simple was removed 2026-12-18)").into());
    }
    // estimator parameters: the launch file's defaults, then every est.* given
    let mut p = Params::default();
    p.scan.min_range = 0.3;
    p.scan.max_range = 12.0;
    if let Ok(params) = node.params.lock() {
        for (name, prm) in params.iter() {
            if let Some(k) = name.strip_prefix("est.") {
                if let Some(v) = val_of(&prm.value) {
                    p.set(k, v).map_err(|e| format!("est.{k}: {e}"))?;
                }
            }
        }
    }
    let curves = format!("{maps_root}/{map_name}/locest/curves.npz");
    let t0 = Instant::now();
    let f = Arc::new(CurveField::load(std::path::Path::new(&curves)).map_err(|e| format!("map: {e}"))?);
    r2r::log_info!(
        &logger,
        "curves: {} closed curves, {} m; map {curves} ({}x{} cells, {} m, {:.1} s)",
        f.curves.len(),
        f.lengths().iter().map(|l| format!("{l:.1}")).collect::<Vec<_>>().join(", "),
        f.w,
        f.h,
        f.res,
        t0.elapsed().as_secs_f64()
    );
    let lf = str_or(&y, "laser_frame", "");
    let imf = str_or(&y, "imu_frame", "");
    let st = Rc::new(RefCell::new(State {
        pl: Pipeline::new(f.clone(), p, bias_s),
        laser_frame: (!lf.is_empty()).then_some(lf),
        imu_frame: (!imf.is_empty()).then_some(imf),
        statics: vec![],
        n_upd: 0,
        n_rej: 0,
        t_upd: VecDeque::new(),
        laps: Laps::default(),
        t_path: 0.0,
        t_sub: 0.0,
    }));
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    // live est.* changes
    {
        let (s, lg) = (st.clone(), logger.clone());
        watch_params(&mut node, &spawner, move |name, v| {
            let Some(k) = name.strip_prefix("est.") else { return };
            let Some(val) = val_of(v) else { return };
            match s.borrow_mut().pl.set_param(k, val) {
                Ok(()) => r2r::log_info!(&lg, "est.{k} = {v:?}"),
                Err(e) => r2r::log_warn!(&lg, "est.{k} not applied: {e}"),
            }
        })?;
    }

    // latched: the curves (RViz / ur-pit) and the map grid
    let curve_pub = node.create_publisher::<MarkerArray>("/locest/curves", latched_qos())?;
    curve_pub.publish(&curve_markers(&f, &map_frame))?;
    let grid_topic = str_or(&y, "grid_topic", "");
    let _grid_pub = if grid_topic.is_empty() {
        None
    } else {
        let yml = std::path::PathBuf::from(format!("{maps_root}/{map_name}/grid/{map_name}.yaml"));
        match grid(&yml, &map_frame) {
            Ok(g) => {
                let gp = node.create_publisher::<OccupancyGrid>(&grid_topic, latched_qos())?;
                r2r::log_info!(&logger, "grid {}x{} @ {} m on {grid_topic}", g.info.width, g.info.height, g.info.resolution);
                gp.publish(&g)?;
                Some(gp)
            }
            Err(e) => {
                r2r::log_warn!(&logger, "no grid ({e}): {grid_topic} not published");
                None
            }
        }
    };
    let odom_pub = node.create_publisher::<Odometry>(&str_or(&y, "odom_topic", "/car_state/odom"), QosProfile::default().keep_last(20))?;
    let tf_pub = node.create_publisher::<TFMessage>("/tf", tf::dynamic_qos())?;
    let scan_out = str_or(&y, "scan_out_topic", "/locest/scan");
    let scan_pub = if scan_out.is_empty() { None } else { Some(node.create_publisher::<LaserScan>(&scan_out, sensor_qos())?) };
    let path_cur = node.create_publisher::<Path>(&str_or(&y, "path_current_topic", "/locest/path_current"), QosProfile::default().keep_last(1))?;
    let path_prev = node.create_publisher::<Path>(&str_or(&y, "path_previous_topic", "/locest/path_previous"), latched_qos())?;
    let sub_hz = f64_or(&y, "submap_hz", 5.0);
    let sub_pub = node.create_publisher::<PointCloud2>(&str_or(&y, "submap_topic", "/locest/submap"), sensor_qos())?;

    // inputs: static TFs (the mounts), wheel speed, motor current, scans
    {
        let (s, base, lg) = (st.clone(), base_frame.clone(), logger.clone());
        on_msg::<TFMessage, _>(&mut node, &spawner, "/tf_static", tf::static_qos(), move |m| {
            let mut st = s.borrow_mut();
            for t in &m.transforms {
                let (tr, q) = (&t.transform.translation, &t.transform.rotation);
                st.statics.push((t.header.frame_id.trim_start_matches('/').to_string(), t.child_frame_id.trim_start_matches('/').to_string(), [tr.x, tr.y, tr.z], [q.x, q.y, q.z, q.w]));
            }
            if let Some(msg) = st.resolve_mounts(&base) {
                r2r::log_info!(&lg, "{msg}");
            }
        })?;
    }
    {
        let s = st.clone();
        on_msg::<Odometry, _>(&mut node, &spawner, &str_or(&y, "wheel_topic", "/vesc/odom"), sensor_qos().keep_last(100), move |m| {
            s.borrow_mut().pl.on_wheel(convert::stamp_secs(&m.header.stamp), m.twist.twist.linear.x);
        })?;
    }
    {
        let s = st.clone();
        on_msg::<VescStateStamped, _>(&mut node, &spawner, &str_or(&y, "core_topic", "/vesc/sensors/core"), sensor_qos(), move |m| {
            s.borrow_mut().pl.on_motor_current(m.state.current_motor);
        })?;
    }
    {
        let s = st.clone();
        on_msg::<LaserScan, _>(&mut node, &spawner, &str_or(&y, "scan_topic", "/scan"), sensor_qos().keep_last(20), move |mut m| {
            let mut st = s.borrow_mut();
            if st.laser_frame.is_none() {
                st.laser_frame = Some(m.header.frame_id.trim_start_matches('/').to_string());
            }
            st.pl.on_scan(Scan { t0: convert::stamp_secs(&m.header.stamp), dt_beam: f64::from(m.time_increment), angle_min: f64::from(m.angle_min), angle_inc: f64::from(m.angle_increment), ranges: m.ranges.clone() });
            // the beams locest uses, for display
            if let Some(sp) = scan_pub.as_ref() {
                let (lo, hi) = (st.pl.p.scan.min_range as f32, st.pl.p.scan.max_range as f32);
                let same = m.intensities.len() == m.ranges.len();
                for (i, r) in m.ranges.iter_mut().enumerate() {
                    if !(*r > lo && *r < hi) {
                        *r = f32::INFINITY;
                        if same {
                            m.intensities[i] = 0.0;
                        }
                    }
                }
                m.range_min = lo;
                m.range_max = hi;
                sp.publish(&m).ok();
            }
        })?;
    }

    // start: /initialpose, or the first pose of init_from
    let start = {
        let (s, lg) = (st.clone(), logger.clone());
        Rc::new(move |x: f64, yy: f64, yaw: f64, why: &str| {
            let mut st = s.borrow_mut();
            match st.pl.start([x, yy, yaw]) {
                Ok(()) => {
                    st.laps.reset();
                    r2r::log_info!(&lg, "started from {why}: [{x:.2} {yy:.2} {:.1} deg], gyro bias {:+.3} deg/s", yaw.to_degrees(), st.pl.bias.unwrap_or(0.0).to_degrees());
                }
                Err(e) => r2r::log_warn!(&lg, "initial pose from {why} ignored: {e}"),
            }
        })
    };
    {
        let start = start.clone();
        on_msg::<PoseWithCovarianceStamped, _>(&mut node, &spawner, "/initialpose", QosProfile::default().keep_last(5), move |m| {
            let p = &m.pose.pose;
            start(p.position.x, p.position.y, yaw_from_quat(&p.orientation), "/initialpose");
        })?;
    }
    let init_from = str_or(&y, "init_from", "");
    if !init_from.is_empty() {
        let (s, start, name) = (st.clone(), start.clone(), init_from.clone());
        on_msg::<Odometry, _>(&mut node, &spawner, &init_from, QosProfile::default().keep_last(5), move |m| {
            let ready = {
                let st = s.borrow();
                st.pl.est.is_none() && st.pl.bias.is_some()
            };
            if ready {
                let p = &m.pose.pose;
                start(p.position.x, p.position.y, yaw_from_quat(&p.orientation), &name);
            }
        })?;
    }

    // IMU: drives the estimate; every output is published here
    {
        let (s, base, mf, of, lg) = (st.clone(), base_frame.clone(), map_frame.clone(), out_frame.clone(), logger.clone());
        // deep queues (2026-12-09): a slow scan update must not drop IMU samples (the dead reckoning needs every one)
        on_msg::<Imu, _>(&mut node, &spawner, &str_or(&y, "imu_topic", "/microstrain/imu/data_raw"), sensor_qos().keep_last(100), move |m| {
            let mut stb = s.borrow_mut();
            let st = &mut *stb;
            if st.imu_frame.is_none() {
                st.imu_frame = Some(m.header.frame_id.trim_start_matches('/').to_string());
            }
            st.resolve_mounts(&base);
            let t = convert::stamp_secs(&m.header.stamp);
            let a = &m.angular_velocity;
            let l = &m.linear_acceleration;
            let Some(out) = st.pl.on_imu(t, [a.x, a.y, a.z], Some([l.x, l.y, l.z])) else { return };
            for u in &out.updates {
                st.t_upd.push_back(u.secs);
                if st.t_upd.len() > 200 {
                    st.t_upd.pop_front();
                }
                st.n_upd += 1;
                st.n_rej += usize::from(!u.ok);
            }
            let (x, pm) = (out.x, out.pm);
            let mut o = Odometry { header: Header { stamp: m.header.stamp.clone(), frame_id: mf.clone() }, child_frame_id: of.clone(), ..Default::default() };
            o.pose.pose.position.x = x[0];
            o.pose.pose.position.y = x[1];
            o.pose.pose.orientation = quat_from_yaw(x[2]);
            let mut cov = vec![0.0; 36];
            (cov[0], cov[1], cov[6], cov[7]) = (pm[0][0], pm[0][1], pm[1][0], pm[1][1]);
            (cov[5], cov[11], cov[30], cov[31], cov[35]) = (pm[0][2], pm[1][2], pm[2][0], pm[2][1], pm[2][2]);
            o.pose.covariance = cov;
            o.twist.twist.linear.x = out.v;
            o.twist.twist.angular.z = out.w;
            odom_pub.publish(&o).ok();
            if st.laps.update(t, x[0], x[1], x[2], out.v) {
                r2r::log_info!(&lg, "lap {}: {:.2} s", st.laps.n, st.laps.lap_time);
                path_prev.publish(&path_msg(&st.laps.prev, &m.header.stamp, &mf)).ok();
            }
            if t - st.t_path >= 0.5 {
                st.t_path = t;
                path_cur.publish(&path_msg(&st.laps.cur, &m.header.stamp, &mf)).ok();
            }
            if publish_tf {
                tf_pub.publish(&TFMessage { transforms: vec![tf::stamped(&m.header.stamp, &mf, &of, x[0], x[1], x[2])] }).ok();
            }
            if sub_hz > 0.0 && t - st.t_sub >= 1.0 / sub_hz {
                st.t_sub = t;
                let ts = st.pl.est.as_ref().and_then(|e| e.twost.as_ref());
                if let Some(ts) = ts.filter(|ts| !ts.last_p.is_empty()) {
                    let fr = unicorn_locest::Frame::of(&ts.t_map().unwrap_or([0.0; 3]));
                    let header = Header { stamp: m.header.stamp.clone(), frame_id: mf.clone() };
                    sub_pub.publish(&cloud(ts.last_p.iter().map(|&(px, py)| fr.apply(px, py)), header)).ok();
                }
            }
        })?;
    }

    // status line every 10 s
    {
        let (s, lg) = (st.clone(), logger.clone());
        let mut last_wait = Instant::now() - Duration::from_secs(60);
        let mut last_run = Instant::now() - Duration::from_secs(60);
        on_timer(&mut node, &spawner, Duration::from_secs(2), move || {
            let st = s.borrow();
            match st.pl.est.as_ref() {
                None => {
                    if last_wait.elapsed().as_secs() >= 10 {
                        last_wait = Instant::now();
                        r2r::log_info!(
                            &lg,
                            "waiting: TFs {}, gyro bias {}, initial pose -",
                            if st.pl.laser.is_some() && st.pl.rz.is_some() { "ok".to_string() } else { format!("- ({:?}, {:?})", st.laser_frame, st.imu_frame) },
                            st.pl.bias.map_or("- (keep still)".into(), |b| format!("{:+.3} deg/s", b.to_degrees()))
                        );
                    }
                }
                Some(e) => {
                    if last_run.elapsed().as_secs() >= 10 {
                        last_run = Instant::now();
                        let mut u: Vec<f64> = st.t_upd.iter().copied().collect();
                        u.sort_by(f64::total_cmp);
                        let um = u.get(u.len() / 2).map_or(f64::NAN, |x| x * 1e3);
                        let fit = e.twost.as_ref().map_or(f64::NAN, |t| t.fit);
                        r2r::log_info!(
                            &lg,
                            "scans {} rej {}  map fit {fit:.2}  update {um:.1} ms  sigma {:.1}/{:.1} cm {:.2} deg",
                            st.n_upd,
                            st.n_rej,
                            100.0 * e.pm[0][0].sqrt(),
                            100.0 * e.pm[1][1].sqrt(),
                            e.pm[2][2].sqrt().to_degrees()
                        );
                    }
                }
            }
        })?;
    }
    r2r::log_info!(&logger, "map {map_name}, waiting for TFs, IMU bias (car still {bias_s:.1} s) and an initial pose (2D Pose Estimate or {})", if init_from.is_empty() { "-" } else { &init_from });
    spin(node, pool)
}
