//! ROS 2 node for unicorn-slam, a drop-in for `cartographer_node`:
//! `mode:=localization` (default) localizes on a frozen map like `localization.launch.xml`;
//! `mode:=mapping` builds a map like `mapping.launch.xml`, publishes `/map` every
//! `map_publish_period_s` (10 s; built on a worker thread) and serves `/slam/write_map`
//! (std_srvs/Trigger: final optimization, then `<map_output>.pbstream` (the submaps with their
//! global poses, nodes and constraints, Cartographer's format; localize on this one) and
//! `<map_output>.pgm/.yaml` (one global grid, for map_server), default `/tmp/unicorn_slam_map`),
//! both loadable by `mode:=localization`. With `threaded_graph` (default) the mapping pose graph
//! runs on a worker thread as Cartographer's background optimization: the scan callback never
//! waits for constraint search or optimization; write_map answers when the worker has added the
//! queued scans and run the final optimization.
//!
//! Subscribes: `scan_topic` (/scan), `odom_topic` (/vesc/odom, wheel odometry; used when
//! `use_odometry`), `imu_topic` ("" = none), `/initialpose`, `/tf`, `/tf_static`.
//! Publishes: `/tracked_pose` (PoseStamped, like cartographer_ros `publish_tracked_pose`),
//! `/tracked_pose/cov` (PoseWithCovarianceStamped, localization mode: x/y/yaw covariance, see
//! docs/slam/RESULTS.md §8.7; also copied into the Odometry output's pose.covariance),
//! `odom_out_topic` (nav_msgs/Odometry in `map`, "" = off; e.g. `/car_state/odom` to feed the
//! driver directly in sim), optional TF map->base_link (`publish_to_tf`, default false: the EKF
//! owns it, as in the stack), `/slam/latency_ms` (Float32, per scan), `/diagnostics`
//! (diagnostic_msgs/DiagnosticArray at 1 Hz, status `slam_node`: odometry, scan and IMU age by
//! receive time, initial pose, lost scans, map score, slip gate; ERROR while odometry or scans are
//! stale, WARN while lost or without an initial pose).
//! Parameters: `map_path` (.pbstream or ROS map .yaml, required), `use_odometry` (true),
//! `odom_timeout_s` (0 = off; car 0.2: odometry older than this is not used to predict, the
//! front end falls back to the matched poses, `/diagnostics` goes ERROR, and `odom_out_topic`
//! and TF, published from the odometry callback, stop until it is back; the controller's and
//! the drive gate's own staleness checks then stop the car. Localizer::set_odometry_timeout),
//! `initial_pose` ([x, y, yaw], optional), `initial_pose_topic` (Odometry topic whose first
//! message sets the initial pose, e.g. the simulator's truth for an automatic start; "" = off),
//! `base_frame` (base_link), `relocalization` (true: when lost, an ambiguity-checked full-map
//! search runs on a worker thread and its result is applied on a later scan), `threaded_graph`
//! (true: the pose graph runs on a worker thread, in both modes; RESULTS §8.5),
//! `gravity_alignment` (false; true: Cartographer's IMU gravity estimate in the front end, needs
//! `imu_topic`; `imu_gravity_time_constant` 10 s; LocalOptions::gravity. The accelerometer is
//! rotated into base_link by the IMU frame's TF yaw, else by `floor_reject_imu_yaw_deg`).
//! Real-car options (config/slam_real_car.yaml, docs/slam/REAL_CAR.md; every default keeps the
//! simulator behaviour): `odom_speed_only` (false: take only the forward wheel displacement,
//! heading from the gyro), `odom_speed_scale` (1.0: multiplies the odometry positions, i.e. the
//! true / vesc.yaml ERPM-gain ratio of the mounted tires), `slip_gate` (false) with
//! `slip_gate_max_speed_error` (0.5 m/s), `slip_gate_max_accel` (3.76 m/s², μ·g of the tires),
//! `slip_gate_hold_s` (0.5), `slip_gate_window_s` (0.1), `slip_gate_settled_check` (false: a
//! closed gate is kept closed by the wheel-vs-scan comparison only where the scans settle the
//! closed-state front end within the hold; LocalizerOptions), `carry_velocity` (false: keep the
//! velocity across a relocalization restart), `reloc_min_score` (0.6),
//! `reloc_hold_next_search_only` (false; true: a held far relocalization candidate is verified
//! only by the next search, a search that is not accepted drops it; false: it waits for any later
//! accepted search, which let an along-track look-alike be verified two laps later in Isaac,
//! 2026-11-15-reloc-lookalike; RelocalizationOptions), `reloc_along_odom_guard` (false; true: a
//! far result that differs from the estimate only along the track, by more than 3σ of what the
//! wheel odometry allows since the map last observed the along-track direction at a well-fitting
//! scan, with the slip gate open throughout and the estimate following the wheel, is refused;
//! needs `slip_gate`; 2026-11-16-reloc-straight; RelocalizationOptions::along_odom_guard),
//! `reloc_along_guard_near` (false; true: the same test on a near result, within 0.5 m and 10° of
//! the estimate, which is otherwise applied at once: refused when its along-track offset exceeds
//! that 3σ while the wheel pins the estimate; needs `slip_gate`; 2026-11-16-false-lost;
//! RelocalizationOptions::along_guard_near), `reloc_along_slip_coef` (0 s²/m: off; > 0: the
//! along-track pin's 1σ of both guards gains c × the range of the wheel's w²/2 since the pin (w
//! its speed over the slip gate's window), c the wheel's slip ratio per m/s² of the mounted tire
//! set, real car normal 0.0107, taped 0.0277, slick 0.0095; 2026-11-16-guard-slip;
//! RelocalizationOptions::along_slip_coef),
//! `odom_scale_sigma`
//! (0.017), `scan_time_offset` (0 s, added to the scan header stamps), `floor_mask` (false) with
//! `floor_mask_bearing_min_deg` (-45), `floor_mask_bearing_max_deg` (90), `floor_mask_range_m`
//! (5.0): beams in that band closer than the range are dropped.
//! `floor_reject` (false; localization mode): per-beam floor rejection in the localizer instead of
//! a fixed band (LocalizerOptions::floor_reject, unicorn_slam::floor; 2026-11-15-floor-mask): the
//! returns on each scan's floor line are dropped, the line fitted per scan around a prior from
//! the mounted lidar's measured floor line and the accelerometer. `floor_reject_tolerance`
//! (0.08, relative band half-width), `floor_reject_a0` / `floor_reject_b0` (0.2825 / 0.0579 1/m)
//! and `floor_reject_a_per_accel_x` / `floor_reject_b_per_accel_y` (-0.0131 / -0.0246 1/m per
//! m/s²): the real car's measured line; `floor_reject_imu_yaw_deg` (180: yaw of the IMU frame in
//! base_link, the MicroStrain's mounting; rotates the accelerometer x/y into the car frame). Use
//! it with `floor_mask: false` (with both, the fixed band is applied first).
//! `ros_map_distance_gate` (false; true = before 2026-11-15): keep Cartographer's 15 m
//! constraint-distance gate on a ROS-map (.yaml) frozen map. Such a map is one submap at the
//! map origin, so the gate let no scan farther than 15 m from (0, 0) constrain the trajectory
//! to the map (RESULTS §8.14).

use futures::executor::LocalPool;
use futures::task::LocalSpawnExt;
use futures::StreamExt;
use r2r::diagnostic_msgs::msg::{DiagnosticArray, DiagnosticStatus, KeyValue};
use r2r::geometry_msgs::msg::{PoseStamped, PoseWithCovarianceStamped};
use r2r::nav_msgs::msg::{MapMetaData, OccupancyGrid, Odometry};
use r2r::sensor_msgs::msg::{Imu, LaserScan};
use r2r::std_msgs::msg::{Float32, Header};
use r2r::std_srvs::srv::Trigger;
use r2r::tf2_msgs::msg::TFMessage;
use r2r::{Publisher, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::mpsc;
use std::time::Instant;
use unicorn_nodes::node_util::{bool_or, f64_or, on_msg, on_timer, str_or};
use unicorn_nodes::{
    convert, params_to_yaml, quat_from_yaw, sensor_qos, spin, tf, yaw_from_quat, NodeResult,
};
use unicorn_slam::extrapolator::{ImuSample, OdometrySample};
use unicorn_slam::io::rosmap::FrozenMap;
use unicorn_slam::io::rosmap::{grid_from_parts, OccupancyImage};
use unicorn_slam::localization::{
    Localizer, LocalizerOptions, RelocOutcome, RelocalizationOptions, SlipGateOptions,
};
use unicorn_slam::mapping::Mapper;
use unicorn_slam::range_data;
use unicorn_slam::Pose2;

struct State {
    loc: Option<Localizer>,
    mapper: Option<Mapper>,
    mapping: bool,
    threaded_graph: bool,
    v1_output: bool,
    v1_last: Option<(f64, Pose2)>,
    lateral_velocity: bool,
    /// Publish the speed corrected by the map-derived odometry scale (sim: the platform
    /// regulates true speed). Off on the car while the VESC regulates its own (ERPM-scaled)
    /// speed: REAL_CAR.md "Published speed".
    publish_scaled_speed: bool,
    /// Output-only ramp after relocalization corrections (A/B, RESULTS §8.13).
    output_ramp: bool,
    /// Added to every scan's header stamp [s] (real car: the Hokuyo stamps are 28.18 ms late).
    scan_time_offset: f64,
    /// Factor applied to the wheel-odometry positions (true / vesc.yaml ERPM gain).
    odom_speed_scale: f64,
    /// Floor band to drop: bearing min/max [rad] in the laser frame, ranges below [m]
    /// (real car: the lidar sees the floor at -45..+90 deg, < 5 m; REAL_CAR.md).
    floor_mask: Option<(f64, f64, f64)>,
    scale_pub: Publisher<Float32>,
    lag_pub: Publisher<Float32>,
    /// Scheduling diagnostics: per callback kind (scan, odom, tf, tf_static) count and busy
    /// ms since the previous scan; scan lags of the last summary period.
    cb_busy: [(u32, f64); 4],
    lags: Vec<f64>,
    last_scan_wall: Option<Instant>,
    last_summary: Option<Instant>,
    map_tx: mpsc::Sender<OccupancyImage>,
    map_rx: mpsc::Receiver<OccupancyImage>,
    /// Mapping-graph backlog and longest worker step at the last summary (diagnostics).
    graph_summary: (usize, f64),
    map_busy: bool,
    map: Option<FrozenMap>,
    options: LocalizerOptions,
    buffer: tf::Buffer,
    base_frame: String,
    pending_initial: Option<Pose2>,
    pose_pub: Publisher<PoseStamped>,
    cov_pub: Publisher<PoseWithCovarianceStamped>,
    /// Last scan-time position/yaw covariance (x, y, yaw 3×3 row-major, map frame); zero in
    /// mapping mode (no covariance is computed there).
    last_cov: [f64; 9],
    odom_pub: Option<Publisher<Odometry>>,
    tf_pub: Option<Publisher<TFMessage>>,
    lat_pub: Publisher<Float32>,
    /// Odometry timeout [s] (0 = off): `odom_timeout_s`.
    odom_timeout: f64,
    /// Receive times of the last odometry and IMU message, and the last localization quality
    /// (map score, lost scans), for `/diagnostics`.
    last_odom_wall: Option<Instant>,
    last_imu_wall: Option<Instant>,
    last_map_score: Option<f32>,
    imu_used: bool,
    diag_pub: Publisher<DiagnosticArray>,
    logger: String,
    reloc_tx: mpsc::Sender<RelocOutcome>,
    reloc_rx: mpsc::Receiver<RelocOutcome>,
}

impl State {
    fn ensure_localizer(&mut self, laser_frame: &str) -> bool {
        if self.loc.is_some() || self.mapper.is_some() {
            return true;
        }
        let Some(t) = self.buffer.lookup(&self.base_frame, laser_frame, None) else {
            return false;
        };
        if self.mapping {
            let o = unicorn_slam::local::LocalOptions {
                use_imu_data: self.options.local.use_imu_data,
                ..unicorn_slam::local::LocalOptions::stack_mapping()
            };
            let mut lo = o;
            lo.rotation_prior = self.options.local.rotation_prior;
            lo.gravity = self.options.local.gravity;
            let mut m = Mapper::new(
                lo,
                unicorn_slam::graph::pose_graph::PoseGraphOptions::stack_mapping(),
                Pose2::new(t[0], t[1], t[2]),
                self.options.use_odometry,
            );
            if self.threaded_graph {
                m.use_threaded_graph();
            }
            m.local.set_odometry_timeout(self.odom_timeout);
            self.mapper = Some(m);
            r2r::log_info!(
                &self.logger,
                "mapper ready ({} -> {} = {:.3}, {:.3}, {:.3}), graph {}",
                self.base_frame,
                laser_frame,
                t[0],
                t[1],
                t[2],
                if self.threaded_graph {
                    "on a worker thread"
                } else {
                    "inline"
                }
            );
            return true;
        }
        let Some(map) = self.map.take() else {
            return false;
        };
        let mut loc = Localizer::new(map, self.options, Pose2::new(t[0], t[1], t[2]));
        loc.async_relocalization = true;
        loc.output_ramp = self.output_ramp;
        loc.set_odometry_timeout(self.odom_timeout);
        if self.threaded_graph {
            loc.use_threaded_graph();
        }
        if let Some(p) = self.pending_initial.take() {
            loc.set_initial_pose(p);
        }
        r2r::log_info!(
            &self.logger,
            "localizer ready ({} -> {} = {:.3}, {:.3}, {:.3})",
            self.base_frame,
            laser_frame,
            t[0],
            t[1],
            t[2]
        );
        self.loc = Some(loc);
        true
    }

    fn scan(&mut self, m: &LaserScan) {
        let t0 = Instant::now();
        self.scan_diagnostics(m);
        if !self.ensure_localizer(&m.header.frame_id) {
            return;
        }
        let n = m.ranges.len();
        // ROS stamps the first beam; the localizer stamps the last one. `scan_time_offset`
        // corrects a late header stamp (real car: -0.02818 s, REAL_CAR.md).
        let first = convert::stamp_secs(&m.header.stamp) + self.scan_time_offset;
        let ti = m.time_increment.max(0.0);
        let fm = self.floor_mask;
        let scan = range_data::LaserScan {
            time: first + ti as f64 * n.saturating_sub(1) as f64,
            angle_min: m.angle_min,
            angle_increment: m.angle_increment,
            time_increment: ti,
            ranges: m
                .ranges
                .iter()
                .enumerate()
                .map(|(i, &r)| {
                    let b = m.angle_min as f64 + i as f64 * m.angle_increment as f64;
                    // Floor band (bearing, range): dropped like an invalid beam.
                    let floor =
                        fm.is_some_and(|(lo, hi, rmax)| b >= lo && b <= hi && (r as f64) < rmax);
                    if r.is_finite() && r >= m.range_min && r <= m.range_max && !floor {
                        r
                    } else {
                        f32::INFINITY
                    }
                })
                .collect(),
        };
        if let Ok(out) = self.reloc_rx.try_recv() {
            let applied = self
                .loc
                .as_mut()
                .is_some_and(|l| l.apply_relocalization(&out));
            r2r::log_info!(
                &self.logger,
                "relocalization: {:?} in {:.0} ms (best {:?}, second {:?}){}{}",
                out.verdict,
                out.ms,
                out.best.map(|b| b.1),
                out.second.map(|b| b.1),
                if applied { " -> applied" } else { "" },
                self.loc
                    .as_ref()
                    .and_then(|l| l.last_reloc_decision)
                    .map(|(d, m, r)| format!(
                        " decision {d:?}, offset {m:.3} m {:.2} deg",
                        r.to_degrees()
                    ))
                    .unwrap_or_default()
            );
        }
        if let Some(m) = self.mapper.as_mut() {
            if let Some((t, p)) = m.add_scan(&scan) {
                let mut ps = PoseStamped {
                    header: Header {
                        stamp: convert::stamp_of(t),
                        frame_id: "map".into(),
                    },
                    ..Default::default()
                };
                ps.pose.position.x = p.x;
                ps.pose.position.y = p.y;
                ps.pose.orientation = quat_from_yaw(p.theta);
                let _ = self.pose_pub.publish(&ps);
                self.publish_state(t, p, [0.0; 2], 0.0);
            }
            let _ = self.lat_pub.publish(&Float32 {
                data: t0.elapsed().as_secs_f32() * 1e3,
            });
            return;
        }
        let r = self.loc.as_mut().and_then(|l| l.add_scan(&scan));
        if let Some(l) = self.loc.as_mut() {
            if let Some(cloud) = l.take_relocalization_request() {
                let cur = l.request_estimate();
                if let Some(ctx) = l.relocalization_context() {
                    let tx = self.reloc_tx.clone();
                    std::thread::spawn(move || {
                        let _ = tx.send(ctx.search_from(&cloud, cur));
                    });
                }
            }
        }
        if let Some((t0, t1, d, to)) = self.loc.as_mut().and_then(|l| l.last_reanchor.take()) {
            r2r::log_info!(
                &self.logger,
                "re-anchor: correction at {:.3}, first scan {:.3} (+{:.0} ms), carried {:.3} m, odometry up to {:.3}",
                t0,
                t1,
                (t1 - t0) * 1e3,
                d,
                to
            );
        }
        let Some(r) = r else { return };
        self.last_map_score = Some(r.map_score);
        let stamp = convert::stamp_of(r.time);
        let mut ps = PoseStamped {
            header: Header {
                stamp: stamp.clone(),
                frame_id: "map".into(),
            },
            ..Default::default()
        };
        ps.pose.position.x = r.pose.x;
        ps.pose.position.y = r.pose.y;
        ps.pose.orientation = quat_from_yaw(r.pose.theta);
        let _ = self.pose_pub.publish(&ps);
        self.last_cov = r.covariance;
        let mut pc = PoseWithCovarianceStamped {
            header: ps.header.clone(),
            ..Default::default()
        };
        pc.pose.pose = ps.pose.clone();
        fill_covariance(&mut pc.pose.covariance, &r.covariance);
        let _ = self.cov_pub.publish(&pc);
        // With odometry the output is published at the odometry rate (see `odometry`).
        if self.v1_output {
            // Diagnostic: the first live build's output (scan rate, yaw rate differentiated
            // from consecutive poses) to reproduce its wall hits (RESULTS §5.1).
            let w = self.v1_last.map_or(0.0, |(t, p): (f64, Pose2)| {
                if r.time > t {
                    unicorn_slam::geometry::normalize_angle(r.pose.theta - p.theta) / (r.time - t)
                } else {
                    0.0
                }
            });
            self.v1_last = Some((r.time, r.pose));
            self.publish_state(r.time, r.pose, r.velocity, w);
        } else if !self.options.use_odometry {
            self.publish_state(r.time, r.pose, r.velocity, r.yaw_rate);
        }
        let _ = self.lat_pub.publish(&Float32 {
            data: t0.elapsed().as_secs_f32() * 1e3,
        });
    }
}

/// x, y, yaw (3×3) into a ROS 6×6 pose covariance (x, y, z, roll, pitch, yaw). z, roll and
/// pitch are not estimated and stay 0, as in the stack's 2D EKF configuration.
fn fill_covariance(dst: &mut Vec<f64>, c: &[f64; 9]) {
    dst.clear();
    dst.resize(36, 0.0);
    let idx = [0usize, 1, 5];
    for a in 0..3 {
        for b in 0..3 {
            dst[idx[a] * 6 + idx[b]] = c[a * 3 + b];
        }
    }
}

impl State {
    /// Receive time vs stamp of each scan (the node runs on one thread: a late scan means
    /// the callbacks before it took the time), what ran since the previous scan, and the
    /// graph lock wait. Logged when a scan is > 50 ms late and every 10 s.
    fn scan_diagnostics(&mut self, m: &LaserScan) {
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0.0, |d| d.as_secs_f64());
        let lag = (now - convert::stamp_secs(&m.header.stamp)) * 1e3;
        let w = Instant::now();
        let gap = self
            .last_scan_wall
            .map_or(0.0, |p| (w - p).as_secs_f64() * 1e3);
        self.last_scan_wall = Some(w);
        let _ = self.lag_pub.publish(&Float32 { data: lag as f32 });
        self.lags.push(lag);
        let b = std::mem::take(&mut self.cb_busy);
        let lock = self.loc.as_ref().map_or(0.0, |l| l.take_ltg_wait_max_ms());
        if lag > 50.0 {
            r2r::log_info!(
                &self.logger,
                "late scan: {:.0} ms after its stamp, {:.0} ms since the previous scan; since then: scan {}x {:.1} ms, odom {}x {:.1} ms, tf {}x {:.1} ms, tf_static {}x {:.1} ms; graph lock wait max {:.2} ms",
                lag, gap, b[0].0, b[0].1, b[1].0, b[1].1, b[2].0, b[2].1, b[3].0, b[3].1, lock
            );
        }
        if let Some(l) = self.loc.as_ref() {
            let _ = self.scale_pub.publish(&Float32 {
                data: l.odom_scale() as f32,
            });
        }
        if let Some(m) = self.mapper.as_ref() {
            let st = m.stats();
            self.graph_summary.0 = self.graph_summary.0.max(m.backlog());
            self.graph_summary.1 = st.max_node_ms;
        }
        if self
            .last_summary
            .is_none_or(|t| w - t > std::time::Duration::from_secs(10))
        {
            self.last_summary = Some(w);
            let mut v = std::mem::take(&mut self.lags);
            v.sort_by(|a, b| a.partial_cmp(b).unwrap());
            if !v.is_empty() {
                let q = |p: f64| v[((v.len() - 1) as f64 * p) as usize];
                r2r::log_info!(
                    &self.logger,
                    "scan lag ms p50 {:.1} p99 {:.1} max {:.1} (n {}); odometry scale {:.4}",
                    q(0.5),
                    q(0.99),
                    v[v.len() - 1],
                    v.len(),
                    self.loc.as_ref().map_or(1.0, |l| l.odom_scale())
                );
            }
            if let Some(m) = self.mapper.as_ref() {
                let st = m.stats();
                r2r::log_info!(
                    &self.logger,
                    "mapping graph: {} nodes, {} optimizations, {} loop closures; queued now {}, max queued {}, longest worker step {:.0} ms",
                    st.nodes,
                    st.graph.optimizations,
                    st.graph.inter_constraints,
                    m.backlog(),
                    self.graph_summary.0.max(st.max_backlog),
                    self.graph_summary.1
                );
                self.graph_summary.0 = 0;
            }
        }
    }

    fn busy(&mut self, kind: usize, since: Instant) {
        let e = &mut self.cb_busy[kind];
        e.0 += 1;
        e.1 += since.elapsed().as_secs_f64() * 1e3;
    }
}

/// `<out>.pbstream` (submaps, nodes, constraints) and `<out>.pgm/.yaml` (global grid).
fn write_map_files(
    f: &unicorn_slam::mapping::FinishedMap,
    out: &str,
    resolution: f64,
) -> Trigger::Response {
    let pb = format!("{out}.pbstream");
    if let Err(e) = f.pbstream.write(std::path::Path::new(&pb)) {
        return Trigger::Response {
            success: false,
            message: format!("cannot write {pb}: {e}"),
        };
    }
    let Some(g) = f.grid(resolution) else {
        return Trigger::Response {
            success: false,
            message: "no map yet".into(),
        };
    };
    let img = OccupancyImage::from_grid(&g);
    let (pgm, yaml) = (format!("{out}.pgm"), format!("{out}.yaml"));
    match img.write(std::path::Path::new(&pgm), std::path::Path::new(&yaml)) {
        Ok(()) => Trigger::Response {
            success: true,
            message: format!(
                "wrote {pb} ({} submaps, {} nodes, final optimization {:.0} ms) and {yaml} ({}x{})",
                f.pbstream.submaps.len(),
                f.pbstream.nodes.len(),
                f.final_opt_ms,
                img.width,
                img.height
            ),
        },
        Err(e) => Trigger::Response {
            success: false,
            message: format!("cannot write {pgm}: {e}"),
        },
    }
}

fn occupancy_msg(img: &OccupancyImage) -> OccupancyGrid {
    let mut info = MapMetaData {
        resolution: img.resolution as f32,
        width: img.width as u32,
        height: img.height as u32,
        ..Default::default()
    };
    info.origin.position.x = img.origin[0];
    info.origin.position.y = img.origin[1];
    info.origin.orientation.w = 1.0;
    OccupancyGrid {
        header: Header {
            frame_id: "map".into(),
            ..Default::default()
        },
        info,
        data: img.ros_data(),
    }
}

impl State {
    /// One `slam_node` status for `/diagnostics` (1 Hz). Ages are by receive time (wall clock),
    /// so a stopped driver shows even when no message stamps arrive.
    fn diagnostics(&self) -> DiagnosticStatus {
        let now = Instant::now();
        let age = |w: Option<Instant>| w.map(|w| (now - w).as_secs_f64());
        let odom_age = age(self.last_odom_wall);
        let scan_age = age(self.last_scan_wall);
        let imu_age = age(self.last_imu_wall);
        let fmt = |a: Option<f64>| a.map_or("never".to_string(), |a| format!("{a:.3}"));
        let odom_stale = self.options.use_odometry
            && self.odom_timeout > 0.0
            && odom_age.is_none_or(|a| a > self.odom_timeout);
        let scan_stale = scan_age.is_none_or(|a| a > 0.5);
        let (initialised, lost, gate) = match self.loc.as_ref() {
            Some(l) => (l.has_initial_pose(), l.lost_scans(), Some(l.slip_gate_open())),
            None => (false, 0, None),
        };
        let mut problems: Vec<String> = Vec::new();
        // diagnostic_msgs levels (r2r generates the constants as an enum).
        let (ok, warn, error) = (
            DiagnosticStatus::OK as u8,
            DiagnosticStatus::WARN as u8,
            DiagnosticStatus::ERROR as u8,
        );
        let mut level = ok;
        if odom_stale {
            level = error;
            // Localization publishes the state from the odometry callback, so it stops; mapping
            // publishes it per scan (scan matching only meanwhile).
            problems.push(format!(
                "odometry stale ({} s > {} s): not predicting with it; {}",
                fmt(odom_age),
                self.odom_timeout,
                if self.mapping {
                    "mapping on scan matching only"
                } else {
                    "state output stopped"
                }
            ));
        }
        if scan_stale {
            level = error;
            problems.push(format!("no scan for {} s", fmt(scan_age)));
        }
        if !self.mapping && !initialised {
            level = level.max(warn);
            problems.push("no initial pose".into());
        }
        if lost > 0 {
            level = level.max(warn);
            problems.push(format!("lost for {lost} scans"));
        }
        let kv = |k: &str, v: String| KeyValue {
            key: k.into(),
            value: v,
        };
        DiagnosticStatus {
            level,
            name: "slam_node".into(),
            message: if problems.is_empty() {
                "ok".into()
            } else {
                problems.join("; ")
            },
            hardware_id: String::new(),
            values: vec![
                kv("mode", if self.mapping { "mapping" } else { "localization" }.into()),
                kv("odom_age_s", fmt(odom_age)),
                kv("odom_timeout_s", format!("{}", self.odom_timeout)),
                kv("scan_age_s", fmt(scan_age)),
                kv(
                    "imu_age_s",
                    if self.imu_used { fmt(imu_age) } else { "unused".into() },
                ),
                kv("initial_pose", initialised.to_string()),
                kv("lost_scans", lost.to_string()),
                kv(
                    "map_score",
                    self.last_map_score.map_or("none".into(), |s| format!("{s:.3}")),
                ),
                kv("slip_gate_open", gate.map_or("n/a".into(), |g| g.to_string())),
            ],
        }
    }

    /// `odom_out_topic` and TF: pose with a body-frame twist, as the gym bridge's /car_state/odom.
    fn publish_state(&self, time: f64, pose: Pose2, v_map: [f64; 2], yaw_rate: f64) {
        let stamp = convert::stamp_of(time);
        if let Some(p) = &self.odom_pub {
            let mut o = Odometry {
                header: Header {
                    stamp: stamp.clone(),
                    frame_id: "map".into(),
                },
                child_frame_id: self.base_frame.clone(),
                ..Default::default()
            };
            o.pose.pose.position.x = pose.x;
            o.pose.pose.position.y = pose.y;
            o.pose.pose.orientation = quat_from_yaw(pose.theta);
            fill_covariance(&mut o.pose.covariance, &self.last_cov);
            let (s, c) = pose.theta.sin_cos();
            o.twist.twist.linear.x = c * v_map[0] + s * v_map[1];
            if !self.publish_scaled_speed {
                // Back to the odometry's own units (the extrapolators run on scaled odometry),
                // i.e. the VESC's units also when `odom_speed_scale` corrects the ERPM gain.
                let k = self.loc.as_ref().map_or(1.0, |l| l.odom_scale()) * self.odom_speed_scale;
                o.twist.twist.linear.x /= k;
            }
            // No lateral velocity: the estimate's pose-differenced lateral component is not a
            // measured sideslip, and drivers (unicorn-next's safety filter: beta =
            // atan2(vy, vx)) read it as one; the simulator and wheel odometry publish 0
            // (RESULTS §5.1). `lateral_velocity:=true` restores it.
            o.twist.twist.linear.y = if self.lateral_velocity {
                -s * v_map[0] + c * v_map[1]
            } else {
                0.0
            };
            o.twist.twist.angular.z = yaw_rate;
            let _ = p.publish(&o);
        }
        if let Some(p) = &self.tf_pub {
            let _ = p.publish(&TFMessage {
                transforms: vec![tf::stamped(
                    &stamp,
                    "map",
                    &self.base_frame,
                    pose.x,
                    pose.y,
                    pose.theta,
                )],
            });
        }
    }

    fn odometry(&mut self, time: f64, pose: Pose2) {
        self.last_odom_wall = Some(Instant::now());
        if let Some(m) = self.mapper.as_mut() {
            m.add_odometry(OdometrySample { time, pose });
            return;
        }
        let Some(l) = self.loc.as_mut() else { return };
        l.add_odometry(OdometrySample { time, pose });
        if self.options.use_odometry && !self.v1_output {
            if let Some((p, v, w)) = l.extrapolate(time) {
                self.publish_state(time, p, v, w);
            }
        }
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "slam_node", "")?;
    let y = params_to_yaml(&node);
    let mapping = str_or(&y, "mode", "localization") == "mapping";
    let map_path = str_or(&y, "map_path", "");
    if map_path.is_empty() && !mapping {
        return Err(
            "parameter 'map_path' (.pbstream or .yaml) is required for localization".into(),
        );
    }
    let imu_topic = str_or(&y, "imu_topic", "");
    let use_odometry = bool_or(&y, "use_odometry", true);
    let mut options = LocalizerOptions::stack(!imu_topic.is_empty(), use_odometry);
    if bool_or(&y, "relocalization", true) {
        let mut r = RelocalizationOptions::default();
        // Real car: 0.45 (config/slam_real_car.yaml); the default 0.6 was derived on the sim map.
        r.min_score = f64_or(&y, "reloc_min_score", r.min_score as f64) as f32;
        // 2026-11-15-reloc-lookalike: a held far candidate is verified only by the next search;
        // false = the behaviour before (a stale candidate can be verified laps later).
        r.hold_next_search_only = bool_or(&y, "reloc_hold_next_search_only", false);
        // 2026-11-16-reloc-straight: refuse a far result that differs only along the track beyond
        // what the wheel odometry allows since the map last pinned the along-track position;
        // false = every far result goes to the two-step check.
        r.along_odom_guard = bool_or(&y, "reloc_along_odom_guard", false);
        // 2026-11-16-false-lost: the same test on a near result (otherwise applied at once): a
        // false lost alarm on a self-similar straight can find a place a few decimetres along the
        // track; false = every near result is applied.
        r.along_guard_near = bool_or(&y, "reloc_along_guard_near", false);
        // 2026-11-16-guard-slip: wheel slip in the guards' along-track bound (the tire set's slip
        // ratio per m/s² of acceleration, s²/m); 0 = off (the bound without slip).
        r.along_slip_coef = f64_or(&y, "reloc_along_slip_coef", 0.0);
        options.relocalization = Some(r);
    }
    // Real-car options (docs/slam/REAL_CAR.md, config/slam_real_car.yaml); the defaults keep
    // the simulator behaviour.
    options.odom_speed_only = bool_or(&y, "odom_speed_only", false);
    options.carry_velocity = bool_or(&y, "carry_velocity", false);
    // 2026-11-15-slip-gate: no self-locking of a closed slip gate where the scans cannot settle
    // the closed-state front end (long straights); false = the 2026-11-14 gate.
    options.slip_gate_settled_check = bool_or(&y, "slip_gate_settled_check", false);
    // 2026-11-15-floor-mask: per-beam floor rejection on the scan's own floor line; false = off
    // (scans used as given, after the optional fixed `floor_mask` band).
    if bool_or(&y, "floor_reject", false) {
        let mut f = unicorn_slam::floor::FloorRejectOptions::real_car();
        f.tolerance = f64_or(&y, "floor_reject_tolerance", f.tolerance);
        f.a0 = f64_or(&y, "floor_reject_a0", f.a0);
        f.b0 = f64_or(&y, "floor_reject_b0", f.b0);
        f.a_per_accel_x = f64_or(&y, "floor_reject_a_per_accel_x", f.a_per_accel_x);
        f.b_per_accel_y = f64_or(&y, "floor_reject_b_per_accel_y", f.b_per_accel_y);
        options.floor_reject = Some(f);
    }
    // Yaw of the IMU frame in base_link (MicroStrain on the real car: rotated 180 deg about z).
    let imu_yaw = f64_or(&y, "floor_reject_imu_yaw_deg", 180.0).to_radians();
    // true = the behaviour before 2026-11-15: Cartographer's 15 m constraint-distance gate also
    // on a ROS-map (.yaml) frozen map, measured from the map origin (LocalizerOptions).
    options.ros_map_distance_gate = bool_or(&y, "ros_map_distance_gate", false);
    options.odom_scale_sigma = f64_or(&y, "odom_scale_sigma", options.odom_scale_sigma);
    if bool_or(&y, "slip_gate", false) {
        options.slip_gate = Some(SlipGateOptions {
            max_speed_error: f64_or(&y, "slip_gate_max_speed_error", 0.5),
            // μ·g of the mounted tire set; default: the taped tires' (lowest, most cautious).
            max_accel: f64_or(&y, "slip_gate_max_accel", 3.76),
            hold_s: f64_or(&y, "slip_gate_hold_s", 0.5),
            window_s: f64_or(&y, "slip_gate_window_s", 0.1),
        });
    }
    // Multiplies the wheel-odometry translation (the odometry-frame position of each message):
    // the true / vesc.yaml ERPM gain ratio of the mounted tires while vesc.yaml keeps 3447.54.
    let odom_speed_scale = f64_or(&y, "odom_speed_scale", 1.0);
    // 2026-11-16: Cartographer's IMU gravity estimate in the front end (both modes); false = the
    // port's identity gravity alignment (behaviour before).
    if bool_or(&y, "gravity_alignment", false) {
        if imu_topic.is_empty() {
            return Err("gravity_alignment needs imu_topic".into());
        }
        let mut g = unicorn_slam::imu_tracker::GravityOptions::default();
        g.time_constant = f64_or(&y, "imu_gravity_time_constant", g.time_constant);
        options.local.gravity = Some(g);
    }
    let (reloc_tx, reloc_rx) = mpsc::channel();
    if bool_or(&y, "rotation_prior_at_prediction", true) {
        options.local.rotation_prior = unicorn_slam::local::RotationPrior::Prediction;
    }
    let logger = node.logger().to_owned();
    let map = if mapping {
        None
    } else {
        let m = FrozenMap::load(
            std::path::Path::new(&map_path),
            options.local.submaps.resolution,
        )
        .map_err(|e| format!("cannot load map {map_path}: {e}"))?;
        r2r::log_info!(
            &logger,
            "map {map_path}: {} submap(s) ({}), ros_map_distance_gate {}",
            m.submaps.len(),
            m.source,
            options.ros_map_distance_gate
        );
        Some(m)
    };
    let (map_tx, map_rx) = mpsc::channel();
    let map_pub = node.create_publisher::<OccupancyGrid>("/map", unicorn_nodes::latched_qos())?;
    // Localization: publish the map once (latched) so viewers (ur-pit, RViz) show it. A .pbstream written by
    // /slam/write_map has its global grid beside it as <stem>.yaml; a ROS map .yaml is shown as it is.
    if !mapping {
        let p = std::path::Path::new(&map_path);
        let shown = if p.extension().is_some_and(|e| e == "yaml") { Some(p.to_path_buf()) } else { Some(p.with_extension("yaml")).filter(|y| y.is_file()) };
        match shown.map(|y| (FrozenMap::load(&y, options.local.submaps.resolution), y)) {
            Some((Ok(m), y)) => {
                if let Some((_, s)) = m.submaps.first() {
                    let _ = map_pub.publish(&occupancy_msg(&OccupancyImage::from_grid(&s.grid)));
                    r2r::log_info!(&logger, "published {} on /map", y.display());
                }
            }
            Some((Err(e), y)) => r2r::log_warn!(&logger, "{}: {e}; /map not published", y.display()),
            None => r2r::log_info!(&logger, "no <stem>.yaml beside {map_path}; /map not published"),
        }
    }
    // `initial_pose` is an array parameter: read it from the node, not from `params_to_yaml`
    // (that skips arrays, so before 2026-12-04 the parameter was always ignored).
    let initial_param: Option<Vec<f64>> = node.params.lock().ok().and_then(|p| {
        p.get("initial_pose").and_then(|x| match &x.value {
            r2r::ParameterValue::DoubleArray(v) => Some(v.clone()),
            r2r::ParameterValue::IntegerArray(v) => Some(v.iter().map(|&i| i as f64).collect()),
            _ => None,
        })
    });
    let pending_initial = match initial_param.as_deref() {
        Some(&[x, y, yaw]) => {
            r2r::log_info!(&logger, "initial pose from the parameter: {x:.2}, {y:.2}, {yaw:.2}");
            Some(Pose2::new(x, y, yaw))
        }
        Some(v) => {
            r2r::log_warn!(&logger, "initial_pose needs [x, y, yaw], got {} values; ignored", v.len());
            None
        }
        None => None,
    };
    let q = || QosProfile::default().keep_last(10);
    let odom_out = str_or(&y, "odom_out_topic", "");
    let state = Rc::new(RefCell::new(State {
        loc: None,
        mapper: None,
        mapping,
        threaded_graph: bool_or(&y, "threaded_graph", true),
        v1_output: bool_or(&y, "v1_output", false),
        lateral_velocity: bool_or(&y, "lateral_velocity", false),
        publish_scaled_speed: bool_or(&y, "publish_scaled_speed", true),
        output_ramp: bool_or(&y, "output_ramp", false),
        scan_time_offset: f64_or(&y, "scan_time_offset", 0.0),
        odom_speed_scale,
        floor_mask: bool_or(&y, "floor_mask", false).then(|| {
            (
                f64_or(&y, "floor_mask_bearing_min_deg", -45.0).to_radians(),
                f64_or(&y, "floor_mask_bearing_max_deg", 90.0).to_radians(),
                f64_or(&y, "floor_mask_range_m", 5.0),
            )
        }),
        scale_pub: node.create_publisher::<Float32>("/slam/odom_scale", q())?,
        lag_pub: node.create_publisher::<Float32>("/slam/scan_lag_ms", q())?,
        cb_busy: [(0, 0.0); 4],
        lags: Vec::new(),
        last_scan_wall: None,
        last_summary: None,
        v1_last: None,
        map_tx,
        map_rx,
        graph_summary: (0, 0.0),
        map_busy: false,
        map,
        options,
        buffer: tf::Buffer::default(),
        base_frame: str_or(&y, "base_frame", "base_link"),
        pending_initial,
        pose_pub: node.create_publisher::<PoseStamped>("/tracked_pose", q())?,
        cov_pub: node.create_publisher::<PoseWithCovarianceStamped>("/tracked_pose/cov", q())?,
        last_cov: [0.0; 9],
        odom_pub: if odom_out.is_empty() {
            None
        } else {
            Some(node.create_publisher::<Odometry>(&odom_out, q())?)
        },
        tf_pub: if bool_or(&y, "publish_to_tf", false) {
            Some(node.create_publisher::<TFMessage>("/tf", tf::dynamic_qos())?)
        } else {
            None
        },
        lat_pub: node.create_publisher::<Float32>("/slam/latency_ms", q())?,
        odom_timeout: f64_or(&y, "odom_timeout_s", 0.0).max(0.0),
        last_odom_wall: None,
        last_imu_wall: None,
        last_map_score: None,
        imu_used: !imu_topic.is_empty(),
        diag_pub: node.create_publisher::<DiagnosticArray>("/diagnostics", q())?,
        logger: logger.clone(),
        reloc_tx,
        reloc_rx,
    }));
    let pool = LocalPool::new();
    let sp = pool.spawner();
    let s = state.clone();
    on_msg::<LaserScan, _>(
        &mut node,
        &sp,
        &str_or(&y, "scan_topic", "/scan"),
        sensor_qos(),
        move |m| {
            let t = Instant::now();
            let mut st = s.borrow_mut();
            st.scan(&m);
            st.busy(0, t);
        },
    )?;
    let s = state.clone();
    on_msg::<Odometry, _>(
        &mut node,
        &sp,
        &str_or(&y, "odom_topic", "/vesc/odom"),
        q(),
        move |m| {
            let p = &m.pose.pose;
            // Scaling every position of the odometry frame scales every increment's translation.
            let pose = Pose2::new(
                p.position.x * odom_speed_scale,
                p.position.y * odom_speed_scale,
                yaw_from_quat(&p.orientation),
            );
            let t = Instant::now();
            let mut st = s.borrow_mut();
            st.odometry(convert::stamp_secs(&m.header.stamp), pose);
            st.busy(1, t);
        },
    )?;
    if !imu_topic.is_empty() {
        let s = state.clone();
        let (sy, cy) = imu_yaw.sin_cos();
        on_msg::<Imu, _>(&mut node, &sp, &imu_topic, sensor_qos(), move |m| {
            let mut st = s.borrow_mut();
            st.last_imu_wall = Some(Instant::now());
            let t = convert::stamp_secs(&m.header.stamp);
            let gyro = ImuSample {
                time: t,
                gyro_z: m.angular_velocity.z,
            };
            let (ax, ay, az) = (
                m.linear_acceleration.x,
                m.linear_acceleration.y,
                m.linear_acceleration.z,
            );
            // Gravity estimate (no-op unless `gravity_alignment`): the specific force in
            // base_link, rotated by the IMU frame's yaw (TF when known, else the parameter).
            let gravity = st.options.local.gravity.is_some();
            let (gs, gc) = if gravity {
                st.buffer
                    .lookup(&st.base_frame, &m.header.frame_id, None)
                    .map_or((sy, cy), |tf| tf[2].sin_cos())
            } else {
                (sy, cy)
            };
            let a3 = [gc * ax - gs * ay, gs * ax + gc * ay, az];
            // Mapping mode: before 2026-11-16 the samples went to the localizer only, so with
            // `imu_topic` set the mapper's extrapolator never started and no scan was used.
            if let Some(mp) = st.mapper.as_mut() {
                mp.add_imu(gyro);
                if gravity {
                    mp.add_imu_accel(t, a3);
                }
                return;
            }
            if let Some(l) = st.loc.as_mut() {
                l.add_imu(gyro);
                if gravity {
                    l.add_imu_accel(t, a3);
                }
                // Floor rejection's attitude prior (no-op when `floor_reject` is off).
                l.add_accel(t, cy * ax - sy * ay, sy * ax + cy * ay);
            }
        })?;
    }
    let s = state.clone();
    on_msg::<PoseWithCovarianceStamped, _>(&mut node, &sp, "/initialpose", q(), move |m| {
        let p = &m.pose.pose;
        let pose = Pose2::new(p.position.x, p.position.y, yaw_from_quat(&p.orientation));
        let mut st = s.borrow_mut();
        r2r::log_info!(
            &st.logger,
            "initial pose {:.2}, {:.2}, {:.2}",
            pose.x,
            pose.y,
            pose.theta
        );
        match st.loc.as_mut() {
            Some(l) => l.set_initial_pose(pose),
            None => st.pending_initial = Some(pose),
        }
    })?;
    let init_topic = str_or(&y, "initial_pose_topic", "");
    if !init_topic.is_empty() {
        let s = state.clone();
        let done = Rc::new(RefCell::new(false));
        on_msg::<Odometry, _>(&mut node, &sp, &init_topic, q(), move |m| {
            if *done.borrow() {
                return;
            }
            *done.borrow_mut() = true;
            let p = &m.pose.pose;
            let pose = Pose2::new(p.position.x, p.position.y, yaw_from_quat(&p.orientation));
            let mut st = s.borrow_mut();
            r2r::log_info!(
                &st.logger,
                "initial pose from {}: {:.2}, {:.2}, {:.2}",
                "topic",
                pose.x,
                pose.y,
                pose.theta
            );
            match st.loc.as_mut() {
                Some(l) => l.set_initial_pose(pose),
                None => st.pending_initial = Some(pose),
            }
        })?;
    }
    if mapping {
        let period = f64_or(&y, "map_publish_period_s", 10.0);
        let resolution = options.local.submaps.resolution;
        let s = state.clone();
        if period > 0.0 {
            on_timer(
                &mut node,
                &sp,
                std::time::Duration::from_secs_f64(period.min(1.0)),
                move || {
                    let mut st = s.borrow_mut();
                    if let Ok(img) = st.map_rx.try_recv() {
                        st.map_busy = false;
                        let _ = map_pub.publish(&occupancy_msg(&img));
                    }
                    if st.map_busy {
                        return;
                    }
                    let Some(m) = st.mapper.as_ref() else { return };
                    // The parts arrive from the graph worker (threaded) without blocking here.
                    let parts = m.request_map_parts();
                    let tx = st.map_tx.clone();
                    st.map_busy = true;
                    std::thread::spawn(move || {
                        if let Some(g) = parts.recv().ok().and_then(|p| grid_from_parts(&p, resolution)) {
                            let _ = tx.send(OccupancyImage::from_grid(&g));
                        }
                    });
                },
            )?;
        }
        // map_output may be changed while mapping (`ros2 param set`, ur-pit "Save map as"): read at each call.
        let out_default = str_or(&y, "map_output", "/tmp/unicorn_slam_map");
        let (param_handler, _param_events) = node.make_parameter_handler()?;
        sp.spawn_local(param_handler)?;
        let node_params = node.params.clone();
        let mut srv =
            node.create_service::<Trigger::Service>("/slam/write_map", QosProfile::default())?;
        let s = state.clone();
        sp.spawn_local(async move {
            while let Some(req) = srv.next().await {
                // Final optimization after the queued scans (on the graph worker when threaded),
                // then the files are written on a helper thread; the executor keeps running the
                // scan callbacks meanwhile.
                let (fin, logger) = {
                    let mut st = s.borrow_mut();
                    (st.mapper.as_mut().map(|m| m.finish_async()), st.logger.clone())
                };
                let (tx, rx) = futures::channel::oneshot::channel::<Trigger::Response>();
                let out = match node_params.lock().ok().and_then(|p| p.get("map_output").map(|x| x.value.clone())) {
                    Some(r2r::ParameterValue::String(v)) if !v.is_empty() => v,
                    _ => out_default.clone(),
                };
                if let Some(d) = std::path::Path::new(&out).parent() {
                    let _ = std::fs::create_dir_all(d);
                }
                std::thread::spawn(move || {
                    let res = match fin.and_then(|r| r.recv().ok()) {
                        Some(f) => write_map_files(&f, &out, resolution),
                        None => Trigger::Response {
                            success: false,
                            message: "no map yet".into(),
                        },
                    };
                    let _ = tx.send(res);
                });
                let res = rx.await.unwrap_or(Trigger::Response {
                    success: false,
                    message: "map writer failed".into(),
                });
                r2r::log_info!(&logger, "write_map: {}", res.message);
                let _ = req.respond(res);
            }
        })?;
    }
    let s = state.clone();
    on_timer(&mut node, &sp, std::time::Duration::from_secs(1), move || {
        let st = s.borrow();
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0.0, |d| d.as_secs_f64());
        let _ = st.diag_pub.publish(&DiagnosticArray {
            header: Header {
                stamp: convert::stamp_of(now),
                frame_id: String::new(),
            },
            status: vec![st.diagnostics()],
        });
    })?;
    let s = state.clone();
    on_msg::<TFMessage, _>(&mut node, &sp, "/tf", tf::dynamic_qos(), move |m| {
        let t = Instant::now();
        let mut st = s.borrow_mut();
        st.buffer.add(&m.transforms, false);
        st.busy(2, t);
    })?;
    let s = state.clone();
    on_msg::<TFMessage, _>(&mut node, &sp, "/tf_static", tf::static_qos(), move |m| {
        let t = Instant::now();
        let mut st = s.borrow_mut();
        st.buffer.add(&m.transforms, true);
        st.busy(3, t);
    })?;
    spin(node, pool)
}
