//! Mapping (local + pose graph) and localization runs.

use crate::dataset::Dataset;
use crate::runner::{anchor, events, Event, MapImage, RunResult, RunStats};
use std::path::Path;
use std::time::Instant;
use unicorn_slam::extrapolator::{ImuSample, OdometrySample};
use unicorn_slam::graph::pose_graph::{PoseGraph, PoseGraphOptions};
use unicorn_slam::grid::{MapLimits, ProbabilityGrid};
use unicorn_slam::inserter::ProbabilityGridInserter;
use unicorn_slam::local::LocalOptions;
use unicorn_slam::mapping::Mapper;
use unicorn_slam::Pose2;

pub struct Config {
    pub local: LocalOptions,
    pub graph: PoseGraphOptions,
    pub use_odometry: bool,
}

impl Config {
    pub fn for_dataset(d: &Dataset, localization: bool) -> Self {
        let mut local = if localization {
            LocalOptions::stack_localization()
        } else {
            LocalOptions::stack_mapping()
        };
        let mut graph = if localization {
            PoseGraphOptions::stack_localization()
        } else {
            PoseGraphOptions::stack_mapping()
        };
        if !localization && std::env::var("UR_SLAM_PROFILE").is_ok_and(|v| v == "upstream") {
            // Cartographer's own 2D defaults, for same-config comparisons (RESULTS §6).
            local = LocalOptions::cartographer_default();
            graph = PoseGraphOptions::cartographer_default();
        }
        apply_experiments(&mut local);
        if let Some(n) = std::env::var("UR_SLAM_OPT_EVERY")
            .ok()
            .and_then(|v| v.parse().ok())
        {
            graph.optimize_every_n_nodes = n; // debugging override
        }
        // Logs without an IMU (CARMEN) run with use_imu_data = false and wheel odometry.
        let no_imu = d.imu.is_empty();
        if no_imu {
            local.use_imu_data = false;
        }
        let odom_env = std::env::var("UR_SLAM_ODOM").is_ok_and(|v| v == "1");
        let no_odom_env = std::env::var("UR_SLAM_NO_ODOM").is_ok_and(|v| v == "1");
        Self {
            local,
            graph,
            use_odometry: (no_imu || odom_env) && !no_odom_env && !d.odom.is_empty(),
        }
    }
}

/// Relocalization constants (docs/slam/PARAMS.md).
pub fn default_reloc() -> unicorn_slam::localization::RelocalizationOptions {
    let d = unicorn_slam::localization::RelocalizationOptions::default();
    let env = |k: &str, v: f64| {
        std::env::var(k)
            .ok()
            .and_then(|x| x.parse().ok())
            .unwrap_or(v)
    };
    unicorn_slam::localization::RelocalizationOptions {
        lost_score: env("UR_SLAM_LOST_SCORE", d.lost_score as f64) as f32,
        lost_scans: env("UR_SLAM_LOST_SCANS", d.lost_scans as f64) as usize,
        min_score: env("UR_SLAM_RELOC_MIN", d.min_score as f64) as f32,
        ambiguity_margin: env("UR_SLAM_RELOC_MARGIN", d.ambiguity_margin as f64) as f32,
        retry_scans: env("UR_SLAM_RETRY", d.retry_scans as f64) as usize,
        apply_close: std::env::var("UR_SLAM_APPLY_CLOSE").map_or(d.apply_close, |v| v == "1"),
        ..d
    }
}

/// Phase-7 experiment switches (environment), so A/B runs need no rebuild:
/// `UR_SLAM_ROT_PRIOR=prediction`; `UR_SLAM_GRAVITY=1`: Cartographer's IMU gravity estimate
/// (`LocalOptions::gravity`, time constant `UR_SLAM_GRAVITY_TC`, default 10 s).
pub fn apply_experiments(local: &mut LocalOptions) {
    if std::env::var("UR_SLAM_ROT_PRIOR").is_ok_and(|v| v == "prediction") {
        local.rotation_prior = unicorn_slam::local::RotationPrior::Prediction;
    }
    if std::env::var("UR_SLAM_GRAVITY").is_ok_and(|v| v == "1") {
        let mut g = unicorn_slam::imu_tracker::GravityOptions::default();
        if let Some(tc) = std::env::var("UR_SLAM_GRAVITY_TC")
            .ok()
            .and_then(|v| v.parse().ok())
        {
            g.time_constant = tc;
        }
        local.gravity = Some(g);
    }
}

/// The dataset's accelerometer sample as 3D specific force: `.usds` stores x/y only (tracking
/// frame), z is taken as standard gravity (level IMU).
pub fn imu_accel(i: &crate::dataset::Imu) -> [f64; 3] {
    [i.ax, i.ay, 9.80665]
}

/// Rebuilds one global grid from the nodes' range data at their optimized poses.
pub fn build_map(g: &PoseGraph, resolution: f64) -> Option<ProbabilityGrid> {
    let ins = ProbabilityGridInserter::new(0.55, 0.49, true);
    let mut grid: Option<ProbabilityGrid> = None;
    for n in &g.nodes {
        let Some(rd) = &n.range_data else { continue };
        let t = n.global_pose.compose(&n.local_pose.inverse());
        let w = rd.transform(&t);
        let gr = grid.get_or_insert_with(|| {
            ProbabilityGrid::new(MapLimits::new(
                resolution,
                [w.origin[0] as f64 + 2.5, w.origin[1] as f64 + 2.5],
                100,
                100,
            ))
        });
        ins.insert(&w, gr);
    }
    grid
}

pub fn run_mapping(d: &Dataset) -> Result<RunResult, Box<dyn std::error::Error>> {
    let cfg = Config::for_dataset(d, false);
    let mut m = Mapper::new(cfg.local, cfg.graph, d.laser_to_base(), cfg.use_odometry);
    // Deterministic inline graph by default; UR_SLAM_THREADED=1 runs it on the worker thread
    // as slam_node does (results then depend on timing).
    let threaded = std::env::var("UR_SLAM_THREADED").is_ok_and(|v| v == "1");
    if threaded {
        m.use_threaded_graph();
    }
    let mut lat = Vec::new();
    let mut graph_ns = Vec::new();
    let mut online = Vec::new();
    let mut max_backlog = 0usize;
    let mut stats = RunStats {
        mode: "mapping".into(),
        ..Default::default()
    };
    for (_, _, e) in events(d) {
        match e {
            Event::Imu(i) => {
                m.add_imu(ImuSample {
                    time: d.imu[i].time,
                    gyro_z: d.imu[i].gyro_z,
                });
                m.add_imu_accel(d.imu[i].time, imu_accel(&d.imu[i]));
            }
            Event::Odom(i) => m.add_odometry(OdometrySample {
                time: d.odom[i].time,
                pose: d.odom[i].pose,
            }),
            Event::Scan(i) => {
                stats.scans += 1;
                let t0 = Instant::now();
                let r = m.local.add_scan(&d.scans[i]);
                lat.push(t0.elapsed().as_nanos() as u64);
                if let Some(r) = r {
                    stats.matched += 1;
                    let t1 = Instant::now();
                    let (node, p) = m.add_matching_result(r);
                    if node {
                        stats.nodes += 1;
                    }
                    graph_ns.push(t1.elapsed().as_nanos() as u64);
                    online.push(p);
                    max_backlog = max_backlog.max(m.backlog());
                }
            }
        }
    }
    let t0 = Instant::now();
    let fin = m.finish_map().ok_or("graph worker ended")?;
    // Threaded: includes waiting for the queued nodes.
    let finish_wait_ms = t0.elapsed().as_secs_f64() * 1e3;
    let a = anchor(d);
    if let Ok(p) = std::env::var("UR_SLAM_ONLINE_OUT") {
        // Per-scan pose as known at that time (comparable to slam_toolbox's online map->base_link).
        let o: Vec<(f64, Pose2)> = online.iter().map(|(t, p)| (*t, a.compose(p))).collect();
        crate::runner::write_traj(Path::new(&p), &o)?;
    }
    let mut out: Vec<(f64, Pose2)> = fin
        .pbstream
        .nodes
        .iter()
        .map(|n| (n.time, a.compose(&n.global_pose)))
        .collect();
    out.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
    let ws = m.stats();
    let g = fin.stats;
    stats.latency = crate::metrics::latency(&lat);
    stats.extra = Some(serde_json::json!({
        "graph": { "optimizations": g.optimizations, "constraint_searches": g.constraint_searches,
                   "inter_constraints": g.inter_constraints, "submaps": fin.pbstream.submaps.len(), "final_opt_ms": fin.final_opt_ms },
        "graph_latency": crate::metrics::latency(&graph_ns),
        "threaded": threaded,
        "worker": { "max_node_ms": ws.max_node_ms, "max_backlog": max_backlog.max(ws.max_backlog), "finish_wait_ms": finish_wait_ms },
    }));
    let map = fin
        .grid(cfg.local.submaps.resolution)
        .map(|gr| MapImage::from_grid(&gr));
    Ok(RunResult {
        traj: out,
        stats,
        map,
        pbstream: Some(fin.pbstream),
    })
}

/// Transform from the truth (world) frame into the map frame, `UR_SLAM_MAP_FROM_WORLD=x,y,th`
/// (identity for maps of the simulated world itself).
fn map_from_world() -> Pose2 {
    std::env::var("UR_SLAM_MAP_FROM_WORLD")
        .ok()
        .and_then(|s| {
            let v: Vec<f64> = s.split(',').filter_map(|x| x.parse().ok()).collect();
            (v.len() == 3).then(|| Pose2::new(v[0], v[1], v[2]))
        })
        .unwrap_or(Pose2::IDENTITY)
}

pub fn run_localization(d: &Dataset, map: &Path) -> Result<RunResult, Box<dyn std::error::Error>> {
    let cfg = Config::for_dataset(d, true);
    let frozen = unicorn_slam::io::rosmap::FrozenMap::load(map, cfg.local.submaps.resolution)?;
    let source = frozen.source.clone();
    let mut opts = unicorn_slam::localization::LocalizerOptions {
        local: cfg.local,
        graph: cfg.graph,
        use_odometry: cfg.use_odometry,
        relocalization: None,
        odom_scale_sigma: 0.017,
        position_floor_sigma: 0.035,
        odom_scale_from_map: std::env::var("UR_SLAM_ODOM_SCALE_MAP").map_or(true, |v| v == "1"),
        along_gate: std::env::var("UR_SLAM_ALONG_GATE").map_or(true, |v| v == "1"),
        odom_scale_residual_sigma: std::env::var("UR_SLAM_SCALE_RESID")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(0.005),
        odom_speed_only: false,
        slip_gate: None,
        carry_velocity: false,
        // Old behaviour (before 2026-11-15-slam-jumps): Cartographer's 15 m constraint-distance
        // gate also on a ROS-map frozen map, measured from the map origin.
        ros_map_distance_gate: std::env::var("UR_SLAM_ROS_MAP_DISTANCE_GATE")
            .is_ok_and(|v| v == "1"),
        slip_gate_settled_check: false,
        floor_reject: None,
    };
    if std::env::var("UR_SLAM_RELOC").is_ok_and(|v| v == "1") {
        opts.relocalization = Some(default_reloc());
    }
    // Initial-pose error (stress test): `dx,dy,dtheta` added in the map frame.
    let init_err = std::env::var("UR_SLAM_INIT_ERR").ok().and_then(|s| {
        let v: Vec<f64> = s.split(',').filter_map(|x| x.parse().ok()).collect();
        (v.len() == 3).then(|| Pose2::new(v[0], v[1], v[2]))
    });
    let no_init = std::env::var("UR_SLAM_NO_INIT").is_ok_and(|v| v == "1");
    let init_pose = std::env::var("UR_SLAM_INIT_POSE").ok().and_then(|s| {
        let v: Vec<f64> = s.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        (v.len() == 3).then(|| Pose2::new(v[0], v[1], v[2]))
    });
    let mut scores = String::from("t,map_score,relocalized,cxx,cxy,cyy,cyaw,unobserved_along_m\n");
    let mut loc = unicorn_slam::localization::Localizer::new(frozen, opts, d.laser_to_base());
    if std::env::var("UR_SLAM_THREADED").is_ok_and(|v| v == "1") {
        loc.use_threaded_graph();
    }
    // Relocalization on a worker thread as slam_node runs it (results applied at the next
    // scan); with UR_SLAM_REALTIME=1 the search then has its live latency.
    let async_reloc = std::env::var("UR_SLAM_ASYNC_RELOC").is_ok_and(|v| v == "1");
    loc.async_relocalization = async_reloc;
    loc.seed_output_odometry = !std::env::var("UR_SLAM_NO_OUT_SEED").is_ok_and(|v| v == "1");
    loc.output_ramp = std::env::var("UR_SLAM_RAMP").is_ok_and(|v| v == "1");
    let (reloc_tx, reloc_rx) = std::sync::mpsc::channel();
    let m2w = map_from_world();
    let mut out = Vec::new();
    let mut tot_ns = Vec::new();
    let mut stats = RunStats {
        mode: "localization".into(),
        ..Default::default()
    };
    let realtime = std::env::var("UR_SLAM_REALTIME").is_ok_and(|v| v == "1");
    let output_rate = std::env::var("UR_SLAM_OUTPUT_RATE").is_ok_and(|v| v == "1");
    let wall0 = Instant::now();
    let data0 = d.scans.first().map_or(0.0, |s| s.time);
    // Diagnostic: deliver each scan this late (odometry up to then arrives first), as when
    // the node's scan callback runs behind under load (RESULTS §8.10).
    let scan_delay = std::env::var("UR_SLAM_SCAN_DELAY_MS")
        .ok()
        .and_then(|v| v.parse::<f64>().ok())
        .unwrap_or(0.0)
        * 1e-3;
    let mut evs = events(d);
    if scan_delay > 0.0 {
        for ev in evs.iter_mut() {
            if matches!(ev.2, Event::Scan(_)) {
                ev.0 += scan_delay;
            }
        }
        evs.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
    }
    for (_, _, e) in evs {
        match e {
            Event::Imu(i) => {
                loc.add_imu(ImuSample {
                    time: d.imu[i].time,
                    gyro_z: d.imu[i].gyro_z,
                });
                loc.add_imu_accel(d.imu[i].time, imu_accel(&d.imu[i]));
            }
            Event::Odom(i) => {
                loc.add_odometry(OdometrySample {
                    time: d.odom[i].time,
                    pose: d.odom[i].pose,
                });
                // As slam_node publishes /slam/odom: extrapolated at every odometry message.
                if output_rate {
                    if let Some((p, _, _)) = loc.extrapolate(d.odom[i].time) {
                        out.push((d.odom[i].time, m2w.inverse().compose(&p)));
                    }
                }
            }
            Event::Scan(i) => {
                if realtime {
                    // Pace to the data clock, as the node sees it (the graph thread then has
                    // the same time per scan as live).
                    let due =
                        std::time::Duration::from_secs_f64((d.scans[i].time - data0).max(0.0));
                    if let Some(w) = due.checked_sub(wall0.elapsed()) {
                        std::thread::sleep(w);
                    }
                }
                stats.scans += 1;
                if !loc.has_initial_pose() && !no_init && stats.scans == 1 {
                    // Initial pose as set_initial_pose_node gives it: the true pose at the first
                    // scan, or `UR_SLAM_INIT_POSE=x,y,th` (map frame; e.g. when the truth starts
                    // after the first scan).
                    let p = match init_pose {
                        Some(p) => p,
                        None => m2w.compose(
                            &crate::dataset::interpolate(&d.truth, d.scans[i].time)
                                .ok_or("no truth for the initial pose")?,
                        ),
                    };
                    let p = match init_err {
                        Some(e) => Pose2::new(p.x + e.x, p.y + e.y, p.theta + e.theta),
                        None => p,
                    };
                    loc.set_initial_pose(p);
                }
                let t0 = Instant::now();
                if let Ok(o) = reloc_rx.try_recv() {
                    let applied = loc.apply_relocalization(&o);
                    if std::env::var("UR_SLAM_RELOC_LOG").is_ok() {
                        eprintln!(
                            "reloc t={:.3} {:?} applied={} {:?} fs={:?} cs={:?} raw={:?}",
                            d.scans[i].time,
                            o.verdict,
                            applied,
                            loc.last_reloc_decision,
                            o.accepted_score,
                            o.current_score,
                            o.current_raw_score
                        );
                    }
                }
                let r = loc.add_scan(&d.scans[i]);
                if async_reloc {
                    if let Some(cloud) = loc.take_relocalization_request() {
                        let cur = if std::env::var("UR_SLAM_NO_KEEP").is_ok_and(|v| v == "1") {
                            None
                        } else {
                            loc.request_estimate()
                        };
                        if let Some(ctx) = loc.relocalization_context() {
                            let tx = reloc_tx.clone();
                            std::thread::spawn(move || {
                                let _ = tx.send(ctx.search_from(&cloud, cur));
                            });
                        }
                    }
                }
                tot_ns.push(t0.elapsed().as_nanos() as u64);
                let Some(r) = r else { continue };
                stats.matched += 1;
                stats.nodes += r.inserted as usize;
                if !output_rate {
                    out.push((r.time, m2w.inverse().compose(&r.pose)));
                }
                // Covariance in the truth frame (rotate the xy block by world<-map).
                let (sn, cs) = m2w.inverse().theta.sin_cos();
                let c = r.covariance;
                let (a, b, d) = (c[0], c[1], c[4]);
                let xx = cs * cs * a - 2.0 * sn * cs * b + sn * sn * d;
                let yy = sn * sn * a + 2.0 * sn * cs * b + cs * cs * d;
                let xy = sn * cs * (a - d) + (cs * cs - sn * sn) * b;
                scores.push_str(&format!(
                    "{:.6},{:.4},{},{:.6e},{:.6e},{:.6e},{:.6e},{:.3}\n",
                    r.time,
                    r.map_score,
                    r.relocalized as u8,
                    xx,
                    xy,
                    yy,
                    c[8],
                    r.unobserved_along_m
                ));
            }
        }
    }
    let g = loc.graph_stats();
    stats.latency = crate::metrics::latency(&tot_ns);
    stats.extra = Some(serde_json::json!({
        "graph": { "optimizations": g.optimizations, "constraint_searches": g.constraint_searches,
                   "inter_constraints": g.inter_constraints, "last_solve_ms": g.last_solve_ms },
        "map": source,
        "odom_scale": loc.odom_scale(),
        "reloc_applied": loc.reloc_stats.confirmed + loc.reloc_stats.verified,
        "reloc_kept": loc.reloc_stats.kept,
        "gated": g.gated,
        "reloc": { "attempts": loc.reloc_stats.attempts, "accepted": loc.reloc_stats.accepted, "rejected_ambiguous": loc.reloc_stats.rejected_ambiguous,
                   "rejected_score": loc.reloc_stats.rejected_score, "total_ms": loc.reloc_stats.total_ms, "last_ms": loc.reloc_stats.last_ms },
    }));
    if let Ok(p) = std::env::var("UR_SLAM_SCORES_OUT") {
        std::fs::write(p, scores)?;
    }
    Ok(RunResult {
        traj: out,
        stats,
        map: None,
        pbstream: None,
    })
}
