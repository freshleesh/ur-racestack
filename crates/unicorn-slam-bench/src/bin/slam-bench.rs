//! slam-bench: dataset generation, running unicorn-slam, and evaluation.

use clap::{Parser, Subcommand};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use unicorn_slam::geometry::Pose2;
use unicorn_slam_bench::dataset::Dataset;
use unicorn_slam_bench::metrics;
use unicorn_slam_bench::runner;
use unicorn_slam_bench::simgen::{self, SensorNoise, SimSpec};

#[derive(Parser)]
#[command(about = "unicorn-slam datasets, runs and metrics")]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Simulate a dataset with ground truth on a stack track.
    Gen {
        #[arg(long, default_value = "f")]
        track: String,
        #[arg(long, default_value = "../unicorn-racing-stack")]
        stack: PathBuf,
        #[arg(long, default_value_t = 0.7)]
        speed: f64,
        #[arg(long, default_value_t = 2.0)]
        laps: f64,
        #[arg(long, default_value_t = 1)]
        seed: u64,
        /// real | clean
        #[arg(long, default_value = "real")]
        noise: String,
        /// Seconds standing still before driving.
        #[arg(long, default_value_t = 0.0)]
        hold: f64,
        /// Lidar rate [Hz] (stress: 20).
        #[arg(long, default_value_t = 40.0)]
        scan_hz: f64,
        /// Simulate on this map instead of the track's (e.g. a `texture-map` output).
        #[arg(long)]
        map_yaml: Option<PathBuf>,
        #[arg(long)]
        out: PathBuf,
    },
    /// Run unicorn-slam on a dataset; writes the trajectory CSV (t,x,y,theta of base).
    Run {
        #[arg(long)]
        data: PathBuf,
        /// local | mapping | localization
        #[arg(long, default_value = "mapping")]
        mode: String,
        /// Map for localization: .pbstream (Cartographer's, or one written by `--write-map`) or
        /// .yaml of a pgm/png map.
        #[arg(long)]
        map: Option<PathBuf>,
        #[arg(long)]
        out: PathBuf,
        /// Also write the map next to `out` (mapping): `.pbstream` (submaps with their global
        /// poses, nodes, constraints; loadable by `--mode localization --map` and by
        /// Cartographer) and the global grid as `.pgm` + `.yaml`.
        #[arg(long)]
        write_map: bool,
    },
    /// Evaluate a trajectory CSV against the dataset's ground truth.
    Eval {
        #[arg(long)]
        data: PathBuf,
        #[arg(long)]
        traj: PathBuf,
        /// Align with SE(2) least squares (mapping); off for localization on a known map.
        #[arg(long)]
        align: bool,
    },
    /// Trajectory nodes of a Cartographer .pbstream as CSV (times shifted back by --offset).
    PbstreamTraj {
        #[arg(long)]
        pbstream: PathBuf,
        #[arg(long, default_value_t = 1_700_000_000.0)]
        offset: f64,
        /// Only this trajectory id (default: the last one).
        #[arg(long)]
        trajectory: Option<i32>,
        /// Write local-SLAM poses instead of optimized global poses.
        #[arg(long)]
        local: bool,
        /// Print trajectory 0's local->global transform (last submap) instead.
        #[arg(long)]
        ltg: bool,
        #[arg(long)]
        out: PathBuf,
    },
    /// Converts a CARMEN .clf log (untrusted; parsed by our reader) to .usds.
    ImportCarmen {
        #[arg(long)]
        clf: PathBuf,
        #[arg(long, default_value_t = 50.0)]
        max_range: f64,
        /// Give beams the SICK LMS 75 Hz sweep timing (default: none, as the logs store none).
        #[arg(long)]
        sick_timing: bool,
        #[arg(long)]
        out: PathBuf,
    },
    /// Kümmerle et al. 2009 relation error of a trajectory CSV.
    EvalRelations {
        #[arg(long)]
        relations: PathBuf,
        #[arg(long)]
        traj: PathBuf,
    },
    /// Sim sanity check: scan endpoints projected at the true pose should lie on obstacles.
    CheckScans {
        #[arg(long)]
        data: PathBuf,
    },
    /// SE(2) transform world<-traj that best aligns a trajectory to the dataset truth.
    Align {
        #[arg(long)]
        data: PathBuf,
        #[arg(long)]
        traj: PathBuf,
    },
    /// Applies a transform `x,y,theta` (left-multiplied) to a trajectory CSV.
    Transform {
        #[arg(long)]
        traj: PathBuf,
        #[arg(long, allow_hyphen_values = true)]
        t: String,
        #[arg(long)]
        out: PathBuf,
    },
    /// True base pose at the first scan, expressed in a map frame (`--world-from-map x,y,th`).
    InitialPose {
        #[arg(long)]
        data: PathBuf,
        #[arg(long, allow_hyphen_values = true, default_value = "0,0,0")]
        world_from_map: String,
    },
    /// The stack's EKF replica over a pose trajectory (e.g. Cartographer /tracked_pose) and the
    /// dataset's wheel odometry; writes the 100 Hz filtered trajectory.
    Ekf {
        #[arg(long)]
        data: PathBuf,
        #[arg(long)]
        traj: PathBuf,
        #[arg(long)]
        out: PathBuf,
    },
    /// Writes a textured copy of a track's simulator map (wall roughness + posts).
    TextureMap {
        #[arg(long, default_value = "f")]
        track: String,
        #[arg(long, default_value = "../unicorn-racing-stack")]
        stack: PathBuf,
        #[arg(long, default_value_t = 1)]
        seed: u64,
        #[arg(long, default_value_t = 0.05)]
        roughness: f64,
        #[arg(long, default_value_t = 3.0)]
        post_spacing: f64,
        #[arg(long, default_value_t = 0.05)]
        post_radius: f64,
        #[arg(long, default_value_t = 0.15)]
        post_offset: f64,
        #[arg(long)]
        out_dir: PathBuf,
    },
    /// Converts a ROS 2 MCAP bag (untrusted; our own reader) to .usds.
    ImportBag {
        #[arg(long)]
        mcap: PathBuf,
        #[arg(long, default_value = "/scan")]
        scan: String,
        #[arg(long, default_value = "/imu")]
        imu: String,
        #[arg(long, default_value = "/vesc/odom")]
        odom: String,
        #[arg(long, default_value = "base_link")]
        base_frame: String,
        /// Ground-truth Odometry topic (sim bags), optional.
        #[arg(long, default_value = "")]
        truth: String,
        #[arg(long)]
        out: PathBuf,
    },
    /// Along-track self-similarity of a map: at each pose of `--poses` (CSV with x,y,theta
    /// columns), a 270° scan is ray-cast on the map and scored at along-track shifts of
    /// ±1.5 m (best frozen part containing the shifted pose). Writes x,y,theta,score_0,
    /// best_far (|shift| ≥ 0.5 m), shift_of_best_far.
    Selfsim {
        #[arg(long)]
        map: PathBuf,
        #[arg(long)]
        poses: PathBuf,
        #[arg(long)]
        out: PathBuf,
    },
    /// Summary statistics of a dataset.
    Info {
        #[arg(long)]
        data: PathBuf,
    },
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    match Cli::parse().cmd {
        Cmd::Gen {
            track,
            stack,
            speed,
            laps,
            seed,
            noise,
            hold,
            scan_hz,
            map_yaml,
            out,
        } => {
            let (mut track_map, track_line) = simgen::load_stack_track(&stack, &track)?;
            if let Some(y) = &map_yaml {
                track_map = Arc::new(unicorn_sim::GridMap::load(y, None)?);
            }
            // `real` | `clean`, optionally followed by `,key=value` overrides.
            let mut parts = noise.split(',');
            let mut noise = match parts.next() {
                Some("clean") => SensorNoise::clean(),
                _ => SensorNoise::real(),
            };
            for kv in parts {
                let (k, v) = kv
                    .split_once('=')
                    .ok_or("noise override must be key=value")?;
                let v: f64 = v.parse()?;
                match k {
                    "range_std" => noise.range_std = v,
                    "dropout" => noise.dropout = v,
                    "false_returns" => noise.false_returns = v,
                    "gyro_bias_max" => noise.gyro_bias_max = v,
                    "gyro_std" => noise.gyro_std = v,
                    "distortion" => noise.distortion = v != 0.0,
                    _ => return Err(format!("unknown noise key {k}").into()),
                }
            }
            let spec = SimSpec {
                track: track.clone(),
                speed_scale: speed,
                laps,
                seed,
                noise,
                scan_hz,
                num_beams: 1080,
                fov: 4.7,
                range_max: 30.0,
                hold_s: hold,
            };
            let yaml = stack
                .join("stack_master/maps")
                .join(&track)
                .join(format!("{track}.yaml"));
            let d = simgen::generate(
                &spec,
                Arc::clone(&track_map),
                &track_line,
                Some(map_yaml.clone().unwrap_or(yaml).display().to_string()),
            );
            d.save(&out)?;
            println!(
                "{}",
                serde_json::json!({"out": out, "scans": d.scans.len(), "duration_s": d.truth.last().map(|x| x.0), "notes": d.meta.notes})
            );
        }
        Cmd::Run {
            data,
            mode,
            map,
            out,
            write_map,
        } => {
            let d = Dataset::load(&data)?;
            let r = runner::run(&d, &mode, map.as_deref())?;
            runner::write_traj(&out, &r.traj)?;
            if write_map {
                if let Some(m) = &r.map {
                    m.write_pgm(&out.with_extension("pgm"), &out.with_extension("yaml"))?;
                }
                if let Some(p) = &r.pbstream {
                    p.write(&out.with_extension("pbstream"))?;
                }
            }
            println!("{}", serde_json::to_string(&r.stats)?);
        }
        Cmd::Eval { data, traj, align } => {
            let d = Dataset::load(&data)?;
            let est = runner::read_traj(&traj)?;
            let m = metrics::evaluate(&est, &d.truth, align);
            println!("{}", serde_json::to_string(&m)?);
        }
        Cmd::PbstreamTraj {
            pbstream,
            offset,
            trajectory,
            local,
            ltg,
            out,
        } => {
            let s = unicorn_slam::io::pbstream::PbStream::read(&pbstream)?;
            if ltg {
                let last = s
                    .submaps
                    .iter()
                    .filter(|m| m.trajectory_id == 0)
                    .max_by_key(|m| m.submap_index)
                    .ok_or("no submaps")?;
                let t = last
                    .global_pose
                    .ok_or("no global pose")?
                    .compose(&last.local_pose.inverse());
                println!("{},{},{}", t.x, t.y, t.theta);
                return Ok(());
            }
            let tid = trajectory
                .unwrap_or_else(|| s.nodes.iter().map(|n| n.trajectory_id).max().unwrap_or(0));
            let mut traj: Vec<_> = s
                .nodes
                .iter()
                .filter(|n| n.trajectory_id == tid)
                .filter_map(|n| {
                    Some((
                        n.time - offset,
                        if local { n.local_pose? } else { n.global_pose },
                    ))
                })
                .collect();
            traj.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
            runner::write_traj(&out, &traj)?;
            println!(
                "{}",
                serde_json::json!({"nodes": traj.len(), "submaps": s.submaps.len(), "constraints": s.num_constraints, "inter": s.num_inter_constraints})
            );
        }
        Cmd::ImportCarmen {
            clf,
            max_range,
            sick_timing,
            out,
        } => {
            let meta = std::fs::metadata(&clf)?;
            if meta.len() > 512 << 20 {
                return Err("log larger than 512 MB".into());
            }
            let text = std::fs::read_to_string(&clf)?;
            let name = clf
                .file_stem()
                .map(|s| s.to_string_lossy().to_string())
                .unwrap_or_default();
            let (d, st) = unicorn_slam_bench::carmen::parse_clf_timed(
                &text,
                &name,
                max_range,
                if sick_timing {
                    unicorn_slam_bench::carmen::SICK_SWEEP_TIME_PER_DEG
                } else {
                    0.0
                },
            );
            d.save(&out)?;
            println!("{}", serde_json::to_string(&st)?);
        }
        Cmd::EvalRelations { relations, traj } => {
            let text = std::fs::read_to_string(&relations)?;
            let rels = unicorn_slam_bench::carmen::parse_relations(&text);
            let est = runner::read_traj(&traj)?;
            println!(
                "{}",
                serde_json::to_string(&unicorn_slam_bench::carmen::relation_error(&est, &rels))?
            );
        }
        Cmd::CheckScans { data } => {
            let d = Dataset::load(&data)?;
            let yaml = d.meta.map_yaml.clone().ok_or("dataset has no map")?;
            let map = unicorn_sim::GridMap::load(&yaml, None)?;
            let l2b = d.laser_to_base();
            let mut per_scan = Vec::new();
            for s in d.scans.iter().step_by(10) {
                let Some(base) = unicorn_slam_bench::dataset::interpolate(&d.truth, s.time) else {
                    continue;
                };
                let lp = base.compose(&l2b);
                let pts = s.timed_points();
                let mut dist: Vec<f64> = pts
                    .iter()
                    .filter(|p| p.range < 29.0)
                    .map(|p| {
                        let w = lp.apply([p.p[0] as f64, p.p[1] as f64]);
                        map.distance_at(w[0], w[1])
                    })
                    .collect();
                dist.sort_by(|a, b| a.partial_cmp(b).unwrap());
                if !dist.is_empty() {
                    per_scan.push((s.time, dist[dist.len() / 2], pts.len()));
                }
            }
            let med: Vec<f64> = per_scan.iter().map(|x| x.1).collect();
            let worst = per_scan
                .iter()
                .cloned()
                .fold((0.0, 0.0, 0), |a, b| if b.1 > a.1 { b } else { a });
            println!(
                "{}",
                serde_json::json!({"scans_checked": per_scan.len(), "mean_median_dist_m": med.iter().sum::<f64>() / med.len().max(1) as f64, "worst": worst, "first": per_scan.first()})
            );
        }
        Cmd::Align { data, traj } => {
            let d = Dataset::load(&data)?;
            let est = runner::read_traj(&traj)?;
            let (mut e, mut t) = (Vec::new(), Vec::new());
            for (ti, p) in &est {
                if let Some(g) = unicorn_slam_bench::dataset::interpolate(&d.truth, *ti) {
                    e.push(*p);
                    t.push(g);
                }
            }
            let a = metrics::align_se2(&e, &t);
            println!("{},{},{}", a.x, a.y, a.theta);
        }
        Cmd::Transform { traj, t, out } => {
            let v: Vec<f64> = t
                .split(',')
                .map(|x| x.trim().parse())
                .collect::<Result<_, _>>()?;
            let a = unicorn_slam::Pose2::new(v[0], v[1], v[2]);
            let est: Vec<_> = runner::read_traj(&traj)?
                .into_iter()
                .map(|(ti, p)| (ti, a.compose(&p)))
                .collect();
            runner::write_traj(&out, &est)?;
        }
        Cmd::InitialPose {
            data,
            world_from_map,
        } => {
            let d = Dataset::load(&data)?;
            let v: Vec<f64> = world_from_map
                .split(',')
                .map(|x| x.trim().parse())
                .collect::<Result<_, _>>()?;
            let w = unicorn_slam::Pose2::new(v[0], v[1], v[2]);
            let t = d.scans.first().ok_or("no scans")?.time;
            let p = w
                .inverse()
                .compose(&unicorn_slam_bench::dataset::interpolate(&d.truth, t).ok_or("no truth")?);
            println!("{},{},{}", p.x, p.y, p.theta);
        }
        Cmd::Ekf { data, traj, out } => {
            let d = Dataset::load(&data)?;
            let t = runner::read_traj(&traj)?;
            runner::write_traj(&out, &unicorn_slam_bench::ekf::run(&t, &d.odom, 100.0))?;
        }
        Cmd::TextureMap {
            track,
            stack,
            seed,
            roughness,
            post_spacing,
            post_radius,
            post_offset,
            out_dir,
        } => {
            let (m, _) = simgen::load_stack_track(&stack, &track)?;
            let y = simgen::texture_map(
                &m,
                &out_dir,
                &format!("{track}_rough"),
                seed,
                roughness,
                post_spacing,
                post_radius,
                post_offset,
            )?;
            println!("{}", y.display());
        }
        Cmd::ImportBag {
            mcap,
            scan,
            imu,
            odom,
            base_frame,
            truth,
            out,
        } => {
            if std::fs::metadata(&mcap)?.len() > 16 << 30 {
                return Err("bag larger than 16 GB".into());
            }
            let bytes = std::fs::read(&mcap)?;
            let t = unicorn_slam_bench::rosbag::Topics {
                scan,
                imu,
                odom,
                base_frame,
                truth,
            };
            let (d, st) = unicorn_slam_bench::rosbag::read_mcap(&bytes, &t)?;
            d.save(&out)?;
            println!(
                "{}",
                serde_json::json!({"stats": st, "laser_to_base": d.meta.laser_to_base, "scan_hz": d.meta.scan_hz})
            );
        }
        Cmd::Selfsim { map, poses, out } => {
            let fm = unicorn_slam::io::rosmap::FrozenMap::load(&map, 0.05)?;
            let text = std::fs::read_to_string(&poses)?;
            let mut lines = text.lines();
            let hdr: Vec<&str> = lines.next().ok_or("empty poses")?.split(',').collect();
            let col = |n: &str| {
                hdr.iter()
                    .position(|h| h.trim() == n)
                    .ok_or(format!("no column {n}"))
            };
            let (cx, cy, ct) = (col("x")?, col("y")?, col("theta")?);
            let parts: Vec<(Pose2, &unicorn_slam::submap::Submap2D)> = fm
                .submaps
                .iter()
                .map(|(g, sm)| (g.compose(&sm.local_pose().inverse()), sm))
                .collect();
            let prob = |x: f64, y: f64| -> Option<f32> {
                let mut best: Option<f32> = None;
                for (t, sm) in &parts {
                    let l = t.inverse().compose(&Pose2::translation(x, y));
                    let lim = sm.grid.limits();
                    let c = lim.cell_index([l.x as f32, l.y as f32]);
                    if lim.contains(c) && sm.grid.is_known(c) {
                        let p = sm.grid.probability(c);
                        best = Some(best.map_or(p, |b: f32| b.max(p)));
                    }
                }
                best
            };
            let mut o = String::from("x,y,theta,score_0,best_far,shift_best_far\n");
            for l in lines {
                let v: Vec<f64> = l.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                if v.len() < hdr.len() {
                    continue;
                }
                let pose = Pose2::new(v[cx], v[cy], v[ct]);
                // Ray-cast (occupied: p > 0.65) in the tracking frame.
                let mut pts: Vec<[f32; 2]> = Vec::new();
                for k in 0..541 {
                    let a = -135f64.to_radians() + k as f64 * 270f64.to_radians() / 540.0;
                    let (sa, ca) = (pose.theta + a).sin_cos();
                    let mut r = 0.1;
                    while r < 10.0 {
                        let (x, y) = (pose.x + ca * r, pose.y + sa * r);
                        if prob(x, y).is_some_and(|p| p > 0.65) {
                            pts.push([(r * a.cos()) as f32, (r * a.sin()) as f32]);
                            break;
                        }
                        r += 0.025;
                    }
                }
                if pts.len() < 50 {
                    continue;
                }
                let score = |p: &Pose2| -> f32 {
                    pts.iter()
                        .map(|q| {
                            let w = p.apply_f32(*q);
                            prob(w[0] as f64, w[1] as f64).unwrap_or(0.0)
                        })
                        .sum::<f32>()
                        / pts.len() as f32
                };
                let s0 = score(&pose);
                let (mut bf, mut bs) = (0.0f32, 0.0);
                for k in -15..=15i32 {
                    if k.abs() < 5 {
                        continue;
                    }
                    let sh = k as f64 * 0.1;
                    let sc = score(&pose.compose(&Pose2::translation(sh, 0.0)));
                    if sc > bf {
                        (bf, bs) = (sc, sh);
                    }
                }
                o += &format!(
                    "{},{},{},{:.4},{:.4},{:.1}\n",
                    pose.x, pose.y, pose.theta, s0, bf, bs
                );
            }
            std::fs::write(&out, o)?;
        }
        Cmd::Info { data } => {
            let d = Dataset::load(Path::new(&data))?;
            println!(
                "{}",
                serde_json::json!({"meta": d.meta, "scans": d.scans.len(), "imu": d.imu.len(), "odom": d.odom.len(), "truth": d.truth.len()})
            );
        }
    }
    Ok(())
}
