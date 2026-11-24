//! Runs unicorn-slam over a dataset in time order and collects poses and timing.

use crate::dataset::Dataset;
use serde::Serialize;
use std::io::Write;
use std::path::Path;
use std::time::Instant;
use unicorn_slam::extrapolator::{ImuSample, OdometrySample};
use unicorn_slam::grid::ProbabilityGrid;
use unicorn_slam::local::{LocalOptions, LocalTrajectoryBuilder};
use unicorn_slam::Pose2;

#[derive(Debug, Clone, Serialize, Default)]
pub struct RunStats {
    pub mode: String,
    pub scans: usize,
    pub matched: usize,
    pub nodes: usize,
    pub latency: crate::metrics::Latency,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub extra: Option<serde_json::Value>,
}

pub struct RunResult {
    pub traj: Vec<(f64, Pose2)>,
    pub stats: RunStats,
    pub map: Option<MapImage>,
    /// The mapper's submaps, nodes and constraints (mapping mode), for `.pbstream` output.
    pub pbstream: Option<unicorn_slam::io::pbstream::PbStream>,
}

/// An occupancy image in ROS map conventions.
pub struct MapImage {
    pub resolution: f64,
    pub origin: [f64; 2],
    pub width: usize,
    pub height: usize,
    /// Row-major, row 0 = top; 0 occupied, 254 free, 205 unknown.
    pub pixels: Vec<u8>,
}

impl MapImage {
    pub fn from_grid(g: &ProbabilityGrid) -> Self {
        let l = g.limits();
        let (w, h) = (l.num_y as usize, l.num_x as usize);
        let mut pixels = vec![205u8; w * h];
        for v in 0..h {
            for u in 0..w {
                let c = [v as i32, (l.num_y - 1) - u as i32];
                if g.is_known(c) {
                    let p = g.probability(c);
                    pixels[v * w + u] = if p > 0.65 {
                        0
                    } else if p < 0.196 {
                        254
                    } else {
                        205
                    };
                }
            }
        }
        Self {
            resolution: l.resolution,
            origin: [
                l.max[0] - l.resolution * l.num_y as f64,
                l.max[1] - l.resolution * l.num_x as f64,
            ],
            width: w,
            height: h,
            pixels,
        }
    }

    pub fn write_pgm(&self, pgm: &Path, yaml: &Path) -> std::io::Result<()> {
        let mut f = std::io::BufWriter::new(std::fs::File::create(pgm)?);
        write!(f, "P5\n{} {}\n255\n", self.width, self.height)?;
        f.write_all(&self.pixels)?;
        std::fs::write(
            yaml,
            format!(
                "image: {}\nmode: trinary\nresolution: {}\norigin: [{}, {}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n",
                pgm.file_name().unwrap().to_string_lossy(),
                self.resolution,
                self.origin[0],
                self.origin[1]
            ),
        )
    }
}

pub enum Event {
    Imu(usize),
    Odom(usize),
    Scan(usize),
}

/// All sensor events in time order (ties: IMU, odometry, then scan).
pub fn events(d: &Dataset) -> Vec<(f64, u8, Event)> {
    let mut ev: Vec<(f64, u8, Event)> =
        Vec::with_capacity(d.imu.len() + d.odom.len() + d.scans.len());
    ev.extend(
        d.imu
            .iter()
            .enumerate()
            .map(|(i, s)| (s.time, 0, Event::Imu(i))),
    );
    ev.extend(
        d.odom
            .iter()
            .enumerate()
            .map(|(i, s)| (s.time, 1, Event::Odom(i))),
    );
    ev.extend(
        d.scans
            .iter()
            .enumerate()
            .map(|(i, s)| (s.time, 2, Event::Scan(i))),
    );
    ev.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
    ev
}

/// Converts local tracking poses to the truth frame for evaluation: the dataset's first
/// truth pose anchors the local frame (Cartographer starts at identity).
pub fn anchor(d: &Dataset) -> Pose2 {
    d.truth.first().map_or(Pose2::IDENTITY, |p| p.1)
}

pub fn run(
    d: &Dataset,
    mode: &str,
    map: Option<&Path>,
) -> Result<RunResult, Box<dyn std::error::Error>> {
    match mode {
        "local" => Ok(run_local(d)),
        "mapping" => crate::run_global::run_mapping(d),
        "localization" => {
            crate::run_global::run_localization(d, map.ok_or("--map is required for localization")?)
        }
        "pf" => crate::run_pf::run_pf(
            d,
            map.ok_or("--map is required for pf")?,
            Path::new("../unicorn-racing-stack"),
            1,
        ),
        _ => Err(format!("unknown mode {mode}").into()),
    }
}

fn run_local(d: &Dataset) -> RunResult {
    let mut lo = LocalOptions::stack_mapping();
    lo.use_imu_data = !d.imu.is_empty() && !std::env::var("UR_SLAM_NO_IMU").is_ok_and(|v| v == "1");
    crate::run_global::apply_experiments(&mut lo);
    let mut b = LocalTrajectoryBuilder::new(lo, d.laser_to_base());
    let mut traj = Vec::new();
    let mut lat = Vec::new();
    let a = anchor(d);
    let mut stats = RunStats {
        mode: "local".into(),
        ..Default::default()
    };
    let use_odom = std::env::var("UR_SLAM_ODOM").is_ok_and(|v| v == "1") || d.imu.is_empty();
    for (_, _, e) in events(d) {
        match e {
            Event::Imu(i) => {
                b.add_imu(ImuSample {
                    time: d.imu[i].time,
                    gyro_z: d.imu[i].gyro_z,
                });
                b.add_imu_accel(d.imu[i].time, crate::run_global::imu_accel(&d.imu[i]));
            }
            Event::Odom(i) => {
                if use_odom {
                    b.add_odometry(OdometrySample {
                        time: d.odom[i].time,
                        pose: d.odom[i].pose,
                    });
                }
            }
            Event::Scan(i) => {
                stats.scans += 1;
                let t0 = Instant::now();
                let r = b.add_scan(&d.scans[i]);
                lat.push(t0.elapsed().as_nanos() as u64);
                if let Some(r) = r {
                    stats.matched += 1;
                    if r.insertion.is_some() {
                        stats.nodes += 1;
                    }
                    traj.push((r.time, a.compose(&r.local_pose)));
                }
            }
        }
    }
    stats.latency = crate::metrics::latency(&lat);
    RunResult {
        traj,
        stats,
        map: None,
        pbstream: None,
    }
}

pub fn write_traj(path: &Path, traj: &[(f64, Pose2)]) -> std::io::Result<()> {
    if let Some(d) = path.parent() {
        std::fs::create_dir_all(d)?;
    }
    let mut f = std::io::BufWriter::new(std::fs::File::create(path)?);
    writeln!(f, "t,x,y,theta")?;
    for (t, p) in traj {
        writeln!(f, "{t:.6},{:.6},{:.6},{:.6}", p.x, p.y, p.theta)?;
    }
    Ok(())
}

pub fn read_traj(path: &Path) -> std::io::Result<Vec<(f64, Pose2)>> {
    let text = std::fs::read_to_string(path)?;
    let mut v = Vec::new();
    for line in text.lines().skip(1) {
        let f: Vec<f64> = line
            .split(',')
            .filter_map(|x| x.trim().parse().ok())
            .collect();
        if f.len() >= 4 {
            v.push((f[0], Pose2::new(f[1], f[2], f[3])));
        }
    }
    v.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    Ok(v)
}
