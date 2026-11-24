//! Simulated datasets with ground truth: `unicorn-sim` dynamics driven by pure pursuit along
//! a track's reference line, with realistic sensor models.
//!
//! - Lidar: 40 Hz, 1080 beams over 4.7 rad (the sim's scanner geometry), every beam cast from
//!   the laser pose *at its own time* (motion distortion), Gaussian range noise, dropouts
//!   (no return) and false short returns (as `rcs dropout/false_returns`).
//! - IMU: gyro z = true yaw rate + constant bias + white noise, 200 Hz.
//! - Wheel odometry: 50 Hz, speed with a scale error and noise, yaw rate from the Ackermann
//!   model `v tan(δ)/L` (so it is wrong when the tyres slip), integrated to a pose.

use crate::dataset::{Dataset, Imu, Meta, Odom};
use rand::{Rng, SeedableRng};
use rand_chacha::ChaCha8Rng;
use rand_distr::{Distribution, Normal};
use serde::{Deserialize, Serialize};
use std::sync::Arc;
use unicorn_core::Wpnt;
use unicorn_sim::{GridMap, Simulator, SimulatorConfig};
use unicorn_slam::range_data::LaserScan;
use unicorn_slam::Pose2;

pub const GENERATOR_VERSION: &str = "simgen-3";
const LASER_X: f64 = 0.27; // unicorn-sim LASER_DISTANCE

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SensorNoise {
    pub range_std: f64,
    pub dropout: f64,
    pub false_returns: f64,
    pub gyro_bias_max: f64,
    pub gyro_std: f64,
    pub odom_scale_max: f64,
    pub odom_speed_std: f64,
    /// Model per-beam timing (motion distortion).
    pub distortion: bool,
}

impl SensorNoise {
    pub fn real() -> Self {
        Self {
            range_std: 0.015,
            dropout: 0.01,
            false_returns: 0.002,
            gyro_bias_max: 0.01,
            gyro_std: 0.005,
            odom_scale_max: 0.03,
            odom_speed_std: 0.05,
            distortion: true,
        }
    }
    pub fn clean() -> Self {
        Self {
            range_std: 0.0,
            dropout: 0.0,
            false_returns: 0.0,
            gyro_bias_max: 0.0,
            gyro_std: 0.0,
            odom_scale_max: 0.0,
            odom_speed_std: 0.0,
            distortion: false,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimSpec {
    pub track: String,
    pub speed_scale: f64,
    pub laps: f64,
    pub seed: u64,
    pub noise: SensorNoise,
    pub scan_hz: f64,
    pub num_beams: usize,
    pub fov: f64,
    pub range_max: f64,
    /// Seconds standing still before driving (the car on the grid while localization starts).
    #[serde(default)]
    pub hold_s: f64,
}

fn trace(map: &GridMap, mut x: f64, mut y: f64, a: f64, max: f64) -> f64 {
    let (s, c) = a.sin_cos();
    let mut d = map.distance_at(x, y);
    let mut total = d;
    while d > 1e-4 && total <= max {
        x += d * c;
        y += d * s;
        d = map.distance_at(x, y);
        total += d;
    }
    total.min(max)
}

/// Drives the reference line and records the dataset. Returns `None` on an early crash.
pub fn generate(
    spec: &SimSpec,
    map: Arc<GridMap>,
    line: &[Wpnt],
    map_yaml: Option<String>,
) -> Dataset {
    let dt = 0.005;
    let mut rng = ChaCha8Rng::seed_from_u64(spec.seed);
    let cfg = SimulatorConfig {
        num_beams: 108,
        scan_noise_std: 0.0,
        time_step: dt,
        seed: spec.seed,
        ..Default::default()
    };
    let wheelbase = cfg.params.lf + cfg.params.lr;
    let mut sim = Simulator::new(cfg, map.clone());
    let total_s = line[line.len() - 1].s_m;
    let s0 = rng.gen_range(0.0..total_s);
    let (_, start) = pose_at(line, s0);
    sim.reset(&[start]);
    let n = &spec.noise;
    let gyro_bias = if n.gyro_bias_max > 0.0 {
        rng.gen_range(-n.gyro_bias_max..n.gyro_bias_max)
    } else {
        0.0
    };
    let odom_scale = 1.0
        + if n.odom_scale_max > 0.0 {
            rng.gen_range(-n.odom_scale_max..n.odom_scale_max)
        } else {
            0.0
        };
    let gauss = |s: f64| Normal::new(0.0, s.max(1e-12)).unwrap();
    let (g_range, g_gyro, g_speed) = (
        gauss(n.range_std),
        gauss(n.gyro_std),
        gauss(n.odom_speed_std),
    );

    let scan_period = 1.0 / spec.scan_hz;
    let steps_per_scan = (scan_period / dt).round() as usize;
    let inc = spec.fov / (spec.num_beams - 1) as f64;
    // A 270° Hokuyo-like scanner sweeps 360° per period; beams are fov/(2π) of it.
    let time_inc = if n.distortion {
        scan_period / (std::f64::consts::TAU / inc)
    } else {
        0.0
    };
    let max_time = spec.hold_s
        + 3.0 * spec.laps * total_s
            / (line.iter().map(|w| w.vx_mps).sum::<f64>() / line.len() as f64 * spec.speed_scale)
                .max(0.5);

    let mut d = Dataset {
        meta: Meta {
            name: format!("sim-{}-v{}-seed{}", spec.track, spec.speed_scale, spec.seed),
            version: GENERATOR_VERSION.into(),
            source: "unicorn-sim".into(),
            laser_to_base: [LASER_X, 0.0, 0.0],
            scan_hz: spec.scan_hz,
            range_max: spec.range_max,
            map_yaml,
            notes: serde_json::json!({ "spec": spec, "gyro_bias": gyro_bias, "odom_scale": odom_scale }),
        },
        ..Default::default()
    };
    let mut hist: Vec<(f64, Pose2)> = Vec::new();
    let mut odom_pose = Pose2::new(start[0], start[1], start[2]);
    let mut last_v = 0.0;
    let mut s_travel = 0.0;
    let mut last_xy = [start[0], start[1]];
    let mut t = 0.0;
    let mut step = 0usize;
    while t < max_time && s_travel < spec.laps * total_s {
        let st = sim.agents[0].state;
        let (x, y, steer, v, yaw, yaw_rate) = (st[0], st[1], st[2], st[3], st[4], st[5]);
        let pose = Pose2::new(x, y, yaw);
        hist.push((t, pose));
        d.truth.push((t, pose));
        // IMU every step.
        let ax = (v - last_v) / dt;
        last_v = v;
        d.imu.push(Imu {
            time: t,
            gyro_z: yaw_rate + gyro_bias + g_gyro.sample(&mut rng),
            ax,
            ay: v * yaw_rate,
        });
        // Odometry at 50 Hz.
        if step.is_multiple_of(4) {
            let vm = v * odom_scale + g_speed.sample(&mut rng);
            let wm = vm * steer.tan() / wheelbase;
            if step > 0 {
                let h = 4.0 * dt;
                odom_pose = odom_pose.compose(&Pose2::new(vm * h, 0.0, wm * h));
            }
            d.odom.push(Odom {
                time: t,
                pose: odom_pose,
                v: vm,
                w: wm,
            });
        }
        // Scan at the end of each period.
        if step > 0 && step.is_multiple_of(steps_per_scan) {
            let mut ranges = Vec::with_capacity(spec.num_beams);
            for i in 0..spec.num_beams {
                let bt = t - (spec.num_beams - 1 - i) as f64 * time_inc;
                let bp = interp_hist(&hist, bt, dt);
                let lp = bp.compose(&Pose2::new(LASER_X, 0.0, 0.0));
                let a = lp.theta - spec.fov / 2.0 + i as f64 * inc;
                let mut r = trace(&map, lp.x, lp.y, a, spec.range_max) + g_range.sample(&mut rng);
                let u: f64 = rng.gen();
                if u < n.dropout || r >= spec.range_max {
                    r = f64::INFINITY;
                } else if u < n.dropout + n.false_returns {
                    r = rng.gen_range(0.3..r.max(0.4));
                }
                ranges.push(r as f32);
            }
            d.scans.push(LaserScan {
                time: t,
                angle_min: (-spec.fov / 2.0) as f32,
                angle_increment: inc as f32,
                time_increment: time_inc as f32,
                ranges,
            });
        }
        // Pure pursuit on the reference line.
        let (si, _) = nearest_s(line, [x, y]);
        let look = 0.6 + 0.15 * v.max(0.0);
        let (_, tgt) = pose_at(line, si + look);
        let vref = if t < spec.hold_s {
            0.0
        } else {
            line_speed(line, si) * spec.speed_scale
        };
        let alpha = (tgt[1] - y).atan2(tgt[0] - x) - yaw;
        let delta = (2.0 * wheelbase * alpha.sin() / look).atan();
        let obs = sim.step(&[[delta, vref]]);
        if obs.collisions[0] {
            d.meta.notes["crashed_at"] = serde_json::json!(t);
            break;
        }
        let st2 = sim.agents[0].state;
        s_travel += (st2[0] - last_xy[0]).hypot(st2[1] - last_xy[1]);
        last_xy = [st2[0], st2[1]];
        t += dt;
        step += 1;
    }
    d
}

fn interp_hist(h: &[(f64, Pose2)], t: f64, dt: f64) -> Pose2 {
    let t0 = h[0].0;
    let k = ((t - t0) / dt).floor().max(0.0) as usize;
    if k + 1 >= h.len() {
        return h[h.len() - 1].1;
    }
    let u = ((t - h[k].0) / dt).clamp(0.0, 1.0);
    Pose2::interpolate(&h[k].1, &h[k + 1].1, u)
}

fn nearest_s(line: &[Wpnt], p: [f64; 2]) -> (f64, f64) {
    let mut best = (0.0, f64::INFINITY);
    for w in line {
        let d = (w.x_m - p[0]).hypot(w.y_m - p[1]);
        if d < best.1 {
            best = (w.s_m, d);
        }
    }
    best
}

fn line_speed(line: &[Wpnt], s: f64) -> f64 {
    let i = line.partition_point(|w| w.s_m <= s).clamp(1, line.len()) - 1;
    line[i].vx_mps
}

/// Linear interpolation of position on a closed loop; heading of the segment (as
/// `unicorn_bench::runner::pose_at`).
pub fn pose_at(line: &[Wpnt], s: f64) -> (f64, [f64; 3]) {
    let total = line[line.len() - 1].s_m;
    let s = s.rem_euclid(total);
    let i = line
        .partition_point(|w| w.s_m <= s)
        .clamp(1, line.len() - 1)
        - 1;
    let (a, b) = (line[i], line[i + 1]);
    let t = if b.s_m > a.s_m {
        (s - a.s_m) / (b.s_m - a.s_m)
    } else {
        0.0
    };
    let yaw = (b.y_m - a.y_m).atan2(b.x_m - a.x_m);
    (
        s,
        [
            a.x_m + t * (b.x_m - a.x_m),
            a.y_m + t * (b.y_m - a.y_m),
            yaw,
        ],
    )
}

/// A stack track: the simulator map and the IQP raceline (`global_waypoints.json`), as
/// `unicorn_bench::load_stack` loads them (read only).
/// Textured copy of a simulator map (sim-realism variant): every wall-surface cell grows a bump
/// of up to `roughness_m` into free space with probability 0.3, and a post of radius
/// `post_radius_m` stands `post_offset_m` in front of the wall every `post_spacing_m` of wall.
/// Writes `<dir>/<name>.pgm` + `.yaml` and returns the yaml path.
#[allow(clippy::too_many_arguments)]
pub fn texture_map(
    map: &GridMap,
    dir: &std::path::Path,
    name: &str,
    seed: u64,
    roughness_m: f64,
    post_spacing_m: f64,
    post_radius_m: f64,
    post_offset_m: f64,
) -> std::io::Result<std::path::PathBuf> {
    let (w, h, r) = (map.width, map.height, map.resolution);
    let mut rng = ChaCha8Rng::seed_from_u64(seed);
    let mut occ: Vec<bool> = map.free.iter().map(|f| !f).collect();
    let idx = |x: usize, y: usize| y * w + x;
    let mut surface = Vec::new();
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            if map.free[idx(x, y)] {
                let n = [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)];
                if let Some(&(ox, oy)) = n.iter().find(|&&(a, b)| !map.free[idx(a, b)]) {
                    surface.push((x, y, x as i64 - ox as i64, y as i64 - oy as i64));
                }
            }
        }
    }
    let k_max = (roughness_m / r).round().max(0.0) as i64;
    for &(x, y, dx, dy) in &surface {
        if k_max > 0 && rng.gen::<f64>() < 0.3 {
            let k = rng.gen_range(1..=k_max);
            for s in 0..k {
                let (px, py) = (x as i64 + dx * s, y as i64 + dy * s);
                if px >= 0 && py >= 0 && (px as usize) < w && (py as usize) < h {
                    occ[idx(px as usize, py as usize)] = true;
                }
            }
        }
    }
    let every = (post_spacing_m / r).max(1.0) as usize;
    let (rad, off) = (post_radius_m / r, post_offset_m / r);
    for (i, &(x, y, dx, dy)) in surface.iter().enumerate() {
        if i % every != 0 || post_radius_m <= 0.0 {
            continue;
        }
        let (cx, cy) = (x as f64 + dx as f64 * off, y as f64 + dy as f64 * off);
        let rr = rad.ceil() as i64;
        for oy in -rr..=rr {
            for ox in -rr..=rr {
                if ((ox * ox + oy * oy) as f64) <= rad * rad {
                    let (px, py) = (cx as i64 + ox, cy as i64 + oy);
                    if px >= 0 && py >= 0 && (px as usize) < w && (py as usize) < h {
                        occ[idx(px as usize, py as usize)] = true;
                    }
                }
            }
        }
    }
    std::fs::create_dir_all(dir)?;
    let pgm = dir.join(format!("{name}.pgm"));
    let mut bytes = format!("P5\n{w} {h}\n255\n").into_bytes();
    for row in (0..h).rev() {
        for col in 0..w {
            bytes.push(if occ[idx(col, row)] { 0 } else { 254 });
        }
    }
    std::fs::write(&pgm, bytes)?;
    let yaml = dir.join(format!("{name}.yaml"));
    std::fs::write(
        &yaml,
        format!(
            "image: {name}.pgm\nmode: trinary\nresolution: {r}\norigin: [{}, {}, {}]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n",
            map.origin_x, map.origin_y, map.origin_theta
        ),
    )?;
    Ok(yaml)
}

pub fn load_stack_track(
    stack: &std::path::Path,
    name: &str,
) -> Result<(Arc<GridMap>, Vec<Wpnt>), Box<dyn std::error::Error>> {
    if !name
        .chars()
        .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
    {
        return Err(format!("bad track name {name:?}").into());
    }
    let dir = stack.join("stack_master/maps").join(name);
    let map = GridMap::load(dir.join(format!("{name}.yaml")), None)?;
    let w = unicorn_core::GlobalWaypoints::load(dir.join("global_waypoints.json"))?;
    Ok((Arc::new(map), w.iqp))
}
