//! Localization evaluation on map `f`. Same inputs are fed to the original filter by
//! `baseline/eval_pf_localization.py`.
//!
//!   pf_eval gen     --seed S --duration D --out data.bin      drive the car, record truth, scans, odom
//!   pf_eval run     --data data.bin --seed S --particles N --threads T --out est.json [--init global]
//!   pf_eval closed  --seed S --duration D --particles N --threads T --out closed.json
//!
//! `closed` feeds the filter's pose to the controller instead of the true pose.

use std::f64::consts::TAU;
use std::io::{Read, Write};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;

use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;
use rand_distr::{Distribution, Normal};
use unicorn_control::l1::{ControlInput, L1Controller, L1Params, LocalWaypoint, State};
use unicorn_core::math::np_argmin;
use unicorn_core::{FrenetConverter, GlobalWaypoints};
use unicorn_pf::raycaster::{load_map_yaml, RaycastEngine, ScanRequest};
use unicorn_pf::{
    ChaChaPfRng, OccupancyGrid, OdomModel, ParticleFilter, PfParams, ScanInput, TrigMode,
};
use unicorn_sim::{GridMap, Simulator, SimulatorConfig};

const DT: f64 = 0.0125; // sim_step_hz = 80
const CTRL_DT: f64 = 0.02;
const SCAN_DECIM: usize = 2; // scan_hz = 40
const BEAMS: usize = 2160; // stack_master/config/SIM/sim.yaml
const FOV: f64 = 4.7;
const HORIZON: usize = 80;
const LASER: f64 = 0.27; // scan_distance_to_base_link
const SCAN_NOISE: f64 = 0.01; // raycaster_scan_noise_std
const ODOM_V_NOISE: f64 = 0.05;
const ODOM_W_NOISE: f64 = 0.05;
const ODOM_V_SCALE_STD: f64 = 0.01;
const ODOM_W_BIAS_STD: f64 = 0.01;

fn arg(args: &[String], name: &str) -> Option<String> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1))
        .cloned()
}

fn stack_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../unicorn-racing-stack")
}

struct Drive {
    xs: Vec<f64>,
    ys: Vec<f64>,
    table: Vec<LocalWaypoint>,
    conv: FrenetConverter,
    ctl: L1Controller,
    track_length: f64,
    local: Vec<LocalWaypoint>,
    start: [f64; 3],
}

impl Drive {
    fn new() -> Self {
        let root = stack_root();
        let global = GlobalWaypoints::load(root.join("stack_master/maps/f/global_waypoints.json"))
            .unwrap()
            .iqp;
        let cfg =
            std::fs::read_to_string(root.join("stack_master/config/controller.yaml")).unwrap();
        let params = L1Params::from_ros_yaml(&cfg).unwrap();
        let xs: Vec<f64> = global.iter().map(|w| w.x_m).collect();
        let ys: Vec<f64> = global.iter().map(|w| w.y_m).collect();
        let conv = FrenetConverter::new(&xs, &ys, None).unwrap();
        let track_length = global[global.len() - 1].s_m;
        let table: Vec<LocalWaypoint> = global.iter().map(LocalWaypoint::from).collect();
        let ctl = L1Controller::new(params, conv.clone());
        let start = [global[0].x_m, global[0].y_m, global[0].psi_rad];
        Self {
            xs,
            ys,
            table,
            conv,
            ctl,
            track_length,
            local: vec![LocalWaypoint::default(); HORIZON],
            start,
        }
    }

    /// One controller tick from a pose and speed; returns `[steer, speed]`, and the lateral offset.
    fn control(&mut self, pose: [f64; 3], speed: f64) -> ([f64; 2], f64, f64) {
        let i0 = np_argmin(
            self.xs
                .iter()
                .zip(&self.ys)
                .map(|(x, y)| (x - pose[0]).hypot(y - pose[1])),
        )
        .unwrap();
        for (j, slot) in self.local.iter_mut().enumerate() {
            *slot = self.table[(i0 + j) % self.table.len()];
        }
        let (s, d) = self.conv.get_frenet(pose[0], pose[1]);
        let out = self
            .ctl
            .step(&ControlInput {
                state: State::Other,
                pose,
                waypoints: &self.local,
                speed_now: speed,
                yaw_rate: 0.0,
                opponent: None,
                frenet: [s, d, speed, 0.0],
                acc_now: [0.0; 10],
                track_length: self.track_length,
            })
            .unwrap();
        ([out.steering_angle, out.speed], s, d)
    }
}

fn simulator() -> Simulator {
    let map = Arc::new(
        GridMap::load(
            stack_root().join("stack_master/maps/f/f.yaml"),
            Some(".png"),
        )
        .unwrap(),
    );
    Simulator::new(
        SimulatorConfig {
            time_step: DT,
            num_beams: BEAMS,
            scan_noise_std: 0.0,
            ..Default::default()
        },
        map,
    )
}

struct Sensors {
    engine: RaycastEngine,
    rng: ChaCha8Rng,
    scan_noise: Normal<f64>,
    v_noise: Normal<f64>,
    w_noise: Normal<f64>,
    v_scale: f64,
    w_bias: f64,
    buf: Vec<f64>,
}

impl Sensors {
    fn new(seed: u64) -> Self {
        let map = load_map_yaml(stack_root().join("stack_master/maps/f/f.yaml")).unwrap();
        let mut rng = ChaCha8Rng::seed_from_u64(seed);
        let unit = Normal::new(0.0, 1.0).unwrap();
        let v_scale = 1.0 + ODOM_V_SCALE_STD * unit.sample(&mut rng);
        let w_bias = ODOM_W_BIAS_STD * unit.sample(&mut rng);
        Self {
            engine: RaycastEngine::new(&map, 10.0).unwrap(),
            rng,
            scan_noise: Normal::new(0.0, SCAN_NOISE).unwrap(),
            v_noise: Normal::new(0.0, ODOM_V_NOISE).unwrap(),
            w_noise: Normal::new(0.0, ODOM_W_NOISE).unwrap(),
            v_scale,
            w_bias,
            buf: Vec::new(),
        }
    }

    /// The bridge's `_raycast_scan`: laser at +0.27 m, 10 m range, NaN on miss, white noise.
    fn scan(&mut self, state: &[f64; 7], out: &mut [f32]) {
        let yaw = state[4];
        let pose = [
            state[0] + LASER * yaw.cos(),
            state[1] + LASER * yaw.sin(),
            yaw,
        ];
        let req = ScanRequest {
            num_beams: BEAMS,
            fov: FOV,
            max_range: None,
            miss: Some(f64::NAN),
        };
        self.engine
            .scan_with_dynamics_into(pose, &req, &[], (0.58, 0.31), &[], &mut self.buf);
        for (o, r) in out.iter_mut().zip(&self.buf) {
            *o = (r + self.scan_noise.sample(&mut self.rng)) as f32;
        }
    }

    fn odom(&mut self, state: &[f64; 7]) -> (f64, f64) {
        (
            state[3] * self.v_scale + self.v_noise.sample(&mut self.rng),
            state[5] + self.w_bias + self.w_noise.sample(&mut self.rng),
        )
    }
}

fn gen(args: &[String]) {
    let seed: u64 = arg(args, "--seed").unwrap().parse().unwrap();
    let duration: f64 = arg(args, "--duration").map_or(60.0, |v| v.parse().unwrap());
    let out_path = arg(args, "--out").unwrap();
    let mut drive = Drive::new();
    let mut sim = simulator();
    let mut sensors = Sensors::new(seed);
    sim.reset(&[drive.start]);
    let steps = (duration / DT).round() as usize;
    let mut f = std::io::BufWriter::new(std::fs::File::create(&out_path).unwrap());
    f.write_all(&(BEAMS as u32).to_le_bytes()).unwrap();
    let mut cmd = [0.0, 0.0];
    let mut next_ctrl = 0.0;
    let mut ranges = vec![0.0f32; BEAMS];
    let mut frames = 0u32;
    let mut collisions = 0;
    let (mut max_v, mut max_d) = (0.0f64, 0.0f64);
    for k in 0..steps {
        let t = k as f64 * DT;
        if t >= next_ctrl - 1e-12 {
            next_ctrl += CTRL_DT;
            let st = sim.agents[0].state;
            let yaw = st[4].sin().atan2(st[4].cos());
            let (c, _s, d) = drive.control([st[0], st[1], yaw], st[3]);
            cmd = c;
            max_d = max_d.max(d.abs());
        }
        if sim.step(&[cmd]).collisions[0] {
            collisions += 1;
        }
        if (k + 1) % SCAN_DECIM == 0 {
            let st = sim.agents[0].state;
            sensors.scan(&st, &mut ranges);
            let (ov, ow) = sensors.odom(&st);
            max_v = max_v.max(st[3]);
            for v in [t + DT, st[0], st[1], st[4], st[3], st[5], ov, ow] {
                f.write_all(&v.to_le_bytes()).unwrap();
            }
            for r in &ranges {
                f.write_all(&r.to_le_bytes()).unwrap();
            }
            frames += 1;
        }
    }
    println!("{out_path}: {frames} frames, max speed {max_v:.2} m/s, max |d| {max_d:.3} m, collision steps {collisions}");
}

struct Frame {
    t: f64,
    x: f64,
    y: f64,
    yaw: f64,
    odom_v: f64,
    odom_w: f64,
    ranges: Vec<f32>,
}

fn load_data(path: &str) -> Vec<Frame> {
    let mut b = Vec::new();
    std::fs::File::open(path)
        .unwrap()
        .read_to_end(&mut b)
        .unwrap();
    let beams = u32::from_le_bytes(b[0..4].try_into().unwrap()) as usize;
    let stride = 64 + beams * 4;
    b[4..]
        .chunks_exact(stride)
        .map(|c| {
            let d = |i: usize| f64::from_le_bytes(c[i * 8..i * 8 + 8].try_into().unwrap());
            Frame {
                t: d(0),
                x: d(1),
                y: d(2),
                yaw: d(3),
                odom_v: d(6),
                odom_w: d(7),
                ranges: c[64..]
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|r| f32::from_le_bytes(*r))
                    .collect(),
            }
        })
        .collect()
}

/// Sets the flags named in `--fix a,b,c` (`all` for the four accuracy-relevant ones).
fn apply_fixes(p: &mut PfParams, args: &[String]) {
    let list = arg(args, "--fix").unwrap_or_default();
    for name in list.split(',').filter(|s| !s.is_empty()) {
        match name {
            "fix_pf_nan_as_max" => p.fix_pf_nan_as_max = true,
            "fix_pf_covariance" => p.fix_pf_covariance = true,
            "fix_pf_circular_mean" => p.fix_pf_circular_mean = true,
            "fix_pf_laser_velocity" => p.fix_pf_laser_velocity = true,
            "all" => {
                p.fix_pf_nan_as_max = true;
                p.fix_pf_covariance = true;
                p.fix_pf_circular_mean = true;
                p.fix_pf_laser_velocity = true;
            }
            other => panic!("unknown flag {other}"),
        }
    }
}

fn pf_params(n: usize) -> PfParams {
    let text = std::fs::read_to_string(stack_root().join("stack_master/config/pf.yaml")).unwrap();
    let mut p = PfParams::from_ros_yaml(&text).unwrap();
    p.max_particles = n;
    p
}

fn make_filter(
    n: usize,
    seed: u64,
    threads: usize,
    args: &[String],
) -> ParticleFilter<ChaChaPfRng> {
    let grid =
        OccupancyGrid::from_map_yaml(stack_root().join("stack_master/maps/f/f.yaml")).unwrap();
    let mut params = pf_params(n);
    apply_fixes(&mut params, args);
    let mut pf = ParticleFilter::new(
        params,
        OdomModel::Velocity,
        &grid,
        ChaChaPfRng::seed(seed),
        threads,
    )
    .unwrap();
    pf.set_base_to_laser(LASER, 0.0, 0.0);
    pf
}

fn run(args: &[String]) {
    let data = load_data(&arg(args, "--data").unwrap());
    let seed: u64 = arg(args, "--seed").unwrap().parse().unwrap();
    let n: usize = arg(args, "--particles").map_or(2000, |v| v.parse().unwrap());
    let threads: usize = arg(args, "--threads").map_or(1, |v| v.parse().unwrap());
    let limit: usize = arg(args, "--frames").map_or(data.len(), |v| v.parse().unwrap());
    let init = arg(args, "--init").unwrap_or_else(|| "pose".into());
    let mut pf = make_filter(n, seed, threads, args);
    let trig = arg(args, "--trig").unwrap_or_else(|| "table".into());
    if trig == "exact" {
        pf.set_trig_mode(TrigMode::Exact);
    }
    if init == "pose" {
        let f = &data[0];
        pf.initialize_pose(f.x + LASER * f.yaw.cos(), f.y + LASER * f.yaw.sin(), f.yaw);
    }
    let mut est = Vec::with_capacity(limit);
    let mut times = Vec::with_capacity(limit);
    for f in data.iter().take(limit) {
        pf.odom_cb([0.0; 3], f.odom_v, f.odom_w);
        let scan = ScanInput {
            stamp: f.t,
            angle_min: -FOV / 2.0,
            angle_max: FOV / 2.0,
            ranges: &f.ranges,
        };
        let t0 = Instant::now();
        let up = pf.lidar_cb(&scan).unwrap().unwrap();
        times.push(t0.elapsed().as_secs_f64());
        let o = up.odom.unwrap();
        est.push([o.pose[0], o.pose[1], o.pose[2]]);
    }
    let out = serde_json::json!({
        "impl": "rust", "seed": seed, "particles": n, "threads": threads, "init": init, "trig": trig,
        "est": est, "update_s": times, "degenerate": pf.degenerate_updates(),
    });
    std::fs::write(arg(args, "--out").unwrap(), out.to_string()).unwrap();
}

fn closed(args: &[String]) {
    let seed: u64 = arg(args, "--seed").unwrap().parse().unwrap();
    let duration: f64 = arg(args, "--duration").map_or(60.0, |v| v.parse().unwrap());
    let n: usize = arg(args, "--particles").map_or(2000, |v| v.parse().unwrap());
    let threads: usize = arg(args, "--threads").map_or(1, |v| v.parse().unwrap());
    let mut drive = Drive::new();
    let mut sim = simulator();
    let mut sensors = Sensors::new(seed);
    let mut pf = make_filter(n, seed.wrapping_add(1000), threads, args);
    let start = drive.start;
    pf.initialize_pose(
        start[0] + LASER * start[2].cos(),
        start[1] + LASER * start[2].sin(),
        start[2],
    );
    sim.reset(&[start]);
    let steps = (duration / DT).round() as usize;
    let mut cmd = [0.0, 0.0];
    let mut next_ctrl = 0.0;
    let mut ranges = vec![0.0f32; BEAMS];
    let mut est = start;
    let mut speed = 0.0;
    let (mut progress, mut prev_s) = (0.0f64, 0.0f64);
    let mut true_s_prev = 0.0;
    let mut true_progress = 0.0f64;
    let mut collided_at = None;
    let mut pos_err = Vec::new();
    let mut yaw_err = Vec::new();
    let mut d_true = Vec::new();
    for k in 0..steps {
        let t = k as f64 * DT;
        if t >= next_ctrl - 1e-12 {
            next_ctrl += CTRL_DT;
            let yaw = est[2].sin().atan2(est[2].cos());
            let (c, s, _d) = drive.control([est[0], est[1], yaw], speed);
            cmd = c;
            let mut ds = s - prev_s;
            ds -= drive.track_length * (ds / drive.track_length).round();
            progress += ds;
            prev_s = s;
            let st = sim.agents[0].state;
            let (ts, td) = drive.conv.get_frenet(st[0], st[1]);
            let mut dts = ts - true_s_prev;
            dts -= drive.track_length * (dts / drive.track_length).round();
            true_progress += dts;
            true_s_prev = ts;
            d_true.push(td.abs());
        }
        if sim.step(&[cmd]).collisions[0] && collided_at.is_none() {
            collided_at = Some(t);
        }
        if (k + 1) % SCAN_DECIM == 0 {
            let st = sim.agents[0].state;
            sensors.scan(&st, &mut ranges);
            let (ov, ow) = sensors.odom(&st);
            speed = ov;
            pf.odom_cb([0.0; 3], ov, ow);
            let scan = ScanInput {
                stamp: t + DT,
                angle_min: -FOV / 2.0,
                angle_max: FOV / 2.0,
                ranges: &ranges,
            };
            let up = pf.lidar_cb(&scan).unwrap().unwrap();
            est = up.odom.unwrap().pose;
            if t > 2.0 {
                pos_err.push((est[0] - st[0]).hypot(est[1] - st[1]));
                let dy = (est[2] - st[4]).rem_euclid(TAU);
                yaw_err.push(dy.min(TAU - dy));
            }
        }
    }
    let rmse = |v: &[f64]| (v.iter().map(|e| e * e).sum::<f64>() / v.len().max(1) as f64).sqrt();
    let out = serde_json::json!({
        "impl": "rust", "seed": seed, "particles": n, "duration": duration,
        "collided_at": collided_at,
        "laps_true": true_progress / drive.track_length,
        "laps_estimated": progress / drive.track_length,
        "pos_rmse": rmse(&pos_err),
        "pos_max": pos_err.iter().cloned().fold(0.0, f64::max),
        "yaw_rmse": rmse(&yaw_err),
        "yaw_max": yaw_err.iter().cloned().fold(0.0, f64::max),
        "mean_abs_d": d_true.iter().sum::<f64>() / d_true.len() as f64,
        "max_abs_d": d_true.iter().cloned().fold(0.0, f64::max),
    });
    std::fs::write(arg(args, "--out").unwrap(), out.to_string()).unwrap();
    println!("{out}");
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    match args.get(1).map(String::as_str) {
        Some("gen") => gen(&args),
        Some("run") => run(&args),
        Some("closed") => closed(&args),
        _ => eprintln!("usage: pf_eval gen|run|closed ..."),
    }
}
