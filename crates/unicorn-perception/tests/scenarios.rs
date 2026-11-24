//! Realistic scan sequences from `unicorn-sim`: ego plus up to two other cars, placed on the
//! `f` map's raceline by script so obstacles appear, move, get occluded and vanish on exact ticks.
//! Shared by `tests/parity.rs` and the examples through `#[path]`; each uses part of it.
#![allow(dead_code)]

use std::f64::consts::PI;
use std::path::PathBuf;
use std::sync::Arc;
use unicorn_core::{FrenetConverter, GlobalWaypoints, Wpnt};
use unicorn_sim::{GridMap, Simulator, SimulatorConfig};

pub const TICK_RATE: f64 = 40.0;
pub const NUM_BEAMS: usize = 1080;
pub const FOV: f64 = 4.7;
const PARKED: [f64; 3] = [-1000.0, -1000.0, 0.0];
const LASER_DISTANCE: f64 = 0.27;

/// One tick of inputs the ROS node would receive.
#[derive(Debug, Clone, Copy)]
pub struct Frame {
    /// `[tx, ty, tz, qx, qy, qz, qw]` of `map -> laser`.
    pub tf: [f64; 7],
    pub car_s: f64,
    pub car_x: f64,
    pub car_y: f64,
    pub car_yaw: f64,
}

pub struct Scenario {
    pub name: &'static str,
    pub ranges: Vec<f32>,
    pub frames: Vec<Frame>,
    /// Per tick, the true `(s, d)` of every car except ego, `None` while it is absent.
    pub truth: Vec<Vec<Option<(f64, f64)>>>,
}

impl Scenario {
    pub fn scan(&self, tick: usize) -> &[f32] {
        &self.ranges[tick * NUM_BEAMS..(tick + 1) * NUM_BEAMS]
    }

    /// FNV-1a of the raw scan bytes, to prove fixtures and this run use the same inputs.
    pub fn hash(&self) -> u64 {
        let mut h: u64 = 0xcbf29ce484222325;
        for r in &self.ranges {
            for b in r.to_le_bytes() {
                h ^= b as u64;
                h = h.wrapping_mul(0x100000001b3);
            }
        }
        h
    }
}

pub fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

pub fn map_dir() -> PathBuf {
    workspace().join("../unicorn-racing-stack/stack_master/maps/f")
}

pub fn raceline() -> Vec<Wpnt> {
    GlobalWaypoints::load(map_dir().join("global_waypoints.json"))
        .expect("map f waypoints")
        .iqp
}

pub fn angle_min() -> f64 {
    (-FOV / 2.0) as f32 as f64
}

pub fn angle_increment() -> f64 {
    (FOV / (NUM_BEAMS - 1) as f64) as f32 as f64
}

pub type Rail = Box<dyn Fn(usize) -> Option<(f64, f64)>>;

fn t(tick: usize) -> f64 {
    tick as f64 / TICK_RATE
}

/// Rail with constant speed from `s0` at lateral offset `d`.
pub fn cruise(s0: f64, v: f64, d: f64) -> Rail {
    Box::new(move |k| Some((s0 + v * t(k), d)))
}

/// Parked car, present for `ticks` only.
fn parked(s: f64, d: f64, ticks: std::ops::Range<usize>) -> Rail {
    Box::new(move |k| ticks.contains(&k).then_some((s, d)))
}

pub fn run(name: &'static str, ticks: usize, ego: Rail, others: Vec<Rail>) -> Scenario {
    let map = Arc::new(GridMap::load(map_dir().join("f.yaml"), Some(".png")).expect("map f"));
    let wpnts = raceline();
    let length = wpnts[wpnts.len() - 1].s_m;
    let x: Vec<f64> = wpnts.iter().map(|w| w.x_m).collect();
    let y: Vec<f64> = wpnts.iter().map(|w| w.y_m).collect();
    let conv = FrenetConverter::new(&x, &y, None).expect("raceline spline");
    let place = |s: f64, d: f64| -> [f64; 3] {
        let s = s.rem_euclid(length);
        let (px, py) = conv.get_cartesian(s, d);
        let (dx, dy) = conv.derivative(s);
        [px, py, dy.atan2(dx).rem_euclid(2.0 * PI)]
    };

    let mut rails = vec![ego];
    rails.extend(others);
    let n = rails.len();
    let cfg = SimulatorConfig {
        num_agents: n,
        num_beams: NUM_BEAMS,
        fov: FOV,
        time_step: 1.0 / TICK_RATE,
        ..Default::default() // Gaussian scan noise of 0.01 m, seeded, so runs are reproducible.
    };
    let mut sim = Simulator::new(cfg, map);
    sim.reset(&vec![PARKED; n]);
    let zero = vec![[0.0, 0.0]; n];

    let mut ranges = Vec::with_capacity(ticks * NUM_BEAMS);
    let mut frames = Vec::with_capacity(ticks);
    let mut truth = Vec::with_capacity(ticks);
    for k in 0..ticks {
        truth.push(
            rails[1..]
                .iter()
                .map(|r| r(k).map(|(s, d)| (s.rem_euclid(length), d)))
                .collect(),
        );
        for (agent, rail) in sim.agents.iter_mut().zip(&rails) {
            let pose = rail(k).map_or(PARKED, |(s, d)| place(s, d));
            agent.state = [pose[0], pose[1], 0.0, 0.0, pose[2], 0.0, 0.0];
            agent.in_collision = false;
        }
        let obs = sim.step(&zero);
        ranges.extend(obs.scans[0].iter().map(|&r| r as f32));
        let [px, py, yaw] = sim.agents[0].pose();
        let (s_ego, _) = rails[0](k).expect("ego is always on the track");
        frames.push(Frame {
            tf: [
                px + LASER_DISTANCE * yaw.cos(),
                py + LASER_DISTANCE * yaw.sin(),
                0.0,
                0.0,
                0.0,
                (yaw / 2.0).sin(),
                (yaw / 2.0).cos(),
            ],
            car_s: s_ego.rem_euclid(length),
            car_x: px,
            car_y: py,
            car_yaw: yaw,
        });
    }
    Scenario {
        name,
        ranges,
        frames,
        truth,
    }
}

/// All scenarios, in the order fixtures store them.
pub fn all() -> Vec<Scenario> {
    let length = raceline().last().expect("waypoints").s_m;
    vec![
        // A parked car appears at tick 40 and is taken away at tick 240, with ego still behind it.
        run(
            "static_appear_remove",
            320,
            cruise(62.0, 0.6, 0.6),
            vec![parked(67.0, 1.0, 40..240)],
        ),
        // Ego drives past a parked car that stays, so the track ends up behind the car.
        run(
            "static_passed",
            320,
            cruise(62.0, 2.5, 0.2),
            vec![parked(67.0, 1.1, 0..320)],
        ),
        // Ego catches a slower car; both cross the s = 0 seam.
        run(
            "moving_across_seam",
            400,
            cruise(length - 12.0, 3.0, 0.3),
            vec![cruise(length - 8.0, 2.2, -0.3)],
        ),
        // A car weaves across the track behind a parked car, going out of sight on each crossing.
        run(
            "occluded_by_parked_car",
            320,
            cruise(62.0, 0.0, 0.6),
            vec![
                parked(64.5, 0.6, 0..320),
                Box::new(|k| {
                    let phase = (t(k) / 1.5).rem_euclid(2.0);
                    let lateral = if phase < 1.0 { phase } else { 2.0 - phase };
                    Some((68.0 + 0.3 * t(k), 1.7 - 1.8 * lateral))
                }),
            ],
        ),
        // A car drives, stops, vanishes, then reappears further on and moves off.
        run(
            "stop_vanish_reappear",
            400,
            cruise(60.0, 0.5, 0.6),
            vec![Box::new(|k| match k {
                0..120 => Some((63.0 + 2.0 * t(k), 1.0)),
                120..280 => Some((69.0, 1.0)),
                280..330 => None,
                _ => Some((71.5 + t(k - 330), 1.0)),
            })],
        ),
        // Two cars side by side, inside each other's association gate.
        run(
            "two_close_cars",
            320,
            cruise(60.0, 1.5, 0.6),
            vec![cruise(64.0, 1.2, 1.3), cruise(64.6, 1.2, 0.2)],
        ),
    ]
}
