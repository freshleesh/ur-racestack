//! A reinforcement-learning environment over stdin/stdout, for `zoo/learn/ppo.py`.
//! The simulator, tracks and observation are the bench's; nothing here is trained.
//!
//! `rl_env <track> [track ...]` (`f1tenth:<Name>` or a stack map), 1080 beams, 25 Hz.
//!
//! Protocol (little-endian). Requests:
//!   `R` u32 track_index u64 seed   reset at a random centreline start, from rest
//!   `S` f32 a0 f32 a1              step with actions in [-1, 1]
//! Reply to both: f32 x OBS (108 min-pooled bins / 10 m, speed / 8, last steer / s_max),
//! then f32 reward, u8 done, f32 progress [m], u8 crashed, u8 lap_done.
//!
//! Action: steer = a0 · s_max, speed = 1 + (a1 + 1)/2 · 7 m/s (the `ppo` driver's
//! `v_min` 1, `v_max` 8). Reward: progress along the reference line [m] per step, minus
//! 0.05·|Δsteer|, −10 on a crash, +10 for completing a lap. Done: crash, lap, 3000 steps
//! (120 s), or less than 1 m of progress in the last 5 s.

use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;
use std::io::{Read, Write};
use unicorn_bench::{load_f1tenth, load_stack, BenchConfig, Track};
use unicorn_sim::{Simulator, SimulatorConfig};
use unicorn_zoo::track::SpeedProfile;
use unicorn_zoo_learn::bin_scan;

const N_BINS: usize = 108;
const V_MIN: f64 = 1.0;
const V_MAX: f64 = 8.0;
const CTRL_EVERY: usize = 4;
const MAX_STEPS: usize = 3000;

struct Env {
    tracks: Vec<Track>,
    cfg: SimulatorConfig,
    sim: Option<Simulator>,
    ti: usize,
    prev_s: f64,
    progress: f64,
    last_steer: f64,
    steps: usize,
    hist: std::collections::VecDeque<f64>,
    obs: Vec<f32>,
}

impl Env {
    fn observe(&mut self) {
        let sim = self.sim.as_ref().expect("reset first");
        self.obs.clear();
        bin_scan(
            &sim.observation().scans[0],
            N_BINS,
            10.0,
            true,
            &mut self.obs,
        );
        self.obs.push((sim.agents[0].state[3] / V_MAX) as f32);
        self.obs
            .push((self.last_steer / self.cfg.params.s_max) as f32);
    }

    fn reset(&mut self, ti: usize, seed: u64) {
        self.ti = ti % self.tracks.len();
        let t = &self.tracks[self.ti];
        let mut rng = ChaCha8Rng::seed_from_u64(seed);
        let (_, pose) = unicorn_bench::runner::random_start(&t.start_line, &mut rng);
        let mut cfg = self.cfg.clone();
        cfg.seed = seed;
        let mut sim = Simulator::new(cfg, t.map.clone());
        sim.reset(&[pose]);
        self.prev_s = t.refline.conv.get_frenet(pose[0], pose[1]).0;
        self.sim = Some(sim);
        self.progress = 0.0;
        self.last_steer = 0.0;
        self.steps = 0;
        self.hist.clear();
        self.observe();
    }

    fn step(&mut self, a0: f64, a1: f64) -> (f32, bool, bool, bool) {
        let p = self.cfg.params;
        let steer = a0.clamp(-1.0, 1.0) * p.s_max;
        let speed = V_MIN + 0.5 * (a1.clamp(-1.0, 1.0) + 1.0) * (V_MAX - V_MIN);
        let sim = self.sim.as_mut().expect("reset first");
        let mut crashed = false;
        for _ in 0..CTRL_EVERY {
            if sim.step(&[[steer, speed]]).collisions[0] {
                crashed = true;
                break;
            }
        }
        let t = &self.tracks[self.ti];
        let st = sim.agents[0].state;
        let s = t.refline.conv.get_frenet(st[0], st[1]).0;
        let len = t.refline.length;
        let mut ds = s - self.prev_s;
        ds -= len * (ds / len).round();
        self.prev_s = s;
        self.progress += ds;
        let mut r = ds - 0.05 * (steer - self.last_steer).abs();
        self.last_steer = steer;
        self.steps += 1;
        self.hist.push_back(self.progress);
        if self.hist.len() > 125 {
            self.hist.pop_front();
        }
        let lap = self.progress >= len;
        let stuck = self.hist.len() == 125 && self.progress - self.hist[0] < 1.0;
        if crashed {
            r -= 10.0;
        }
        if lap {
            r += 10.0;
        }
        let done = crashed || lap || stuck || self.steps >= MAX_STEPS;
        self.observe();
        (r as f32, done, crashed, lap)
    }
}

fn main() {
    let names: Vec<String> = std::env::args().skip(1).collect();
    if names.is_empty() {
        eprintln!("usage: rl_env <track> [track ...]");
        std::process::exit(2);
    }
    let tracks: Vec<Track> = names
        .iter()
        .map(|t| {
            match t.strip_prefix("f1tenth:") {
                Some(n) => load_f1tenth(
                    "zoo/cache/f1tenth_racetracks".as_ref(),
                    n,
                    SpeedProfile::default(),
                ),
                None => load_stack("../unicorn-racing-stack".as_ref(), t),
            }
            .unwrap_or_else(|e| panic!("{t}: {e}"))
        })
        .collect();
    let mut cfg = BenchConfig::default().sim;
    cfg.num_beams = 1080;
    let mut env = Env {
        tracks,
        cfg,
        sim: None,
        ti: 0,
        prev_s: 0.0,
        progress: 0.0,
        last_steer: 0.0,
        steps: 0,
        hist: Default::default(),
        obs: Vec::new(),
    };
    let stdin = std::io::stdin();
    let mut inp = stdin.lock();
    let stdout = std::io::stdout();
    let mut out = std::io::BufWriter::new(stdout.lock());
    let mut op = [0u8; 1];
    let mut buf = [0u8; 12];
    while inp.read_exact(&mut op).is_ok() {
        let (r, done, crashed, lap) = match op[0] {
            b'R' => {
                if inp.read_exact(&mut buf).is_err() {
                    break;
                }
                let ti = u32::from_le_bytes(buf[0..4].try_into().expect("4")) as usize;
                let seed = u64::from_le_bytes(buf[4..12].try_into().expect("8"));
                env.reset(ti, seed);
                (0.0, false, false, false)
            }
            b'S' => {
                if inp.read_exact(&mut buf[..8]).is_err() {
                    break;
                }
                let a0 = f32::from_le_bytes(buf[0..4].try_into().expect("4")) as f64;
                let a1 = f32::from_le_bytes(buf[4..8].try_into().expect("4")) as f64;
                env.step(a0, a1)
            }
            _ => break,
        };
        for v in &env.obs {
            out.write_all(&v.to_le_bytes()).expect("write");
        }
        out.write_all(&r.to_le_bytes()).expect("write");
        out.write_all(&[done as u8]).expect("write");
        out.write_all(&(env.progress as f32).to_le_bytes())
            .expect("write");
        out.write_all(&[crashed as u8, lap as u8]).expect("write");
        out.flush().expect("flush");
    }
}
