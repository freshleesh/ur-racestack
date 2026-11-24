//! Imitation-learning data: an expert drives, with DART-style Gaussian noise on the
//! applied steering (M. Laskey et al., "DART: Noise Injection for Robust Imitation
//! Learning", CoRL 2017), and every control tick records the scan and the expert's own
//! (noise-free) command.
//!
//! `collect_il <out.bin> <expert spec> <noise_std_rad> <seeds> <track> [track ...]`
//! Tracks: `f1tenth:<Name>` (centreline + profile) or a stack map name. Output: one JSON
//! header line, then per sample `n_bins` u16 ranges in mm (1080 bins, centre beam, clipped
//! at 30 m) and three f32: current speed, expert steer, expert speed.

use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;
use rand_distr::{Distribution, Normal};
use std::io::Write;
use unicorn_bench::{load_f1tenth, load_stack, BenchConfig};
use unicorn_sim::Simulator;
use unicorn_zoo::simio::{laser_scan_for, odom_from_state, SIM_LASER_X};
use unicorn_zoo::track::SpeedProfile;
use unicorn_zoo::{DriverSpec, FrenetState, Obs, SlotCtx};

const N_BINS: usize = 1080;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    if a.len() < 6 {
        eprintln!("usage: collect_il <out.bin> <expert spec> <noise_std> <seeds> <track>...");
        std::process::exit(2);
    }
    let spec = DriverSpec::parse(&a[2]).expect("expert spec");
    let noise: f64 = a[3].parse().expect("noise");
    let seeds: u64 = a[4].parse().expect("seeds");
    let cfg = BenchConfig::default();
    let mut out = std::io::BufWriter::new(std::fs::File::create(&a[1]).expect("out"));
    let mut body: Vec<u8> = Vec::new();
    let mut n_samples = 0usize;
    let mut per_track = Vec::new();
    for t in &a[5..] {
        let track = match t.strip_prefix("f1tenth:") {
            Some(n) => load_f1tenth(
                "zoo/cache/f1tenth_racetracks".as_ref(),
                n,
                SpeedProfile::default(),
            ),
            None => load_stack("../unicorn-racing-stack".as_ref(), t),
        }
        .unwrap_or_else(|e| panic!("{e}"));
        let mut track_samples = 0;
        let mut crashes = 0;
        for seed in 0..seeds {
            let (mut driver, _) = (cfg.builder)(&spec).expect("expert");
            let mut rng = ChaCha8Rng::seed_from_u64(seed.wrapping_mul(0x9E37) ^ 0x11);
            let (_, pose) = unicorn_bench::runner::random_start(&track.start_line, &mut rng);
            let mut sim_cfg = cfg.sim.clone();
            sim_cfg.seed = seed + 77;
            let mut sim = Simulator::new(sim_cfg.clone(), track.map.clone());
            sim.reset(&[pose]);
            let ctx = SlotCtx {
                vehicle: &sim_cfg.params,
                refline: &track.refline,
                track_name: &track.name,
                dt: 0.02,
                seed,
                laser_x: SIM_LASER_X,
                prior_map: Some(&track.map),
                track_dir: track.stack_dir.as_deref(),
            };
            driver.reset(&ctx);
            let mut scan = laser_scan_for(&sim_cfg);
            let nd = Normal::new(0.0, noise.max(1e-12)).expect("std");
            let (mut cmd, mut progress, mut prev_s) = ([0.0, 0.0], 0.0, None::<f64>);
            let len = track.refline.length;
            let steps = (1.6 * len / 2.0 / sim_cfg.time_step) as usize;
            for k in 0..steps {
                let tnow = k as f64 * sim_cfg.time_step;
                if k % 2 == 0 {
                    let st = sim.agents[0].state;
                    let (s, d) = track.refline.conv.get_frenet(st[0], st[1]);
                    if let Some(p) = prev_s {
                        let mut ds = s - p;
                        ds -= len * (ds / len).round();
                        progress += ds;
                    }
                    prev_s = Some(s);
                    if progress > len {
                        break;
                    }
                    scan.ranges.copy_from_slice(&sim.observation().scans[0]);
                    let odom = odom_from_state(&st, tnow);
                    let obs = Obs {
                        stamp: tnow,
                        odom: &odom,
                        frenet: Some(FrenetState {
                            s,
                            d,
                            vs: odom.vx,
                            vd: odom.vy,
                        }),
                        scan: &scan,
                        refline: &track.refline,
                        obstacles: &[],
                        steer: st[2],
                        truth: &[],
                    };
                    let c = driver.act(&obs);
                    let n = scan.ranges.len();
                    for b in 0..N_BINS {
                        let (lo, hi) = (
                            b * n / N_BINS,
                            ((b + 1) * n / N_BINS).max(b * n / N_BINS + 1),
                        );
                        let r = scan.ranges[((lo + hi) / 2).min(n - 1)];
                        let r = if r.is_finite() {
                            r.clamp(0.0, 30.0)
                        } else {
                            30.0
                        };
                        body.extend_from_slice(&((r * 1000.0).round() as u16).to_le_bytes());
                    }
                    for v in [odom.vx as f32, c.steering_angle as f32, c.speed as f32] {
                        body.extend_from_slice(&v.to_le_bytes());
                    }
                    n_samples += 1;
                    track_samples += 1;
                    let ns = if noise > 0.0 {
                        nd.sample(&mut rng)
                    } else {
                        0.0
                    };
                    cmd = [c.steering_angle + ns, c.speed];
                }
                if sim.step(&[cmd]).collisions[0] {
                    crashes += 1;
                    break;
                }
            }
        }
        eprintln!("{t}: {track_samples} samples, {crashes} crashes");
        per_track
            .push(serde_json::json!({"track": t, "samples": track_samples, "crashes": crashes}));
    }
    let header = serde_json::json!({
        "n_bins": N_BINS, "samples": n_samples, "expert": a[2], "noise_std": noise,
        "seeds": seeds, "tracks": per_track, "beams": cfg.sim.num_beams, "fov": cfg.sim.fov,
        "record": "u16 mm x n_bins, f32 speed, f32 steer, f32 speed_cmd",
    });
    writeln!(out, "{header}").expect("write");
    out.write_all(&body).expect("write");
}
