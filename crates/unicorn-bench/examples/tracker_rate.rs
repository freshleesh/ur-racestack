//! Tracked speed of a car ahead against its true speed, at several scan rates.
//!
//! `tracker_rate <driver spec> <track> <seeds> [rcs extra]`
//!
//! Runs `opp0.6` (a pure-pursuit car at 0.6 of the reference speed, starting ahead) with the
//! ego's scan held to 50 (every tick), 40, 20 and 10 Hz. For every tick where the ego's
//! detector has a moving detection within 1 m of the other car, it compares the tracked
//! speed `vs` with the car's true speed. Prints coverage, median ratio, bias and RMS error.

use unicorn_bench::runner::{run_episode_vs, Rcs};
use unicorn_bench::{load_stack, BenchConfig, Scenario};
use unicorn_zoo::DriverSpec;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let spec = DriverSpec::parse(&a[1]).expect("driver spec");
    let track = load_stack("../unicorn-racing-stack".as_ref(), &a[2]).expect("track");
    let seeds: u64 = a[3].parse().expect("seeds");
    let extra = a.get(4).cloned().unwrap_or_default();
    println!("| scan rate | tracked ticks | median vs/v | bias [m/s] | RMS error [m/s] |");
    println!("|---|---|---|---|---|");
    for hz in [0.0, 40.0, 20.0, 10.0] {
        let mut cfg = BenchConfig {
            record_trace: true,
            ..Default::default()
        };
        let r = if hz > 0.0 {
            format!(
                "scan_hz={hz}{}{extra}",
                if extra.is_empty() { "" } else { "," }
            )
        } else {
            extra.clone()
        };
        cfg.rcs = Rcs::parse(&r, cfg.sim.time_step).expect("rcs");
        let sc = Scenario::parse("opp0.6").expect("scenario");
        let (mut n, mut tracked, mut ratios, mut err, mut sq) =
            (0usize, 0usize, Vec::new(), 0.0, 0.0);
        for seed in 0..seeds {
            let rec =
                run_episode_vs(&cfg, &spec, &a[1], sc, &track, 7000 + seed, None).expect("episode");
            for &[_, v, vs] in &rec.trace_speed {
                if v < 0.5 {
                    continue;
                }
                n += 1;
                if vs.is_finite() {
                    tracked += 1;
                    ratios.push(vs / v);
                    err += vs - v;
                    sq += (vs - v) * (vs - v);
                }
            }
        }
        ratios.sort_by(f64::total_cmp);
        let m = tracked.max(1) as f64;
        println!(
            "| {} | {tracked}/{n} | {:.2} | {:+.2} | {:.2} |",
            if hz > 0.0 {
                format!("{hz} Hz")
            } else {
                "50 Hz (every tick)".into()
            },
            ratios.get(ratios.len() / 2).copied().unwrap_or(f64::NAN),
            err / m,
            (sq / m).sqrt()
        );
    }
}
