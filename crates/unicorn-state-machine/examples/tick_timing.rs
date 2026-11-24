//! Per-tick `step()` time on the fixture inputs. The Python counterpart is
//! `baseline/gen_unicorn_state_machine_fixtures.py --timing N`.
//!
//! taskset -c 3 cargo run --release -p unicorn-state-machine --example tick_timing -- 5 [--no-debug]

#[path = "replay/mod.rs"]
mod replay;

use std::time::Instant;

fn pct(sorted: &[f64], p: f64) -> f64 {
    let pos = p / 100.0 * (sorted.len() - 1) as f64;
    let (lo, hi) = (pos.floor() as usize, pos.ceil() as usize);
    sorted[lo] + (sorted[hi] - sorted[lo]) * (pos - lo as f64)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let repeats: usize = args.first().and_then(|s| s.parse().ok()).unwrap_or(5);
    let debug = !args.iter().any(|a| a == "--no-debug");
    let (gb, names) = replay::load_gb();
    let scenarios: Vec<_> = names
        .iter()
        .filter(|n| n.as_str() != "nan_pose")
        .map(|n| replay::load_scenario(n, &gb))
        .collect();
    println!("debug snapshots: {debug}");
    let mut all: Vec<Vec<f64>> = vec![Vec::new(); repeats];
    for sc in &scenarios {
        let mut line = format!("{:22}", sc.name);
        for (r, bucket) in all.iter_mut().enumerate() {
            let (mut sm, _) = sc.build();
            sm.debug_snapshots = debug;
            let mut t = Vec::with_capacity(sc.ticks.len());
            for tick in &sc.ticks {
                sc.apply(&mut sm, tick);
                let t0 = Instant::now();
                let out = sm.step(tick.now).expect("step");
                std::hint::black_box(out);
                t.push(t0.elapsed().as_nanos() as f64 / 1e3);
            }
            bucket.extend_from_slice(&t);
            t.sort_by(f64::total_cmp);
            if r == 0 {
                line += &format!(" ticks {:6}", t.len());
            }
            line += &format!(" | p50 {:6.2} p99 {:6.2}", pct(&t, 50.0), pct(&t, 99.0));
        }
        println!("{line}");
    }
    for (r, a) in all.iter_mut().enumerate() {
        let mean = a.iter().sum::<f64>() / a.len() as f64;
        a.sort_by(f64::total_cmp);
        println!(
            "ALL run {r}: ticks {} mean {:.2} p50 {:.2} p99 {:.2} max {:.2} us",
            a.len(),
            mean,
            pct(a, 50.0),
            pct(a, 99.0),
            a[a.len() - 1]
        );
    }
}
