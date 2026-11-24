//! Times one planning call of each planner on the inputs recorded in the fixture, the same ticks
//! as `baseline/gen_unicorn_overtake_fixtures.py --timing`.
//!
//! taskset -c 3 cargo run --release -p unicorn-overtake --example overtake_bench -- [repeats] [out.json]

#[path = "../tests/common/mod.rs"]
mod common;

use common::*;
use std::time::Instant;

fn stats(mut v: Vec<f64>) -> serde_json::Value {
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let n = v.len();
    serde_json::json!({
        "n": n,
        "mean_us": v.iter().sum::<f64>() / n as f64 * 1e6,
        "p50_us": v[n / 2] * 1e6,
        "p95_us": v[n * 95 / 100] * 1e6,
        "max_us": v[n - 1] * 1e6,
    })
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let repeats: usize = args.get(1).map_or(5, |v| v.parse().unwrap());
    let data = fixture();
    let wp = waypoints();
    let grid = occupancy();

    let mut sqp_runs = Vec::new();
    for _ in 0..repeats {
        let mut samples = Vec::new();
        for case in data["sqp"].as_array().unwrap() {
            let ticks = case["ticks"].as_array().unwrap();
            if !ticks.iter().any(|t| !t["out"]["solve"].is_null()) {
                continue;
            }
            let mut node = make_sqp(case, &wp.iqp);
            for t in ticks {
                apply_sqp_tick(&mut node, t);
                let t0 = Instant::now();
                let _ = std::hint::black_box(node.step(1000.0));
                samples.push(t0.elapsed().as_secs_f64());
            }
        }
        sqp_runs.push(stats(samples));
    }

    let mut lane_runs = Vec::new();
    for _ in 0..repeats {
        let mut samples = Vec::new();
        for case in data["lane"].as_array().unwrap() {
            let ticks = case["ticks"].as_array().unwrap();
            if !ticks.iter().any(|t| {
                t["out"]["evasion"]
                    .as_array()
                    .is_some_and(|a| !a.is_empty())
            }) {
                continue;
            }
            let mut node = make_lane(case, &wp, &grid);
            let mut clock = 1000.0;
            for t in ticks {
                let now = apply_lane_tick(&mut node, t, clock);
                clock += 0.05;
                let t0 = Instant::now();
                let _ = std::hint::black_box(node.step(now));
                samples.push(t0.elapsed().as_secs_f64());
            }
        }
        lane_runs.push(stats(samples));
    }

    let result = serde_json::json!({ "sqp": sqp_runs, "lane": lane_runs });
    let text = serde_json::to_string_pretty(&result).unwrap();
    println!("{text}");
    if let Some(path) = args.get(2) {
        std::fs::write(path, text).unwrap();
    }
}
