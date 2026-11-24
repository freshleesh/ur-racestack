//! Prints a per-tick trace of one episode as CSV, for debugging a driver.
//!
//! `cargo run --release -p unicorn-bench --example trace_episode -- <stack_root> <map> <driver spec> <seed> [scenario]`

use unicorn_bench::{load_stack, run_episode, BenchConfig, Scenario};
use unicorn_zoo::DriverSpec;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    if a.len() < 5 {
        eprintln!("usage: trace_episode <stack_root> <map> <driver spec> <seed> [scenario]");
        std::process::exit(2);
    }
    // `<stack_root>` may also be a generated map folder (zoo/make_stack_maps.sh) given as `gen:<dir>`.
    let track = match a[1].strip_prefix("gen:") {
        Some(dir) => unicorn_bench::load_stack_dir(std::path::Path::new(dir), &a[2]),
        None => load_stack(a[1].as_ref(), &a[2]),
    }
    .unwrap_or_else(|e| panic!("{e}"));
    let spec = DriverSpec::parse(&a[3]).unwrap_or_else(|e| panic!("{e}"));
    let seed: u64 = a[4].parse().expect("seed");
    let sc = a
        .get(5)
        .and_then(|s| Scenario::parse(s))
        .unwrap_or(Scenario::TimeTrial);
    let cfg = BenchConfig {
        record_trace: true,
        ..Default::default()
    };
    let r = run_episode(&cfg, &spec, &a[3], sc, &track, seed).unwrap_or_else(|e| panic!("{e}"));
    println!("t,x,y,v,steer,steer_cmd,speed_cmd,d,state,detections");
    for (i, row) in r.trace.iter().enumerate() {
        let s: Vec<String> = row.iter().map(|v| format!("{v:.4}")).collect();
        let (state, dets) = r.trace_detail.get(i).cloned().unwrap_or_default();
        let d: Vec<String> = dets
            .iter()
            .map(|o| {
                format!(
                    "{}@{:.1}/{:.2}{}",
                    o[0],
                    o[1],
                    o[2],
                    if o[3] > 0.5 { "S" } else { "D" }
                )
            })
            .collect();
        println!("{},{},{}", s.join(","), state, d.join(" "));
    }
    eprintln!(
        "completed {} crash {:?} laps {:?}",
        r.completed, r.crash, r.lap_times_s
    );
}
