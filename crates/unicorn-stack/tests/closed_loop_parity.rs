//! The Rust stack must drive the same path as the original Python controller and gym.
//! Regenerate the fixture with `baseline/run_closed_loop.py --golden`.

use serde_json::Value;
use std::path::PathBuf;
use unicorn_stack::timetrial::{run, Options};

const TOL: f64 = 1e-6;

#[test]
fn follows_the_python_trajectory() {
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let path = manifest.join("../../baseline/fixtures/closed_loop_golden.json");
    let golden: Value = serde_json::from_slice(&std::fs::read(&path).unwrap_or_else(|e| {
        panic!(
            "{}: {e}; run baseline/run_closed_loop.py --golden",
            path.display()
        )
    }))
    .unwrap();
    let trace = golden["trace"].as_array().unwrap();
    let last_k = trace.last().unwrap()["k"].as_u64().unwrap() as f64;

    let (_, ours) = run(&Options {
        stack_root: manifest.join("../../../unicorn-racing-stack"),
        map: golden["map"].as_str().unwrap().into(),
        duration: (last_k + 1.0) * 0.0125,
        speed_scale: golden["speed_scale"].as_f64().unwrap(),
        noise: false,
        record_trace: true,
    })
    .unwrap();

    assert_eq!(ours.len(), trace.len());
    let mut worst = 0.0f64;
    let mut top_speed = 0.0f64;
    for (a, b) in ours.iter().zip(trace) {
        assert_eq!(a.k as u64, b["k"].as_u64().unwrap());
        for (i, w) in b["state"].as_array().unwrap().iter().enumerate() {
            let err = (a.state[i] - w.as_f64().unwrap()).abs();
            worst = worst.max(err);
            assert!(err < TOL, "step {} state[{i}]: err {err:e}", a.k);
        }
        for (i, w) in b["cmd"].as_array().unwrap().iter().enumerate() {
            let err = (a.cmd[i] - w.as_f64().unwrap()).abs();
            assert!(err < TOL, "step {} cmd[{i}]: err {err:e}", a.k);
        }
        top_speed = top_speed.max(a.state[3]);
    }
    println!(
        "worst state error {worst:.2e} over {} samples, top speed {top_speed:.2} m/s",
        ours.len()
    );
    assert!(
        top_speed > 5.0,
        "the trace must exercise high-speed dynamics"
    );
}
