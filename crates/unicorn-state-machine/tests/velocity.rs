//! `GlobalplanVelocity` against every `calc_vel_profile` call recorded from the original.

#[path = "../examples/replay/mod.rs"]
mod replay;

use replay::{load_json, num, stack_dir};
use unicorn_state_machine::{GlobalplanVelocity, VelProfileRequest, VelocityPlanner};

const TOL: f64 = 1e-9;

#[test]
fn matches_recorded_calc_vel_profile() {
    let cfg = stack_dir().join("stack_master/config/CAR");
    let mut planner = GlobalplanVelocity::load(&cfg).unwrap();
    let names = load_json("common.json")["scenarios"].clone();
    let list =
        |v: &serde_json::Value| -> Vec<f64> { v.as_array().unwrap().iter().map(num).collect() };
    let (mut calls, mut worst) = (0usize, 0.0f64);
    let mut out = Vec::new();
    for name in names.as_array().unwrap() {
        let doc = load_json(&format!("{}.json", name.as_str().unwrap()));
        let table = doc["vel_table"].as_array().unwrap();
        for call in doc["vel_calls"].as_array().unwrap() {
            let rec = &table[call[4].as_u64().unwrap() as usize];
            let (kappa, el, want) = (list(&rec["kappa"]), list(&rec["el"]), list(&rec["vx"]));
            out.clear();
            planner
                .calc_vel_profile(
                    &VelProfileRequest {
                        kappa: &kappa,
                        el_lengths: &el,
                        v_start: num(&call[1]),
                        v_end: num(&call[2]),
                        safety_factor: num(&call[3]),
                    },
                    &mut out,
                )
                .unwrap();
            assert_eq!(out.len(), want.len());
            for (a, b) in out.iter().zip(&want) {
                worst = worst.max((a - b).abs());
            }
            calls += 1;
        }
    }
    println!("{calls} recorded calls, max |vx error| {worst:.3e} m/s");
    assert!(calls > 500, "only {calls} calls");
    assert!(worst <= TOL, "max |vx error| {worst}");
}
