//! Per-tick timing on the inputs that `baseline/gen_perception_fixtures.py` leaves behind.
//! `bench_perception detect <repeats>` or `bench_perception tracker <repeats>`; prints JSON.
//! Counterparts: `detect_harness <case> <out> <repeats>` and `baseline/bench_perception.py`.

#[path = "../tests/scenarios.rs"]
mod scenarios;

use serde_json::{json, Value};
use std::hint::black_box;
use std::time::Instant;
use unicorn_core::msgs::{LaserScan, Obstacle};
use unicorn_perception::detect::{Detect, DetectParams, Transform};
use unicorn_perception::tracking::{StaticDynamic, TrackerParams};
use unicorn_perception::GridFilter;

fn stats(mut v: Vec<f64>) -> Value {
    let mean = v.iter().sum::<f64>() / v.len() as f64;
    v.sort_by(f64::total_cmp);
    let pct = |q: f64| v[(q * (v.len() - 1) as f64) as usize];
    json!({"ticks": v.len(), "mean_ns": mean.round(), "p50_ns": pct(0.5), "p99_ns": pct(0.99), "max_ns": pct(1.0)})
}

fn main() {
    let mode = std::env::args().nth(1).expect("mode: detect | tracker");
    let repeats: usize = std::env::args()
        .nth(2)
        .and_then(|a| a.parse().ok())
        .unwrap_or(10);
    let root = scenarios::workspace();
    let build = root.join("target/unicorn-perception/harness");
    let meta: Value = serde_json::from_slice(
        &std::fs::read(build.join("perception_scans.json")).expect("run the generator"),
    )
    .unwrap();
    let raw = std::fs::read(build.join("perception_scans.bin")).expect("run the generator");
    let scans: Vec<f64> = raw
        .as_chunks::<4>()
        .0
        .iter()
        .map(|b| f32::from_le_bytes(*b) as f64)
        .collect();
    let n = meta["num_beams"].as_u64().unwrap() as usize;
    let params_file =
        root.join("../unicorn-racing-stack/stack_master/config/opponent_tracker_params.yaml");
    let wpnts = scenarios::raceline();

    if mode == "detect" {
        let dir = scenarios::map_dir();
        let grid = GridFilter::load_map_from_yaml(dir.join("f.yaml"), dir.join("f.png")).unwrap();
        let mut det = Detect::new(DetectParams::from_yaml(&params_file).unwrap(), grid);
        det.path_cb(&wpnts).unwrap();
        let mut ticks: Vec<(LaserScan, Transform)> = Vec::new();
        for s in meta["scenarios"].as_array().unwrap() {
            let offset = s["offset"].as_u64().unwrap() as usize;
            for (k, tf) in s["tf"].as_array().unwrap().iter().enumerate() {
                let tf: Vec<f64> = tf
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|v| v.as_f64().unwrap())
                    .collect();
                ticks.push((
                    LaserScan {
                        angle_min: meta["angle_min"].as_f64().unwrap(),
                        angle_increment: meta["angle_increment"].as_f64().unwrap(),
                        ranges: scans[offset + k * n..offset + (k + 1) * n].to_vec(),
                        ..Default::default()
                    },
                    Transform {
                        translation: [tf[0], tf[1], tf[2]],
                        rotation: [tf[3], tf[4], tf[5], tf[6]],
                    },
                ));
            }
        }
        let (mut total, mut cluster, mut fit) = (Vec::new(), Vec::new(), Vec::new());
        for _ in 0..repeats {
            for (scan, tf) in &ticks {
                let t0 = Instant::now();
                det.clustering(scan, Some(tf));
                let t1 = Instant::now();
                det.fitting_l_shape();
                let t2 = Instant::now();
                det.check_obstacles();
                det.publish_obstacles_message();
                let t3 = Instant::now();
                black_box(det.output());
                total.push((t3 - t0).as_nanos() as f64);
                cluster.push((t1 - t0).as_nanos() as f64);
                fit.push((t2 - t1).as_nanos() as f64);
            }
        }
        let mean = |v: &[f64]| (v.iter().sum::<f64>() / v.len() as f64).round();
        let mut out = stats(total);
        out["cluster_mean_ns"] = json!(mean(&cluster));
        out["fit_mean_ns"] = json!(mean(&fit));
        println!("{out}");
    } else {
        let detect: Value = serde_json::from_slice(
            &std::fs::read(root.join("baseline/fixtures/perception_detect_golden.json"))
                .expect("fixture"),
        )
        .unwrap();
        let params = TrackerParams::from_yaml(&params_file).unwrap();
        let mut times = Vec::new();
        for _ in 0..repeats {
            for s in meta["scenarios"].as_array().unwrap() {
                let name = s["name"].as_str().unwrap();
                let det = detect["scenarios"][name]["ticks"].as_array().unwrap();
                let offset = s["offset"].as_u64().unwrap() as usize;
                let car = s["car"].as_array().unwrap();
                let mut t = StaticDynamic::new(params.clone());
                t.path_callback(&wpnts).unwrap();
                for k in 0..det.len() {
                    let obs: Vec<Obstacle> = det[k]["obstacles"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .map(|o| Obstacle {
                            s_center: o[5].as_f64().unwrap(),
                            d_center: o[6].as_f64().unwrap(),
                            size: o[7].as_f64().unwrap(),
                            ..Default::default()
                        })
                        .collect();
                    t.obstacle_callback(k as f64, &obs);
                    let c = car[k].as_array().unwrap();
                    let v = |i: usize| c[i].as_f64().unwrap();
                    t.car_state_callback(v(0));
                    t.car_state_glob_callback(v(1), v(2), v(3));
                    t.scans_callback(&scans[offset + k * n..offset + (k + 1) * n]);
                    let t0 = Instant::now();
                    t.opponents_predict();
                    t.update();
                    t.publish_obstacles();
                    times.push(t0.elapsed().as_nanos() as f64);
                    black_box(t.output());
                }
            }
        }
        println!("{}", stats(times));
    }
}
