//! Compares the Rust simulator with fixtures recorded from the original `f110_gym`.
//! Regenerate with `baseline/gen_sim_fixtures.py`.

use serde_json::Value;
use std::path::PathBuf;
use std::sync::Arc;
use unicorn_sim::{GridMap, Integrator, Simulator, SimulatorConfig};

const STATE_TOL: f64 = 1e-9;
const SCAN_TOL: f64 = 1e-9;

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn floats(v: &Value) -> Vec<f64> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect()
}

#[test]
fn matches_original_gym() {
    let path = workspace().join("baseline/fixtures/sim_golden.json");
    let data: Value =
        serde_json::from_slice(&std::fs::read(&path).unwrap_or_else(|e| {
            panic!("{}: {e}; run baseline/gen_sim_fixtures.py", path.display())
        }))
        .unwrap();
    // The fixture names the map in the original stack; its data now lives in stack/ of this repository.
    let map_rel = data["map"].as_str().unwrap();
    let map_path = workspace().join(map_rel.replacen("unicorn-racing-stack/", "stack/", 1));
    let map = Arc::new(GridMap::load(map_path, Some(".png")).unwrap());

    for case in data["cases"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let cfg = SimulatorConfig {
            num_agents: 2,
            time_step: case["dt"].as_f64().unwrap(),
            num_beams: case["num_beams"].as_u64().unwrap() as usize,
            scan_noise_std: 0.0,
            integrator: match case["integrator"].as_str().unwrap() {
                "RK4" => Integrator::Rk4,
                _ => Integrator::Euler,
            },
            ..Default::default()
        };
        let mut sim = Simulator::new(cfg, map.clone());
        let poses: Vec<[f64; 3]> = case["poses"]
            .as_array()
            .unwrap()
            .iter()
            .map(|p| floats(p).try_into().unwrap())
            .collect();
        sim.reset(&poses);

        let (mut max_state, mut max_scan, mut scans_checked) = (0.0f64, 0.0f64, 0);
        for (k, frame) in case["frames"].as_array().unwrap().iter().enumerate() {
            let cmd: Vec<[f64; 2]> = frame["cmd"]
                .as_array()
                .unwrap()
                .iter()
                .map(|c| floats(c).try_into().unwrap())
                .collect();
            sim.step(&cmd);

            for (a, want) in frame["state"].as_array().unwrap().iter().enumerate() {
                for (i, w) in floats(want).iter().enumerate() {
                    let err = (sim.agents[a].state[i] - w).abs();
                    max_state = max_state.max(err);
                    assert!(
                        err < STATE_TOL,
                        "{name} frame {k} agent {a} state[{i}]: err {err:e}"
                    );
                }
            }
            let collisions = floats(&frame["collisions"]);
            for (a, c) in collisions.iter().enumerate() {
                assert_eq!(
                    sim.observation().collisions[a],
                    *c != 0.0,
                    "{name} frame {k} agent {a} collision"
                );
            }
            if let Some(scans) = frame.get("scans") {
                for (a, want) in scans.as_array().unwrap().iter().enumerate() {
                    for (i, w) in floats(want).iter().enumerate() {
                        let err = (sim.observation().scans[a][i] - w).abs();
                        max_scan = max_scan.max(err);
                        assert!(
                            err < SCAN_TOL,
                            "{name} frame {k} agent {a} beam {i}: err {err:e}"
                        );
                    }
                    scans_checked += 1;
                }
            }
        }
        println!("{name}: max state err {max_state:.2e}, max scan err {max_scan:.2e}, {scans_checked} scans compared");
    }
}
