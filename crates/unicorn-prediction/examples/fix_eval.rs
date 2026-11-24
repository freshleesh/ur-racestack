//! Prediction error against the scripted opponent's true speed and `d`, on the recorded pipeline
//! inputs (`baseline/fixtures/prediction_pipeline.json`), with each fix flag off and on.
//!
//!     CARGO_TARGET_DIR=target/unicorn-prediction cargo run --release -p unicorn-prediction --example fix_eval
//!
//! The truth is the formula that generated the data in `baseline/gen_unicorn_prediction_fixtures.py`:
//! `scale * vx(s)` and `0.12 sin(6 pi s / L) + 0.05 sin(14 pi s / L)`. It leaves out that script's
//! scripted excursions, so a fit that follows an excursion counts as error here.

use serde_json::Value;
use std::path::PathBuf;
use unicorn_core::msgs::{Obstacle, OpponentTrajectory, ProjOppTraj};
use unicorn_core::GlobalWaypoints;
use unicorn_prediction::gaussian_process_opp_traj::{GpOppTrajNode, Params as GpParams};
use unicorn_prediction::interp::np_interp;
use unicorn_prediction::opponent_trajectory::{OpponentTrajectoryNode, Params};
use unicorn_prediction::ObstacleArray;

fn f1(v: &Value) -> f64 {
    v.as_f64().unwrap_or(f64::NAN)
}

fn obstacles(tick: &Value) -> ObstacleArray {
    let obstacles = tick["obs"]
        .as_array()
        .unwrap()
        .iter()
        .map(|o| Obstacle {
            id: o[0].as_i64().unwrap() as i32,
            s_start: f1(&o[1]),
            s_center: f1(&o[2]),
            d_center: f1(&o[3]),
            vs: f1(&o[4]),
            vd: f1(&o[5]),
            is_static: o[6].as_bool().unwrap(),
            is_visible: o[7].as_bool().unwrap(),
            s_var: f1(&o[8]),
            d_var: f1(&o[9]),
            vs_var: f1(&o[10]),
            vd_var: f1(&o[11]),
            size: f1(&o[12]),
            ..Obstacle::default()
        })
        .collect();
    ObstacleArray {
        stamp: f1(&tick["stamp"]),
        obstacles,
    }
}

#[derive(Default, Clone)]
struct Score {
    vs_sq: f64,
    vs_max: f64,
    vs_n: usize,
    d_sq: f64,
    d_max: f64,
    d_n: usize,
    rejected: usize,
    updates: usize,
    n_train: usize,
    zero_vs: usize,
    final_lap: f64,
    gp_errors: usize,
}

fn main() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let wp = GlobalWaypoints::load(
        root.join("../unicorn-racing-stack/stack_master/maps/f/global_waypoints.json"),
    )
    .unwrap();
    let s: Vec<f64> = wp.iqp.iter().map(|w| w.s_m).collect();
    let vx: Vec<f64> = wp.iqp.iter().map(|w| w.vx_mps).collect();
    let l = *s.last().unwrap();
    let g: Value = serde_json::from_slice(
        &std::fs::read(root.join("baseline/fixtures/prediction_pipeline.json")).unwrap(),
    )
    .unwrap();
    let tp = std::f64::consts::TAU;
    let top = vx.iter().cloned().fold(f64::MIN, f64::max);
    let settings: [(&str, GpParams, bool); 6] = [
        ("all off", GpParams::default(), false),
        (
            "fix_gp_sanity",
            GpParams {
                fix_gp_sanity: true,
                ..GpParams::default()
            },
            false,
        ),
        (
            "fix_gp_var_align",
            GpParams {
                fix_gp_var_align: true,
                ..GpParams::default()
            },
            false,
        ),
        (
            "fix_gp_prune",
            GpParams {
                fix_gp_prune: true,
                ..GpParams::default()
            },
            false,
        ),
        ("fix_lap_count_gap", GpParams::default(), true),
        (
            "all on",
            GpParams {
                fix_gp_sanity: true,
                fix_gp_var_align: true,
                fix_gp_prune: true,
            },
            true,
        ),
    ];
    let scenarios = g["scenarios"].as_array().unwrap();
    println!("Whole-lap trajectories only, every waypoint. RMSE and max error over waypoints that have an estimate ('points').");
    println!(
        "{:18} {:18} {:>7} {:>7} {:>8} {:>8} {:>6} {:>7} {:>6} {:>6}",
        "scenario",
        "setting",
        "vs rmse",
        "vs max",
        "d rmse",
        "d max",
        "rej",
        "zero vs",
        "laps",
        "points"
    );
    let mut totals = vec![Score::default(); settings.len()];
    for sc in scenarios {
        let name = sc["name"].as_str().unwrap();
        let scale = match name {
            "dirty" => 0.9,
            "sparse_fast" => 2.0,
            _ => 0.8,
        };
        for (si, (label, gp_params, lap_fix)) in settings.iter().enumerate() {
            let params = Params {
                fix_lap_count_gap: *lap_fix,
                ..Params::default()
            };
            let mut coll = OpponentTrajectoryNode::new(&wp.iqp, params).unwrap();
            let mut gp = GpOppTrajNode::with_params(&wp.iqp, *gp_params).unwrap();
            let mut score = Score::default();
            let mut pending: Vec<ProjOppTraj> = Vec::new();
            let mut pending_traj: Vec<OpponentTrajectory> = Vec::new();
            let mut last: Option<OpponentTrajectory> = None;
            let mut feed = |pending: &mut Vec<ProjOppTraj>,
                            pending_traj: &mut Vec<OpponentTrajectory>,
                            score: &mut Score| {
                for m in pending.drain(..) {
                    score.zero_vs += m.detections.iter().skip(1).filter(|p| p.vs == 0.0).count();
                    score.final_lap = m.lapcount;
                    match gp.on_proj_opp_traj(&m) {
                        Ok(out) => {
                            for u in gp.last_updates() {
                                score.updates += 1;
                                score.n_train += u.n_train;
                                score.rejected +=
                                    usize::from(u.vs_rejected) + usize::from(u.d_rejected);
                                if u.vs_rejected {
                                    println!(
                                        "    {name} {label}: rejected vs fit, n={}, predicted [{:.2}, {:.2}], true top speed {:.2}",
                                        u.n_train, u.vs_pred_range.0, u.vs_pred_range.1, scale * top
                                    );
                                }
                            }
                            for t in out {
                                if t.lap_count >= 1.0 {
                                    let st: Vec<f64> = t.oppwpnts.iter().map(|w| w.s_m).collect();
                                    let v = np_interp(&st, &s, &vx).unwrap();
                                    for (w, v) in t.oppwpnts.iter().zip(&v) {
                                        let (ev, ed) = (
                                            w.proj_vs_mps - scale * v,
                                            w.d_m
                                                - (0.12 * (tp * w.s_m / l * 3.0).sin()
                                                    + 0.05 * (tp * w.s_m / l * 7.0).sin()),
                                        );
                                        // A waypoint still at the initial 100 m/s has no estimate yet.
                                        if w.proj_vs_mps != 100.0 {
                                            score.vs_sq += ev * ev;
                                            score.vs_max = score.vs_max.max(ev.abs());
                                            score.vs_n += 1;
                                            score.d_sq += ed * ed;
                                            score.d_max = score.d_max.max(ed.abs());
                                            score.d_n += 1;
                                        }
                                    }
                                }
                                pending_traj.push(t);
                            }
                        }
                        Err(_) => score.gp_errors += 1,
                    }
                }
            };
            for tick in sc["ticks"].as_array().unwrap() {
                feed(&mut pending, &mut pending_traj, &mut score);
                for t in pending_traj.drain(..) {
                    coll.on_opponent_trajectory(&t);
                    last = Some(t);
                }
                if tick["inject"].as_bool().unwrap() {
                    if let Some(t) = &last {
                        coll.on_opponent_trajectory(t);
                    }
                }
                coll.on_state_machine(tick["state"].as_str().unwrap());
                coll.on_obstacles(obstacles(tick));
                let e: Vec<f64> = tick["ego"].as_array().unwrap().iter().map(f1).collect();
                coll.on_odom_frenet(e[0], e[1], e[2], e[3]);
                pending.extend(coll.step(f1(&tick["t"])));
            }
            feed(&mut pending, &mut pending_traj, &mut score);
            if score.vs_n > 0 {
                println!(
                    "{name:18} {label:18} {:7.3} {:7.3} {:8.4} {:8.4} {:>6} {:>7} {:6.3} {:>6}",
                    (score.vs_sq / score.vs_n as f64).sqrt(),
                    score.vs_max,
                    (score.d_sq / score.d_n as f64).sqrt(),
                    score.d_max,
                    score.rejected,
                    score.zero_vs,
                    score.final_lap,
                    score.vs_n
                );
            }
            let t = &mut totals[si];
            t.vs_sq += score.vs_sq;
            t.vs_n += score.vs_n;
            t.d_sq += score.d_sq;
            t.d_n += score.d_n;
            t.vs_max = t.vs_max.max(score.vs_max);
            t.d_max = t.d_max.max(score.d_max);
            t.rejected += score.rejected;
            t.zero_vs += score.zero_vs;
            t.gp_errors += score.gp_errors;
        }
    }
    println!("--- all scenarios");
    for ((label, _, _), t) in settings.iter().zip(&totals) {
        println!(
            "{label:18} vs rmse {:.3} max {:.3}  d rmse {:.4} max {:.4}  rejected {} zero-vs samples {} GP errors {}",
            (t.vs_sq / t.vs_n as f64).sqrt(),
            t.vs_max,
            (t.d_sq / t.d_n as f64).sqrt(),
            t.d_max,
            t.rejected,
            t.zero_vs,
            t.gp_errors
        );
    }
}
