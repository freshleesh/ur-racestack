//! `race --scenario NAME [--seed N | --seeds A..B] [--jobs N] [--duration S] [--fixes a,b|all|none] [--no-noise] [--box-noise STD] [--placement-jitter M]
//!       [--ot-planner lane_change|sqp] [--ot-flag SECTOR[:END]]... [--sector-scaling X] [--only-ftg SECTOR]...
//!       [--opp-speed-scale X] [--opp-s S] [--ego-s S] [--static S:D]... [--out FILE]
//!       [--trace FILE.csv] [--stack-root PATH] [--map M] [--list]`
//!
//! One seed prints the full JSON. Several seeds print the distribution and every run's outcome.

use std::path::PathBuf;
use std::process::ExitCode;
use unicorn_stack::race::scenario::parse_fixes;
use unicorn_stack::race::{
    distribution, run_seeds, OtPlanner, OtSectorOverride, RaceConfig, SCENARIOS,
};

fn parse_seeds(v: &str) -> Vec<u64> {
    if let Some((a, b)) = v.split_once("..") {
        let (a, b): (u64, u64) = (
            a.parse().expect("seed range"),
            b.parse().expect("seed range"),
        );
        (a..b).collect()
    } else {
        v.split(',').map(|s| s.parse().expect("seed")).collect()
    }
}

fn main() -> ExitCode {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../unicorn-racing-stack");
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|a| a == "--list") {
        println!("{}", SCENARIOS.join("\n"));
        return ExitCode::SUCCESS;
    }
    let scenario = args
        .iter()
        .position(|a| a == "--scenario")
        .and_then(|i| args.get(i + 1))
        .cloned()
        .unwrap_or_else(|| "timetrial".into());
    let Some(mut cfg) = RaceConfig::preset(&scenario, root) else {
        eprintln!("unknown scenario {scenario}; --list shows them");
        return ExitCode::from(2);
    };
    let mut seeds = vec![cfg.seed];
    let (mut jobs, mut out_path, mut trace_path) = (1usize, None, None);
    let mut it = args.into_iter();
    while let Some(arg) = it.next() {
        let mut value = || it.next().unwrap_or_else(|| panic!("{arg} needs a value"));
        match arg.as_str() {
            "--scenario" => {
                value();
            }
            "--seed" | "--seeds" => seeds = parse_seeds(&value()),
            "--jobs" => jobs = value().parse().expect("--jobs"),
            "--duration" => cfg.duration_s = value().parse().expect("--duration"),
            "--no-noise" => cfg.noise = false,
            "--map" => cfg.map = value(),
            "--stack-root" => cfg.stack_root = value().into(),
            "--out" => out_path = Some(value()),
            "--trace" => {
                trace_path = Some(value());
                cfg.record_trace = true;
            }
            "--ot-planner" => {
                cfg.ot_planner = match value().as_str() {
                    "sqp" => OtPlanner::Sqp,
                    _ => OtPlanner::LaneChange,
                }
            }
            "--ot-flag" => {
                let v = value();
                let (i, end) = match v.split_once(':') {
                    Some((i, e)) => (i.to_string(), Some(e.parse().expect("--ot-flag end"))),
                    None => (v, None),
                };
                cfg.ot_sector_overrides.push(OtSectorOverride {
                    index: i.parse().expect("--ot-flag sector"),
                    ot_flag: true,
                    end,
                });
            }
            "--fixes" => match parse_fixes(&value()) {
                Ok(f) => cfg.fixes = f,
                Err(e) => {
                    eprintln!("{e}");
                    return ExitCode::from(2);
                }
            },
            "--l1-brake-rate" => cfg.l1_brake_rate_limit = Some(value().parse().expect("number")),
            "--l1-lat-accel" => cfg.l1_lat_accel_limit = Some(value().parse().expect("number")),
            "--l1-lookahead-time" => {
                cfg.l1_min_lookahead_time = Some(value().parse().expect("number"))
            }
            "--cmd-delay-ms" => {
                let ms: f64 = value().parse().expect("--cmd-delay-ms");
                cfg.cmd_delay_us = ((ms * 1000.0 / 2500.0).round() as u64) * 2500;
            }
            "--opp-lookahead" => cfg.opp_lookahead = Some(value().parse().expect("number")),
            "--box-noise" => cfg.box_noise_std = value().parse().expect("--box-noise"),
            "--placement-jitter" => {
                cfg.placement_jitter_m = value().parse().expect("--placement-jitter")
            }
            "--only-ftg" => cfg
                .only_ftg_sectors
                .push(value().parse().expect("--only-ftg")),
            "--sector-scaling" => {
                cfg.sector_scaling = Some(value().parse().expect("--sector-scaling"))
            }
            "--opp-speed-scale" => {
                let x = value().parse().expect("--opp-speed-scale");
                if let Some(o) = &mut cfg.opponent {
                    o.speed_scale = x;
                }
            }
            "--opp-s" => {
                let x = value().parse().expect("--opp-s");
                if let Some(o) = &mut cfg.opponent {
                    o.s = x;
                }
            }
            "--ego-s" => cfg.ego_start.s = value().parse().expect("--ego-s"),
            "--static" => {
                let v = value();
                let (s, d) = v.split_once(':').expect("--static S:D");
                cfg.static_obstacles.push((
                    s.parse().expect("--static s"),
                    d.parse().expect("--static d"),
                ));
            }
            other => {
                eprintln!("unknown argument: {other}");
                return ExitCode::from(2);
            }
        }
    }
    let results = run_seeds(&cfg, &seeds, jobs);
    let mut ok = Vec::new();
    for r in results {
        match r {
            Ok(x) => ok.push(x),
            Err(e) => {
                eprintln!("run failed: {e}");
                return ExitCode::FAILURE;
            }
        }
    }
    if let Some(path) = trace_path {
        let mut text = String::from(
            "t,x,y,s,d,vs,yaw,heading_err,cmd_speed,cmd_steer,state,local_first_s,local_first_v,opp_s,opp_d,opp_v,rel,n_tracked,steer_actual,yaw_rate,slip,l1_distance,curv_wp,local_kappa_max,src,lat_err_wp,ay_kin\n",
        );
        for r in &ok[0].trace {
            text += &format!(
                "{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{},{:.4},{:.4},{:.4},{:.3},{:.3},{:.3},{},{:.3},{:.2}\n",
                r.t, r.x, r.y, r.s, r.d, r.vs, r.yaw, r.heading_err, r.cmd_speed, r.cmd_steer,
                r.state, r.local_first_s, r.local_first_v, r.opp_s, r.opp_d, r.opp_v, r.rel, r.n_tracked, r.steer_actual, r.yaw_rate, r.slip, r.l1_distance, r.curv_wp, r.local_kappa_max, r.src, r.lat_err_wp, r.ay_kin
            );
        }
        if let Err(e) = std::fs::write(&path, text) {
            eprintln!("cannot write {path}: {e}");
        }
    }
    let text = if ok.len() == 1 {
        serde_json::to_string_pretty(&ok[0]).expect("plain data")
    } else {
        let outcomes: Vec<_> = ok.iter().map(|r| &r.outcome).collect();
        serde_json::to_string_pretty(&serde_json::json!({
            "scenario": scenario,
            "seeds": seeds,
            "distribution": distribution(&outcomes),
            "runs": ok,
        }))
        .expect("plain data")
    };
    match out_path {
        Some(p) => {
            if let Err(e) = std::fs::write(&p, &text) {
                eprintln!("cannot write {p}: {e}");
                return ExitCode::FAILURE;
            }
        }
        None => println!("{text}"),
    }
    ExitCode::SUCCESS
}
