//! Per-tick CSV trace of one episode on any bench track (stack map, `f1tenth:<Name>`,
//! `gen:<Name>`), for debugging. Run with `NEXT_DEBUG=1` for unicorn-next internals.
//!
//! `next_trace <track> <driver spec> <seed> [scenario] [laps] [mu]`

use unicorn_bench::runner::run_episode_vs;
use unicorn_bench::{load_f1tenth, load_stack, load_stack_dir, BenchConfig, Scenario};
use unicorn_zoo::track::SpeedProfile;
use unicorn_zoo::DriverSpec;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    if a.len() < 4 {
        eprintln!("usage: next_trace <track> <driver spec> <seed> [scenario] [laps] [mu]");
        std::process::exit(2);
    }
    let t = &a[1];
    let track = if let Some(n) = t.strip_prefix("f1tenth:") {
        load_f1tenth(
            "zoo/cache/f1tenth_racetracks".as_ref(),
            n,
            SpeedProfile::default(),
        )
    } else if let Some(n) = t.strip_prefix("gen:") {
        load_stack_dir(&std::path::Path::new("zoo/cache/stack_maps").join(n), n)
    } else {
        load_stack("../unicorn-racing-stack".as_ref(), t)
    }
    .unwrap_or_else(|e| panic!("{e}"));
    let spec = DriverSpec::parse(&a[2]).unwrap_or_else(|e| panic!("{e}"));
    let seed: u64 = a[3].parse().expect("seed");
    // Scenario: as the bench CLI, or `chase:<rival spec>` / `lead:<rival spec>` (line
    // start, 4 m) and `gridchase:` / `gridlead:` (grid start).
    let arg = a.get(4).cloned().unwrap_or_default();
    let (sc, rival) = if let Some((kind, r)) = arg
        .split_once(':')
        .filter(|(k, _)| ["chase", "lead", "gridchase", "gridlead"].contains(k))
    {
        let ego_ahead = kind.ends_with("lead");
        let sc = if kind.starts_with("grid") {
            Scenario::Grid {
                gap: 0.8,
                lateral: 0.3,
                ego_ahead,
                clamp: true,
            }
        } else {
            Scenario::HeadToHead {
                gap: 4.0,
                ego_ahead,
            }
        };
        (
            sc,
            Some(DriverSpec::parse(r).unwrap_or_else(|e| panic!("{e}"))),
        )
    } else {
        (Scenario::parse(&arg).unwrap_or(Scenario::TimeTrial), None)
    };
    let mut cfg = BenchConfig {
        record_trace: true,
        ..Default::default()
    };
    if let Some(l) = a.get(5) {
        cfg.laps = l.parse().expect("laps");
    }
    if let Ok(ms) = std::env::var("CMD_DELAY_MS") {
        let ms: f64 = ms.parse().expect("delay ms");
        cfg.cmd_delay_steps = (ms / 1000.0 / cfg.sim.time_step).round() as usize;
    }
    if let Ok(ms) = std::env::var("CMD_JITTER_MS") {
        let ms: f64 = ms.parse().expect("jitter ms");
        cfg.cmd_delay_jitter_steps = (ms / 1000.0 / cfg.sim.time_step).round() as usize;
    }
    if let Ok(r) = std::env::var("RCS") {
        cfg.rcs = unicorn_bench::runner::Rcs::parse(&r, cfg.sim.time_step).expect("RCS");
        if cfg.rcs.steer_rate_scale > 0.0 {
            cfg.driver_vehicle = Some(cfg.sim.params);
            cfg.sim.params.sv_max *= cfg.rcs.steer_rate_scale;
            cfg.sim.params.sv_min *= cfg.rcs.steer_rate_scale;
            cfg.rcs.steer_rate_scale = 0.0;
        }
    }
    if let Ok(v) = std::env::var("START_S") {
        cfg.fixed_start_s = Some(v.parse().expect("START_S"));
    }
        if let Ok(t) = std::env::var("TRACE_TIMEOUT") {
        cfg.timeout_factor = t.parse().expect("timeout factor");
    }
    if let Some(mu) = a.get(6) {
        cfg.driver_vehicle = Some(cfg.sim.params);
        cfg.sim.params.mu = mu.parse().expect("mu");
    }
    if rival.is_some() && a.get(5).is_none() {
        cfg.laps = 3;
    }
    let rv = rival.as_ref().map(|r| ("rival", r));
    let r =
        run_episode_vs(&cfg, &spec, &a[2], sc, &track, seed, rv).unwrap_or_else(|e| panic!("{e}"));
    println!("t,x,y,v,steer,steer_cmd,speed_cmd,d,wall,state,detections");
    for (i, row) in r.trace.iter().enumerate() {
        let s: Vec<String> = row.iter().map(|v| format!("{v:.3}")).collect();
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
        let wall = track.map.distance_at(row[1], row[2]);
        println!("{},{wall:.3},{},{}", s.join(","), state, d.join(" "));
    }
    eprintln!(
        "completed {} crash {:?} laps {:?} obstacles {:?} race {:?} stats {:?}",
        r.completed, r.crash, r.lap_times_s, r.obstacles, r.race, r.driver_stats
    );
}
