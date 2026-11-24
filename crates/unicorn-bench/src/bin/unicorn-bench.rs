//! `unicorn-bench`: run (driver × scenario × track × seed) episodes and write
//! `records.jsonl`, `summary.csv`, `summary.md` and `leaderboard.html`.

use clap::Parser;
use serde_json::json;
use std::path::PathBuf;
use std::process::ExitCode;
use unicorn_bench::report::{
    h2h_markdown, html, markdown, summarise, summarise_h2h, write_csv, write_jsonl,
};
use unicorn_bench::runner::run_episode_vs;
use unicorn_bench::{
    load_f1tenth, load_stack, load_stack_dir, BenchConfig, RunRecord, Scenario, Track,
};
use unicorn_zoo::track::SpeedProfile;
use unicorn_zoo::{DriverSpec, DRIVER_NAMES};
use unicorn_zoo_stack::STACK_DRIVER_NAMES;

#[derive(Parser, Debug)]
#[command(about = "Benchmark unicorn-zoo drivers on unicorn-sim")]
struct Args {
    /// Comma-separated driver names (no parameters). Use --driver for parameters.
    #[arg(
        long,
        default_value = "map,pp,stanley,mppi,ftg,gap_follow,wall_follow,disparity"
    )]
    drivers: String,
    /// Extra driver, `name` or `name:{json}`; repeatable.
    #[arg(long = "driver")]
    driver: Vec<String>,
    /// Comma-separated scenarios: tt, static, static:<n>, opp:<k> (or opp0.5).
    #[arg(long, default_value = "tt,static,opp0.5,opp0.7,opp0.9")]
    scenarios: String,
    /// Head-to-head: driver labels (from --drivers/--driver) separated by `;` (labels may
    /// contain commas). Every unordered pair races once per seed with each car leading.
    #[arg(long, default_value = "")]
    h2h: String,
    /// Head-to-head start gap along the raceline [m].
    #[arg(long, default_value_t = 4.0)]
    h2h_gap: f64,
    /// Head-to-head start: `line` (both on the raceline, the leader `--h2h-gap` ahead) or
    /// `grid` (staggered: the leader `--h2h-gap` ahead and 0.3 m left, the follower 0.3 m
    /// right, clamped to the track width; ids `grid2_*`), or `grid_v1` (unclamped, the
    /// first version; ids `grid_*`).
    #[arg(long, default_value = "line")]
    h2h_start: String,
    /// Laps per head-to-head race.
    #[arg(long, default_value_t = 3)]
    h2h_laps: usize,
    /// Laps for slow-opponent scenarios. The stack waits about one lap of opponent
    /// observation before it plans a pass, so one lap cannot show its overtaking.
    #[arg(long, default_value_t = 3)]
    opp_laps: usize,
    /// Comma-separated tracks: stack map names, or `f1tenth:<Name>`.
    #[arg(long, default_value = "f")]
    tracks: String,
    /// Path of the unicorn-racing-stack checkout (read only).
    #[arg(long, default_value = "../unicorn-racing-stack")]
    stack_root: PathBuf,
    /// Cache filled by zoo/fetch_tracks.sh.
    #[arg(long, default_value = "zoo/cache/f1tenth_racetracks")]
    f1tenth_dir: PathBuf,
    #[arg(long, default_value_t = 10)]
    seeds: u64,
    #[arg(long, default_value_t = 0)]
    seed_base: u64,
    #[arg(long, default_value_t = 1)]
    laps: usize,
    /// Episode worker threads. Keep threads + rollout_threads at 8 or less on shared machines.
    #[arg(long, default_value_t = 4)]
    threads: usize,
    /// Rayon threads for in-driver parallelism (MPPI rollouts). Episodes run on plain
    /// threads, so a driver waiting on its rollouts never picks up another episode.
    #[arg(long, default_value_t = 4)]
    rollout_threads: usize,
    #[arg(long, default_value_t = 50.0)]
    ctrl_hz: f64,
    #[arg(long, default_value_t = 0.01)]
    sim_dt: f64,
    #[arg(long, default_value_t = 0.01)]
    scan_noise: f64,
    /// The stack's 2160 beams by default (the ABD+KF tracker assumes them).
    #[arg(long, default_value_t = 2160)]
    beams: usize,
    /// Speed profile for centreline tracks: `const:<v>` or `curv:<v_max>,<a_lat>,<a_acc>,<a_dec>`.
    #[arg(long, default_value = "curv:8.0,4.5,4.5,5.0")]
    csv_profile: String,
    #[arg(long, default_value = "results/zoo/stage1")]
    out: PathBuf,
    /// Tire friction μ of the simulated cars (default: the sim's 1.0489). Drivers keep the
    /// nominal parameters.
    #[arg(long)]
    mu: Option<f64>,
    /// Extra Gaussian noise on the scan the drivers see [m]. Unlike --scan-noise it does
    /// not reach the sim's TTC collision check.
    #[arg(long, default_value_t = 0.0)]
    obs_noise: f64,
    /// Actuation delay added between driver and sim [ms], rounded to physics steps.
    #[arg(long, default_value_t = 0.0)]
    cmd_delay_ms: f64,
    /// Extra random actuation delay per command, uniform in [0, this] ms (rounded to physics
    /// steps), on top of --cmd-delay-ms: live-like timing jitter.
    #[arg(long, default_value_t = 0.0)]
    cmd_delay_jitter_ms: f64,
    /// The drivers see the scan from this many ms ago (stamped so) with the current pose:
    /// live-like scan/pose time skew.
    #[arg(long, default_value_t = 0.0)]
    scan_skew_ms: f64,
    /// Real-car stress perturbations of the ego, `key=value,...` (see `runner::Rcs::parse`).
    /// The drivers keep the nominal vehicle parameters.
    #[arg(long, default_value = "")]
    rcs: String,
    /// Write a UR Pitwall replay file (JSON lines) per episode into this directory.
    #[arg(long)]
    pitwall_dir: Option<PathBuf>,
    /// Folder of generated stack maps for `gen:<Name>` tracks (zoo/make_stack_maps.sh).
    #[arg(long, default_value = "zoo/cache/stack_maps")]
    gen_dir: PathBuf,
}

fn parse_profile(s: &str) -> Option<SpeedProfile> {
    if let Some(v) = s.strip_prefix("const:") {
        return v.parse().ok().map(|v| SpeedProfile::Constant { v });
    }
    let v: Vec<f64> = s
        .strip_prefix("curv:")?
        .split(',')
        .map(|x| x.parse().ok())
        .collect::<Option<_>>()?;
    (v.len() == 4).then(|| SpeedProfile::CurvatureLimited {
        v_max: v[0],
        a_lat: v[1],
        a_acc: v[2],
        a_dec: v[3],
    })
}

fn main() -> ExitCode {
    let a = Args::parse();
    let threads = a.threads.clamp(1, 64);
    let rollout_threads = a.rollout_threads.clamp(1, 64);
    if rayon::ThreadPoolBuilder::new()
        .num_threads(rollout_threads)
        .build_global()
        .is_err()
    {
        eprintln!("cannot configure the rollout thread pool");
        return ExitCode::FAILURE;
    }
    let Some(profile) = parse_profile(&a.csv_profile) else {
        eprintln!("bad --csv-profile {:?}", a.csv_profile);
        return ExitCode::FAILURE;
    };

    let mut specs: Vec<(String, DriverSpec)> = Vec::new();
    for n in a
        .drivers
        .split(',')
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        if !DRIVER_NAMES.contains(&n)
            && !STACK_DRIVER_NAMES.contains(&n)
            && !unicorn_zoo_learn::LEARNED_DRIVER_NAMES.contains(&n)
            && !unicorn_next::NEXT_DRIVER_NAMES.contains(&n)
        {
            eprintln!(
                "unknown driver {n:?}; known: {}, {}",
                DRIVER_NAMES.join(", "),
                STACK_DRIVER_NAMES.join(", ")
            );
            return ExitCode::FAILURE;
        }
        specs.push((n.to_string(), DriverSpec::parse(n).expect("plain name")));
    }
    for d in &a.driver {
        match DriverSpec::parse(d) {
            Ok(s) => specs.push((d.clone(), s)),
            Err(e) => {
                eprintln!("{e}");
                return ExitCode::FAILURE;
            }
        }
    }
    let mut scenarios = Vec::new();
    for s in a
        .scenarios
        .split(',')
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        match Scenario::parse(s) {
            Some(sc) => scenarios.push(sc),
            None => {
                eprintln!("unknown scenario {s:?}");
                return ExitCode::FAILURE;
            }
        }
    }
    let mut tracks: Vec<Track> = Vec::new();
    for t in a.tracks.split(',').map(str::trim).filter(|s| !s.is_empty()) {
        let r = if let Some(name) = t.strip_prefix("f1tenth:") {
            load_f1tenth(&a.f1tenth_dir, name, profile)
        } else if let Some(name) = t.strip_prefix("gen:") {
            load_stack_dir(&a.gen_dir.join(name), name)
        } else {
            load_stack(&a.stack_root, t)
        };
        match r {
            Ok(tr) => {
                eprintln!(
                    "track {}: {:.1} m, est lap {:.2} s, {:?}",
                    tr.name, tr.refline.length, tr.est_lap_time, tr.ref_kind
                );
                tracks.push(tr);
            }
            Err(e) => {
                eprintln!("{e}");
                return ExitCode::FAILURE;
            }
        }
    }

    let mut cfg = BenchConfig::default();
    cfg.sim.time_step = a.sim_dt;
    cfg.sim.scan_noise_std = a.scan_noise;
    cfg.sim.num_beams = a.beams;
    if let Some(mu) = a.mu {
        cfg.driver_vehicle = Some(cfg.sim.params);
        cfg.sim.params.mu = mu;
    }
    cfg.obs_noise_std = a.obs_noise;
    cfg.pitwall_dir = a.pitwall_dir.clone();
    cfg.cmd_delay_steps = (a.cmd_delay_ms / 1000.0 / a.sim_dt).round().max(0.0) as usize;
    cfg.cmd_delay_jitter_steps =
        (a.cmd_delay_jitter_ms / 1000.0 / a.sim_dt).round().max(0.0) as usize;
    cfg.scan_skew_steps = (a.scan_skew_ms / 1000.0 / a.sim_dt).round().max(0.0) as usize;
    cfg.rcs = match unicorn_bench::runner::Rcs::parse(&a.rcs, a.sim_dt) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::FAILURE;
        }
    };
    if cfg.rcs.steer_rate_scale > 0.0 && cfg.driver_vehicle.is_none() {
        cfg.driver_vehicle = Some(cfg.sim.params);
    }
    cfg.ctrl_hz = a.ctrl_hz;
    cfg.laps = a.laps;

    // The full-stack driver needs the stack's sector files: stack tracks only.
    let runs_on = |di: usize, t: &Track| specs[di].1.name != "unicorn" || t.stack_dir.is_some();
    let mut jobs: Vec<(usize, Scenario, usize, u64, Option<usize>)> = Vec::new();
    let mut skipped = 0;
    for (ti, t) in tracks.iter().enumerate() {
        for &sc in &scenarios {
            for di in 0..specs.len() {
                if !runs_on(di, t) {
                    skipped += 1;
                    continue;
                }
                for seed in a.seed_base..a.seed_base + a.seeds {
                    jobs.push((ti, sc, di, seed, None));
                }
            }
        }
    }
    let h2h: Vec<usize> = a
        .h2h
        .split(';')
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(|l| {
            specs
                .iter()
                .position(|(sl, _)| sl == l)
                .ok_or(l.to_string())
        })
        .collect::<Result<_, _>>()
        .unwrap_or_else(|l| {
            eprintln!("--h2h names {l:?}, which is not among the drivers");
            std::process::exit(2)
        });
    let h2h_jobs = jobs.len();
    for (ti, t) in tracks.iter().enumerate() {
        for (x, &ai) in h2h.iter().enumerate() {
            for &bi in &h2h[x + 1..] {
                if !runs_on(ai, t) || !runs_on(bi, t) {
                    skipped += 1;
                    continue;
                }
                for ego_ahead in [true, false] {
                    let sc = if a.h2h_start == "grid" || a.h2h_start == "grid_v1" {
                        Scenario::Grid {
                            gap: a.h2h_gap,
                            lateral: 0.3,
                            ego_ahead,
                            clamp: a.h2h_start == "grid",
                        }
                    } else {
                        Scenario::HeadToHead {
                            gap: a.h2h_gap,
                            ego_ahead,
                        }
                    };
                    for seed in a.seed_base..a.seed_base + a.seeds {
                        jobs.push((ti, sc, ai, seed, Some(bi)));
                    }
                }
            }
        }
    }
    let n_h2h = jobs.len() - h2h_jobs;
    if skipped > 0 {
        eprintln!(
            "skipped {skipped} (driver, track) combinations: `unicorn` runs on stack maps only"
        );
    }
    let mut h2h_cfg = cfg.clone();
    h2h_cfg.laps = a.h2h_laps;
    let mut opp_cfg = cfg.clone();
    opp_cfg.laps = a.opp_laps;
    eprintln!(
        "{} episodes ({n_h2h} head-to-head) on {threads} episode + {rollout_threads} rollout threads",
        jobs.len()
    );
    let t0 = std::time::Instant::now();
    let done = std::sync::atomic::AtomicUsize::new(0);
    // Plain threads, not a rayon pool: a rayon worker that waits on MPPI's rollouts
    // steals other episodes meanwhile, which once inflated a single tick to 109 s.
    let next = std::sync::atomic::AtomicUsize::new(0);
    let slots: Vec<std::sync::Mutex<Option<Result<RunRecord, String>>>> =
        jobs.iter().map(|_| std::sync::Mutex::new(None)).collect();
    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| loop {
                let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some(&(ti, sc, di, seed, rival)) = jobs.get(k) else {
                    break;
                };
                let (label, spec) = &specs[di];
                let rv = rival.map(|bi| (specs[bi].0.as_str(), &specs[bi].1));
                let c = match sc {
                    Scenario::HeadToHead { .. } | Scenario::Grid { .. } => &h2h_cfg,
                    Scenario::SlowOpponent { .. } | Scenario::Defender { .. } => &opp_cfg,
                    _ => &cfg,
                };
                let r = run_episode_vs(c, spec, label, sc, &tracks[ti], seed, rv).map_err(|e| {
                    format!("{label} {} {} seed {seed}: {e}", sc.id(), tracks[ti].name)
                });
                *slots[k].lock().expect("no panics while holding the lock") = Some(r);
                let n = done.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
                if n.is_multiple_of(20) || n == jobs.len() {
                    eprintln!("  {n}/{} ({:.0} s)", jobs.len(), t0.elapsed().as_secs_f64());
                }
            });
        }
    });
    let results = slots.into_iter().map(|m| {
        m.into_inner()
            .ok()
            .flatten()
            .unwrap_or_else(|| Err("episode did not run".into()))
    });
    let mut records = Vec::new();
    for r in results {
        match r {
            Ok(r) => records.push(r),
            Err(e) => {
                eprintln!("{e}");
                return ExitCode::FAILURE;
            }
        }
    }

    if let Err(e) = std::fs::create_dir_all(&a.out) {
        eprintln!("cannot create {}: {e}", a.out.display());
        return ExitCode::FAILURE;
    }
    let (h2h_recs, solo): (Vec<RunRecord>, Vec<RunRecord>) =
        records.iter().cloned().partition(|r| {
            matches!(
                r.scenario_params,
                Scenario::HeadToHead { .. } | Scenario::Grid { .. }
            )
        });
    let rows = summarise(&solo);
    let pairs = summarise_h2h(&h2h_recs);
    let meta = json!({
        "sim_config": cfg.to_json(),
        "opponent": cfg.opponent,
        "csv_profile": profile,
        "drivers": specs.iter().map(|(l, _)| l).collect::<Vec<_>>(),
        "scenarios": scenarios,
        "tracks": tracks.iter().map(|t| json!({"name": t.name, "source": t.source, "length_m": t.refline.length, "est_lap_time_s": t.est_lap_time, "ref_kind": t.ref_kind})).collect::<Vec<_>>(),
        "seeds": [a.seed_base, a.seed_base + a.seeds],
        "opp_laps": opp_cfg.laps,
        "opp_laps": opp_cfg.laps,
        "h2h": {"drivers": h2h.iter().map(|&i| &specs[i].0).collect::<Vec<_>>(), "gap_m": a.h2h_gap, "laps": h2h_cfg.laps},
        "threads": threads,
        "rollout_threads": rollout_threads,
        "wall_time_s": t0.elapsed().as_secs_f64(),
    });
    let io = (|| -> std::io::Result<()> {
        write_jsonl(&a.out.join("records.jsonl"), &records)?;
        write_csv(&a.out.join("summary.csv"), &rows)?;
        std::fs::write(
            a.out.join("summary.md"),
            markdown(&rows) + &h2h_markdown(&pairs),
        )?;
        std::fs::write(
            a.out.join("h2h.json"),
            serde_json::to_string_pretty(&pairs).unwrap_or_default(),
        )?;
        std::fs::write(a.out.join("leaderboard.html"), html(&rows, &pairs, &meta))?;
        std::fs::write(
            a.out.join("meta.json"),
            serde_json::to_string_pretty(&meta).unwrap_or_default(),
        )
    })();
    if let Err(e) = io {
        eprintln!("cannot write results: {e}");
        return ExitCode::FAILURE;
    }
    println!("{}{}", markdown(&rows), h2h_markdown(&pairs));
    eprintln!(
        "wrote {} records to {} in {:.1} s",
        records.len(),
        a.out.display(),
        t0.elapsed().as_secs_f64()
    );
    ExitCode::SUCCESS
}
