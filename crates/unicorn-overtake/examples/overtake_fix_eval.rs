//! Runs the SQP and lane change nodes over the recorded fixture inputs under each `fix_*` setting
//! and prints the before and after numbers of `docs/reports/unicorn-overtake.md` section 8.
//!
//! cargo run --release -p unicorn-overtake --example overtake_fix_eval

#[path = "../tests/common/mod.rs"]
mod common;

use common::*;
use serde_json::Value;
use unicorn_core::math::py_mod;
use unicorn_core::msgs::{Obstacle, OtWpntArray};
use unicorn_core::wpnt::{GlobalWaypoints, Wpnt};
use unicorn_overtake::slsqp::{self, minimize, Options, Workspace};
use unicorn_overtake::sqp::{ConsecutiveForm, Side, SqpParams, SqpProblem};

fn pct(v: &mut [f64], q: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[((v.len() - 1) as f64 * q) as usize]
}

/// Whether a path point is inside an obstacle's box grown by half the car width, or off the track.
fn path_faults(
    msg: &OtWpntArray,
    obstacles: &[Obstacle],
    iqp: &[Wpnt],
    max_s: f64,
) -> (bool, bool) {
    let mut hit = false;
    let mut off = false;
    for w in &msg.wpnts {
        for o in obstacles {
            let ds = py_mod(w.s_m - o.s_start, max_s);
            let len = py_mod(o.s_end - o.s_start, max_s);
            if ds <= len && w.d_m < o.d_left + 0.15 && w.d_m > o.d_right - 0.15 {
                hit = true;
            }
        }
        let i = iqp.partition_point(|p| p.s_m < w.s_m).min(iqp.len() - 1);
        if w.d_m > iqp[i].d_left || w.d_m < -iqp[i].d_right {
            off = true;
        }
    }
    (hit, off)
}

#[derive(Default)]
struct Row {
    ticks: usize,
    err: usize,
    solves: usize,
    ok: usize,
    augmented: usize,
    paths: usize,
    hit: usize,
    off: usize,
    viol: Vec<f64>,
    fun: Vec<f64>,
    kappa: Vec<f64>,
    clear: Vec<f64>,
}

fn run_sqp(
    data: &Value,
    wp: &GlobalWaypoints,
    set: impl Fn(&mut SqpParams),
    filter: impl Fn(&str) -> bool,
) -> Row {
    let max_s = num(&data["max_s"]);
    let mut r = Row::default();
    for case in data["sqp"].as_array().unwrap() {
        if !filter(case["name"].as_str().unwrap()) {
            continue;
        }
        let mut node = make_sqp(case, &wp.iqp);
        set(&mut node.params);
        let mut known: Vec<Obstacle> = Vec::new();
        for t in case["ticks"].as_array().unwrap() {
            apply_sqp_tick(&mut node, t);
            let now = [obstacles(&t["tracking"]), obstacles(&t["prediction"])].concat();
            if !now.is_empty() {
                known = now;
            }
            r.ticks += 1;
            let out = match node.step(1000.0) {
                Ok(o) => o,
                Err(_) => {
                    r.err += 1;
                    continue;
                }
            };
            let Some(d) = out.solve else { continue };
            r.solves += 1;
            r.augmented += usize::from(d.augmented > 0);
            if d.status == 0 {
                r.ok += 1;
                r.viol.push(d.max_violation);
                r.fun.push(d.fun);
                let mut c = f64::INFINITY;
                for (k, &i) in d.obs_indices.iter().enumerate() {
                    c = c.min((d.x[i] - d.obs_center_d[k]).abs() - d.obs_min_dist[k]);
                }
                if c.is_finite() {
                    r.clear.push(c);
                }
            }
            if let Some(msg) = out.evasion.as_ref().filter(|m| !m.wpnts.is_empty()) {
                r.paths += 1;
                let (hit, off) = path_faults(msg, &known, &wp.iqp, max_s);
                r.hit += usize::from(hit);
                r.off += usize::from(off);
                r.kappa.push(
                    msg.wpnts
                        .iter()
                        .map(|w| w.kappa_radpm.abs())
                        .fold(0.0, f64::max),
                );
            }
        }
    }
    r
}

fn print_row(name: &str, mut r: Row) {
    println!(
        "{name:<26} {:>5} {:>4} {:>6} {:>5} {:>5.1}% {:>5} {:>6} {:>4} {:>4} {:>8.4} {:>8.4} {:>8.2} {:>8.3} {:>8.3}",
        r.ticks,
        r.err,
        r.solves,
        r.ok,
        r.ok as f64 / r.solves.max(1) as f64 * 100.0,
        r.augmented,
        r.paths,
        r.hit,
        r.off,
        pct(&mut r.viol, 0.5),
        pct(&mut r.viol, 0.9),
        if r.fun.is_empty() { f64::NAN } else { r.fun.iter().sum::<f64>() / r.fun.len() as f64 },
        pct(&mut r.kappa, 0.95),
        pct(&mut r.clear, 0.1),
    );
}

const HEADER: &str = "config                     ticks  err solves    ok  rate%   aug  paths  hit  off  viol.p50 viol.p90 mean-obj kappa.p95 clear.p10";

/// The solver alone, on the recorded inputs, for each way of writing the constraint, split by whether
/// the problem has a feasible point (`baseline/gen_overtake_feasibility.py`).
fn solver_forms(data: &Value) {
    let path = workspace().join("baseline/fixtures/overtake_feasible.json");
    let labels: Value = serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
    println!("\nsolver alone, recorded inputs");
    println!("variant              all: ok/n  rate%   feasible: ok/n  rate%  infeasible: ok/n  mean-obj(feasible ok)");
    let mut ws = Workspace::default();
    let opts = Options {
        ftol: 1e-1,
        maxiter: 20,
        eps: slsqp::DEFAULT_EPS,
    };
    for (name, form, signed) in [
        ("step (original)", ConsecutiveForm::Step, false),
        ("product", ConsecutiveForm::Product, false),
        ("side-linear", ConsecutiveForm::SideLinear, false),
        ("signed desired_dd", ConsecutiveForm::Step, true),
        ("signed + product", ConsecutiveForm::Product, true),
    ] {
        let (mut n, mut ok, mut fn_, mut fok, mut iok, mut sum) = (0, 0, 0, 0, 0, 0.0);
        let mut label = labels.as_array().unwrap().iter();
        for case in data["sqp"].as_array().unwrap() {
            for t in case["ticks"].as_array().unwrap() {
                let s = &t["out"]["solve"];
                let l = label.next().unwrap();
                if s.is_null() || !s["raised"].is_null() {
                    continue;
                }
                let feasible = l[usize::from(signed)].as_bool().unwrap();
                let side = if s["side"].as_str() == Some("left") {
                    Side::Left
                } else {
                    Side::Right
                };
                let x0 = floats(&s["x0"]);
                let bounds: Vec<(f64, f64)> =
                    rows(&s["bounds"]).iter().map(|r| (r[0], r[1])).collect();
                let mut p = SqpProblem::new(
                    x0.len(),
                    num(&s["delta_s"]),
                    num(&s["current_d"]),
                    num(&s["desired_dd"]),
                    num(&s["vx"]),
                    side,
                    floats(&s["indices"]).iter().map(|&v| v as usize).collect(),
                    floats(&s["center"]),
                    floats(&s["min_dist"]),
                );
                p.consecutive = form;
                p.signed_desired_dd = signed;
                let m = p.m();
                let o = minimize(&p, &x0, &bounds, SqpProblem::MEQ, m, opts, &mut ws).unwrap();
                n += 1;
                fn_ += usize::from(feasible);
                if o.status == 0 {
                    ok += 1;
                    if feasible {
                        fok += 1;
                        sum += o.fun;
                    } else {
                        iok += 1;
                    }
                }
            }
        }
        println!(
            "{name:<20} {ok:>4}/{n:<4} {:>5.1}%   {fok:>4}/{fn_:<4} {:>5.1}%   {iok:>4}/{:<4}   {:>8.2}",
            ok as f64 / n as f64 * 100.0,
            fok as f64 / fn_ as f64 * 100.0,
            n - fn_,
            sum / f64::from(fok.max(1)),
        );
    }
}

/// Status counts at the original's 20 iterations and at more, on the same recorded inputs.
fn iteration_limit(data: &Value) {
    println!("\nsolver alone, by iteration limit (not a flag)");
    let mut ws = Workspace::default();
    for maxiter in [20, 50, 200] {
        let opts = Options {
            ftol: 1e-1,
            maxiter,
            eps: slsqp::DEFAULT_EPS,
        };
        let mut counts = std::collections::BTreeMap::new();
        for case in data["sqp"].as_array().unwrap() {
            for t in case["ticks"].as_array().unwrap() {
                let s = &t["out"]["solve"];
                if s.is_null() || !s["raised"].is_null() {
                    continue;
                }
                let side = if s["side"].as_str() == Some("left") {
                    Side::Left
                } else {
                    Side::Right
                };
                let x0 = floats(&s["x0"]);
                let bounds: Vec<(f64, f64)> =
                    rows(&s["bounds"]).iter().map(|r| (r[0], r[1])).collect();
                let p = SqpProblem::new(
                    x0.len(),
                    num(&s["delta_s"]),
                    num(&s["current_d"]),
                    num(&s["desired_dd"]),
                    num(&s["vx"]),
                    side,
                    floats(&s["indices"]).iter().map(|&v| v as usize).collect(),
                    floats(&s["center"]),
                    floats(&s["min_dist"]),
                );
                let o = minimize(&p, &x0, &bounds, SqpProblem::MEQ, p.m(), opts, &mut ws).unwrap();
                *counts.entry(o.status).or_insert(0) += 1;
            }
        }
        println!("  maxiter {maxiter}: status counts {counts:?}");
    }
}

fn main() {
    let data = fixture();
    let wp = waypoints();
    let all = |_: &str| true;
    type Set = fn(&mut SqpParams);
    let configs: [(&str, Set); 6] = [
        ("all flags off", |_| {}),
        ("fix_sqp_wrap", |p| p.fix_sqp_wrap = true),
        ("fix_sqp_obs_alias", |p| p.fix_sqp_obs_alias = true),
        ("fix_sqp_desired_dd", |p| p.fix_sqp_desired_dd = true),
        ("fix_sqp_consecutive_c.", |p| {
            p.fix_sqp_consecutive_constraint = true
        }),
        ("all together", |p| {
            p.fix_sqp_wrap = true;
            p.fix_sqp_obs_alias = true;
            p.fix_sqp_desired_dd = true;
            p.fix_sqp_consecutive_constraint = true;
        }),
    ];
    println!("SQP node over every recorded tick (warm start as in a run)");
    println!("{HEADER}");
    for (name, set) in configs {
        print_row(name, run_sqp(&data, &wp, set, all));
    }
    println!("\nsame, finish-line cases only (wrap_*, sequence_3, sequence_4)");
    println!("{HEADER}");
    let near = |n: &str| n.starts_with("wrap") || n == "sequence_3" || n == "sequence_4";
    for (name, set) in configs {
        print_row(name, run_sqp(&data, &wp, set, near));
    }
    solver_forms(&data);
    iteration_limit(&data);

    // Lane change over the same recorded ticks.
    let grid = occupancy();
    println!("\nlane change node over every recorded tick");
    println!("config                         ticks  err paths  hit  off differs-from-off");
    let mut base: Vec<Option<Vec<[f64; 2]>>> = Vec::new();
    let lane_cfg: [(&str, bool, bool); 4] = [
        ("all flags off", false, false),
        ("fix_lane_prediction_mutation", true, false),
        ("fix_lane_gap_average", false, true),
        ("all together", true, true),
    ];
    let max_s = num(&data["max_s"]);
    for (ci, (name, mutation, gap)) in lane_cfg.iter().enumerate() {
        let (mut ticks, mut err, mut paths, mut hit, mut off, mut differ) = (0, 0, 0, 0, 0, 0);
        let mut k = 0;
        for case in data["lane"].as_array().unwrap() {
            let mut node = make_lane(case, &wp, &grid);
            node.params.fix_lane_prediction_mutation = *mutation;
            node.params.fix_lane_gap_average = *gap;
            let mut clock = 1000.0;
            let mut known = Vec::new();
            for t in case["ticks"].as_array().unwrap() {
                let now = apply_lane_tick(&mut node, t, clock);
                clock += 0.05;
                ticks += 1;
                let all_obs = [obstacles(&t["tracking"]), obstacles(&t["prediction"])].concat();
                if !all_obs.is_empty() {
                    known = all_obs;
                }
                let path = match node.step(now) {
                    Err(_) => {
                        err += 1;
                        None
                    }
                    Ok(out) => out.evasion.filter(|m| !m.wpnts.is_empty()).map(|m| {
                        paths += 1;
                        let (h, o) = path_faults(&m, &known, &wp.iqp, max_s);
                        hit += usize::from(h);
                        off += usize::from(o);
                        m.wpnts.iter().map(|w| [w.x_m, w.y_m]).collect::<Vec<_>>()
                    }),
                };
                if ci == 0 {
                    base.push(path);
                } else {
                    if base[k] != path {
                        differ += 1;
                    }
                    k += 1;
                }
            }
        }
        println!("{name:<30} {ticks:>5} {err:>4} {paths:>5} {hit:>4} {off:>4} {differ:>6}");
    }
}
