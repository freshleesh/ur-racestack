//! The SQP planner against the recorded original: first the solver alone on recorded inputs, then
//! the whole node.

mod common;

use common::*;
use serde_json::Value;
use unicorn_overtake::slsqp::{self, minimize, Options, Problem, Workspace};
use unicorn_overtake::sqp::{Side, SqpProblem};

fn problem(s: &Value) -> (SqpProblem, Vec<f64>, Vec<(f64, f64)>) {
    let side = if s["side"].as_str() == Some("left") {
        Side::Left
    } else {
        Side::Right
    };
    let x0 = floats(&s["x0"]);
    let bounds: Vec<(f64, f64)> = rows(&s["bounds"]).iter().map(|r| (r[0], r[1])).collect();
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
    (p, x0, bounds)
}

fn percentile(sorted: &[f64], q: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    sorted[((sorted.len() - 1) as f64 * q) as usize]
}

fn describe(name: &str, mut v: Vec<f64>) {
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    println!(
        "  {name:<34} n={:<4} p50={:.3e} p90={:.3e} p99={:.3e} max={:.3e}",
        v.len(),
        percentile(&v, 0.5),
        percentile(&v, 0.9),
        percentile(&v, 0.99),
        v.last().copied().unwrap_or(f64::NAN)
    );
}

#[test]
fn objective_is_bit_exact_on_recorded_solutions() {
    let data = fixture();
    let (mut n, mut exact, mut worst) = (0, 0, 0.0f64);
    for case in data["sqp"].as_array().unwrap() {
        for t in case["ticks"].as_array().unwrap() {
            let s = &t["out"]["solve"];
            if s.is_null() || s["x"].is_null() {
                continue;
            }
            let (p, _, _) = problem(s);
            let got = p.objective(&floats(&s["x"]));
            let want = num(&s["fun_check"]);
            n += 1;
            if got.to_bits() == want.to_bits() {
                exact += 1;
            }
            worst = worst.max((got - want).abs());
        }
    }
    println!("objective on {n} recorded x: {exact} bit-exact, worst {worst:e}");
    assert_eq!(exact, n, "worst {worst:e}");
}

#[test]
fn jac_10_point_is_recorded_as_no_jac() {
    let data = fixture();
    let mut n = 0;
    for case in data["sqp"].as_array().unwrap() {
        for t in case["ticks"].as_array().unwrap() {
            let s = &t["out"]["solve"];
            if !s.is_null() && !s["x"].is_null() {
                assert_eq!(s["jac_none_identical"].as_bool(), Some(true));
                n += 1;
            }
        }
    }
    assert!(n > 300);
}

/// Solver alone, from the same x0 and bounds. The two sides disagree on many ill-posed inputs, so
/// this splits results by whether the linearization was consistent, and compares with scipy's
/// own sensitivity. See docs/reports/unicorn-overtake.md.
#[test]
fn solver_against_scipy() {
    let data = fixture();
    let mut ws = Workspace::default();
    let opts = Options {
        ftol: 1e-1,
        maxiter: 20,
        eps: slsqp::DEFAULT_EPS,
    };
    let (mut total, mut py_err, mut rs_err) = (0, 0, 0);
    let (mut same_status, mut same_nit) = (0, 0);
    let (mut py_fail, mut rs_fail) = (0, 0);
    let mut flips = Vec::new();
    let mut other_status = Vec::new();
    // Index 0: Rust never augmented. Index 1: it did, at least once.
    let mut dx = [Vec::new(), Vec::new()];
    let mut df_ok = [Vec::new(), Vec::new()];
    let mut counts = [0usize; 2];
    let mut stratum_flips = [0usize; 2];
    let mut stratum_status = [0usize; 2];
    // How scipy and the port each move under a perturbed x0, by relative size.
    let mut noise_py: Vec<(f64, Vec<f64>, usize)> = Vec::new();
    let mut noise_rs: Vec<(f64, Vec<f64>, usize)> = Vec::new();
    let mut noise_py_clean: Vec<(f64, Vec<f64>)> = Vec::new();
    let (mut viol_py, mut viol_rs) = (Vec::new(), Vec::new());
    let mut far = Vec::new();
    let (mut rs_lower, mut py_lower, mut sum_py, mut sum_rs) = (0, 0, 0.0, 0.0);

    for case in data["sqp"].as_array().unwrap() {
        for (ti, t) in case["ticks"].as_array().unwrap().iter().enumerate() {
            let s = &t["out"]["solve"];
            if s.is_null() {
                continue;
            }
            let (p, x0, bounds) = problem(s);
            let label = format!("{}#{ti}", case["name"].as_str().unwrap());
            total += 1;
            let raised = !s["raised"].is_null();
            py_err += usize::from(raised);
            let got = minimize(&p, &x0, &bounds, SqpProblem::MEQ, p.m(), opts, &mut ws);
            let Ok(got) = got else {
                rs_err += 1;
                assert!(raised, "{label}: Rust raised and Python did not");
                continue;
            };
            assert!(
                !raised,
                "{label}: Python raised {} and Rust returned {got:?}",
                s["raised"]
            );
            let status = s["status"].as_i64().unwrap();
            let x_py = floats(&s["x"]);
            let x_rs = ws.x().to_vec();
            let d = x_rs
                .iter()
                .zip(&x_py)
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f64::max);
            let bucket = usize::from(got.augmented > 0);
            counts[bucket] += 1;
            dx[bucket].push(d);
            py_fail += usize::from(status != 0);
            rs_fail += usize::from(got.status != 0);
            same_nit += usize::from(got.nit as i64 == s["nit"].as_i64().unwrap());
            if got.status == status {
                same_status += 1;
            } else {
                stratum_status[bucket] += 1;
                other_status.push(format!("{label}: py {status} rs {} dx {d:.2e}", got.status));
            }
            if (got.status == 0) != (status == 0) {
                stratum_flips[bucket] += 1;
                flips.push(format!(
                    "{label}: py {status} rs {} augmented {} dx {d:.2e}",
                    got.status, got.augmented
                ));
            }
            if status == 0 && got.status == 0 {
                df_ok[bucket].push((got.fun - num(&s["fun"])).abs());
                let f_py = num(&s["fun"]);
                rs_lower += usize::from(got.fun < f_py);
                py_lower += usize::from(f_py < got.fun);
                sum_py += f_py;
                sum_rs += got.fun;
                viol_py.push(p.max_violation(&x_py, &bounds));
                viol_rs.push(p.max_violation(&x_rs, &bounds));
            }
            if d > 1e-3 {
                far.push(format!(
                    "{label}: py {status}/{} rs {}/{} aug {} dx {d:.3e}",
                    s["nit"], got.status, got.nit, got.augmented
                ));
            }
            for n in s["noise"].as_array().unwrap() {
                let rel = num(&n["rel"]);
                let x_noise = floats(&n["x"]);
                let dp = x_noise
                    .iter()
                    .zip(&x_py)
                    .map(|(a, b)| (a - b).abs())
                    .fold(0.0, f64::max);
                let flip_py = (n["status"].as_i64().unwrap() == 0) != (status == 0);
                let at = noise_py.iter().position(|e| e.0 == rel).unwrap_or_else(|| {
                    noise_py.push((rel, Vec::new(), 0));
                    noise_rs.push((rel, Vec::new(), 0));
                    noise_py_clean.push((rel, Vec::new()));
                    noise_py.len() - 1
                });
                noise_py[at].1.push(dp);
                noise_py[at].2 += usize::from(flip_py);
                if bucket == 0 {
                    noise_py_clean[at].1.push(dp);
                }
                if let Ok(o) = minimize(
                    &p,
                    &floats(&n["x0"]),
                    &bounds,
                    SqpProblem::MEQ,
                    p.m(),
                    opts,
                    &mut ws,
                ) {
                    let dr = ws
                        .x()
                        .iter()
                        .zip(&x_rs)
                        .map(|(a, b)| (a - b).abs())
                        .fold(0.0, f64::max);
                    noise_rs[at].1.push(dr);
                    noise_rs[at].2 += usize::from((o.status == 0) != (got.status == 0));
                }
            }
        }
    }

    println!("solver level, {total} recorded solves, same inputs");
    println!("  exceptions: python {py_err}, rust {rs_err}");
    println!("  non-success: python {py_fail}, rust {rs_fail}");
    println!("  same status {same_status}, same iteration count {same_nit}");
    println!("  success/failure flips: {}", flips.len());
    for s in &flips {
        println!("    {s}");
    }
    for (i, name) in ["never augmented", "augmented at least once"]
        .iter()
        .enumerate()
    {
        println!(
            "  {name}: {} solves, {} status differs, {} success flips",
            counts[i], stratum_status[i], stratum_flips[i]
        );
        describe("|x_py - x_rs|inf", dx[i].clone());
        describe("|f_py - f_rs|, both success", df_ok[i].clone());
    }
    println!("  both success: objective lower in rust {rs_lower}, python {py_lower}; mean python {:.3}, rust {:.3}", sum_py / viol_py.len() as f64, sum_rs / viol_py.len() as f64);
    describe("max violation python, both success", viol_py);
    describe("max violation rust, both success", viol_rs);
    for i in 0..noise_py.len() {
        let (rel, v, f) = &noise_py[i];
        println!("  scipy vs scipy, x0 perturbed by {rel:e}: {f} success flips");
        describe("|x - x_perturbed|inf", v.clone());
        describe("same, never-augmented solves", noise_py_clean[i].1.clone());
        let (_, v, f) = &noise_rs[i];
        println!("  port vs port, same perturbation: {f} success flips");
        describe("|x - x_perturbed|inf", v.clone());
    }
    println!("  cases with |dx| > 1e-3: {}", far.len());
    for s in far.iter().take(25) {
        println!("    {s}");
    }

    assert!(total > 400);
    assert_eq!(py_err, rs_err);
    // Regression limits. These are measured values with some headroom, not a parity claim.
    assert!(
        flips.len() * 100 <= total * 10,
        "{} flips of {total}",
        flips.len()
    );
    assert!(
        far.len() * 100 <= total * 45,
        "{} far of {total}",
        far.len()
    );
}

/// The whole node. Everything before the solver and after it must match; the solver's own result
/// varies as described in `solver_against_scipy`.
#[test]
fn node_against_original() {
    let data = fixture();
    let wp = waypoints();
    let max_s = num(&data["max_s"]);
    let (mut ticks, mut exceptions, mut clears, mut idle) = (0, 0, 0, 0);
    let (mut solves, mut both_path, mut only_py, mut only_rs, mut both_empty) = (0, 0, 0, 0, 0);
    let mut path_all = Vec::new();
    let mut matched_worst = 0.0f64;
    let mut matched = 0;
    let mut pre_worst = 0.0f64;
    let mut x0_exact = 0;
    let mut warm_diverged = 0;
    for case in data["sqp"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let mut node = make_sqp(case, &wp.iqp);
        for (i, t) in case["ticks"].as_array().unwrap().iter().enumerate() {
            let label = format!("{name}#{i}");
            apply_sqp_tick(&mut node, t);
            ticks += 1;
            let out = &t["out"];
            let got = node.step(1000.0);
            if !out["exception"].is_null() {
                exceptions += 1;
                assert!(
                    got.is_err(),
                    "{label}: Python raised {} and Rust returned {:?}",
                    out["exception"],
                    got.map(|_| ())
                );
                continue;
            }
            let got = got.unwrap_or_else(|e| panic!("{label}: Rust raised {e}, Python did not"));
            assert_eq!(
                got.clear_markers,
                out["clear"].as_bool().unwrap(),
                "{label}: clear"
            );
            clears += usize::from(got.clear_markers);
            let s = &out["solve"];
            assert_eq!(got.solve.is_some(), !s.is_null(), "{label}: solver reached");
            let Some(diag) = &got.solve else {
                idle += 1;
                assert!(got.evasion.is_none() && out["evasion"].is_null(), "{label}");
                continue;
            };
            solves += 1;
            // Inputs to the solver do not depend on the solver, except the warm start.
            let (p, x0, bounds) = problem(s);
            assert_eq!(
                diag.side == Side::Left,
                s["side"].as_str() == Some("left"),
                "{label}: side"
            );
            assert_eq!(diag.obs_indices, p.obs_indices, "{label}: obstacle indices");
            assert_eq!(diag.bounds.len(), bounds.len());
            let mut w = (diag.delta_s - p.delta_s)
                .abs()
                .max((diag.desired_dd - p.desired_dd).abs());
            for (a, b) in diag.bounds.iter().zip(&bounds) {
                w = w.max((a.0 - b.0).abs()).max((a.1 - b.1).abs());
            }
            for (a, b) in diag.obs_center_d.iter().zip(&p.obs_center_d) {
                w = w.max((a - b).abs());
            }
            for (a, b) in diag.obs_min_dist.iter().zip(&p.obs_min_dist) {
                w = w.max((a - b).abs());
            }
            pre_worst = pre_worst.max(w);
            let x0_d = diag
                .x0
                .iter()
                .zip(&x0)
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f64::max);
            if x0_d == 0.0 {
                x0_exact += 1;
            } else if x0_d > 1e-9 {
                warm_diverged += 1;
            }

            let want = rows(&out["evasion"]);
            let msg = got.evasion.as_ref().expect("the solver always publishes");
            assert_eq!(
                got.merger.is_some(),
                !msg.wpnts.is_empty(),
                "{label}: merger"
            );
            match (msg.wpnts.is_empty(), want.is_empty()) {
                (true, true) => both_empty += 1,
                (true, false) => only_py += 1,
                (false, true) => only_rs += 1,
                (false, false) => {
                    both_path += 1;
                    let mut worst = 0.0f64;
                    assert_eq!(msg.wpnts.len(), want.len(), "{label}: path length");
                    for (w, r) in msg.wpnts.iter().zip(&want) {
                        worst = worst.max((w.x_m - r[2]).hypot(w.y_m - r[3]));
                        assert_eq!(w.id, 0);
                    }
                    path_all.push(worst);
                    let dx = diag
                        .x
                        .iter()
                        .zip(floats(&s["x"]))
                        .map(|(a, b)| (a - b).abs())
                        .fold(0.0, f64::max);
                    if dx < 1e-6 {
                        matched += 1;
                        let mut d = worst;
                        for (w, r) in msg.wpnts.iter().zip(&want) {
                            let ds = (w.s_m - r[0]).abs();
                            for e in [
                                ds.min((ds - max_s).abs()),
                                w.d_m - r[1],
                                w.psi_rad - r[4],
                                w.vx_mps - r[6],
                            ] {
                                d = d.max(e.abs());
                            }
                            // Kappa is a difference of headings over 0.1 m, so it is weighted.
                            d = d.max((w.kappa_radpm - r[5]).abs() * 0.1);
                        }
                        matched_worst = matched_worst.max(d);
                    }
                }
            }
        }
    }
    println!("node level: {ticks} ticks, {exceptions} exceptions on both sides, {clears} clears, {idle} idle");
    println!("  solver inputs, worst difference {pre_worst:e}; x0 identical in {x0_exact}, warm start diverged in {warm_diverged}");
    println!("  {solves} solves: both path {both_path}, both empty {both_empty}, python only {only_py}, rust only {only_rs}");
    describe("max path distance [m], both path", path_all.clone());
    println!("  path where |dx| < 1e-6 ({matched} ticks): worst {matched_worst:e}");
    assert!(exceptions >= 9);
    assert!(pre_worst < 1e-11, "{pre_worst}");
    assert!(matched >= 30, "{matched}");
    assert!(matched_worst < 1e-5, "{matched_worst}");
}
