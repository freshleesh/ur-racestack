//! Golden comparison against the original Python node. Generate the fixtures with
//! `baseline/.env/bin/python baseline/gen_unicorn_state_machine_fixtures.py`.

#[path = "../examples/replay/mod.rs"]
mod replay;

use replay::*;
use serde_json::Value;
use std::collections::HashMap;
use unicorn_state_machine::*;

/// Mismatches collected for a scenario; the test fails at the end, listing the first few.
struct Check {
    tick: usize,
    errors: Vec<String>,
    total: usize,
    /// The last `ax` list seen; the generator stores it only when it changes.
    ax: Vec<f64>,
    max_ax_err: f64,
}

impl Check {
    fn fail(&mut self, msg: String) {
        self.total += 1;
        if self.errors.len() < 12 {
            self.errors.push(format!("tick {}: {msg}", self.tick));
        }
    }

    fn eq<T: PartialEq + std::fmt::Debug>(&mut self, what: &str, py: T, rust: T) {
        if py != rust {
            self.fail(format!("{what}: python {py:?}, rust {rust:?}"));
        }
    }

    /// The snapshot rounds to `dp` places, so a value agrees if it is within half a unit of them.
    fn rounded(&mut self, what: &str, py: &Value, rust: f64, dp: i32) {
        let p = num(py);
        let tol = 0.5 * 10f64.powi(-dp) + 1e-9;
        let same = (p.is_nan() && rust.is_nan()) || p == rust || (p - rust).abs() <= tol;
        if !same {
            self.fail(format!("{what}: python {p}, rust {rust}"));
        }
    }

    fn opt(&mut self, what: &str, py: &Value, rust: Option<f64>, dp: i32) {
        match (py.is_null(), rust) {
            (true, None) => {}
            (false, Some(r)) => self.rounded(what, py, r, dp),
            _ => self.fail(format!("{what}: python {py}, rust {rust:?}")),
        }
    }
}

/// [m/s^2] `ax_mps2` divides by a segment length that can differ by one ulp from NumPy's.
const AX_TOL: f64 = 1e-9;

fn check_cache(c: &mut Check, name: &str, py: &Value, r: &CacheDebug) {
    c.opt(&format!("{name}.topic_s"), &py["topic_s"], r.topic_s, 3);
    c.opt(&format!("{name}.cache_s"), &py["cache_s"], r.cache_s, 3);
    c.opt(
        &format!("{name}.cache_last_s"),
        &py["cache_last_s"],
        r.cache_last_s,
        3,
    );
    c.opt(
        &format!("{name}.cache_age"),
        &py["cache_age"],
        r.cache_age,
        3,
    );
    c.opt(
        &format!("{name}.reinit_age"),
        &py["reinit_age"],
        r.reinit_age,
        3,
    );
    c.eq(
        &format!("{name}.reinit_count"),
        py["reinit_count"].as_u64().unwrap(),
        r.reinit_count,
    );
    c.eq(
        &format!("{name}.is_init"),
        py["is_init"].as_bool().unwrap(),
        r.is_init,
    );
}

fn check_free(c: &mut Check, name: &str, py: &Value, r: &Option<FreeDebug>) {
    match (py.is_null(), r) {
        (true, None) => {}
        (false, Some(r)) => {
            c.eq(
                &format!("{name}.is_init"),
                py["is_init"].as_bool().unwrap(),
                r.is_init,
            );
            c.eq(
                &format!("{name}.is_free"),
                py["is_free"].as_bool().unwrap(),
                r.is_free,
            );
            c.eq(
                &format!("{name}.n_obs"),
                py["n_obs"].as_u64().unwrap() as usize,
                r.n_obs,
            );
            let obs = py["obs"].as_array().unwrap();
            c.eq(&format!("{name}.obs.len"), obs.len(), r.obs.len());
            for (p, o) in obs.iter().zip(&r.obs) {
                c.eq("rec.id", p["id"].as_i64().unwrap() as i32, o.id);
                c.eq("rec.static", p["static"].as_bool().unwrap(), o.is_static);
                c.eq("rec.branch", p["branch"].as_str().unwrap(), o.branch);
                c.eq("rec.blocked", p["blocked"].as_bool().unwrap(), o.blocked);
                c.rounded("rec.gap", &p["gap"], o.gap, 2);
                c.rounded("rec.d", &p["d"], o.d, 3);
                c.opt("rec.free_dist", &p["free_dist"], o.free_dist, 3);
                c.eq("rec.pred_n", p["pred_n"].as_i64(), o.pred_n);
                c.eq(
                    "rec.pred_len",
                    p["pred_len"].as_u64().map(|v| v as usize),
                    o.pred_len,
                );
                c.eq(
                    "rec.pred_id",
                    p["pred_id"].as_i64().map(|v| v as i32),
                    o.pred_id,
                );
            }
        }
        _ => c.fail(format!("{name}: python {py}, rust {r:?}")),
    }
}

fn check_snapshot(c: &mut Check, py: &Value, r: &DebugSnapshot) {
    c.rounded("t", &py["t"], r.t, 3);
    c.eq("snap.src", py["src"].as_str().unwrap(), r.src);
    c.eq("snap.state", py["state"].as_str().unwrap(), r.state);
    c.rounded("cur_s", &py["cur_s"], r.cur_s, 3);
    c.rounded("cur_d", &py["cur_d"], r.cur_d, 4);
    c.rounded("cur_vs", &py["cur_vs"], r.cur_vs, 3);
    c.eq(
        "close",
        py["close_to_raceline"].as_bool().unwrap(),
        r.close_to_raceline,
    );
    c.eq("n_obs", py["n_obs"].as_u64().unwrap() as usize, r.n_obs);
    c.opt("local_first_s", &py["local_first_s"], r.local_first_s, 3);
    c.opt("local_last_s", &py["local_last_s"], r.local_last_s, 3);
    c.eq(
        "local_n",
        py["local_n"].as_u64().unwrap() as usize,
        r.local_n,
    );
    c.opt("start_gap_m", &py["start_gap_m"], r.start_gap_m, 3);
    check_cache(c, "recovery", &py["recovery"], &r.recovery);
    check_cache(c, "avoidance", &py["avoidance"], &r.avoidance);
    let ps = &py["splini_slice"];
    match (&r.splini_slice, ps.is_null()) {
        (None, true) => {}
        (Some(SpliniSlice::InvalidCache { is_static }), false) => {
            c.eq(
                "splini.invalid",
                true,
                ps["invalid_cache"].as_bool().unwrap_or(false),
            );
            c.eq("splini.static", ps["static"].as_bool().unwrap(), *is_static);
        }
        (
            Some(SpliniSlice::Slice {
                is_static,
                min_idx,
                min_dist,
                pick_s,
                cache_n,
                cache_s0,
                cache_slast,
                n_from_avoid,
                glb_extended,
            }),
            false,
        ) => {
            c.eq("splini.static", ps["static"].as_bool().unwrap(), *is_static);
            c.eq(
                "splini.min_idx",
                ps["min_idx"].as_u64().unwrap() as usize,
                *min_idx,
            );
            c.rounded("splini.min_dist", &ps["min_dist"], *min_dist, 3);
            c.rounded("splini.pick_s", &ps["pick_s"], *pick_s, 3);
            c.eq(
                "splini.cache_n",
                ps["cache_n"].as_u64().unwrap() as usize,
                *cache_n,
            );
            c.rounded("splini.cache_s0", &ps["cache_s0"], *cache_s0, 3);
            c.rounded("splini.cache_slast", &ps["cache_slast"], *cache_slast, 3);
            c.eq(
                "splini.n_from_avoid",
                ps["n_from_avoid"].as_u64().unwrap() as usize,
                *n_from_avoid,
            );
            c.eq(
                "splini.glb_extended",
                ps["glb_extended"].as_u64().unwrap() as usize,
                *glb_extended,
            );
        }
        (other, _) => c.fail(format!("splini: python {ps}, rust {other:?}")),
    }
    let pr = &py["recovery_slice"];
    match (&r.recovery_slice, pr.is_null()) {
        (None, true) => {}
        (Some(s), false) => {
            c.eq(
                "rec_slice.min_idx",
                pr["min_idx"].as_u64().unwrap() as usize,
                s.min_idx,
            );
            c.rounded("rec_slice.min_dist", &pr["min_dist"], s.min_dist, 3);
            c.rounded("rec_slice.pick_s", &pr["pick_s"], s.pick_s, 3);
            c.eq(
                "rec_slice.cache_n",
                pr["cache_n"].as_u64().unwrap() as usize,
                s.cache_n,
            );
            c.rounded("rec_slice.cache_s0", &pr["cache_s0"], s.cache_s0, 3);
            c.rounded(
                "rec_slice.cache_slast",
                &pr["cache_slast"],
                s.cache_slast,
                3,
            );
            c.eq(
                "rec_slice.n_from_rec",
                pr["n_from_rec"].as_u64().unwrap() as usize,
                s.n_from_rec,
            );
            c.eq(
                "rec_slice.glb_extended",
                pr["glb_extended"].as_u64().unwrap() as usize,
                s.glb_extended,
            );
        }
        (other, _) => c.fail(format!("recovery_slice: python {pr}, rust {other:?}")),
    }
    check_free(c, "gb_free", &py["gb_free"], &r.gb_free);
    check_free(c, "recovery_free", &py["recovery_free"], &r.recovery_free);
}

/// The node's JSON payload against what Python published. The generator writes NaN as "nan", and
/// `to_json` as null.
fn json_same(c: &mut Check, py: &Value, rust: &Value, path: &mut Vec<String>) {
    match (py, rust) {
        (Value::Object(p), Value::Object(r)) => {
            if p.len() != r.len() {
                c.fail(format!(
                    "json {path:?}: keys {:?} vs {:?}",
                    p.keys(),
                    r.keys()
                ));
            }
            for (k, v) in p {
                path.push(k.clone());
                json_same(c, v, r.get(k).unwrap_or(&Value::Null), path);
                path.pop();
            }
        }
        (Value::Array(p), Value::Array(r)) if p.len() == r.len() => {
            for (a, b) in p.iter().zip(r) {
                json_same(c, a, b, path);
            }
        }
        (Value::String(s), Value::Null) if s == "nan" => {}
        (Value::Number(a), Value::Number(b)) => {
            if a.as_f64() != b.as_f64() {
                c.fail(format!("json {path:?}: python {a}, rust {b}"));
            }
        }
        _ if py == rust => {}
        _ => c.fail(format!("json {path:?}: python {py}, rust {rust}")),
    }
}

fn check_tick(c: &mut Check, py: &Value, out: &StepOutput, sm: &StateMachine) {
    c.eq(
        "previous",
        py["pv"].as_str().unwrap(),
        out.previous_state.as_str(),
    );
    c.eq("state", py["st"].as_str().unwrap(), out.state.as_str());
    c.eq(
        "src",
        py["src"].as_str().unwrap(),
        out.local_wpnts_src.as_str(),
    );
    match (&out.transition, py["raw"].as_array()) {
        (Some(t), Some(raw)) => {
            c.eq("raw state", raw[0].as_str().unwrap(), t.state.as_str());
            c.eq("raw src", raw[1].as_str().unwrap(), t.src.as_str());
            c.eq(
                "site",
                py["site"].as_u64().unwrap() as u32,
                t.site.python_line(),
            );
        }
        (None, None) => {}
        (t, raw) => c.fail(format!("transition: python {raw:?}, rust {t:?}")),
    }
    let ids = |v: &Value| -> Vec<i32> {
        v.as_array()
            .unwrap()
            .iter()
            .map(|i| i.as_i64().unwrap() as i32)
            .collect()
    };
    let rust_ot: Vec<i32> = out.overtaking_targets.iter().map(|o| o.id).collect();
    let rust_tr: Vec<i32> = out.trailing_targets.iter().map(|o| o.id).collect();
    c.eq("overtaking targets", ids(&py["ot"]), rust_ot);
    c.eq("trailing targets", ids(&py["tr"]), rust_tr);
    c.eq(
        "local n",
        py["n"].as_u64().unwrap() as usize,
        out.local_wpnts.len(),
    );
    c.eq(
        "local hash",
        u64::from_str_radix(py["h"].as_str().unwrap(), 16).unwrap(),
        hash_wpnts(&out.local_wpnts),
    );
    if let Some(ax) = py["ax"].as_array() {
        c.ax = ax.iter().map(num).collect();
    }
    let ax_expected = std::mem::take(&mut c.ax);
    c.eq("ax len", ax_expected.len(), out.local_wpnts.len());
    for (e, w) in ax_expected.iter().zip(&out.local_wpnts) {
        let err = (e - w.ax_mps2).abs();
        if err > c.max_ax_err {
            c.max_ax_err = err;
        }
        if err > AX_TOL {
            c.fail(format!("ax: python {e}, rust {}", w.ax_mps2));
        }
    }
    c.ax = ax_expected;
    let otc: Vec<bool> = py["otc"]
        .as_array()
        .unwrap()
        .iter()
        .map(|b| b.as_bool().unwrap())
        .collect();
    c.eq("ot section checks", otc, out.ot_section_checks.clone());
    c.eq("low voltage", py["low"].as_bool().unwrap(), out.low_voltage);
    c.eq(
        "publish start",
        py["pub_start"].as_bool().unwrap(),
        out.publish_save_start_traj,
    );
    c.eq("ttl", py["ttl"].as_i64().unwrap(), sm.overtaking_ttl_count);
    c.eq(
        "ttl threshold",
        py["ttl_thr"].as_i64().unwrap(),
        sm.overtaking_ttl_threshold(),
    );
    c.eq("ftg", py["ftg"].as_i64().unwrap(), sm.ftg_counter);
    c.eq("ftg threshold", num(&py["ftg_thr"]), sm.ftg_threshold());
    c.eq(
        "grace",
        py["grace"].as_i64().unwrap(),
        sm.blended_grace_count,
    );
    c.eq(
        "static mode",
        py["static"].as_bool().unwrap(),
        sm.static_overtaking_mode,
    );
    c.eq(
        "frozen",
        py["frozen"].as_bool().unwrap(),
        sm.waypoint_data(CacheId::Recovery).frozen,
    );
    c.eq("max_speed", num(&py["max_speed"]), sm.max_speed);
    c.eq(
        "force_trailing",
        py["force_trailing"].as_bool().unwrap(),
        sm.force_trailing,
    );
    if let Some(mk) = py["mk"].as_array() {
        for (i, v) in out.state_marker_xy.iter().enumerate() {
            if (num(&mk[i]) - v).abs() > 1e-9 {
                c.fail(format!(
                    "state marker: python {mk:?}, rust {:?}",
                    out.state_marker_xy
                ));
            }
        }
        let color = out.state.marker_color();
        for i in 0..3 {
            c.eq("marker colour", num(&mk[2 + i]) as f32, color[i]);
        }
    }
    if let (false, Some(snap)) = (py["snap"].is_null(), out.debug.as_ref()) {
        check_snapshot(c, &py["snap"], snap);
        let mut path = Vec::new();
        json_same(c, &py["snap"], &snap.to_json(), &mut path);
    }
}

/// `prev|site` as the generator names it.
fn site_name(s: TransitionSite) -> &'static str {
    match s {
        TransitionSite::RecoveryHold => "REC_HOLD",
        TransitionSite::TrailingFtg => "TR_FTG",
        TransitionSite::OvertakeHoldEnemy => "OT_HOLD_ENEMY",
        TransitionSite::OvertakeHoldTtl => "OT_HOLD_TTL",
        TransitionSite::StartHold => "START_HOLD",
        TransitionSite::FtgToGb => "FTG_GB",
        TransitionSite::FtgToRecovery => "FTG_REC",
        TransitionSite::FtgToOvertake => "FTG_OT",
        TransitionSite::FtgHold => "FTG_HOLD",
        TransitionSite::NoObstacleGb => "NO_GB",
        TransitionSite::NoObstacleRecovery => "NO_REC",
        TransitionSite::NoObstacleLost => "NO_LOST",
        TransitionSite::ObstacleGb => "OB_GB",
        TransitionSite::ObstacleRecovery => "OB_REC",
        TransitionSite::ObstacleOvertake => "OB_OT",
        TransitionSite::ObstacleTrailingClose => "OB_TR_CLOSE",
        TransitionSite::ObstacleTrailingRecovery => "OB_TR_REC",
        TransitionSite::ObstacleTrailingGbFree => "OB_TR_GBFREE",
        TransitionSite::ObstacleTrailingGbBlocked => "OB_TR_GBBLOCKED",
    }
}

#[test]
fn every_scenario_matches_python_tick_by_tick() {
    let (gb, names) = load_gb();
    let mut failures = Vec::new();
    let mut pairs: HashMap<String, u64> = HashMap::new();
    let mut total = 0usize;
    for name in &names {
        let sc = load_scenario(name, &gb);
        let (mut sm, vel_errors) = sc.build();
        let mut c = Check {
            tick: 0,
            errors: Vec::new(),
            total: 0,
            ax: Vec::new(),
            max_ax_err: 0.0,
        };
        assert_eq!(sc.ticks.len(), sc.doc_expected.len().max(sc.ticks.len()));
        for (k, py) in sc.doc_expected.iter().enumerate() {
            c.tick = k;
            let tick = &sc.ticks[k];
            sc.apply(&mut sm, tick);
            let result = sm.step(tick.now);
            if let Some(ex) = py["exception"].as_str() {
                assert_eq!(ex, "ValueError", "unexpected exception kind in {name}");
                assert!(
                    matches!(result, Err(StepError::NonFinitePose(_))),
                    "{name}: {result:?}"
                );
                continue;
            }
            let out = result.expect("step").clone();
            check_tick(&mut c, py, &out, &sm);
            if let Some(t) = out.transition {
                *pairs
                    .entry(format!(
                        "{}|{}",
                        out.previous_state.as_str(),
                        site_name(t.site)
                    ))
                    .or_default() += 1;
            }
            if out.save_params_requested {
                check_saved_params(&sc, &sm);
            }
            total += 1;
        }
        let errs = vel_errors.lock().unwrap();
        println!(
            "{name:24} {} ticks, {} mismatches, max |ax error| {:.2e}",
            sc.doc_expected.len(),
            c.total,
            c.max_ax_err
        );
        if c.total != 0 || !errs.is_empty() {
            failures.push(format!(
                "{name}: {} mismatches, vel errors {:?}\n  {}",
                c.total,
                errs.iter().take(3).collect::<Vec<_>>(),
                c.errors.join("\n  ")
            ));
        }
    }
    println!("{total} ticks compared");
    assert!(failures.is_empty(), "{}", failures.join("\n"));

    // The Rust run visited exactly the same edges the same number of times.
    let cov = load_json("coverage.json");
    for (k, v) in cov["pairs"].as_object().unwrap() {
        assert_eq!(
            pairs.get(k).copied().unwrap_or(0),
            v.as_u64().unwrap(),
            "edge count differs for {k}"
        );
    }
    for k in pairs.keys() {
        assert!(
            cov["pairs"].get(k).is_some(),
            "edge {k} is outside the generator's table"
        );
    }
}

fn check_saved_params(sc: &Scenario, sm: &StateMachine) {
    let dir = std::env::temp_dir().join(format!("sm_save_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("state_machine_params.yaml");
    std::fs::copy(
        stack_dir().join("stack_master/config/state_machine_params.yaml"),
        &path,
    )
    .unwrap();
    sm.save_params_to_yaml(&path).unwrap();
    let got: serde_yaml::Value =
        serde_yaml::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
    let want: serde_yaml::Value = serde_yaml::to_value(&sc.saved_params).unwrap();
    let block = |v: &serde_yaml::Value| v["state_machine"]["ros__parameters"].clone();
    assert_eq!(block(&got), block(&want), "saved yaml differs");
    std::fs::remove_dir_all(&dir).ok();
}
