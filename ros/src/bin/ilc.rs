//! UNICORN Racing: lap-to-lap learning of ff's feed-forward curvature (team/crates/unicorn-ilc, 2026-12-08).
//!
//! In : `/ff/debug` (ff_controller: e, e_psi, kappa_ff, kappa_cmd, delta, v_cmd, g, s, v, yaw_rate).
//! Out: `/ilc/kappa` (std_msgs/Float64MultiArray, latched): `[ds, k_0, k_1, ...]`, the correction per raceline bin
//!      that ff adds to its feed-forward curvature at its preview point; `/ilc/state` (String JSON, per lap).
//! Parameters: `raceline` (the csv ff follows; its length sets the bins), `gain` 0.3, `lead_m` 1.5, `smooth_m` 1.0,
//! `max` 0.3 1/m, `ds` 0.1 m, `load_path` (optional CSV to load on start), `save_path` (optional CSV to write after
//! each learned lap), `freeze` (bool, default false: publish loaded table read-only without further learning).
//! Speed (2026-12-22, `speed` true): also learns a factor on the planned speed per bin (unicorn_ilc::SpeedIlc: down
//! where the car understeered or ran wide, and before it; up where the lap was clean) -> `/ilc/speed` (latched
//! `[ds, f_0, f_1, ...]`), ff multiplies its target speed by it. `speed_*` parameters = SpeedParams fields,
//! `speed_load_path` / `speed_save_path` as the curvature table's.

use futures::executor::LocalPool;
use r2r::std_msgs::msg::{Float64MultiArray, String as StringMsg};
use r2r::QosProfile;
use std::cell::RefCell;
use std::path::Path;
use std::rc::Rc;
use unicorn_ilc::{Ilc, Params, SpeedIlc, SpeedParams};
use unicorn_nodes::node_util::{bool_or, f64_or, on_msg, str_or};
use unicorn_nodes::{latched_qos, params_to_yaml, spin, NodeResult};

fn load_table(path: &str, expected_n: usize, max_abs: f64) -> Result<Vec<f64>, String> {
    let txt = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let mut ks = Vec::new();
    for line in txt.lines() {
        let l = line.trim();
        if l.is_empty() || l.starts_with('#') || l.starts_with("s_m") {
            continue;
        }
        let mut parts = l.split(',');
        let _s = parts.next();
        let Some(kv) = parts.next() else { return Err(format!("{path}: bad row '{l}'")) };
        let k: f64 = kv.trim().parse().map_err(|e| format!("{path}: bad float '{kv}': {e}"))?;
        if !k.is_finite() {
            return Err(format!("{path}: non-finite k"));
        }
        ks.push(k.clamp(-max_abs, max_abs));
    }
    if ks.len() != expected_n {
        return Err(format!("{path}: bin count {} != expected {expected_n} (map/raceline changed?)", ks.len()));
    }
    Ok(ks)
}

fn save_rows(path: &str, head: &str, ds: f64, v: &[f64]) -> Result<(), String> {
    let p = Path::new(path);
    if let Some(parent) = p.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|e| format!("mkdir {}: {e}", parent.display()))?;
        }
    }
    let mut out = head.to_string();
    for (i, &k) in v.iter().enumerate() {
        out.push_str(&format!("{:.4},{:.6}\n", i as f64 * ds, k));
    }
    let tmp = format!("{path}.tmp");
    std::fs::write(&tmp, out).map_err(|e| format!("write {tmp}: {e}"))?;
    std::fs::rename(&tmp, path).map_err(|e| format!("rename {tmp} -> {path}: {e}"))
}

fn save_table(path: &str, ilc: &Ilc) -> Result<(), String> {
    let p = Path::new(path);
    if let Some(parent) = p.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|e| format!("mkdir {}: {e}", parent.display()))?;
        }
    }
    let mut out = format!("# ilc_kappa ds={:.6} n={} length={:.4}\ns_m,k_radpm\n", ilc.ds, ilc.k.len(), ilc.length);
    for (i, &k) in ilc.k.iter().enumerate() {
        out.push_str(&format!("{:.4},{:.6}\n", i as f64 * ilc.ds, k));
    }
    let tmp = format!("{path}.tmp");
    std::fs::write(&tmp, out).map_err(|e| format!("write {tmp}: {e}"))?;
    std::fs::rename(&tmp, path).map_err(|e| format!("rename {tmp} -> {path}: {e}"))
}

/// Closed raceline length from the csv (s of the last point + the step back to the first).
fn raceline_length(path: &str) -> Option<f64> {
    let txt = std::fs::read_to_string(path).ok()?;
    let mut lines = txt.lines();
    let head: Vec<&str> = lines.next()?.split(',').map(str::trim).collect();
    let col = |n: &str| head.iter().position(|h| *h == n);
    let (is, ix, iy) = (col("s_m")?, col("x_m")?, col("y_m")?);
    let rows: Vec<Vec<f64>> = lines.filter_map(|l| l.split(',').map(|v| v.trim().parse().ok()).collect()).collect();
    let (a, b) = (rows.first()?, rows.last()?);
    Some(b[is] + (a[ix] - b[ix]).hypot(a[iy] - b[iy]))
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "ilc", "")?;
    let y = params_to_yaml(&node);
    let logger = node.logger().to_string();
    let path = str_or(&y, "raceline", "");
    let Some(length) = raceline_length(&path) else {
        r2r::log_error!(&logger, "ilc: cannot read the raceline length from '{path}' (param raceline)");
        std::process::exit(1);
    };
    let d = Params::default();
    let p = Params {
        ds: f64_or(&y, "ds", d.ds),
        gain: f64_or(&y, "gain", d.gain),
        lead_m: f64_or(&y, "lead_m", d.lead_m),
        lead_time: f64_or(&y, "lead_time", d.lead_time),
        smooth_m: f64_or(&y, "smooth_m", d.smooth_m),
        max: f64_or(&y, "max", d.max),
        min_coverage: f64_or(&y, "min_coverage", d.min_coverage),
        fill_m: f64_or(&y, "fill_m", d.fill_m),
    };
    let load_path = str_or(&y, "load_path", "");
    let save_path = str_or(&y, "save_path", "");
    let freeze = bool_or(&y, "freeze", false);
    let mut ilc_inst = Ilc::new(length, p);
    if !load_path.is_empty() {
        match load_table(&load_path, ilc_inst.k.len(), ilc_inst.p.max) {
            Ok(ks) => {
                let max_k = ks.iter().fold(0.0f64, |m, x| m.max(x.abs()));
                ilc_inst.k = ks;
                r2r::log_info!(&logger, "ilc: loaded {} bins from {load_path} (max |k| {max_k:.3}, freeze={freeze})", ilc_inst.k.len());
            }
            Err(e) => {
                r2r::log_warn!(&logger, "ilc: could not load {load_path} ({e}); starting from 0");
            }
        }
    }
    r2r::log_info!(
        &logger,
        "ilc: {path} {length:.2} m, gain {} lead_t {} s (fallback {} m) smooth {} m max {} 1/m, freeze={freeze}, save='{save_path}'",
        ilc_inst.p.gain, ilc_inst.p.lead_time, ilc_inst.p.lead_m, ilc_inst.p.smooth_m, ilc_inst.p.max
    );
    // speed factor (optional)
    let learn_speed = bool_or(&y, "speed", false);
    let sd = SpeedParams::default();
    let sp_p = SpeedParams {
        ds: f64_or(&y, "ds", sd.ds),
        gain_down: f64_or(&y, "speed_gain_down", sd.gain_down),
        gain_up: f64_or(&y, "speed_gain_up", sd.gain_up),
        f_min: f64_or(&y, "speed_f_min", sd.f_min),
        f_max: f64_or(&y, "speed_f_max", sd.f_max),
        us_ratio: f64_or(&y, "speed_us_ratio", sd.us_ratio),
        ay_min: f64_or(&y, "speed_ay_min", sd.ay_min),
        e_ok: f64_or(&y, "speed_e_ok", sd.e_ok),
        e_bad: f64_or(&y, "speed_e_bad", sd.e_bad),
        back_m: f64_or(&y, "speed_back_m", sd.back_m),
        smooth_m: f64_or(&y, "speed_smooth_m", sd.smooth_m),
        min_coverage: f64_or(&y, "min_coverage", sd.min_coverage),
        fill_m: f64_or(&y, "fill_m", sd.fill_m),
    };
    let mut speed_inst = SpeedIlc::new(length, sp_p);
    let speed_load = str_or(&y, "speed_load_path", "");
    let speed_save = str_or(&y, "speed_save_path", "");
    if !speed_load.is_empty() {
        match load_table(&speed_load, speed_inst.f.len(), 10.0) {
            Ok(fs) => {
                speed_inst.f = fs.iter().map(|f| f.clamp(speed_inst.p.f_min, speed_inst.p.f_max)).collect();
                r2r::log_info!(&logger, "ilc speed: loaded {} bins from {speed_load}", speed_inst.f.len());
            }
            Err(e) => r2r::log_warn!(&logger, "ilc speed: could not load {speed_load} ({e}); starting from 1"),
        }
    }
    let have_speed = learn_speed || !speed_load.is_empty();
    let speed = Rc::new(RefCell::new(speed_inst));
    let ilc = Rc::new(RefCell::new(ilc_inst));
    let pool = LocalPool::new();
    let sp = pool.spawner();
    let kpub = node.create_publisher::<Float64MultiArray>("/ilc/kappa", latched_qos())?;
    let spub = node.create_publisher::<StringMsg>("/ilc/state", QosProfile::default().keep_last(10))?;
    let table = |i: &Ilc| Float64MultiArray { data: std::iter::once(i.ds).chain(i.k.iter().copied()).collect(), ..Default::default() };
    kpub.publish(&table(&ilc.borrow()))?;
    let fpub = node.create_publisher::<Float64MultiArray>("/ilc/speed", latched_qos())?;
    let ftable = |i: &SpeedIlc| Float64MultiArray { data: std::iter::once(i.ds).chain(i.f.iter().copied()).collect(), ..Default::default() };
    if have_speed {
        fpub.publish(&ftable(&speed.borrow()))?;
    }
    let mut lap = 0u32;
    on_msg::<Float64MultiArray, _>(&mut node, &sp, "/ff/debug", QosProfile::default().keep_last(50), move |m| {
        if freeze {
            return;
        }
        // e, e_psi, kappa_ff, kappa_cmd, delta, v_cmd, g, s, v, yaw_rate, on raceline, raceline s, ILC weight
        // Moving only. Field 11 (ff since 2026-12-22) is the raceline s also on a local plan (s of field 7 is then the
        // plan's own). Both learn on the raceline and on a local plan that runs on it (field 13: the plan within
        // 5 cm of the raceline from 2 m behind the car to 2 m past its preview), not around an obstacle.
        if m.data.len() < 9 || m.data[8] < 0.5 {
            return;
        }
        let s_line = m.data.get(11).copied().unwrap_or(m.data[7]);
        // field 13: the plan's offset from the raceline around the car (ff since 2026-12-22)
        let on_line = m.data.get(10).is_none_or(|&g| g > 0.5) || m.data.get(13).is_some_and(|&off| off <= 0.05);
        if learn_speed && m.data.len() >= 10 && on_line {
            let sst = speed.borrow_mut().push(s_line, m.data[0], m.data[8], m.data[9], m.data[3]);
            if let Some(sst) = sst {
                let si = speed.borrow();
                if sst.learned {
                    let _ = fpub.publish(&ftable(&si));
                    if !speed_save.is_empty() {
                        let head = format!("# ilc_speed ds={:.6} n={} length={:.4}\ns_m,factor\n", si.ds, si.f.len(), si.length);
                        if let Err(e) = save_rows(&speed_save, &head, si.ds, &si.f) {
                            r2r::log_warn!(&logger, "ilc speed: save failed: {e}");
                        }
                    }
                }
                r2r::log_info!(&logger, "speed: {} (down {:.0} % / up {:.0} % of the lap), factor {:.3}..{:.3}",
                    if sst.learned { "learned" } else { "skipped" }, sst.down * 100.0, sst.up * 100.0, sst.f_min, sst.f_max);
            }
        }
        if !on_line {
            return;
        }
        let st = ilc.borrow_mut().push_v(s_line, m.data[0], m.data[8]);
        if let Some(st) = st {
            lap += 1;
            let i = ilc.borrow();
            if st.learned {
                let _ = kpub.publish(&table(&i));
                if !save_path.is_empty() {
                    if let Err(e) = save_table(&save_path, &i) {
                        r2r::log_warn!(&logger, "ilc: save failed: {e}");
                    } else {
                        r2r::log_info!(&logger, "ilc: saved {} bins -> {save_path}", i.k.len());
                    }
                }
            }
            let j = serde_json::json!({"lap": lap, "learned": st.learned, "coverage": st.coverage,
                "mean_abs_e_cm": st.mean_abs_e * 100.0, "max_abs_e_cm": st.max_abs_e * 100.0, "max_abs_k": st.max_abs_k});
            let _ = spub.publish(&StringMsg { data: j.to_string() });
            r2r::log_info!(&logger, "lap {lap}: mean |e| {:.1} cm, max {:.1} cm, coverage {:.0} % -> {} (max |k| {:.3})",
                st.mean_abs_e * 100.0, st.max_abs_e * 100.0, st.coverage * 100.0, if st.learned { "learned" } else { "skipped" }, st.max_abs_k);
        }
    })?;
    spin(node, pool)
}
