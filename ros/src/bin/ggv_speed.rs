//! UNICORN Racing: online grip envelope -> speed (team/crates/unicorn-ggv, 2026-12-23).
//!
//! In : `/ff/debug` (ff_controller: kappa_ff [2], v [8], yaw_rate [9]), the raceline csv (`raceline`, the one ff follows).
//! Out: `/ilc/speed` (latched `[ds, f_0, f_1, ...]`): per raceline bin, the speed of the profile the learned envelope
//!      allows divided by the raceline's own (`f_min`..`f_max`); ff multiplies its target speed by it, as with the
//!      ILC's speed table (do not run both: ilc `speed` false). `/ggv/state` (JSON, every `publish_s`): the limits.
//! The envelope learns all the time; the table is recomputed every `publish_s` s. `acc` / `brk` [m/s^2]: the
//! profile's longitudinal limits. `lag` [s]: the yaw rate follows the path curvature this much later.
//! `load_path` / `save_path`: the envelope as CSV (v, left, right) to start from / to write after each update.
//! `e_ok` / `e_bad` [m]: the limit rises only within `e_ok` of the line; beyond `e_bad` counts as out of grip.
//! `zero_kappa` (bool): also publish an all-zero `/ilc/kappa`, so ff drops a curvature ILC table it still holds from
//! an earlier run (a "grip envelope only" test, 2026-12-23).

use futures::executor::LocalPool;
use r2r::std_msgs::msg::{Float64MultiArray, String as StringMsg};
use r2r::QosProfile;
use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;
use std::time::Duration;
use unicorn_ggv::{speed_profile, Envelope, Params};
use unicorn_nodes::node_util::{f64_or, on_msg, on_timer, str_or};
use unicorn_nodes::{latched_qos, params_to_yaml, spin, NodeResult};

struct St {
    env: Envelope,
    hist: VecDeque<(f64, f64)>,
    t_last: Option<f64>,
    t0: std::time::Instant,
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "ggv_speed", "")?;
    let y = params_to_yaml(&node);
    let lg = node.logger().to_string();
    let path = str_or(&y, "raceline", "");
    let txt = std::fs::read_to_string(&path).map_err(|e| format!("raceline '{path}': {e}"))?;
    let mut lines = txt.lines();
    let head: Vec<String> = lines.next().unwrap_or_default().split(',').map(|h| h.trim().to_string()).collect();
    let col = |n: &str| head.iter().position(|h| h == n).ok_or(format!("{path}: no column {n}"));
    let (is, ik, iv) = (col("s_m")?, col("kappa_radpm")?, col("vx_mps")?);
    let rows: Vec<Vec<f64>> = lines.filter_map(|l| l.split(',').map(|v| v.trim().parse().ok()).collect()).collect();
    if rows.len() < 10 {
        return Err(format!("{path}: too few rows").into());
    }
    let k: Vec<f64> = rows.iter().map(|r| r[ik]).collect();
    let v_line: Vec<f64> = rows.iter().map(|r| r[iv]).collect();
    let ds = rows[1][is] - rows[0][is];
    let d = Params::default();
    let p = Params {
        init: f64_or(&y, "init", d.init),
        min: f64_or(&y, "min", d.min),
        max: f64_or(&y, "max", d.max),
        rise: f64_or(&y, "rise", d.rise),
        fall: f64_or(&y, "fall", d.fall),
        margin: f64_or(&y, "margin", d.margin),
        e_ok: f64_or(&y, "e_ok", d.e_ok),
        e_bad: f64_or(&y, "e_bad", d.e_bad),
        ..d
    };
    let (acc, brk) = (f64_or(&y, "acc", 5.0), f64_or(&y, "brk", 6.0));
    let (f_min, f_max) = (f64_or(&y, "f_min", 0.6), f64_or(&y, "f_max", 1.15));
    let lag = f64_or(&y, "lag", 0.12);
    let publish_s = f64_or(&y, "publish_s", 2.0);
    let v_cap = f64_or(&y, "v_cap", v_line.iter().copied().fold(0.0, f64::max));
    let save = str_or(&y, "save_path", "");
    let mut env = Envelope::new(p);
    let load = str_or(&y, "load_path", "");
    if !load.is_empty() {
        match std::fs::read_to_string(&load) {
            Ok(t) => {
                for l in t.lines().filter(|l| !l.starts_with('#') && !l.starts_with('v')) {
                    let f: Vec<f64> = l.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                    if f.len() == 3 {
                        let b = ((f[0] / env.p.dv).round() as usize).min(env.left.len() - 1);
                        env.left[b] = f[1].clamp(env.p.min, env.p.max);
                        env.right[b] = f[2].clamp(env.p.min, env.p.max);
                    }
                }
                r2r::log_info!(&lg, "envelope loaded from {load}");
            }
            Err(e) => r2r::log_warn!(&lg, "no envelope at {load} ({e}): starting from {}", env.p.init),
        }
    }
    r2r::log_info!(&lg, "ggv_speed: {path} ({} pts, ds {ds:.3} m), init {} m/s^2, acc {acc} brk {brk}, factor {f_min}..{f_max}", k.len(), env.p.init);
    let st = Rc::new(RefCell::new(St { env, hist: VecDeque::new(), t_last: None, t0: std::time::Instant::now() }));
    let pool = LocalPool::new();
    let sp = pool.spawner();
    {
        let s = st.clone();
        on_msg::<Float64MultiArray, _>(&mut node, &sp, "/ff/debug", QosProfile::default().keep_last(50), move |m| {
            let d = &m.data;
            if d.len() < 10 {
                return;
            }
            let mut st = s.borrow_mut();
            let t = st.t0.elapsed().as_secs_f64();
            let dt = st.t_last.map_or(0.0, |tl| (t - tl).clamp(0.0, 0.1));
            st.t_last = Some(t);
            st.hist.push_back((t, d[2]));
            while st.hist.len() > 1 && st.hist[1].0 <= t - lag {
                st.hist.pop_front();
            }
            let (v, yaw) = (d[8], d[9]);
            let asked = v * v * st.hist[0].1;
            st.env.update_e(v, v * yaw, asked, d[0], dt);
        })?;
    }
    let fpub = node.create_publisher::<Float64MultiArray>("/ilc/speed", latched_qos())?;
    let zero_kappa = unicorn_nodes::node_util::bool_or(&y, "zero_kappa", false);
    let kpub = node.create_publisher::<Float64MultiArray>("/ilc/kappa", latched_qos())?;
    if zero_kappa {
        kpub.publish(&Float64MultiArray { data: std::iter::once(ds).chain(std::iter::repeat(0.0).take(k.len())).collect(), ..Default::default() })?;
        r2r::log_info!(&lg, "published a zero /ilc/kappa: no curvature ILC in ff");
    }
    let spub = node.create_publisher::<StringMsg>("/ggv/state", QosProfile::default().keep_last(5))?;
    {
        let s = st.clone();
        on_timer(&mut node, &sp, Duration::from_secs_f64(publish_s), move || {
            let st = s.borrow();
            let v_new = speed_profile(&k, ds, &st.env, acc, brk, v_cap);
            let f: Vec<f64> = v_new.iter().zip(&v_line).map(|(a, b)| if *b > 0.05 { (a / b).clamp(f_min, f_max) } else { 1.0 }).collect();
            let mut data = vec![ds];
            data.extend(&f);
            let _ = fpub.publish(&Float64MultiArray { data, ..Default::default() });
            let lap = |v: &[f64]| v.iter().map(|x| ds / x.max(0.3)).sum::<f64>();
            let at = |v: f64| [st.env.limit(v, 1.0), st.env.limit(v, -1.0)];
            let j = serde_json::json!({"ok": st.env.n_ok, "understeer": st.env.n_us,
                "limit_lr_2ms": at(2.0), "limit_lr_3ms": at(3.0), "limit_lr_4ms": at(4.0), "limit_lr_5ms": at(5.0),
                "lap_profile_s": lap(&v_new), "lap_line_s": lap(&v_line),
                "factor_min": f.iter().copied().fold(f64::INFINITY, f64::min), "factor_max": f.iter().copied().fold(0.0, f64::max)});
            let _ = spub.publish(&StringMsg { data: j.to_string() });
            if !save.is_empty() {
                let mut out = String::from("# ggv envelope: a_y limit [m/s^2] per speed\nv_mps,left,right\n");
                for i in 0..st.env.left.len() {
                    out.push_str(&format!("{:.2},{:.4},{:.4}\n", i as f64 * st.env.p.dv, st.env.left[i], st.env.right[i]));
                }
                let _ = std::fs::write(&save, out);
            }
        })?;
    }
    spin(node, pool)
}
