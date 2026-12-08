//! UNICORN Racing: lap-to-lap learning of ff's feed-forward curvature (team/crates/unicorn-ilc, 2026-12-08).
//!
//! In : `/ff/debug` (ff_controller: e, e_psi, kappa_ff, kappa_cmd, delta, v_cmd, g, s, v, yaw_rate).
//! Out: `/ilc/kappa` (std_msgs/Float64MultiArray, latched): `[ds, k_0, k_1, ...]`, the correction per raceline bin
//!      that ff adds to its feed-forward curvature at its preview point; `/ilc/state` (String JSON, per lap).
//! Parameters: `raceline` (the csv ff follows; its length sets the bins), `gain` 0.3, `lead_m` 1.5, `smooth_m` 1.0,
//! `max` 0.3 1/m, `ds` 0.1 m. Restart the node to forget what it learned (ff keeps the last table until it gets a
//! new one; ff's param `ilc` false ignores it).

use futures::executor::LocalPool;
use r2r::std_msgs::msg::{Float64MultiArray, String as StringMsg};
use r2r::QosProfile;
use std::cell::RefCell;
use std::rc::Rc;
use unicorn_ilc::{Ilc, Params};
use unicorn_nodes::node_util::{f64_or, on_msg, str_or};
use unicorn_nodes::{latched_qos, params_to_yaml, spin, NodeResult};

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
        smooth_m: f64_or(&y, "smooth_m", d.smooth_m),
        max: f64_or(&y, "max", d.max),
        min_coverage: f64_or(&y, "min_coverage", d.min_coverage),
        fill_m: f64_or(&y, "fill_m", d.fill_m),
    };
    r2r::log_info!(&logger, "ilc: {path} {length:.2} m, gain {} lead {} m smooth {} m max {} 1/m", p.gain, p.lead_m, p.smooth_m, p.max);
    let ilc = Rc::new(RefCell::new(Ilc::new(length, p)));
    let pool = LocalPool::new();
    let sp = pool.spawner();
    let kpub = node.create_publisher::<Float64MultiArray>("/ilc/kappa", latched_qos())?;
    let spub = node.create_publisher::<StringMsg>("/ilc/state", QosProfile::default().keep_last(10))?;
    let table = |i: &Ilc| Float64MultiArray { data: std::iter::once(i.ds).chain(i.k.iter().copied()).collect(), ..Default::default() };
    kpub.publish(&table(&ilc.borrow()))?;
    let mut lap = 0u32;
    on_msg::<Float64MultiArray, _>(&mut node, &sp, "/ff/debug", QosProfile::default().keep_last(50), move |m| {
        // e, e_psi, kappa_ff, kappa_cmd, delta, v_cmd, g, s, v, yaw_rate
        // only while ff follows the raceline (field 10, ff since 2026-12-08), not a local plan, and moving
        if m.data.len() < 9 || m.data[8] < 0.5 || m.data.get(10).is_some_and(|&g| g < 0.5) {
            return;
        }
        let st = ilc.borrow_mut().push(m.data[7], m.data[0]);
        if let Some(st) = st {
            lap += 1;
            let i = ilc.borrow();
            if st.learned {
                let _ = kpub.publish(&table(&i));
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
