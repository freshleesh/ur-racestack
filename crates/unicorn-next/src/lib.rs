//! `unicorn-next`: a next-generation racing driver for the zoo bench (docs/next/DESIGN.md).
//!
//! - [`line`]: an offline minimum-curvature raceline with a friction-circle speed profile.
//! - [`lattice`]: one online planner in which overtaking, following and avoidance are
//!   candidates compared by progress, not discrete states.
//! - [`sampling`]: prototype 2, MPPI with the same objective.
//! - [`predict`]: constant-velocity Frenet prediction of detected objects.
//! - [`filter`]: a planner-agnostic predictive safety filter.
//! - [`physics`]: physical parameters versus the two tuning knobs, and the derivations.
//!
//! Registry: `next`, `next:{"aggressiveness":0.7,"margin":0.15,"filter":true,
//! "planner":"lattice","detector":"abd_kf"}`, and `safe:{"inner":"<driver spec>"}`,
//! which wraps any driver in the filter.

pub mod actuation;
pub mod defend;
pub mod filter;
pub mod lattice;
pub mod line;
pub mod physics;
pub mod policy;
pub mod predict;
pub mod sampling;
pub mod track;
pub mod world;

pub use physics::{Derived, Knobs, Physical};
pub use policy::{NextPolicy, PlannerKind, SafeWrap};

use serde_json::{json, Value};
use unicorn_zoo::{build_detector, Driver, DriverSpec, RegistryError};

/// Driver names this crate builds.
pub const NEXT_DRIVER_NAMES: &[&str] = &["next", "safe", "defend"];

/// Builds `next` or `safe`; `None` for other names. `inner` builds the wrapped driver
/// for `safe` (the bench passes its full builder).
pub fn build(
    spec: &DriverSpec,
    inner: fn(&DriverSpec) -> Result<(Driver, Value), RegistryError>,
) -> Option<Result<(Driver, Value), RegistryError>> {
    let err = |n: &str, e: String| RegistryError::Params(n.into(), e);
    let mut obj = match &spec.params {
        Value::Object(m) => m.clone(),
        Value::Null => serde_json::Map::new(),
        _ => {
            return Some(Err(err(&spec.name, "expected a JSON object".into())));
        }
    };
    match spec.name.as_str() {
        "next" => Some((|| {
            let use_filter = match obj.remove("filter") {
                Some(Value::Bool(b)) => b,
                None => true,
                Some(_) => return Err(err("next", "filter must be a bool".into())),
            };
            let planner: PlannerKind = match obj.remove("planner") {
                Some(v) => serde_json::from_value(v).map_err(|e| err("next", e.to_string()))?,
                None => PlannerKind::Lattice,
            };
            let delay_id = match obj.remove("delay_id") {
                Some(Value::Bool(b)) => b,
                None => true,
                Some(_) => return Err(err("next", "delay_id must be a bool".into())),
            };
            // Actuation model of the identification: "pure" (default, as before) or "lag"
            // (dead time + first-order lag, `actuation.rs`).
            let delay_model: filter::DelayModel = match obj.remove("delay_model") {
                Some(v) => serde_json::from_value(v)
                    .map_err(|e| err("next", format!("delay_model: {e}")))?,
                None => filter::DelayModel::Pure,
            };
            let reverse_escape = match obj.remove("reverse_escape") {
                Some(Value::Bool(b)) => b,
                None => true,
                Some(_) => return Err(err("next", "reverse_escape must be a bool".into())),
            };
            let loc_sigma = match obj.remove("loc_sigma") {
                Some(Value::Number(n)) => n.as_f64().unwrap_or(physics::LOC_SIGMA),
                None => physics::LOC_SIGMA,
                Some(_) => return Err(err("next", "loc_sigma must be a number [m]".into())),
            };
            let v_cap = match obj.remove("v_cap") {
                Some(Value::Number(n)) => n.as_f64().unwrap_or(f64::INFINITY),
                None => f64::INFINITY,
                Some(_) => return Err(err("next", "v_cap must be a number [m/s]".into())),
            };
            let mut gain = |k: &str| match obj.remove(k) {
                Some(Value::Number(n)) => Ok(n.as_f64()),
                None => Ok(None),
                Some(_) => Err(err("next", format!("{k} must be a number [1/s]"))),
            };
            let kp = (gain("kp_acc")?, gain("kp_brake")?);
            let det = obj.remove("detector").unwrap_or(json!("abd_kf"));
            let knobs: Knobs = serde_json::from_value(Value::Object(obj))
                .map_err(|e| err("next", e.to_string()))?;
            let (d, decho) = build_detector(&det)?;
            let mut echo = json!({
                "aggressiveness": knobs.aggressiveness,
                "margin": knobs.margin,
                "filter": use_filter,
                "delay_id": delay_id,
                "loc_sigma": loc_sigma,
                "reverse_escape": reverse_escape,
                "kp_acc": kp.0,
                "kp_brake": kp.1,
                "v_cap": if v_cap.is_finite() { json!(v_cap) } else { Value::Null },
                "planner": planner,
                "detector": decho,
            });
            // Echoed only when set, so the default's echo stays as before.
            if delay_model != filter::DelayModel::Pure {
                echo["delay_model"] = json!(delay_model);
            }
            let mut pol = NextPolicy::new(knobs, use_filter, planner, d);
            pol.delay_id = delay_id;
            pol.delay_model = delay_model;
            pol.loc_sigma = loc_sigma;
            pol.reverse_escape = reverse_escape;
            pol.v_cap = v_cap;
            pol.kp = kp;
            Ok((Driver::EndToEnd(Box::new(pol)), echo))
        })()),
        "safe" => Some((|| {
            let inner_s = match obj.remove("inner") {
                Some(Value::String(s)) => s,
                _ => return Err(err("safe", "needs \"inner\": \"<driver spec>\"".into())),
            };
            let det = obj.remove("detector").unwrap_or(json!("abd_kf"));
            if let Some(k) = obj.keys().next() {
                return Err(err("safe", format!("unknown key {k}")));
            }
            let ispec = DriverSpec::parse(&inner_s)?;
            let (drv, iecho) = inner(&ispec)?;
            let (d, decho) = build_detector(&det)?;
            Ok((
                Driver::EndToEnd(Box::new(SafeWrap::new(drv, d))),
                json!({"inner": inner_s, "inner_params": iecho, "detector": decho}),
            ))
        })()),
        "defend" => Some((|| {
            let p: defend::DefendParams = serde_json::from_value(Value::Object(obj))
                .map_err(|e| err("defend", e.to_string()))?;
            let echo = serde_json::to_value(p).map_err(|e| err("defend", e.to_string()))?;
            Ok((Driver::EndToEnd(Box::new(defend::Defender::new(p))), echo))
        })()),
        _ => None,
    }
}
