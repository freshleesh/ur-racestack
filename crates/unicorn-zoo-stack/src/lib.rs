//! The full UNICORN stack as a `unicorn-zoo` driver.
//!
//! `Driver::Stack { detector, planner: UnicornPlanner, controller: UnicornController }`:
//! the detector slot (default: the stack's own ABD + KF tracker) replaces race.rs's
//! detect/tracking nodes, [`UnicornPlanner`] runs the state machine, planners and
//! prediction, and [`UnicornController`] runs MAP/FTG. See `planner.rs` for the node
//! mapping and the differences from `unicorn-stack`'s `race.rs`.

pub mod config;
pub mod controller;
pub mod planner;

pub use config::{stack_map_dir, OtSectors, UnicornParams, RECOMMENDED_FIXES};
pub use controller::UnicornController;
pub use planner::UnicornPlanner;

use serde_json::{json, Value};
use unicorn_zoo::{build_detector, build_driver, Driver, DriverSpec, RegistryError};

/// Names this crate adds to [`unicorn_zoo::DRIVER_NAMES`].
pub const STACK_DRIVER_NAMES: &[&str] = &["unicorn"];

/// Builds `unicorn` (params: [`UnicornParams`] keys plus `detector`, default `abd_kf`
/// with the tracker fixes from the fix set) or delegates to [`unicorn_zoo::build_driver`].
pub fn build_any_driver(spec: &DriverSpec) -> Result<(Driver, Value), RegistryError> {
    if spec.name != "unicorn" {
        return build_driver(spec);
    }
    let err = |e: String| RegistryError::Params("unicorn".into(), e);
    let mut obj = match &spec.params {
        Value::Object(m) => m.clone(),
        Value::Null => serde_json::Map::new(),
        _ => return Err(err("expected a JSON object".into())),
    };
    let det = obj.remove("detector");
    if let Some(f) = obj.remove("fixes") {
        obj.insert("fixes_spec".into(), f);
    }
    let mut p: UnicornParams =
        serde_json::from_value(Value::Object(obj)).map_err(|e| err(e.to_string()))?;
    p.resolve().map_err(err)?;
    let tracker_fixes: Vec<String> = p
        .fixes
        .iter()
        .filter(|f| {
            ["fix_ttl_dynamic", "fix_invalid_position", "fix_static_flag"].contains(&f.as_str())
        })
        .cloned()
        .collect();
    let det = det.unwrap_or_else(|| json!({"name": "abd_kf", "fixes": tracker_fixes}));
    let (d, decho) = build_detector(&det)?;
    let mut echo = serde_json::to_value(&p).map_err(|e| err(e.to_string()))?;
    if let Value::Object(m) = &mut echo {
        m.insert("fixes".into(), json!(p.fixes));
        m.insert("detector".into(), decho);
    }
    let driver = Driver::stack(
        Box::new(UnicornPlanner::new(p.clone())),
        Box::new(UnicornController::new(p)),
    )
    .with_detector(d);
    Ok((driver, echo))
}
