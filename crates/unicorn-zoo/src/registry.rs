//! Name-to-driver registry, so the CLI can say `mppi:{"samples":1024}`.

use crate::controllers::map_l1::DEFAULT_CONTROLLER_YAML;
use crate::controllers::{
    MapL1, Mpc, MpcParams, Mppi, MppiParams, PurePursuitCtl, PurePursuitParams, Stanley,
    StanleyParams,
};
use crate::detectors::{AbdKf, Dbscan, DbscanParams, Oracle, OracleParams, DEFAULT_TRACKER_YAML};
use crate::planner::RacelinePlanner;
use crate::reactive::{
    DisparityExtender, DisparityParams, FtgConfig, FtgPolicy, GapFollowConfig, GapFollowPolicy,
    WallFollowConfig, WallFollowPolicy,
};
use crate::slots::{Detector, Driver};
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use unicorn_control::L1Params;

/// Every name [`build_driver`] accepts.
pub const DRIVER_NAMES: &[&str] = &[
    "map",
    "pp",
    "stanley",
    "mppi",
    "mppi_st",
    "mpc",
    "mpc_obs",
    "ftg",
    "gap_follow",
    "wall_follow",
    "disparity",
];

#[derive(Debug, thiserror::Error)]
pub enum RegistryError {
    #[error("unknown driver {0:?}; known: {1}")]
    Unknown(String, String),
    #[error("bad parameters for {0}: {1}")]
    Params(String, String),
    #[error("cannot read controller yaml {0}: {1}")]
    Yaml(String, String),
}

/// Every detector name [`build_detector`] accepts.
pub const DETECTOR_NAMES: &[&str] = &["abd_kf", "dbscan", "oracle"];

/// Builds a detector from `"name"` or `{"name": ..., <params>}`. `abd_kf` accepts
/// `tracker_yaml` (path to an `opponent_tracker_params.yaml`; default: the shipped file,
/// embedded) and `fixes` (list of the tracker `fix_*` names).
pub fn build_detector(v: &Value) -> Result<(Box<dyn Detector>, Value), RegistryError> {
    let (name, mut params) = match v {
        Value::String(n) => (n.clone(), serde_json::Map::new()),
        Value::Object(m) => {
            let mut m = m.clone();
            let n = match m.remove("name") {
                Some(Value::String(n)) => n,
                _ => {
                    return Err(RegistryError::Params(
                        "detector".into(),
                        "needs a name".into(),
                    ))
                }
            };
            (n, m)
        }
        _ => {
            return Err(RegistryError::Params(
                "detector".into(),
                "expected a name or object".into(),
            ))
        }
    };
    let err = |e: String| RegistryError::Params(name.clone(), e);
    match name.as_str() {
        "oracle" => {
            let p: OracleParams =
                serde_json::from_value(Value::Object(params)).map_err(|e| err(e.to_string()))?;
            let echo = json!({"name": "oracle", "params": p});
            Ok((Box::new(Oracle::new(p)), echo))
        }
        "dbscan" => {
            let p: DbscanParams =
                serde_json::from_value(Value::Object(params)).map_err(|e| err(e.to_string()))?;
            let echo = json!({"name": "dbscan", "params": p});
            Ok((Box::new(Dbscan::new(p)), echo))
        }
        "abd_kf" => {
            let (text, source) = match params.remove("tracker_yaml") {
                Some(Value::String(path)) => (
                    std::fs::read_to_string(&path)
                        .map_err(|e| RegistryError::Yaml(path.clone(), e.to_string()))?,
                    path,
                ),
                Some(_) => return Err(err("tracker_yaml must be a path".into())),
                None => (DEFAULT_TRACKER_YAML.to_string(), "embedded".to_string()),
            };
            let fixes: Vec<String> = match params.remove("fixes") {
                Some(v) => serde_json::from_value(v).map_err(|e| err(e.to_string()))?,
                None => Vec::new(),
            };
            if let Some(k) = params.keys().next() {
                return Err(err(format!("unknown key {k}")));
            }
            let mut d = AbdKf::from_yaml(&text).map_err(|e| err(e.to_string()))?;
            d.set_fixes(&fixes);
            Ok((
                Box::new(d),
                json!({"name": "abd_kf", "tracker_yaml": source, "fixes": fixes}),
            ))
        }
        _ => Err(RegistryError::Unknown(
            name.clone(),
            DETECTOR_NAMES.join(", "),
        )),
    }
}

/// A driver name plus JSON parameter overrides.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DriverSpec {
    pub name: String,
    #[serde(default)]
    pub params: Value,
}

impl DriverSpec {
    /// Parses `name` or `name:{json}`.
    pub fn parse(s: &str) -> Result<Self, RegistryError> {
        let (name, params) = match s.split_once(':') {
            Some((n, p)) => (
                n.trim(),
                serde_json::from_str(p)
                    .map_err(|e| RegistryError::Params(n.to_string(), e.to_string()))?,
            ),
            None => (s.trim(), Value::Null),
        };
        Ok(Self {
            name: name.to_string(),
            params,
        })
    }
}

/// Parameters shared by the trackers: the planner horizon and speed scale.
#[derive(Debug, Clone, Copy)]
struct PlanCfg {
    horizon: usize,
    speed_scale: f64,
}

fn split<T: DeserializeOwned + Serialize + Default>(
    name: &str,
    params: &Value,
    plan_default: Option<PlanCfg>,
) -> Result<(T, Option<PlanCfg>, Value), RegistryError> {
    let err = |e: serde_json::Error| RegistryError::Params(name.to_string(), e.to_string());
    let mut obj = match params {
        Value::Null => serde_json::Map::new(),
        Value::Object(m) => m.clone(),
        _ => {
            return Err(RegistryError::Params(
                name.into(),
                "expected a JSON object".into(),
            ))
        }
    };
    let plan = match plan_default {
        Some(mut d) => {
            if let Some(h) = obj.remove("plan_horizon") {
                d.horizon = serde_json::from_value(h).map_err(err)?;
            }
            if let Some(s) = obj.remove("plan_speed_scale") {
                d.speed_scale = serde_json::from_value(s).map_err(err)?;
            }
            Some(d)
        }
        None => None,
    };
    let algo: T = serde_json::from_value(Value::Object(obj)).map_err(err)?;
    let mut echo = serde_json::to_value(&algo).map_err(err)?;
    if let (Some(p), Value::Object(m)) = (plan, &mut echo) {
        m.insert("plan_horizon".into(), json!(p.horizon));
        m.insert("plan_speed_scale".into(), json!(p.speed_scale));
    }
    Ok((algo, plan, echo))
}

fn planner(p: Option<PlanCfg>) -> Box<RacelinePlanner> {
    let p = p.expect("trackers always have a plan config");
    Box::new(RacelinePlanner::new(p.horizon, p.speed_scale))
}

/// Builds a driver. Returns it with the fully resolved parameters, for the run record.
/// Every stack driver (trackers) accepts `detector` (see [`build_detector`]); its output
/// reaches the planner as `obs.obstacles`.
///
/// `map` accepts `controller_yaml` (a path to a ROS parameter file with a
/// `controller_manager.ros__parameters` section); without it the shipped
/// `stack_master/config/controller.yaml` values embedded in [`DEFAULT_CONTROLLER_YAML`]
/// are used.
pub fn build_driver(spec: &DriverSpec) -> Result<(Driver, Value), RegistryError> {
    let mut spec = spec.clone();
    let det = match &mut spec.params {
        Value::Object(m) => m.remove("detector"),
        _ => None,
    };
    let (driver, mut echo) = build_plain(&spec)?;
    // `mpc_obs` reads obstacles from the detector slot by default: give it the stack's
    // detector unless one was named or obstacles come from the scan.
    let det = det.or_else(|| {
        (spec.name == "mpc_obs" && echo["obstacles"] == "detector").then(|| json!("abd_kf"))
    });
    match det {
        Some(v) => {
            if matches!(driver, Driver::EndToEnd(_)) {
                return Err(RegistryError::Params(
                    spec.name.clone(),
                    "reactive drivers take no detector".into(),
                ));
            }
            let (d, decho) = build_detector(&v)?;
            if let Value::Object(m) = &mut echo {
                m.insert("detector".into(), decho);
            }
            Ok((driver.with_detector(d), echo))
        }
        None => Ok((driver, echo)),
    }
}

fn build_plain(spec: &DriverSpec) -> Result<(Driver, Value), RegistryError> {
    let name = spec.name.as_str();
    let tracker = Some(PlanCfg {
        horizon: 80,
        speed_scale: 1.0,
    });
    match name {
        "map" => {
            let mut obj = match &spec.params {
                Value::Object(m) => m.clone(),
                Value::Null => serde_json::Map::new(),
                _ => {
                    return Err(RegistryError::Params(
                        name.into(),
                        "expected a JSON object".into(),
                    ))
                }
            };
            let (text, source) = match obj.remove("controller_yaml") {
                Some(Value::String(path)) => (
                    std::fs::read_to_string(&path)
                        .map_err(|e| RegistryError::Yaml(path.clone(), e.to_string()))?,
                    path,
                ),
                Some(_) => {
                    return Err(RegistryError::Params(
                        name.into(),
                        "controller_yaml must be a path".into(),
                    ))
                }
                None => (DEFAULT_CONTROLLER_YAML.to_string(), "embedded".to_string()),
            };
            let params = L1Params::from_ros_yaml(&text)
                .map_err(|e| RegistryError::Yaml(source.clone(), e.to_string()))?;
            let (_unit, plan, mut echo) = split::<Empty>(name, &Value::Object(obj), tracker)?;
            if let Value::Object(m) = &mut echo {
                m.insert("controller_yaml".into(), json!(source));
                m.insert("l1".into(), json!(format!("{params:?}")));
            }
            Ok((
                Driver::stack(planner(plan), Box::new(MapL1::new(params))),
                echo,
            ))
        }
        "pp" => {
            let (p, plan, echo) = split::<PurePursuitParams>(name, &spec.params, tracker)?;
            Ok((
                Driver::stack(planner(plan), Box::new(PurePursuitCtl::new(p))),
                echo,
            ))
        }
        "stanley" => {
            let (p, plan, echo) = split::<StanleyParams>(name, &spec.params, tracker)?;
            Ok((
                Driver::stack(planner(plan), Box::new(Stanley::new(p))),
                echo,
            ))
        }
        "mppi" | "mppi_st" => {
            let mut params = spec.params.clone();
            if name == "mppi_st" {
                let m = match &mut params {
                    Value::Object(m) => m,
                    _ => {
                        params = json!({});
                        params.as_object_mut().expect("just set")
                    }
                };
                m.entry("model").or_insert(json!("single_track"));
            }
            let plan_d = Some(PlanCfg {
                horizon: 150,
                speed_scale: 1.0,
            });
            let (p, plan, echo) = split::<MppiParams>(name, &params, plan_d)?;
            Ok((Driver::stack(planner(plan), Box::new(Mppi::new(p))), echo))
        }
        "mpc_obs" => {
            // Obstacle-aware defaults under the user's overrides.
            let mut base = serde_json::to_value(MpcParams::obstacle_aware())
                .map_err(|e| RegistryError::Params(name.into(), e.to_string()))?;
            if let (Value::Object(b), Value::Object(o)) = (&mut base, &spec.params) {
                for (k, v) in o {
                    if k != "plan_horizon" && k != "plan_speed_scale" {
                        b.insert(k.clone(), v.clone());
                    }
                }
            }
            if let (Value::Object(b), Value::Object(o)) = (&mut base, &spec.params) {
                for k in ["plan_horizon", "plan_speed_scale"] {
                    if let Some(v) = o.get(k) {
                        b.insert(k.into(), v.clone());
                    }
                }
            }
            let (p, plan, echo) = split::<MpcParams>(name, &base, tracker)?;
            Ok((Driver::stack(planner(plan), Box::new(Mpc::new(p))), echo))
        }
        "mpc" => {
            let (p, plan, echo) = split::<MpcParams>(name, &spec.params, tracker)?;
            Ok((Driver::stack(planner(plan), Box::new(Mpc::new(p))), echo))
        }
        "ftg" => {
            let (p, _, echo) = split::<FtgConfig>(name, &spec.params, None)?;
            Ok((Driver::EndToEnd(Box::new(FtgPolicy::new(p))), echo))
        }
        "gap_follow" => {
            let (p, _, echo) = split::<GapFollowConfig>(name, &spec.params, None)?;
            Ok((Driver::EndToEnd(Box::new(GapFollowPolicy::new(p))), echo))
        }
        "wall_follow" => {
            let (p, _, echo) = split::<WallFollowConfig>(name, &spec.params, None)?;
            Ok((Driver::EndToEnd(Box::new(WallFollowPolicy::new(p))), echo))
        }
        "disparity" => {
            let (p, _, echo) = split::<DisparityParams>(name, &spec.params, None)?;
            Ok((Driver::EndToEnd(Box::new(DisparityExtender::new(p))), echo))
        }
        _ => Err(RegistryError::Unknown(
            name.to_string(),
            DRIVER_NAMES.join(", "),
        )),
    }
}

#[derive(Debug, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Empty {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_listed_name_builds() {
        for n in DRIVER_NAMES {
            let (d, echo) = build_driver(&DriverSpec::parse(n).unwrap()).unwrap();
            assert!(!d.name().is_empty());
            assert!(echo.is_object(), "{n}");
        }
    }

    #[test]
    fn overrides_apply_and_unknown_keys_fail() {
        let (_, echo) = build_driver(
            &DriverSpec::parse(r#"mppi:{"samples":64,"plan_horizon":90,"horizon":20}"#).unwrap(),
        )
        .unwrap();
        assert_eq!(echo["samples"], 64);
        assert_eq!(echo["plan_horizon"], 90);
        assert_eq!(echo["horizon"], 20);
        assert!(build_driver(&DriverSpec::parse(r#"pp:{"bogus":1}"#).unwrap()).is_err());
        assert!(build_driver(&DriverSpec::parse("nope").unwrap()).is_err());
        let (_, st) = build_driver(&DriverSpec::parse("mppi_st").unwrap()).unwrap();
        assert_eq!(st["model"], "single_track");
        let (d, e) = build_driver(
            &DriverSpec::parse(r#"pp:{"detector":{"name":"dbscan","eps":0.3}}"#).unwrap(),
        )
        .unwrap();
        assert_eq!(d.detector_name(), Some("dbscan"));
        assert_eq!(e["detector"]["params"]["eps"], 0.3);
        assert!(build_driver(&DriverSpec::parse(r#"ftg:{"detector":"oracle"}"#).unwrap()).is_err());
        assert!(build_driver(&DriverSpec::parse(r#"pp:{"detector":"nope"}"#).unwrap()).is_err());
        for n in DETECTOR_NAMES {
            assert!(build_detector(&json!(n)).is_ok(), "{n}");
        }
    }
}
