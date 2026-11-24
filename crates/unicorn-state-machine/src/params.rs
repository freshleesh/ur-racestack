//! Parameters: `state_machine_params.py`, the planner yamls and `racecar_f110.ini`.

use serde::Deserialize;
use std::path::Path;

#[derive(Debug, thiserror::Error)]
pub enum ParamError {
    #[error("cannot read {path}: {source}")]
    Io {
        path: String,
        source: std::io::Error,
    },
    #[error("bad yaml: {0}")]
    Yaml(#[from] serde_yaml::Error),
    #[error("bad json in ini value {key}: {source}")]
    Json {
        key: String,
        source: serde_json::Error,
    },
    #[error("missing {0}")]
    Missing(String),
    #[error("parameter {name}: value {value} is outside the declared range [{lo}, {hi}]")]
    OutOfRange {
        name: String,
        value: f64,
        lo: f64,
        hi: f64,
    },
    #[error("parameter {0} is read at startup and cannot be changed")]
    ReadOnly(String),
    #[error("parameter {0}: wrong type")]
    WrongType(String),
}

/// Value of a live parameter update. A ROS parameter of any other type maps to `Other`.
#[derive(Debug, Clone, PartialEq)]
pub enum ParamValue {
    Bool(bool),
    Int(i64),
    Double(f64),
    Str(String),
    Other,
}

impl ParamValue {
    fn as_f64(&self, name: &str) -> Result<f64, ParamError> {
        match self {
            ParamValue::Double(v) => Ok(*v),
            ParamValue::Int(v) => Ok(*v as f64),
            _ => Err(ParamError::WrongType(name.to_string())),
        }
    }

    fn as_bool(&self, name: &str) -> Result<bool, ParamError> {
        match self {
            ParamValue::Bool(v) => Ok(*v),
            _ => Err(ParamError::WrongType(name.to_string())),
        }
    }
}

/// `StateMachineParams`. Names and defaults are the original's; `racecar_version` defaults to
/// "NUCX" in the code although the shipped yaml says "CAR".
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default)]
pub struct StateMachineParams {
    pub rate: i64,
    pub n_loc_wpnts: usize,
    pub timetrials_only: bool,
    pub sim: bool,
    pub measure: bool,
    pub racecar_version: String,
    pub ot_planner: String,
    pub track_length: f64,
    pub volt_threshold: f64,
    pub gb_ego_width_m: f64,
    pub gb_horizon_m: f64,
    pub interest_horizon_m: f64,
    pub overtaking_horizon_m: f64,
    pub emergency_break_horizon: f64,
    pub overtake_min_closing_mps: f64,
    pub lateral_width_gb_m: f64,
    pub lateral_width_ot_m: f64,
    pub splini_hyst_timer_sec: f64,
    pub splini_ttl: f64,
    pub pred_splini_ttl: f64,
    pub overtaking_ttl_sec: f64,
    pub ftg_speed_mps: f64,
    pub ftg_timer_sec: f64,
    pub ftg_active: bool,
    #[serde(rename = "force_GBTRACK")]
    pub force_gbtrack: bool,
    pub use_force_trailing: bool,
    pub save_start_traj: bool,
    pub save_params: bool,
    /// Map name, from the launch file.
    pub map: String,
    /// Makes `close_to_raceline` check the heading, as `state_machine_node.py:766` intended. Off by
    /// default, which keeps the original's behaviour. Read at startup only.
    pub fix_heading_check: bool,
}

impl Default for StateMachineParams {
    fn default() -> Self {
        Self {
            rate: 80,
            n_loc_wpnts: 80,
            timetrials_only: false,
            sim: true,
            measure: false,
            racecar_version: "NUCX".into(),
            ot_planner: "lane_change".into(),
            track_length: 1.0,
            volt_threshold: 11.0,
            gb_ego_width_m: 0.4,
            gb_horizon_m: 15.0,
            interest_horizon_m: 20.0,
            overtaking_horizon_m: 6.9,
            emergency_break_horizon: 0.5,
            overtake_min_closing_mps: 2.5,
            lateral_width_gb_m: 0.3,
            lateral_width_ot_m: 0.3,
            splini_hyst_timer_sec: 0.7,
            splini_ttl: 2.0,
            pred_splini_ttl: 2.0,
            overtaking_ttl_sec: 3.0,
            ftg_speed_mps: 0.1,
            ftg_timer_sec: 3.0,
            ftg_active: false,
            force_gbtrack: false,
            use_force_trailing: false,
            save_start_traj: false,
            save_params: false,
            map: String::new(),
            fix_heading_check: false,
        }
    }
}

impl StateMachineParams {
    /// Parses `state_machine_params.yaml` (`state_machine: ros__parameters: ...`).
    pub fn from_ros_yaml(text: &str) -> Result<Self, ParamError> {
        #[derive(Deserialize)]
        struct Node {
            #[allow(non_snake_case)]
            ros__parameters: StateMachineParams,
        }
        #[derive(Deserialize)]
        struct File {
            state_machine: Node,
        }
        Ok(serde_yaml::from_str::<File>(text)?
            .state_machine
            .ros__parameters)
    }

    pub fn load(path: impl AsRef<Path>) -> Result<Self, ParamError> {
        Self::from_ros_yaml(&read(path.as_ref())?)
    }

    /// Whether [`StateMachine::set_param`](crate::StateMachine::set_param) would accept this,
    /// without applying it.
    pub fn check(&self, name: &str, value: &ParamValue) -> Result<(), ParamError> {
        self.clone().store(name, value)
    }

    /// Applies a value after the same checks, to keep a validator in step with the machine.
    pub fn store_checked(&mut self, name: &str, value: &ParamValue) -> Result<(), ParamError> {
        self.store(name, value)
    }

    /// Every parameter the original declares, with its current value. A ROS node declares these so
    /// they can be listed and set even when the parameter file omits them.
    pub fn entries(&self) -> Vec<(&'static str, ParamValue)> {
        use ParamValue::{Bool, Double, Int, Str};
        vec![
            ("rate", Int(self.rate)),
            ("n_loc_wpnts", Int(self.n_loc_wpnts as i64)),
            ("timetrials_only", Bool(self.timetrials_only)),
            ("sim", Bool(self.sim)),
            ("measure", Bool(self.measure)),
            ("racecar_version", Str(self.racecar_version.clone())),
            ("ot_planner", Str(self.ot_planner.clone())),
            ("track_length", Double(self.track_length)),
            ("volt_threshold", Double(self.volt_threshold)),
            ("gb_ego_width_m", Double(self.gb_ego_width_m)),
            ("gb_horizon_m", Double(self.gb_horizon_m)),
            ("interest_horizon_m", Double(self.interest_horizon_m)),
            ("overtaking_horizon_m", Double(self.overtaking_horizon_m)),
            (
                "emergency_break_horizon",
                Double(self.emergency_break_horizon),
            ),
            (
                "overtake_min_closing_mps",
                Double(self.overtake_min_closing_mps),
            ),
            ("lateral_width_gb_m", Double(self.lateral_width_gb_m)),
            ("lateral_width_ot_m", Double(self.lateral_width_ot_m)),
            ("splini_hyst_timer_sec", Double(self.splini_hyst_timer_sec)),
            ("splini_ttl", Double(self.splini_ttl)),
            ("pred_splini_ttl", Double(self.pred_splini_ttl)),
            ("overtaking_ttl_sec", Double(self.overtaking_ttl_sec)),
            ("ftg_speed_mps", Double(self.ftg_speed_mps)),
            ("ftg_timer_sec", Double(self.ftg_timer_sec)),
            ("ftg_active", Bool(self.ftg_active)),
            ("force_GBTRACK", Bool(self.force_gbtrack)),
            ("use_force_trailing", Bool(self.use_force_trailing)),
            ("save_start_traj", Bool(self.save_start_traj)),
            ("save_params", Bool(self.save_params)),
            ("map", Str(self.map.clone())),
            ("fix_heading_check", Bool(self.fix_heading_check)),
        ]
    }

    /// Stores a value, enforcing the range declared in `state_machine_params.py`, which rclpy
    /// checks before the callback runs. rclpy also checks `step`; that is not reproduced.
    /// A name this type does not know is accepted and ignored, as the original's `setattr` would.
    pub(crate) fn store(&mut self, name: &str, value: &ParamValue) -> Result<(), ParamError> {
        let ranged = |v: f64, lo: f64, hi: f64| {
            if (lo..=hi).contains(&v) {
                Ok(v)
            } else {
                Err(ParamError::OutOfRange {
                    name: name.to_string(),
                    value: v,
                    lo,
                    hi,
                })
            }
        };
        match name {
            "rate" => {
                let v = ranged(value.as_f64(name)?, 1.0, 200.0)?;
                self.rate = v as i64;
            }
            "n_loc_wpnts" => {
                let v = value.as_f64(name)?;
                if v < 0.0 {
                    return Err(ParamError::WrongType(name.to_string()));
                }
                self.n_loc_wpnts = v as usize;
            }
            "track_length" => self.track_length = value.as_f64(name)?,
            "volt_threshold" => self.volt_threshold = value.as_f64(name)?,
            "gb_ego_width_m" => self.gb_ego_width_m = value.as_f64(name)?,
            "gb_horizon_m" => self.gb_horizon_m = value.as_f64(name)?,
            "interest_horizon_m" => self.interest_horizon_m = value.as_f64(name)?,
            "overtaking_horizon_m" => self.overtaking_horizon_m = value.as_f64(name)?,
            "emergency_break_horizon" => self.emergency_break_horizon = value.as_f64(name)?,
            "overtake_min_closing_mps" => {
                self.overtake_min_closing_mps = ranged(value.as_f64(name)?, 0.5, 5.0)?
            }
            "lateral_width_gb_m" => {
                self.lateral_width_gb_m = ranged(value.as_f64(name)?, 0.1, 1.75)?
            }
            "lateral_width_ot_m" => {
                self.lateral_width_ot_m = ranged(value.as_f64(name)?, 0.1, 1.75)?
            }
            "splini_hyst_timer_sec" => {
                self.splini_hyst_timer_sec = ranged(value.as_f64(name)?, 0.1, 1.5)?
            }
            "splini_ttl" => self.splini_ttl = value.as_f64(name)?,
            "pred_splini_ttl" => self.pred_splini_ttl = value.as_f64(name)?,
            "overtaking_ttl_sec" => self.overtaking_ttl_sec = value.as_f64(name)?,
            "ftg_speed_mps" => self.ftg_speed_mps = ranged(value.as_f64(name)?, 0.1, 2.0)?,
            "ftg_timer_sec" => self.ftg_timer_sec = ranged(value.as_f64(name)?, 0.5, 7.0)?,
            "ftg_active" => self.ftg_active = value.as_bool(name)?,
            "force_GBTRACK" => self.force_gbtrack = value.as_bool(name)?,
            "use_force_trailing" => self.use_force_trailing = value.as_bool(name)?,
            "save_start_traj" => self.save_start_traj = value.as_bool(name)?,
            "save_params" => self.save_params = value.as_bool(name)?,
            "fix_heading_check" => return Err(ParamError::ReadOnly(name.to_string())),
            _ => {}
        }
        Ok(())
    }
}

/// `WaypointData.update_param`: one planner yaml. The yaml's `is_closed` is ignored by the
/// original, which passes it to the constructor instead.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub struct PlannerParams {
    pub min_horizon: f64,
    pub max_horizon: f64,
    pub lateral_width_m: f64,
    pub free_scaling_reference_distance_m: f64,
    pub latest_threshold: f64,
    pub on_spline_front_horizon_thres_m: f64,
    pub on_spline_min_dist_thres_m: f64,
    pub hyst_timer_sec: f64,
    pub killing_timer_sec: f64,
}

/// `state_machine/config/planners/*.yaml`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlannerSet {
    pub global_tracking: PlannerParams,
    pub recovery_planner: PlannerParams,
    pub dynamic_avoidance_planner: PlannerParams,
    pub static_avoidance_planner: PlannerParams,
    pub start_planner: PlannerParams,
}

impl PlannerSet {
    /// `_load_planner_configs` and `get_planner_param`: the yaml in `dir` when there is one, then
    /// `<planner>.<key>` entries of the node's parameters, which take precedence. A key left
    /// unset by both is an error; the original gets `None` and raises on its first comparison.
    pub fn from_dir_and_overrides(
        dir: Option<&Path>,
        node_params: &serde_yaml::Value,
    ) -> Result<Self, ParamError> {
        let one = |name: &str| -> Result<PlannerParams, ParamError> {
            let mut map = serde_yaml::Mapping::new();
            if let Some(dir) = dir {
                let path = dir.join(format!("{name}.yaml"));
                if path.exists() {
                    let doc: serde_yaml::Value = serde_yaml::from_str(&read(&path)?)?;
                    if let Some(m) = doc.as_mapping() {
                        map = m.clone();
                    }
                }
            }
            if let Some(params) = node_params.as_mapping() {
                let prefix = format!("{name}.");
                for (k, v) in params {
                    if let Some(key) = k.as_str().and_then(|k| k.strip_prefix(&prefix)) {
                        map.insert(key.into(), v.clone());
                    }
                }
            }
            serde_yaml::from_value(serde_yaml::Value::Mapping(map))
                .map_err(|e| ParamError::Missing(format!("planner parameters of {name}: {e}")))
        };
        Ok(Self {
            global_tracking: one("global_tracking")?,
            recovery_planner: one("recovery_planner")?,
            dynamic_avoidance_planner: one("dynamic_avoidance_planner")?,
            static_avoidance_planner: one("static_avoidance_planner")?,
            start_planner: one("start_planner")?,
        })
    }

    /// `<planner>.<key>` pairs, for declaring them on a ROS node.
    pub fn entries(&self) -> Vec<(String, f64)> {
        let mut out = Vec::new();
        for (name, p) in [
            ("global_tracking", &self.global_tracking),
            ("recovery_planner", &self.recovery_planner),
            ("dynamic_avoidance_planner", &self.dynamic_avoidance_planner),
            ("static_avoidance_planner", &self.static_avoidance_planner),
            ("start_planner", &self.start_planner),
        ] {
            for (key, v) in [
                ("min_horizon", p.min_horizon),
                ("max_horizon", p.max_horizon),
                ("lateral_width_m", p.lateral_width_m),
                (
                    "free_scaling_reference_distance_m",
                    p.free_scaling_reference_distance_m,
                ),
                ("latest_threshold", p.latest_threshold),
                (
                    "on_spline_front_horizon_thres_m",
                    p.on_spline_front_horizon_thres_m,
                ),
                ("on_spline_min_dist_thres_m", p.on_spline_min_dist_thres_m),
                ("hyst_timer_sec", p.hyst_timer_sec),
                ("killing_timer_sec", p.killing_timer_sec),
            ] {
                out.push((format!("{name}.{key}"), v));
            }
        }
        out
    }

    pub fn load_dir(dir: impl AsRef<Path>) -> Result<Self, ParamError> {
        let one = |name: &str| -> Result<PlannerParams, ParamError> {
            Ok(serde_yaml::from_str(&read(
                &dir.as_ref().join(format!("{name}.yaml")),
            )?)?)
        };
        Ok(Self {
            global_tracking: one("global_tracking")?,
            recovery_planner: one("recovery_planner")?,
            dynamic_avoidance_planner: one("dynamic_avoidance_planner")?,
            static_avoidance_planner: one("static_avoidance_planner")?,
            start_planner: one("start_planner")?,
        })
    }
}

/// The part of `racecar_f110.ini` `veh_params` the state machine itself reads.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub struct VehicleParams {
    pub length: f64,
}

impl Default for VehicleParams {
    /// The original's fallback when the ini is missing.
    fn default() -> Self {
        Self { length: 0.535 }
    }
}

impl VehicleParams {
    pub fn from_ini_str(text: &str) -> Result<Self, ParamError> {
        let value = ini_value(text, "veh_params")
            .ok_or_else(|| ParamError::Missing("veh_params".into()))?;
        serde_json::from_str(&value).map_err(|source| ParamError::Json {
            key: "veh_params".into(),
            source,
        })
    }

    pub fn load(path: impl AsRef<Path>) -> Result<Self, ParamError> {
        Self::from_ini_str(&read(path.as_ref())?)
    }
}

/// A `key = {...}` value that may span several lines, as `configparser` continues them.
fn ini_value(text: &str, key: &str) -> Option<String> {
    let mut lines = text.lines();
    let first = lines.find(|l| {
        let mut parts = l.splitn(2, '=');
        parts.next().map(str::trim) == Some(key)
            && parts.next().is_some()
            && !l.starts_with(char::is_whitespace)
    })?;
    let mut value = first.split_once('=')?.1.to_string();
    for l in lines {
        if l.starts_with(char::is_whitespace) && !l.trim().is_empty() {
            value.push('\n');
            value.push_str(l);
        } else {
            break;
        }
    }
    Some(value)
}

fn read(path: &Path) -> Result<String, ParamError> {
    std::fs::read_to_string(path).map_err(|source| ParamError::Io {
        path: path.display().to_string(),
        source,
    })
}
