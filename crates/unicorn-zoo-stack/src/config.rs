//! Parameters of the full-stack driver and loading of the stack's shipped files (read only).

use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use unicorn_core::GlobalWaypoints;
use unicorn_stack::race::vel::{VelAdapter, VelErrorCounts};
use unicorn_stack::race::OtPlanner;
use unicorn_state_machine::{PlannerSet, Sectors, StateMachine, StateMachineParams, VehicleParams};
use unicorn_tools::overtaking_sector_tuner::OtParams;
use unicorn_tools::sector_tuner::SectorParams;

/// `fix_lap_accumulators` changes only `lap_analyser`'s statistics, which neither race.rs
/// nor this driver runs; it is accepted and recorded so the recommended set can be named.
pub const NO_OP_FIXES: &[&str] = &["fix_lap_accumulators"];

/// `docs/reports/unicorn-stack-race.md` §7.7, as written to `ros/config/fixes_recommended.yaml`.
pub const RECOMMENDED_FIXES: &[&str] = &[
    "fix_l1_lateral_limit",
    "fix_sector_compounding",
    "fix_lap_accumulators",
];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum OtSectors {
    /// `ot_sectors.yaml` as shipped (map f: both sectors `ot_flag: false`, so no overtaking).
    #[default]
    Shipped,
    /// Every `Overtaking_sector*` flagged, as race.rs's `slow_opponent_ot` preset does.
    All,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct UnicornParams {
    pub stack_root: PathBuf,
    /// `none`, `recommended`, `all`, or a comma-separated list of `fix_*` names.
    pub fixes_spec: String,
    #[serde(skip_deserializing)]
    pub fixes: Vec<String>,
    #[serde(with = "ot_planner_serde")]
    pub ot_planner: OtPlanner,
    pub ot_sectors: OtSectors,
    /// Replaces every speed sector's `scaling` in memory (race.rs's `sector_scaling`).
    pub sector_scaling: Option<f64>,
}

mod ot_planner_serde {
    use super::OtPlanner;
    use serde::{Deserialize, Deserializer, Serializer};
    pub fn serialize<S: Serializer>(p: &OtPlanner, s: S) -> Result<S::Ok, S::Error> {
        s.serialize_str(p.as_str())
    }
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<OtPlanner, D::Error> {
        match String::deserialize(d)?.as_str() {
            "lane_change" => Ok(OtPlanner::LaneChange),
            "sqp" => Ok(OtPlanner::Sqp),
            o => Err(serde::de::Error::custom(format!("unknown ot_planner {o}"))),
        }
    }
}

impl Default for UnicornParams {
    fn default() -> Self {
        Self {
            stack_root: PathBuf::from("../unicorn-racing-stack"),
            fixes_spec: "none".into(),
            fixes: Vec::new(),
            ot_planner: OtPlanner::LaneChange,
            ot_sectors: OtSectors::Shipped,
            sector_scaling: None,
        }
    }
}

impl UnicornParams {
    /// Resolves `fixes_spec` into `fixes`.
    pub fn resolve(&mut self) -> Result<(), String> {
        let mut out = std::collections::BTreeSet::new();
        for name in self
            .fixes_spec
            .split(',')
            .map(str::trim)
            .filter(|n| !n.is_empty())
        {
            match name {
                "none" => {}
                "recommended" => out.extend(RECOMMENDED_FIXES.iter().map(|s| s.to_string())),
                n if NO_OP_FIXES.contains(&n) => {
                    out.insert(n.to_string());
                }
                n => out.extend(unicorn_stack::race::scenario::parse_fixes(n)?),
            }
        }
        self.fixes = out.into_iter().collect();
        Ok(())
    }

    pub fn fix(&self, n: &str) -> bool {
        self.fixes.iter().any(|f| f == n)
    }
}

/// Every file the stack reads, parsed.
pub struct StackFiles {
    pub global: GlobalWaypoints,
    pub sector_params: SectorParams,
    pub ot_params: OtParams,
    pub sm: StateMachine,
    pub controller_yaml: String,
}

fn read(p: &Path) -> Result<String, String> {
    std::fs::read_to_string(p).map_err(|e| format!("cannot read {}: {e}", p.display()))
}

/// Sets `scaling` of every `Sector*` of a `speed_scaling.yaml` text.
pub fn scale_sectors(text: &str, scaling: f64) -> Result<String, String> {
    let mut doc: serde_yaml::Value = serde_yaml::from_str(text).map_err(|e| e.to_string())?;
    let params = doc
        .get_mut("speed_sector_tuner")
        .and_then(|n| n.get_mut("ros__parameters"))
        .and_then(serde_yaml::Value::as_mapping_mut)
        .ok_or("speed_scaling.yaml has no speed_sector_tuner.ros__parameters")?;
    for (k, v) in params.iter_mut() {
        if k.as_str().is_some_and(|k| k.starts_with("Sector")) {
            if let Some(m) = v.as_mapping_mut() {
                m.insert("scaling".into(), serde_yaml::Value::from(scaling));
            }
        }
    }
    serde_yaml::to_string(&doc).map_err(|e| e.to_string())
}

/// Sets `ot_flag: true` on every `Overtaking_sector*` of an `ot_sectors.yaml` text.
pub fn all_ot_flags(text: &str) -> Result<String, String> {
    let mut doc: serde_yaml::Value = serde_yaml::from_str(text).map_err(|e| e.to_string())?;
    let params = doc
        .get_mut("ot_sector_tuner")
        .and_then(|n| n.get_mut("ros__parameters"))
        .and_then(serde_yaml::Value::as_mapping_mut)
        .ok_or("ot_sectors.yaml has no ot_sector_tuner.ros__parameters")?;
    for (k, v) in params.iter_mut() {
        if k.as_str()
            .is_some_and(|k| k.starts_with("Overtaking_sector"))
        {
            if let Some(m) = v.as_mapping_mut() {
                m.insert("ot_flag".into(), serde_yaml::Value::Bool(true));
            }
        }
    }
    serde_yaml::to_string(&doc).map_err(|e| e.to_string())
}

impl StackFiles {
    /// `map_dir` is `stack_master/maps/<map>`.
    pub fn load(p: &UnicornParams, map_dir: &Path) -> Result<Self, String> {
        let master = p.stack_root.join("stack_master");
        let cfg_dir = master.join("config");
        let map = map_dir
            .file_name()
            .and_then(|n| n.to_str())
            .ok_or("bad map directory")?
            .to_string();
        let global = GlobalWaypoints::load(map_dir.join("global_waypoints.json"))
            .map_err(|e| e.to_string())?;
        if global.iqp.len() < 4 {
            return Err("global_waypoints.json too short".into());
        }
        let mut speed_text = read(&map_dir.join("speed_scaling.yaml"))?;
        if let Some(sc) = p.sector_scaling {
            speed_text = scale_sectors(&speed_text, sc)?;
        }
        let mut ot_text = read(&map_dir.join("ot_sectors.yaml"))?;
        if p.ot_sectors == OtSectors::All {
            ot_text = all_ot_flags(&ot_text)?;
        }
        let sector_params =
            SectorParams::from_yaml(&speed_text).map_err(|e| format!("speed_scaling.yaml: {e}"))?;
        let ot_params =
            OtParams::from_yaml(&ot_text).map_err(|e| format!("ot_sectors.yaml: {e}"))?;
        let sectors = Sectors::from_yaml(Some(&speed_text), Some(&ot_text))
            .map_err(|e| format!("sectors: {e}"))?;
        let mut smp = StateMachineParams::load(cfg_dir.join("state_machine_params.yaml"))
            .map_err(|e| format!("state_machine_params.yaml: {e}"))?;
        smp.sim = true;
        smp.racecar_version = "SIM".into();
        smp.timetrials_only = false;
        smp.ot_planner = p.ot_planner.as_str().into();
        smp.map = map;
        smp.fix_heading_check = p.fix("fix_heading_check");
        let planners = PlannerSet::load_dir(p.stack_root.join("state_machine/config/planners"))
            .map_err(|e| format!("planner yamls: {e}"))?;
        let vehicle = VehicleParams::load(cfg_dir.join("SIM/racecar_f110.ini"))
            .map_err(|e| format!("racecar_f110.ini: {e}"))?;
        let errs: VelErrorCounts = Default::default();
        let vel = VelAdapter::load(&cfg_dir.join("SIM"), errs)
            .map_err(|e| format!("veh_dyn_info: {e}"))?;
        let sm = StateMachine::new(smp, planners, vehicle, sectors, Some(Box::new(vel)))
            .map_err(|e| format!("state machine: {e}"))?;
        let controller_yaml = read(&cfg_dir.join("controller.yaml"))?;
        Ok(Self {
            global,
            sector_params,
            ot_params,
            sm,
            controller_yaml,
        })
    }
}

/// `stack_master/maps/<name>` if it has the files the stack needs.
pub fn stack_map_dir(stack_root: &Path, name: &str) -> Option<PathBuf> {
    let d = stack_root.join("stack_master/maps").join(name);
    [
        "global_waypoints.json",
        "speed_scaling.yaml",
        "ot_sectors.yaml",
    ]
    .iter()
    .all(|f| d.join(f).is_file())
    .then_some(d)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fix_sets_resolve() {
        let mut p = UnicornParams::default();
        p.resolve().unwrap();
        assert!(p.fixes.is_empty());
        p.fixes_spec = "recommended".into();
        p.resolve().unwrap();
        assert_eq!(
            p.fixes,
            vec![
                "fix_l1_lateral_limit",
                "fix_lap_accumulators",
                "fix_sector_compounding"
            ]
        );
        p.fixes_spec = "fix_ttl_dynamic,fix_lap_accumulators".into();
        p.resolve().unwrap();
        assert!(p.fix("fix_ttl_dynamic") && p.fix("fix_lap_accumulators"));
        p.fixes_spec = "fix_nonsense".into();
        assert!(p.resolve().is_err());
        p.fixes_spec = "all".into();
        p.resolve().unwrap();
        assert_eq!(
            p.fixes.len(),
            unicorn_stack::race::scenario::ALL_FIXES.len()
        );
    }

    #[test]
    fn scale_sectors_sets_every_speed_sector() {
        let text = "speed_sector_tuner:\n  ros__parameters:\n    n_sectors: 2\n    global_limit: 1.0\n    Sector0:\n      start: 0\n      end: 9\n      scaling: 1.0\n    Sector1:\n      start: 10\n      end: 20\n      scaling: 1.0\n";
        let v: serde_yaml::Value =
            serde_yaml::from_str(&scale_sectors(text, 0.7).unwrap()).unwrap();
        let p = &v["speed_sector_tuner"]["ros__parameters"];
        assert_eq!(p["Sector0"]["scaling"], serde_yaml::Value::from(0.7));
        assert_eq!(p["Sector1"]["scaling"], serde_yaml::Value::from(0.7));
        assert_eq!(p["global_limit"], serde_yaml::Value::from(1.0));
    }

    #[test]
    fn all_ot_flags_sets_every_sector() {
        let text = "ot_sector_tuner:\n  ros__parameters:\n    n_sectors: 2\n    Overtaking_sector0:\n      start: 0\n      end: 10\n      ot_flag: false\n    Overtaking_sector1:\n      start: 11\n      end: 20\n      ot_flag: false\n";
        let out = all_ot_flags(text).unwrap();
        let v: serde_yaml::Value = serde_yaml::from_str(&out).unwrap();
        let p = &v["ot_sector_tuner"]["ros__parameters"];
        assert_eq!(
            p["Overtaking_sector0"]["ot_flag"],
            serde_yaml::Value::Bool(true)
        );
        assert_eq!(
            p["Overtaking_sector1"]["ot_flag"],
            serde_yaml::Value::Bool(true)
        );
        assert_eq!(p["n_sectors"], serde_yaml::Value::from(2));
        assert!(all_ot_flags("other: 1\n").is_err());
    }
}
