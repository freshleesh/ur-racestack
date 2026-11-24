//! Sector yamls of a map: `_load_sector_yamls`, `_load_sector_params` and the live update.

use crate::params::{ParamError, ParamValue};
use serde_yaml::Value;
use std::collections::HashMap;
use std::path::Path;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Sector {
    start: f64,
    end: f64,
    flag: bool,
}

#[derive(Debug, Clone, Default, PartialEq)]
struct SectorGroup {
    n_sectors: i64,
    entries: HashMap<String, Sector>,
}

/// Zones are in waypoint units: `start <= cur_s / 0.1 <= end + 1`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Sectors {
    speed: SectorGroup,
    ot: SectorGroup,
    pub only_ftg_zones: Vec<[f64; 2]>,
    pub overtake_zones: Vec<[f64; 2]>,
    pub ot_begin_margin: f64,
}

fn group(
    text: &str,
    root: &str,
    prefix: &str,
    flag: &str,
) -> Result<(SectorGroup, Value), ParamError> {
    let doc: Value = serde_yaml::from_str(text)?;
    let params = doc
        .get(root)
        .and_then(|r| r.get("ros__parameters"))
        .cloned()
        .unwrap_or(Value::Null);
    let n_sectors = params.get("n_sectors").and_then(Value::as_i64).unwrap_or(0);
    let mut entries = HashMap::new();
    for i in 0..n_sectors {
        let key = format!("{prefix}{i}");
        if let Some(sec) = params.get(&key) {
            entries.insert(
                key,
                Sector {
                    start: sec.get("start").and_then(Value::as_f64).unwrap_or(0.0),
                    end: sec.get("end").and_then(Value::as_f64).unwrap_or(0.0),
                    flag: sec.get(flag).and_then(Value::as_bool).unwrap_or(false),
                },
            );
        }
    }
    Ok((SectorGroup { n_sectors, entries }, params))
}

impl Sectors {
    /// Either file may be absent: the original warns and runs with no zones of that kind.
    pub fn from_yaml(
        speed_scaling: Option<&str>,
        ot_sectors: Option<&str>,
    ) -> Result<Self, ParamError> {
        let mut s = Self {
            ot_begin_margin: 0.5,
            ..Self::default()
        };
        if let Some(text) = speed_scaling {
            s.speed = group(text, "speed_sector_tuner", "Sector", "only_FTG")?.0;
        }
        if let Some(text) = ot_sectors {
            let (g, params) = group(text, "ot_sector_tuner", "Overtaking_sector", "ot_flag")?;
            s.ot = g;
            if let Some(v) = params.get("ot_sector_begin").and_then(Value::as_f64) {
                s.ot_begin_margin = v;
            }
        }
        s.rebuild();
        Ok(s)
    }

    /// Reads `speed_scaling.yaml` and `ot_sectors.yaml` from `stack_master/maps/<map>/`.
    pub fn load_map_dir(dir: impl AsRef<Path>) -> Result<Self, ParamError> {
        let speed = std::fs::read_to_string(dir.as_ref().join("speed_scaling.yaml")).ok();
        let ot = std::fs::read_to_string(dir.as_ref().join("ot_sectors.yaml")).ok();
        Self::from_yaml(speed.as_deref(), ot.as_deref())
    }

    fn rebuild(&mut self) {
        fn zones(g: &SectorGroup, prefix: &str, out: &mut Vec<[f64; 2]>) {
            out.clear();
            for i in 0..g.n_sectors {
                if let Some(sec) = g.entries.get(&format!("{prefix}{i}")) {
                    if sec.flag {
                        // end + 1 closes the 1-index gap between adjacent sectors.
                        out.push([sec.start, sec.end + 1.0]);
                    }
                }
            }
        }
        zones(&self.speed, "Sector", &mut self.only_ftg_zones);
        zones(&self.ot, "Overtaking_sector", &mut self.overtake_zones);
    }

    /// `_sector_param_event_cb`, for one parameter event of another node. Only the flags and
    /// `ot_sector_begin` update live, as in the original; `start` and `end` do not.
    pub fn param_event(&mut self, node: &str, changed: &[(String, ParamValue)]) {
        fn truthy(v: &ParamValue) -> bool {
            match v {
                ParamValue::Bool(b) => *b,
                ParamValue::Int(i) => *i != 0,
                ParamValue::Double(d) => *d != 0.0,
                ParamValue::Str(_) | ParamValue::Other => false,
            }
        }
        match node.trim_start_matches('/') {
            "speed_sector_tuner" => {
                for (name, value) in changed {
                    if name.starts_with("Sector") && name.ends_with(".only_FTG") {
                        let key = name.split('.').next().unwrap_or(name).to_string();
                        self.speed.entries.entry(key).or_default().flag = truthy(value);
                    }
                }
                self.rebuild();
            }
            "ot_sector_tuner" => {
                for (name, value) in changed {
                    if name.starts_with("Overtaking_sector") && name.ends_with(".ot_flag") {
                        let key = name.split('.').next().unwrap_or(name).to_string();
                        self.ot.entries.entry(key).or_default().flag = truthy(value);
                    } else if name == "ot_sector_begin" {
                        match value {
                            ParamValue::Double(d) => self.ot_begin_margin = *d,
                            ParamValue::Int(i) => self.ot_begin_margin = *i as f64,
                            ParamValue::Bool(b) => self.ot_begin_margin = f64::from(u8::from(*b)),
                            // float(None) raises in the original; keep the old value here.
                            ParamValue::Str(_) | ParamValue::Other => {}
                        }
                    }
                }
                self.rebuild();
            }
            _ => {}
        }
    }
}
