//! Speed-profile settings: speed_profile.py's defaults, then raceline/speed_profile.yaml (the settings last used for
//! the map, as make_raceline.py passed them), then `--name value` overrides.

use std::collections::BTreeMap;
use std::path::Path;

pub const KEYS: [(&str, f64); 21] = [
    ("a_y", 4.0),
    ("a_acc", 3.0),
    ("a_dec", 3.0),
    ("v_max", 8.0),
    ("width_cap", 0.0),
    ("narrow_width", 0.7),
    ("v_narrow", 2.5),
    ("narrow_pad", 0.5),
    ("half_width", 0.15),
    ("wall_inflation", 0.10),
    ("err_per_mps", 0.05),
    ("v_proven", 2.0),
    ("tight_kappa", 0.0),
    ("v_tight", 0.0),
    ("steer_margin", 0.0),
    ("steer_left", 0.275),
    ("steer_right", 0.31),
    ("understeer_d", 0.0065),
    ("a_max", 6.2),
    ("c_right", 0.778),
    ("wheelbase", 0.33),
];

pub struct Settings(pub BTreeMap<String, f64>);

impl Settings {
    pub fn defaults() -> Self {
        Self(KEYS.iter().map(|(k, v)| (k.to_string(), *v)).collect())
    }

    pub fn get(&self, k: &str) -> f64 {
        self.0[k]
    }

    /// `key: number` lines of speed_profile.yaml (est_lap_time skipped). Returns whether the file was there.
    pub fn load_yaml(&mut self, path: &Path) -> bool {
        let Ok(t) = std::fs::read_to_string(path) else { return false };
        for l in t.lines() {
            let l = l.split('#').next().unwrap_or("");
            let Some((k, v)) = l.split_once(':') else { continue };
            let k = k.trim();
            if k == "est_lap_time" {
                continue;
            }
            if let (true, Ok(x)) = (self.0.contains_key(k), v.trim().parse::<f64>()) {
                self.0.insert(k.to_string(), x);
            }
        }
        true
    }

    /// `--a-y 4.0` style overrides (dashes or underscores).
    pub fn apply_args(&mut self, args: &[String]) -> Result<(), String> {
        let mut i = 0;
        while i < args.len() {
            if let Some(name) = args[i].strip_prefix("--") {
                let k = name.replace('-', "_");
                if self.0.contains_key(&k) {
                    let v = args.get(i + 1).ok_or(format!("--{name} needs a value"))?.parse::<f64>().map_err(|e| format!("--{name}: {e}"))?;
                    self.0.insert(k, v);
                    i += 2;
                    continue;
                }
            }
            i += 1;
        }
        Ok(())
    }

    pub fn write_yaml(&self, path: &Path, est_lap_time: f64) -> std::io::Result<()> {
        let mut s = String::from("# settings used by unicorn-raceline speed_profile for raceline.csv vx/ax\n");
        for (k, v) in &self.0 {
            s += &format!("{k}: {v}\n");
        }
        s += &format!("est_lap_time: {:.2}\n", est_lap_time);
        std::fs::write(path, s)
    }
}
