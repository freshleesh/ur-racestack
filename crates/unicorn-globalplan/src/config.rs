//! Reads the configuration the original reads: `racecar_f110.ini`, the `veh_dyn_info` CSV tables and
//! `global_planner_params.yaml`. Parameter names and defaults are the originals'.

use serde::Deserialize;
use std::collections::HashMap;
use std::path::{Path, PathBuf};

#[derive(Debug, thiserror::Error)]
pub enum ConfigError {
    #[error("cannot read {0}: {1}")]
    Io(PathBuf, std::io::Error),
    #[error("{0}: missing option {1}")]
    Missing(PathBuf, String),
    #[error("{0}: option {1}: {2}")]
    Json(PathBuf, String, serde_json::Error),
    #[error("{0}: {1}")]
    Yaml(PathBuf, serde_yaml::Error),
    #[error("{0}: {1}")]
    Table(PathBuf, String),
}

#[derive(Debug, Clone, Copy, Deserialize)]
pub struct StepsizeOpts {
    pub stepsize_prep: f64,
    pub stepsize_reg: f64,
    pub stepsize_interp_after_opt: f64,
}

#[derive(Debug, Clone, Copy, Deserialize)]
pub struct RegSmoothOpts {
    pub k_reg: usize,
    pub s_reg: f64,
}

#[derive(Debug, Clone, Copy, Deserialize)]
pub struct VehParams {
    pub v_max: f64,
    pub length: f64,
    pub width: f64,
    pub mass: f64,
    pub dragcoeff: f64,
    pub curvlim: f64,
    pub g: f64,
}

#[derive(Debug, Clone, Copy, Deserialize)]
pub struct VelCalcOpts {
    pub dyn_model_exp: f64,
    pub vel_profile_conv_filt_window: Option<usize>,
}

#[derive(Debug, Clone, Copy, Deserialize)]
pub struct OptimOptsMincurv {
    pub width_opt: f64,
    pub iqp_iters_min: usize,
    pub iqp_curverror_allowed: f64,
}

/// Everything `trajectory_optimizer` loads from the input folder.
#[derive(Debug, Clone)]
pub struct VehicleConfig {
    pub stepsize_opts: StepsizeOpts,
    pub reg_smooth_opts: RegSmoothOpts,
    pub veh_params: VehParams,
    pub vel_calc_opts: VelCalcOpts,
    pub optim_opts_mincurv: OptimOptsMincurv,
    pub ggv: Vec<[f64; 3]>,
    pub ax_max_machines: Vec<[f64; 2]>,
    pub b_ax_max_machines: Vec<[f64; 2]>,
}

fn read(path: &Path) -> Result<String, ConfigError> {
    std::fs::read_to_string(path).map_err(|e| ConfigError::Io(path.to_path_buf(), e))
}

/// `configparser` as far as this file needs it: sections, `key = value`, indented continuation lines,
/// and full-line `#` / `;` comments.
pub fn parse_ini(text: &str) -> HashMap<(String, String), String> {
    let mut out = HashMap::new();
    let mut section = String::new();
    let mut key: Option<String> = None;
    for raw in text.lines() {
        let trimmed = raw.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') || trimmed.starts_with(';') {
            continue;
        }
        let indented = raw.starts_with(char::is_whitespace);
        if indented {
            if let Some(k) = &key {
                if let Some(v) = out.get_mut(&(section.clone(), k.clone())) {
                    let v: &mut String = v;
                    v.push('\n');
                    v.push_str(trimmed);
                }
                continue;
            }
        }
        if trimmed.starts_with('[') && trimmed.ends_with(']') {
            section = trimmed[1..trimmed.len() - 1].to_string();
            key = None;
            continue;
        }
        if let Some((k, v)) = trimmed.split_once('=') {
            let k = k.trim().to_lowercase();
            out.insert((section.clone(), k.clone()), v.trim().to_string());
            key = Some(k);
        }
    }
    out
}

/// `np.loadtxt(comments='#', delimiter=',')` into rows of `N` columns.
fn load_table<const N: usize>(path: &Path) -> Result<Vec<[f64; N]>, ConfigError> {
    let text = read(path)?;
    let bad = |msg: String| ConfigError::Table(path.to_path_buf(), msg);
    let mut rows = Vec::new();
    for line in text.lines() {
        let line = line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let vals: Vec<f64> = line
            .split(',')
            .map(|v| {
                v.trim()
                    .parse::<f64>()
                    .map_err(|e| bad(format!("{v:?}: {e}")))
            })
            .collect::<Result<_, _>>()?;
        let row: [f64; N] = vals
            .try_into()
            .map_err(|_| bad(format!("expected {N} columns in {line:?}")))?;
        rows.push(row);
    }
    if rows.is_empty() {
        return Err(bad("no data".into()));
    }
    Ok(rows)
}

/// `tph.import_veh_dyn_info` for the ggv diagram, with its range checks.
pub fn load_ggv(path: &Path) -> Result<Vec<[f64; 3]>, ConfigError> {
    let ggv = load_table::<3>(path)?;
    if ggv
        .iter()
        .any(|r| r[0] < 0.0 || r[1] > 50.0 || r[2] > 50.0 || r[1] < 0.0 || r[2] < 0.0)
    {
        return Err(ConfigError::Table(
            path.to_path_buf(),
            "ggv seems unreasonable!".into(),
        ));
    }
    Ok(ggv)
}

/// `tph.import_veh_dyn_info` for an `ax_max_machines` table, with its range checks.
pub fn load_ax_machines(path: &Path) -> Result<Vec<[f64; 2]>, ConfigError> {
    let t = load_table::<2>(path)?;
    if t.iter().any(|r| r[0] < 0.0 || r[1] > 20.0 || r[1] < 0.0) {
        return Err(ConfigError::Table(
            path.to_path_buf(),
            "ax_max_machines seems unreasonable!".into(),
        ));
    }
    Ok(t)
}

impl VehicleConfig {
    /// Loads from `stack_master/config/<racecar_version>`.
    pub fn load(input_path: &Path) -> Result<Self, ConfigError> {
        let ini_path = input_path.join("racecar_f110.ini");
        let ini = parse_ini(&read(&ini_path)?);
        fn opt<T: serde::de::DeserializeOwned>(
            ini: &HashMap<(String, String), String>,
            path: &Path,
            section: &str,
            key: &str,
        ) -> Result<T, ConfigError> {
            let raw = ini
                .get(&(section.to_string(), key.to_string()))
                .ok_or_else(|| ConfigError::Missing(path.to_path_buf(), key.to_string()))?;
            serde_json::from_str(raw)
                .map_err(|e| ConfigError::Json(path.to_path_buf(), key.to_string(), e))
        }
        const GEN: &str = "GENERAL_OPTIONS";
        let ggv_file: String = opt(&ini, &ini_path, GEN, "ggv_file")?;
        let ax_file: String = opt(&ini, &ini_path, GEN, "ax_max_machines_file")?;
        let b_file: String = opt(&ini, &ini_path, GEN, "b_ax_max_machines_file")?;
        let dyn_dir = input_path.join("veh_dyn_info");
        Ok(Self {
            stepsize_opts: opt(&ini, &ini_path, GEN, "stepsize_opts")?,
            reg_smooth_opts: opt(&ini, &ini_path, GEN, "reg_smooth_opts")?,
            veh_params: opt(&ini, &ini_path, GEN, "veh_params")?,
            vel_calc_opts: opt(&ini, &ini_path, GEN, "vel_calc_opts")?,
            optim_opts_mincurv: opt(
                &ini,
                &ini_path,
                "OPTIMIZATION_OPTIONS",
                "optim_opts_mincurv",
            )?,
            ggv: load_ggv(&dyn_dir.join(ggv_file))?,
            ax_max_machines: load_ax_machines(&dyn_dir.join(ax_file))?,
            b_ax_max_machines: load_ax_machines(&dyn_dir.join(b_file))?,
        })
    }
}

/// Map metadata from `<map>.yaml`. Only the fields the planner reads.
#[derive(Debug, Clone, Deserialize)]
pub struct MapYaml {
    pub resolution: f64,
    pub origin: Vec<f64>,
}

impl MapYaml {
    pub fn load(path: &Path) -> Result<Self, ConfigError> {
        serde_yaml::from_str(&read(path)?).map_err(|e| ConfigError::Yaml(path.to_path_buf(), e))
    }
}
