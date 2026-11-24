//! Velocity scaling by track sector (`sector_tuner/sector_tuner.py`) and the computation of the
//! matplotlib sector picker (`sector_tuner/sector_slicer.py`).

use serde::Deserialize;
use std::path::{Path, PathBuf};
use unicorn_core::math::np_clip;
use unicorn_core::Wpnt;

use crate::numpy::{interp, py_repr};

#[derive(Debug, thiserror::Error)]
pub enum SectorError {
    #[error("cannot read yaml: {0}")]
    Io(#[from] std::io::Error),
    #[error("bad sector yaml: {0}")]
    Yaml(#[from] serde_yaml::Error),
    #[error("missing key {0}")]
    MissingKey(String),
    /// The original raises `UnboundLocalError`: no branch covers this waypoint index.
    #[error("no sector covers waypoint index {0}")]
    NoSector(usize),
    /// The original raises `IndexError`: a new message is longer than the array being scaled.
    #[error("waypoint {index} is beyond the {len} waypoints being scaled")]
    ScaledTooShort { index: usize, len: usize },
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub struct Sector {
    pub start: i64,
    pub end: i64,
    pub scaling: f64,
    #[serde(rename = "only_FTG", default)]
    pub only_ftg: bool,
    #[serde(rename = "no_FTG", default)]
    pub no_ftg: bool,
}

/// The `speed_sector_tuner` parameters as declared from `speed_scaling.yaml`.
#[derive(Debug, Clone, PartialEq)]
pub struct SectorParams {
    pub global_limit: f64,
    pub n_sectors: usize,
    pub sectors: Vec<Sector>,
    pub save_params: bool,
    pub save_yaml_path: String,
}

/// Picks `ros__parameters` out of a parameter file, whatever node key wraps it.
pub(crate) fn ros_parameters(text: &str, node: &str) -> Result<serde_yaml::Value, SectorError> {
    let v: serde_yaml::Value = serde_yaml::from_str(text)?;
    v.get(node)
        .and_then(|n| n.get("ros__parameters"))
        .cloned()
        .ok_or_else(|| SectorError::MissingKey(format!("{node}.ros__parameters")))
}

pub(crate) fn field<T: serde::de::DeserializeOwned>(
    v: &serde_yaml::Value,
    key: &str,
) -> Result<T, SectorError> {
    let f = v
        .get(key)
        .ok_or_else(|| SectorError::MissingKey(key.to_string()))?;
    Ok(serde_yaml::from_value(f.clone())?)
}

impl SectorParams {
    pub fn from_yaml(text: &str) -> Result<Self, SectorError> {
        let p = ros_parameters(text, "speed_sector_tuner")?;
        let n_sectors: usize = field(&p, "n_sectors")?;
        let sectors = (0..n_sectors)
            .map(|i| field(&p, &format!("Sector{i}")))
            .collect::<Result<Vec<Sector>, _>>()?;
        Ok(Self {
            global_limit: field(&p, "global_limit")?,
            n_sectors,
            sectors,
            save_params: p
                .get("save_params")
                .and_then(serde_yaml::Value::as_bool)
                .unwrap_or(false),
            save_yaml_path: p
                .get("save_yaml_path")
                .and_then(serde_yaml::Value::as_str)
                .unwrap_or("")
                .to_string(),
        })
    }

    pub fn load(path: impl AsRef<Path>) -> Result<Self, SectorError> {
        Self::from_yaml(&std::fs::read_to_string(path)?)
    }
}

const HL_CHANGE: f64 = 10.0;

/// `get_vel_scaling` over the clipped sector table. The original lets a later sector's branch
/// override an earlier match, which this keeps by walking the same chain in the same order.
pub fn vel_scaling(sectors: &[Sector], n_sectors: usize, s: f64) -> Option<f64> {
    if sectors.len() < n_sectors {
        return None;
    }
    if n_sectors == 1 {
        return Some(sectors[0].scaling);
    }
    let mut scaler = None;
    if n_sectors > 1 {
        for i in 0..n_sectors {
            let start = sectors[i].start as f64;
            let prev = if i == 0 { n_sectors - 1 } else { i - 1 };
            if s >= start && s < start + HL_CHANGE {
                scaler = Some(interp(
                    s,
                    &[start - HL_CHANGE, start + HL_CHANGE],
                    &[sectors[prev].scaling, sectors[i].scaling],
                ));
            } else if i != n_sectors - 1 {
                let next = sectors[i + 1].start as f64;
                if s >= start + HL_CHANGE && s < next - HL_CHANGE {
                    scaler = Some(sectors[i].scaling);
                } else if s >= next - HL_CHANGE && s < next {
                    scaler = Some(interp(
                        s,
                        &[next - HL_CHANGE, next + HL_CHANGE],
                        &[sectors[i].scaling, sectors[i + 1].scaling],
                    ));
                }
            } else {
                let end = sectors[i].end as f64;
                if s >= start + HL_CHANGE && s < end - HL_CHANGE {
                    scaler = Some(sectors[i].scaling);
                } else if s >= end - HL_CHANGE {
                    scaler = Some(interp(
                        s,
                        &[end - HL_CHANGE, end + HL_CHANGE],
                        &[sectors[i].scaling, sectors[0].scaling],
                    ));
                }
            }
        }
    }
    scaler
}

/// `yaml.dump`'s text for a float: PyYAML writes exponents as `1.0e-05`.
pub(crate) fn yaml_float(x: f64) -> String {
    let r = py_repr(x);
    if x.is_nan() {
        return ".nan".into();
    }
    if x.is_infinite() {
        return if x > 0.0 {
            ".inf".into()
        } else {
            "-.inf".into()
        };
    }
    match r.split_once('e') {
        Some((m, e)) if !m.contains('.') => format!("{m}.0e{e}"),
        _ => r,
    }
}

fn scaling_yaml(limit: f64, n: usize, sectors: &[Sector]) -> String {
    let mut out = String::from("speed_sector_tuner:\n  ros__parameters:\n    save_params: false\n");
    out.push_str(&format!(
        "    global_limit: {}\n    n_sectors: {n}\n",
        yaml_float(limit)
    ));
    for (i, s) in sectors.iter().take(n).enumerate() {
        out.push_str(&format!(
            "    Sector{i}:\n      start: {}\n      end: {}\n      scaling: {}\n      only_FTG: {}\n      no_FTG: {}\n",
            s.start,
            s.end,
            yaml_float(s.scaling),
            s.only_ftg,
            s.no_ftg
        ));
    }
    out
}

/// Behaviour fixes, all off by default. These are separate from [`SectorParams`] because that
/// struct is rebuilt from the parameter file on every parameter event and is built field by field
/// in the parity tests.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SectorFixes {
    /// Scale from an unscaled copy on every tick, so speeds do not compound while the first
    /// message or an `update_map` is in effect (`sector_tuner.py:232`).
    pub fix_sector_compounding: bool,
}

/// The node. `n_sectors` is fixed at startup and only the table changes afterwards, as in the
/// original.
#[derive(Debug, Clone)]
pub struct SectorTuner {
    n_sectors: usize,
    params: SectorParams,
    og: Option<Vec<Wpnt>>,
    sp: Option<Vec<Wpnt>>,
    scaled: Option<Vec<Wpnt>>,
    /// The original assigns `glb_wpnts_scaled = glb_wpnts_og` without copying, so until the next
    /// `/global_waypoints` message both names are one object. See the report: while this holds,
    /// each tick scales already-scaled speeds.
    scaled_aliases_og: bool,
    update_map: bool,
    fixes: SectorFixes,
}

impl SectorTuner {
    /// `__init__`, including the clip so the yaml is in effect at startup.
    pub fn new(params: SectorParams) -> Self {
        Self::with_fixes(params, SectorFixes::default())
    }

    pub fn with_fixes(mut params: SectorParams, fixes: SectorFixes) -> Self {
        clip_scalings(&mut params);
        Self {
            n_sectors: params.n_sectors,
            params,
            og: None,
            sp: None,
            scaled: None,
            scaled_aliases_og: false,
            update_map: false,
            fixes,
        }
    }

    pub fn params(&self) -> &SectorParams {
        &self.params
    }

    pub fn on_global_waypoints(&mut self, wpnts: Vec<Wpnt>) {
        self.og = Some(wpnts);
        self.scaled_aliases_og = false;
    }

    /// `/global_waypoints/shortest_path`. Stored as in the original, which never scales or
    /// publishes it even though it creates the publisher.
    pub fn on_shortest_path(&mut self, wpnts: Vec<Wpnt>) {
        self.sp = Some(wpnts);
    }

    pub fn on_update_map(&mut self) {
        self.update_map = true;
    }

    /// `dyn_param_cb` for this node. `raw` is the current unclipped parameter table. Returns the
    /// yaml text to write to `save_yaml_path` when `save_params` is set and a path is configured;
    /// the node layer also resets `save_params`. The save happens before the clip, as there.
    pub fn on_params(&mut self, raw: SectorParams) -> Option<String> {
        self.params = raw;
        let saved =
            (self.params.save_params && !self.params.save_yaml_path.is_empty()).then(|| {
                scaling_yaml(
                    self.params.global_limit,
                    self.n_sectors,
                    &self.params.sectors,
                )
            });
        clip_scalings(&mut self.params);
        saved
    }

    /// `get_vel_scaling`.
    pub fn get_vel_scaling(&self, s: usize) -> Result<f64, SectorError> {
        vel_scaling(&self.params.sectors, self.n_sectors, s as f64).ok_or(SectorError::NoSector(s))
    }

    /// `timer_callback` at 2 Hz: the array for `/global_waypoints_scaled`, or `None` before the
    /// first waypoints. On error the original's timer callback raises after a partial write.
    pub fn step(&mut self) -> Result<Option<&[Wpnt]>, SectorError> {
        let Some(n) = self.og.as_ref().map(Vec::len) else {
            return Ok(None);
        };
        if self.scaled.is_none() || self.update_map {
            self.scaled = self.og.clone();
            self.scaled_aliases_og = !self.fixes.fix_sector_compounding;
            self.update_map = false;
        }
        for i in 0..n {
            let scaling = self.get_vel_scaling(i)?;
            let (Some(og), Some(scaled)) = (self.og.as_mut(), self.scaled.as_mut()) else {
                return Ok(None);
            };
            let new_vel = og[i].vx_mps * scaling;
            let len = scaled.len();
            let target = scaled
                .get_mut(i)
                .ok_or(SectorError::ScaledTooShort { index: i, len })?;
            target.vx_mps = new_vel;
            if self.scaled_aliases_og {
                og[i].vx_mps = new_vel;
            }
        }
        Ok(self.scaled.as_deref())
    }
}

fn clip_scalings(p: &mut SectorParams) {
    let limit = p.global_limit;
    for s in &mut p.sectors {
        s.scaling = np_clip(s.scaling, 0.0, limit);
    }
}

/// `_resolve_source_dir` of both slicers: follows a symlink inside the directory to the source
/// tree, or returns the path unchanged.
pub fn resolve_source_dir(save_dir: &str) -> PathBuf {
    let dir = Path::new(save_dir);
    if save_dir.is_empty() || !dir.is_dir() {
        return dir.to_path_buf();
    }
    let mut names: Vec<_> = std::fs::read_dir(dir).map_or_else(
        |_| Vec::new(),
        |it| it.flatten().map(|e| e.file_name()).collect(),
    );
    names.sort();
    for name in names {
        let p = dir.join(name);
        if p.is_symlink() {
            if let Some(parent) = std::fs::canonicalize(&p)
                .ok()
                .and_then(|r| r.parent().map(Path::to_path_buf))
            {
                return parent;
            }
        }
    }
    dir.to_path_buf()
}

/// What the slicers' sliders and buttons do to `sector_pnts`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SlicerState {
    pub sector_pnts: Vec<i64>,
    pub glob_slider_s: i64,
}

impl Default for SlicerState {
    fn default() -> Self {
        Self {
            sector_pnts: vec![0],
            glob_slider_s: 0,
        }
    }
}

impl SlicerState {
    /// `update_s`. `int(slider.val) - 1`, so moving the slider back to 0 selects index -1.
    pub fn update_slider(&mut self, val: f64) {
        self.glob_slider_s = val as i64 - 1;
    }

    /// `select_s`.
    pub fn select(&mut self) {
        self.sector_pnts.push(self.glob_slider_s);
    }

    /// `finish` ("Done"): appends the end and removes duplicates. Closing the window instead skips
    /// this, so the original keeps an open-ended list.
    pub fn finish(&mut self, n_wpnts: usize) {
        self.sector_pnts.push(n_wpnts as i64);
        self.sector_pnts.sort_unstable();
        self.sector_pnts.dedup();
    }

    /// The start of `sectors_to_yaml`. Returns `(start, end)` of each sector.
    pub fn sector_bounds(&mut self, n_wpnts: usize) -> Vec<(i64, i64)> {
        if self.sector_pnts.len() == 1 {
            self.sector_pnts.push(n_wpnts as i64);
        }
        let n = self.sector_pnts.len().saturating_sub(1);
        (0..n)
            .map(|i| {
                let start = if i == 0 {
                    self.sector_pnts[i]
                } else {
                    self.sector_pnts[i] + 1
                };
                (start, self.sector_pnts[i + 1])
            })
            .collect()
    }
}

/// `SectorSlicer.sectors_to_yaml`'s `speed_scaling.yaml` text, byte-identical to PyYAML for these
/// value types.
pub fn slicer_yaml(state: &mut SlicerState, n_wpnts: usize) -> String {
    let speed_scaling = 1.0;
    let sectors: Vec<Sector> = state
        .sector_bounds(n_wpnts)
        .into_iter()
        .map(|(start, end)| Sector {
            start,
            end,
            scaling: speed_scaling,
            only_ftg: false,
            no_ftg: false,
        })
        .collect();
    scaling_yaml(speed_scaling, sectors.len(), &sectors)
}
