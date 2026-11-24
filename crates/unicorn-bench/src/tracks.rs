//! Track loading.
//!
//! - Stack maps: `<stack_root>/stack_master/maps/<name>/{<name>.yaml, <name>.png,
//!   global_waypoints.json}`. The reference line is the IQP raceline; starts are drawn
//!   on the centreline. Read only.
//! - f1tenth_racetracks (GPL-3.0, fetched by `zoo/fetch_tracks.sh` into an untracked
//!   cache): `<dir>/<Name>/{<Name>_map.yaml, <Name>_map.png, <Name>_centerline.csv}`.
//!   These are untrusted: only the yaml, png and csv are parsed, the image path is
//!   derived from the yaml file name (the yaml's `image` field is ignored, so it cannot
//!   point elsewhere), names are restricted to `[A-Za-z0-9_-]`, and file sizes and row
//!   counts are capped. The reference line is the centreline with a curvature-limited
//!   speed profile (see `unicorn_zoo::track`).

use serde::Serialize;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use unicorn_core::{GlobalWaypoints, Wpnt};
use unicorn_sim::GridMap;
use unicorn_zoo::track::{
    apply_speed_profile, profile_lap_time, wpnts_from_centerline, SpeedProfile,
};
use unicorn_zoo::RefLine;

const MAX_FILE_BYTES: u64 = 64 << 20;
const MAX_CSV_ROWS: usize = 200_000;

#[derive(Debug, thiserror::Error)]
pub enum TrackError {
    #[error("bad track name {0:?} (allowed: letters, digits, '_' and '-')")]
    BadName(String),
    #[error("cannot read {0}: {1}")]
    Io(PathBuf, String),
    #[error("{0} is larger than the {1} byte limit")]
    TooLarge(PathBuf, u64),
    #[error("map {0}: {1}")]
    Map(PathBuf, String),
    #[error("waypoints {0}: {1}")]
    Waypoints(PathBuf, String),
    #[error("centreline {0}: {1}")]
    Csv(PathBuf, String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum RefKind {
    /// IQP raceline from `global_waypoints.json`.
    RacelineIqp,
    /// Centreline with a synthetic speed profile.
    CenterlineProfile,
}

pub struct Track {
    pub name: String,
    pub source: String,
    pub map: Arc<GridMap>,
    pub refline: RefLine,
    /// Line random starts are drawn from (centreline).
    pub start_line: Vec<Wpnt>,
    pub ref_kind: RefKind,
    /// Estimated lap time along the reference line [s].
    pub est_lap_time: f64,
    pub profile: Option<SpeedProfile>,
    /// `stack_master/maps/<name>` for stack tracks (the full-stack driver needs it).
    pub stack_dir: Option<PathBuf>,
}

fn check_name(name: &str) -> Result<(), TrackError> {
    if name.is_empty()
        || name.len() > 64
        || !name
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
    {
        return Err(TrackError::BadName(name.to_string()));
    }
    Ok(())
}

fn check_file(path: &Path) -> Result<(), TrackError> {
    let meta =
        std::fs::symlink_metadata(path).map_err(|e| TrackError::Io(path.into(), e.to_string()))?;
    if !meta.file_type().is_file() {
        return Err(TrackError::Io(path.into(), "not a regular file".into()));
    }
    if meta.len() > MAX_FILE_BYTES {
        return Err(TrackError::TooLarge(path.into(), MAX_FILE_BYTES));
    }
    Ok(())
}

fn load_map(yaml: &Path) -> Result<GridMap, TrackError> {
    check_file(yaml)?;
    let png = yaml.with_extension("png");
    check_file(&png)?;
    GridMap::load(yaml, Some(".png")).map_err(|e| TrackError::Map(yaml.into(), e.to_string()))
}

/// A track from the stack's `maps` directory.
pub fn load_stack(stack_root: &Path, name: &str) -> Result<Track, TrackError> {
    load_stack_dir(&stack_root.join("stack_master/maps").join(name), name)
}

/// A stack-style map folder anywhere (`<dir>/<name>.yaml`, `.png`, `global_waypoints.json`,
/// and for the full-stack driver the sector yamls), e.g. one made by `zoo/make_stack_maps.sh`.
pub fn load_stack_dir(dir: &Path, name: &str) -> Result<Track, TrackError> {
    check_name(name)?;
    let dir = dir.to_path_buf();
    let map = load_map(&dir.join(format!("{name}.yaml")))?;
    let wp_path = dir.join("global_waypoints.json");
    check_file(&wp_path)?;
    let g = GlobalWaypoints::load(&wp_path)
        .map_err(|e| TrackError::Waypoints(wp_path.clone(), e.to_string()))?;
    if g.iqp.len() < 4 || g.centerline.len() < 4 {
        return Err(TrackError::Waypoints(wp_path, "too few waypoints".into()));
    }
    let refline =
        RefLine::new(g.iqp).map_err(|e| TrackError::Waypoints(wp_path.clone(), e.to_string()))?;
    Ok(Track {
        name: name.to_string(),
        source: format!("stack:{}", dir.display()),
        map: Arc::new(map),
        refline,
        start_line: g.centerline,
        ref_kind: RefKind::RacelineIqp,
        est_lap_time: g.est_lap_time,
        profile: None,
        stack_dir: Some(dir),
    })
}

/// Parses `x_m, y_m, w_tr_right_m, w_tr_left_m` rows; `#` lines are comments.
pub fn parse_centerline_csv(text: &str) -> Result<[Vec<f64>; 4], String> {
    let mut cols: [Vec<f64>; 4] = Default::default();
    for (ln, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        if cols[0].len() >= MAX_CSV_ROWS {
            return Err(format!("more than {MAX_CSV_ROWS} rows"));
        }
        let vals: Vec<f64> = line
            .split([',', ';'])
            .map(|v| v.trim().parse::<f64>())
            .collect::<Result<_, _>>()
            .map_err(|e| format!("line {}: {e}", ln + 1))?;
        if vals.len() < 4 || vals.iter().any(|v| !v.is_finite()) {
            return Err(format!("line {}: expected 4 finite numbers", ln + 1));
        }
        for k in 0..4 {
            cols[k].push(vals[k]);
        }
    }
    Ok(cols)
}

/// A track from the f1tenth_racetracks cache.
pub fn load_f1tenth(dir: &Path, name: &str, profile: SpeedProfile) -> Result<Track, TrackError> {
    check_name(name)?;
    let tdir = dir.join(name);
    let map = load_map(&tdir.join(format!("{name}_map.yaml")))?;
    let csv = tdir.join(format!("{name}_centerline.csv"));
    check_file(&csv)?;
    let text =
        std::fs::read_to_string(&csv).map_err(|e| TrackError::Io(csv.clone(), e.to_string()))?;
    let [x, y, wr, wl] =
        parse_centerline_csv(&text).map_err(|e| TrackError::Csv(csv.clone(), e))?;
    let mut wp = wpnts_from_centerline(&x, &y, &wr, &wl, 9)
        .ok_or_else(|| TrackError::Csv(csv.clone(), "too few or invalid points".into()))?;
    apply_speed_profile(&mut wp, profile);
    let est = profile_lap_time(&wp);
    let refline =
        RefLine::new(wp.clone()).map_err(|e| TrackError::Csv(csv.clone(), e.to_string()))?;
    Ok(Track {
        name: name.to_string(),
        source: format!(
            "f1tenth_racetracks:{} (GPL-3.0, external cache)",
            tdir.display()
        ),
        map: Arc::new(map),
        refline,
        start_line: wp,
        ref_kind: RefKind::CenterlineProfile,
        est_lap_time: est,
        profile: Some(profile),
        stack_dir: None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csv_parser_accepts_the_f1tenth_layout_and_rejects_junk() {
        let ok = "# x_m, y_m, w_tr_right_m, w_tr_left_m\n0.0, 0.0, 1.1, 1.1\n1,2,3,4\n";
        let c = parse_centerline_csv(ok).unwrap();
        assert_eq!(c[0], vec![0.0, 1.0]);
        assert_eq!(c[3], vec![1.1, 4.0]);
        assert!(parse_centerline_csv("1,2,3\n").is_err());
        assert!(parse_centerline_csv("1,2,3,nan\n").is_err());
        assert!(parse_centerline_csv("a,b,c,d\n").is_err());
    }

    #[test]
    fn names_cannot_escape_the_directory() {
        for bad in ["../x", "a/b", "", ".", "a b"] {
            assert!(check_name(bad).is_err(), "{bad}");
        }
        assert!(check_name("Spielberg").is_ok());
    }
}
