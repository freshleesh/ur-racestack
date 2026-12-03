//! `readwrite_global_waypoints.py`: the `global_waypoints.json` schema and the marker arrays in it.
//!
//! Field order follows `rosidl_runtime_py.convert.message_to_ordereddict` on `visualization_msgs/Marker`
//! and `f110_msgs/WpntArray`, so a file written here has the same keys in the same order as the original's.

use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use unicorn_core::Wpnt;

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Stamp {
    pub sec: i32,
    pub nanosec: u32,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Header {
    pub stamp: Stamp,
    pub frame_id: String,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Xyz {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Quat {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub w: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Pose {
    pub position: Xyz,
    pub orientation: Quat,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Color {
    pub r: f64,
    pub g: f64,
    pub b: f64,
    pub a: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Texture {
    pub header: Header,
    pub format: String,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct MeshFile {
    pub filename: String,
    pub data: Vec<u8>,
}

/// `visualization_msgs/Marker`. The array fields are always empty in this stack.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Marker {
    pub header: Header,
    pub ns: String,
    pub id: i32,
    #[serde(rename = "type")]
    pub kind: i32,
    pub action: i32,
    pub pose: Pose,
    pub scale: Xyz,
    pub color: Color,
    pub lifetime: Stamp,
    pub frame_locked: bool,
    pub points: Vec<Xyz>,
    pub colors: Vec<Color>,
    pub texture_resource: String,
    pub texture: Texture,
    pub uv_coordinates: Vec<serde_json::Value>,
    pub text: String,
    pub mesh_resource: String,
    pub mesh_file: MeshFile,
    pub mesh_use_embedded_materials: bool,
}

pub const SPHERE: i32 = 2;
pub const CYLINDER: i32 = 3;

impl Marker {
    fn at(id: i32, kind: i32, x: f64, y: f64, z: f64, scale: [f64; 3], color: [f64; 4]) -> Self {
        Self {
            header: Header {
                stamp: Stamp::default(),
                frame_id: "map".into(),
            },
            id,
            kind,
            pose: Pose {
                position: Xyz { x, y, z },
                orientation: Quat {
                    w: 1.0,
                    ..Default::default()
                },
            },
            scale: Xyz {
                x: scale[0],
                y: scale[1],
                z: scale[2],
            },
            color: Color {
                r: color[0],
                g: color[1],
                b: color[2],
                a: color[3],
            },
            ..Default::default()
        }
    }

    pub fn sphere(id: i32, x: f64, y: f64, color: [f64; 4]) -> Self {
        Self::at(id, SPHERE, x, y, 0.0, [0.05, 0.05, 0.05], color)
    }

    /// Waypoint marker of `create_wpnts_markers`: height is `vx / max_vx`.
    pub fn cylinder(id: i32, x: f64, y: f64, rel_speed: f64, second_traj: bool) -> Self {
        let g = if second_traj { 1.0 } else { 0.0 };
        Self::at(
            id,
            CYLINDER,
            x,
            y,
            rel_speed / 2.0,
            [0.1, 0.1, rel_speed],
            [1.0, g, 0.0, 1.0],
        )
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct MarkerArray {
    pub markers: Vec<Marker>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct WpntArray {
    pub header: Header,
    pub wpnts: Vec<Wpnt>,
}

impl WpntArray {
    pub fn new(wpnts: Vec<Wpnt>) -> Self {
        Self {
            header: Header::default(),
            wpnts,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct StringMsg {
    pub data: String,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Float64Msg {
    pub data: f64,
}

/// One `global_waypoints.json`.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct GlobalWaypointsFile {
    pub map_info_str: StringMsg,
    pub est_lap_time: Float64Msg,
    pub centerline_markers: MarkerArray,
    pub centerline_waypoints: WpntArray,
    pub global_traj_markers_iqp: MarkerArray,
    pub global_traj_wpnts_iqp: WpntArray,
    pub global_traj_markers_sp: MarkerArray,
    pub global_traj_wpnts_sp: WpntArray,
    pub trackbounds_markers: MarkerArray,
}

#[derive(Debug, thiserror::Error)]
pub enum OutputError {
    #[error("cannot access waypoint file: {0}")]
    Io(#[from] std::io::Error),
    #[error("bad waypoint JSON: {0}")]
    Json(#[from] serde_json::Error),
    /// Python's `json.dump` would write a bare `NaN`, which is not JSON; serde_json would write `null`.
    #[error("{0} contains a non-finite value")]
    NonFinite(&'static str),
}

impl GlobalWaypointsFile {
    /// `write_global_waypoints`.
    pub fn write(&self, path: &Path) -> Result<(), OutputError> {
        for (name, list) in [
            ("centerline_waypoints", &self.centerline_waypoints),
            ("global_traj_wpnts_iqp", &self.global_traj_wpnts_iqp),
            ("global_traj_wpnts_sp", &self.global_traj_wpnts_sp),
        ] {
            let ok = list.wpnts.iter().all(|w| {
                [
                    w.s_m,
                    w.d_m,
                    w.x_m,
                    w.y_m,
                    w.d_right,
                    w.d_left,
                    w.psi_rad,
                    w.kappa_radpm,
                    w.vx_mps,
                    w.ax_mps2,
                ]
                .iter()
                .all(|v| v.is_finite())
            });
            if !ok {
                return Err(OutputError::NonFinite(name));
            }
        }
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent)?;
            }
        }
        let f = std::io::BufWriter::new(std::fs::File::create(path)?);
        serde_json::to_writer(f, self)?;
        Ok(())
    }

    /// `read_global_waypoints`.
    pub fn read(path: &Path) -> Result<Self, OutputError> {
        Ok(serde_json::from_slice(&std::fs::read(path)?)?)
    }
}

/// `get_package_share_directory(package)`: the first prefix in `AMENT_PREFIX_PATH` that has the package.
pub fn package_share_dir(package: &str) -> Option<PathBuf> {
    let prefixes = std::env::var_os("AMENT_PREFIX_PATH")?;
    std::env::split_paths(&prefixes)
        .map(|p| p.join("share").join(package))
        .find(|p| p.is_dir())
}

/// The folder a map's files really live in. Launch passes the install copy, and with
/// `colcon --symlink-install` its files are symlinks back to the source tree, so following one finds the
/// source folder. Same logic as `_resolve_source_map_dir` and `_waypoints_path`. Falls back to `map_dir`.
pub fn resolve_source_map_dir(map_dir: &Path, map_name: &str) -> PathBuf {
    if map_dir.as_os_str().is_empty() {
        return map_dir.to_path_buf();
    }
    for ext in ["yaml", "png", "pgm"] {
        let p = map_dir.join(format!("{map_name}.{ext}"));
        if p.is_symlink() || p.exists() {
            if let Some(dir) = std::fs::canonicalize(&p)
                .ok()
                .and_then(|r| r.parent().map(Path::to_path_buf))
            {
                return dir;
            }
        }
    }
    map_dir.to_path_buf()
}

/// The folder of track maps: `$UR_MAPS_DIR` when set (a car keeps its maps beside its config, where SLAM
/// writes them), else `<stack_master>/maps`. Each map is a folder `<name>/` with `<name>.yaml/.png`,
/// `global_waypoints.json` and the sector files.
pub fn maps_root(stack_master_share: &Path) -> PathBuf {
    match std::env::var_os("UR_MAPS_DIR") {
        Some(d) if !d.is_empty() => PathBuf::from(d),
        _ => stack_master_share.join("maps"),
    }
}

/// `_waypoints_path` with the `stack_master` share folder passed in.
pub fn waypoints_path(stack_master_share: &Path, map_name: &str) -> PathBuf {
    resolve_source_map_dir(&maps_root(stack_master_share).join(map_name), map_name)
        .join("global_waypoints.json")
}
