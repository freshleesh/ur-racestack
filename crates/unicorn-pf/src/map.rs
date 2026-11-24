//! Occupancy maps as the filter receives them (`nav_msgs/OccupancyGrid` from `map_server`).

use crate::utils::MapInfo;
use serde::Deserialize;
use std::path::{Path, PathBuf};

#[derive(Debug, thiserror::Error)]
pub enum PfMapError {
    #[error("cannot read {path}: {source}")]
    Io {
        path: PathBuf,
        source: std::io::Error,
    },
    #[error("bad map yaml {path}: {source}")]
    Yaml {
        path: PathBuf,
        source: serde_yaml::Error,
    },
    #[error("cannot decode map image {path}: {source}")]
    Image {
        path: PathBuf,
        source: image::ImageError,
    },
    #[error("map origin must be [x, y, theta]")]
    BadOrigin,
    #[error("map data has {got} cells, expected {width}x{height}")]
    BadSize {
        got: usize,
        width: usize,
        height: usize,
    },
    #[error("map resolution must be positive and finite")]
    BadResolution,
    #[error("map has no obstacle cells, so the distance transform is undefined")]
    NoObstacles,
    #[error("map has no permissible cells, so global initialization is impossible")]
    NoFreeSpace,
}

#[derive(Debug, Deserialize)]
struct MapYaml {
    image: String,
    resolution: f64,
    origin: Vec<f64>,
    #[serde(default)]
    negate: i64,
    #[serde(default = "default_occ")]
    occupied_thresh: f64,
    #[serde(default = "default_free")]
    free_thresh: f64,
}

fn default_occ() -> f64 {
    0.65
}
fn default_free() -> f64 {
    0.25
}

/// `nav_msgs/OccupancyGrid`: row 0 at the bottom, 0 free, 100 occupied, -1 unknown.
#[derive(Debug, Clone, PartialEq)]
pub struct OccupancyGrid {
    pub width: usize,
    pub height: usize,
    pub info: MapInfo,
    pub data: Vec<i8>,
}

impl OccupancyGrid {
    pub fn new(
        width: usize,
        height: usize,
        info: MapInfo,
        data: Vec<i8>,
    ) -> Result<Self, PfMapError> {
        if data.len() != width * height {
            return Err(PfMapError::BadSize {
                got: data.len(),
                width,
                height,
            });
        }
        if !(info.resolution.is_finite() && info.resolution > 0.0) {
            return Err(PfMapError::BadResolution);
        }
        Ok(Self {
            width,
            height,
            info,
            data,
        })
    }

    /// Loads a map yaml the way `nav2_map_server` does in `trinary` mode, which is what the
    /// filter gets from `/map_server/map`.
    pub fn from_map_yaml(path: impl AsRef<Path>) -> Result<Self, PfMapError> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path).map_err(|source| PfMapError::Io {
            path: path.to_owned(),
            source,
        })?;
        let meta: MapYaml = serde_yaml::from_str(&text).map_err(|source| PfMapError::Yaml {
            path: path.to_owned(),
            source,
        })?;
        if meta.origin.len() < 3 {
            return Err(PfMapError::BadOrigin);
        }
        let img_path = path.with_file_name(&meta.image);
        let img = image::open(&img_path)
            .map_err(|source| PfMapError::Image {
                path: img_path.clone(),
                source,
            })?
            .into_luma8();
        let (w, h) = (img.width() as usize, img.height() as usize);
        let mut data = vec![0i8; w * h];
        for (x, y, p) in img.enumerate_pixels() {
            let shade = p.0[0] as f64 / 255.0;
            let occ = if meta.negate != 0 { shade } else { 1.0 - shade };
            let v = if occ > meta.occupied_thresh {
                100
            } else if occ < meta.free_thresh {
                0
            } else {
                -1
            };
            data[(h - 1 - y as usize) * w + x as usize] = v;
        }
        Self::new(
            w,
            h,
            MapInfo {
                resolution: meta.resolution,
                origin_x: meta.origin[0],
                origin_y: meta.origin[1],
                origin_yaw: meta.origin[2],
            },
            data,
        )
    }
}
