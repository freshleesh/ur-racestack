//! LiDAR perception, ported from the UNICORN stack:
//!
//! - [`detect`]: `perception/src/detect.cpp` (adaptive-breakpoint clustering, L-shape fit).
//! - [`tracking`]: `perception/scripts/multi_tracking.py` (static/dynamic classification, EKF).
//! - [`grid_filter`], [`polygon_filter`]: `race_utils/f110_utils/libs/{grid_filter,polygon_filter}`.
//! - [`frenet_cpp`]: `libs/frenet_conversion/src/frenet_conversion.cc`, which is the converter
//!   `detect.cpp` uses. It differs from the spline-based `unicorn_core::FrenetConverter`.
//! - [`tf_tree`]: the part of `tf2::BufferCore` that `detect` needs, because r2r has no tf2 buffer.
//! - [`teaching`]: new reference implementations of the `creating_autonomous_car` skeletons.
//!   They are not ports, because the Python files are unimplemented TODOs.
//!
//! Behaviour is checked by `tests/` against fixtures from `baseline/gen_perception_fixtures.py`,
//! which runs the original Python and the original C++ (compiled against stub ROS headers).

pub mod detect;
pub mod frenet_cpp;
pub mod grid_filter;
pub mod polygon_filter;
pub mod teaching;
pub mod tf_tree;
pub mod tracking;

pub use detect::{Detect, DetectParams, LShapeObstacle, Point2D, Transform};
pub use frenet_cpp::CppFrenetConverter;
pub use grid_filter::GridFilter;
pub use polygon_filter::PolygonFilter;
pub use tf_tree::TfTree;
pub use tracking::{ObstacleSD, OpponentState, StaticDynamic, TrackerParams};

/// Errors from map files and parameter files.
#[derive(Debug, thiserror::Error)]
pub enum PerceptionError {
    #[error("cannot read {path}: {source}")]
    Io {
        path: String,
        source: std::io::Error,
    },
    #[error("bad yaml {path}: {source}")]
    Yaml {
        path: String,
        source: serde_yaml::Error,
    },
    #[error("cannot decode image {path}: {source}")]
    Image {
        path: String,
        source: image::ImageError,
    },
    #[error("invalid map: {0}")]
    InvalidMap(String),
    #[error("parameter `{name}`: {problem}")]
    Param { name: String, problem: String },
    #[error("global path needs at least two waypoints, got {0}")]
    PathTooShort(usize),
    #[error("cannot build FrenetConverter: {0}")]
    Spline(String),
}
