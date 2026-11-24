//! Reactive drivers for the `Policy` slot: they read only the scan (and odometry speed).

pub mod disparity;
pub mod wrappers;

pub use disparity::{DisparityExtender, DisparityParams};
pub use wrappers::{
    FtgConfig, FtgPolicy, GapFollowConfig, GapFollowPolicy, WallFollowConfig, WallFollowPolicy,
};
