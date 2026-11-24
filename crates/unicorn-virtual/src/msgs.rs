//! Message fields these nodes read that `unicorn_core::msgs` has no type for. Move to
//! `unicorn_core` when convenient.

/// `visualization_msgs/Marker` action.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MarkerAction {
    #[default]
    Add,
    Delete,
    DeleteAll,
}

/// The fields of a `Marker` carrying obstacle state (not visualization) between nodes.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct StateMarker {
    pub action: MarkerAction,
    pub id: i32,
    pub x: f64,
    pub y: f64,
    /// Yaw as `orientation.z = sin(yaw / 2)`, `orientation.w = cos(yaw / 2)`.
    pub qz: f64,
    pub qw: f64,
    pub scale_x: f64,
    pub scale_y: f64,
}
