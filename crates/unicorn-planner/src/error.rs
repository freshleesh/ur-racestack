//! Failures that make the Python node raise inside its timer callback.

use unicorn_core::spline::SplineError;

#[derive(Debug, PartialEq, thiserror::Error)]
pub enum PlannerError {
    /// The original blocks in `wait_for_messages` until these have arrived.
    #[error("still waiting for {0}")]
    NotReady(&'static str),
    #[error("waypoints: {0}")]
    BadWaypoints(&'static str),
    #[error("spline: {0}")]
    Spline(#[from] SplineError),
    /// `BPoly.from_derivatives` raises `ValueError` (for example coincident first points).
    #[error("BPoly x coordinates are not in increasing order")]
    BPolyNotIncreasing,
    /// `int(nan)` / `int(inf)`, or NaN reaching `FrenetConverter`.
    #[error("non-finite value in {0}")]
    NonFinite(&'static str),
    #[error("{what}: need at least {need} points, got {got}")]
    TooFewPoints {
        what: &'static str,
        need: usize,
        got: usize,
    },
    /// Python `IndexError`.
    #[error("index {index} out of range for {what} (len {len})")]
    Index {
        what: &'static str,
        index: i64,
        len: usize,
    },
    /// `dynamic_avoidance_node` does not wait for this topic but dereferences it.
    #[error("/global_waypoints_updated has not been received")]
    MissingUpdatedWaypoints,
    /// Python `ZeroDivisionError` or a modulo by zero.
    #[error("division by zero in {0}")]
    ZeroDivision(&'static str),
    #[error("bad parameter: {0}")]
    BadParameter(String),
    #[error("bad map: {0}")]
    BadMap(String),
    #[error("bad yaml: {0}")]
    Yaml(String),
}
