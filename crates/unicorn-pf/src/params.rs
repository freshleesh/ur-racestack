//! Parameters of the `particle_filter` node (`stack_master/config/pf.yaml`).

use serde::Deserialize;

#[derive(Debug, thiserror::Error)]
pub enum ParamError {
    #[error("bad yaml: {0}")]
    Yaml(#[from] serde_yaml::Error),
    #[error("yaml has no particle_filter.ros__parameters section")]
    MissingSection,
    #[error("rangelib_variant must be 0-4, got {0}")]
    BadVariant(i64),
    #[error("range_method {0:?} is not ported; only 'rm' is (see the report)")]
    UnsupportedRangeMethod(String),
    #[error("parameter {0} is out of range")]
    OutOfRange(&'static str),
}

/// Sensor model variants (`VAR_*` in `particle_filter.py`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RangelibVariant {
    NoEvalSensorModel,
    CalcRangeManyEvalSensor,
    RepeatAnglesEvalSensor,
    RepeatAnglesEvalSensorOneShot,
    RadialCddtOptimizations,
}

impl RangelibVariant {
    pub fn from_i64(v: i64) -> Result<Self, ParamError> {
        Ok(match v {
            0 => Self::NoEvalSensorModel,
            1 => Self::CalcRangeManyEvalSensor,
            2 => Self::RepeatAnglesEvalSensor,
            3 => Self::RepeatAnglesEvalSensorOneShot,
            4 => Self::RadialCddtOptimizations,
            other => return Err(ParamError::BadVariant(other)),
        })
    }
}

/// Node parameters under their original names. `scan_topic`, `odometry_topic` and `publish_tf`
/// are commented out or misspelled in `pf.yaml`, so they are optional here.
#[derive(Debug, Clone, Deserialize, PartialEq)]
pub struct PfParams {
    pub angle_step: usize,
    pub max_particles: usize,
    pub max_viz_particles: usize,
    pub squash_factor: f64,
    pub max_range: f64,
    pub theta_discretization: i64,
    pub range_method: String,
    pub rangelib_variant: i64,
    pub fine_timing: i64,
    pub publish_odom: i64,
    #[serde(default)]
    pub publish_tf: bool,
    pub viz: i64,
    pub z_short: f64,
    pub z_max: f64,
    pub z_rand: f64,
    pub z_hit: f64,
    pub sigma_hit: f64,
    pub motion_dispersion_x: f64,
    pub motion_dispersion_y: f64,
    pub motion_dispersion_theta: f64,
    #[serde(default)]
    pub scan_topic: Option<String>,
    #[serde(default)]
    pub odometry_topic: Option<String>,
    /// Scores a no-return (NaN) beam as a max-range reading instead of 0 m.
    #[serde(default)]
    pub fix_pf_nan_as_max: bool,
    /// Writes x, y, yaw covariance to their 6x6 slots of `pose.covariance`.
    #[serde(default)]
    pub fix_pf_covariance: bool,
    /// Reports the circular mean of the particle headings.
    #[serde(default)]
    pub fix_pf_circular_mean: bool,
    /// Adds the laser's own velocity from turning to the motion model (`OdomModel::Velocity`).
    #[serde(default)]
    pub fix_pf_laser_velocity: bool,
    /// Leaves a scan's NaN beams (masked or invalid returns) out of its sensor model instead of
    /// scoring them as a 0 m reading. Applied after `fix_pf_nan_as_max`, which turns NaN into a
    /// max-range reading, so with both on nothing is left out. Off by default (the original
    /// has no beam mask).
    #[serde(default)]
    pub fix_pf_skip_nan: bool,
}

impl PfParams {
    /// Parses a ROS 2 parameter file with a `particle_filter.ros__parameters` section.
    pub fn from_ros_yaml(text: &str) -> Result<Self, ParamError> {
        let doc: serde_yaml::Value = serde_yaml::from_str(text)?;
        let section = doc
            .get("particle_filter")
            .and_then(|c| c.get("ros__parameters"))
            .ok_or(ParamError::MissingSection)?;
        Ok(serde_yaml::from_value(section.clone())?)
    }

    pub(crate) fn validate(&self) -> Result<RangelibVariant, ParamError> {
        if self.range_method != "rm" {
            return Err(ParamError::UnsupportedRangeMethod(
                self.range_method.clone(),
            ));
        }
        if self.angle_step == 0 {
            return Err(ParamError::OutOfRange("angle_step"));
        }
        if self.max_particles == 0 {
            return Err(ParamError::OutOfRange("max_particles"));
        }
        if !(self.squash_factor.is_finite() && self.squash_factor != 0.0) {
            return Err(ParamError::OutOfRange("squash_factor"));
        }
        if !(self.max_range.is_finite() && self.max_range > 0.0) {
            return Err(ParamError::OutOfRange("max_range"));
        }
        RangelibVariant::from_i64(self.rangelib_variant)
    }
}
