//! `race_utils/odom_calib`: VESC gain identification and dead-reckoning evaluation.
//!
//! `bag_io` is replaced by [`BagData`], which the caller fills; see the report.

pub mod calibrate;
pub mod evaluate;
pub mod fusion;
pub mod gt;
pub mod online_tuner;
pub mod pipeline;
pub mod report;
pub mod util;

/// Why a fit could not run. The Python tools raise on these inputs.
#[derive(Debug, thiserror::Error, PartialEq)]
pub enum CalibError {
    #[error("no samples left for {0}")]
    NoSamples(&'static str),
    #[error("Savitzky-Golay window {window} does not fit {len} samples")]
    Window { window: usize, len: usize },
    #[error("series {0} has mismatched column lengths")]
    Columns(&'static str),
}

/// `tracked_pose`-style pose series.
#[derive(Debug, Clone, Default)]
pub struct PoseSeries {
    pub t: Vec<f64>,
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub yaw: Vec<f64>,
}

/// `/vesc/sensors/core`.
#[derive(Debug, Clone, Default)]
pub struct CoreSeries {
    pub t: Vec<f64>,
    pub erpm: Vec<f64>,
}

/// `/vesc/sensors/servo_position_command`.
#[derive(Debug, Clone, Default)]
pub struct ServoSeries {
    pub t: Vec<f64>,
    pub servo: Vec<f64>,
}

/// `/vesc/sensors/imu_vesc`, already converted to radians.
#[derive(Debug, Clone, Default)]
pub struct ImuSeries {
    pub t: Vec<f64>,
    pub yaw: Vec<f64>,
    pub gyro_z: Vec<f64>,
}

/// `/vesc/ackermann_cmd`.
#[derive(Debug, Clone, Default)]
pub struct AckSeries {
    pub t: Vec<f64>,
    pub ack_steer: Vec<f64>,
}

/// The series `bag_io.read_bag` extracts and the calibration reads. Times share one clock.
#[derive(Debug, Clone, Default)]
pub struct BagData {
    pub duration: f64,
    pub gt: PoseSeries,
    pub vo: PoseSeries,
    pub core: CoreSeries,
    pub servo: ServoSeries,
    pub imu: ImuSeries,
    pub ack: AckSeries,
}

impl PoseSeries {
    pub(crate) fn validate(&self, name: &'static str) -> Result<(), CalibError> {
        let n = self.t.len();
        if self.x.len() != n || self.y.len() != n || self.yaw.len() != n {
            return Err(CalibError::Columns(name));
        }
        Ok(())
    }
}

impl BagData {
    /// Every column of a series has the same length.
    pub fn validate(&self) -> Result<(), CalibError> {
        self.gt.validate("gt")?;
        self.vo.validate("vo")?;
        let same = [
            (self.core.t.len() == self.core.erpm.len(), "core"),
            (self.servo.t.len() == self.servo.servo.len(), "servo"),
            (
                self.imu.t.len() == self.imu.yaw.len() && self.imu.t.len() == self.imu.gyro_z.len(),
                "imu",
            ),
            (self.ack.t.len() == self.ack.ack_steer.len(), "ack"),
        ];
        match same.iter().find(|(ok, _)| !ok) {
            Some((_, name)) => Err(CalibError::Columns(name)),
            None => Ok(()),
        }
    }
}
