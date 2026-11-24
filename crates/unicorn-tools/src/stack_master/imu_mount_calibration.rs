//! IMU mounting roll and pitch from gravity (`stack_master/scripts/imu_mount_calibration.py`).

use crate::numpy::{mean, std};

pub const G: f64 = 9.80665;

/// Where the yaw in the output came from.
#[derive(Debug, Clone, PartialEq)]
pub enum YawSource {
    Parameter,
    Config(String),
    Fallback,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ImuMountResult {
    pub n: usize,
    pub mean: [f64; 3],
    pub std: [f64; 3],
    pub norm: f64,
    /// False when one of the sanity checks warned; the printed block then carries a warning.
    pub ok: bool,
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
    pub yaw_source: YawSource,
    pub tilt_deg: f64,
    /// Calibrated gravity direction in `vesc_imu_rot`, should be `[0, 0, 1]`.
    pub check_up: [f64; 3],
    /// The ready-to-paste block the original prints.
    pub yaml_block: String,
}

#[derive(Debug, thiserror::Error)]
pub enum ImuCalError {
    #[error("bad static_transforms yaml: {0}")]
    Yaml(#[from] serde_yaml::Error),
}

/// `current_yaw`'s config branch: a missing key is a fallback, unparseable yaml is an error, as in
/// the original (which only catches `OSError`, `KeyError` and `TypeError`).
pub fn yaw_from_config(text: &str) -> Result<Option<f64>, ImuCalError> {
    let v: serde_yaml::Value = serde_yaml::from_str(text)?;
    Ok(v.get("/**")
        .and_then(|p| p.get("ros__parameters"))
        .and_then(|p| p.get("vesc_imu_rot_to_vesc_imu"))
        .and_then(|p| p.get("rpy"))
        .and_then(|p| p.get(2))
        .and_then(serde_yaml::Value::as_f64))
}

#[derive(Debug, Clone)]
pub struct ImuMountCalibration {
    duration: f64,
    t_first_ns: Option<i64>,
    samples: Vec<[f64; 3]>,
}

impl ImuMountCalibration {
    pub fn new(duration: f64) -> Self {
        Self {
            duration,
            t_first_ns: None,
            samples: Vec::new(),
        }
    }

    /// IMU callback. True once enough time has passed and [`Self::finish`] should run.
    pub fn on_imu(&mut self, now_ns: i64, acc: [f64; 3]) -> bool {
        let first = *self.t_first_ns.get_or_insert(now_ns);
        self.samples.push(acc);
        now_ns.saturating_sub(first) as f64 * 1e-9 >= self.duration
    }

    /// `finish`. `yaw` is `Some` for an explicit parameter or `None`/`Fallback` handling by caller.
    pub fn finish(&self, yaw: f64, yaw_source: YawSource) -> ImuMountResult {
        let col = |i: usize| self.samples.iter().map(|s| s[i]).collect::<Vec<_>>();
        let (c0, c1, c2) = (col(0), col(1), col(2));
        let mean_v = [mean(&c0), mean(&c1), mean(&c2)];
        let std_v = [std(&c0), std(&c1), std(&c2)];
        let norm = (mean_v[0] * mean_v[0] + mean_v[1] * mean_v[1] + mean_v[2] * mean_v[2]).sqrt();
        let n = self.samples.len();

        let mut ok = true;
        if n < 20 {
            ok = false;
        }
        if (norm - G).abs() > 0.5 {
            ok = false;
        }
        // ndarray.max propagates NaN, and NaN > 0.3 is false.
        let max_std = if std_v.iter().any(|s| s.is_nan()) {
            f64::NAN
        } else {
            std_v[0].max(std_v[1]).max(std_v[2])
        };
        if max_std > 0.3 {
            ok = false;
        }

        let u = [mean_v[0] / norm, mean_v[1] / norm, mean_v[2] / norm];
        let roll = u[1].atan2(u[2]);
        let pitch = (-u[0]).atan2(u[1].hypot(u[2]));
        let clipped = unicorn_core::math::np_clip(u[2], -1.0, 1.0);
        let tilt_deg = clipped.acos().to_degrees();

        let (cr, sr, cp, sp) = (roll.cos(), roll.sin(), pitch.cos(), pitch.sin());
        let rx_u = [u[0], cr * u[1] - sr * u[2], sr * u[1] + cr * u[2]];
        let check_up = [
            cp * rx_u[0] + sp * rx_u[2],
            rx_u[1],
            -sp * rx_u[0] + cp * rx_u[2],
        ];

        let warning = if ok {
            ""
        } else {
            "   # WARNING: see log above, result may be unreliable"
        };
        let yaml_block = format!(
            "\n# paste into stack_master/config/CAR/static_transforms.yaml{warning}\n    vesc_imu_rot_to_vesc_imu:\n      parent: vesc_imu_rot\n      child: vesc_imu\n      xyz: [0.0, 0.0, 0.0]\n      rpy: [{roll:.7}, {pitch:.7}, {yaw:.7}]  # roll/pitch from gravity cal, yaw = mounting direction\n\n"
        );
        ImuMountResult {
            n,
            mean: mean_v,
            std: std_v,
            norm,
            ok,
            roll,
            pitch,
            yaw,
            yaw_source,
            tilt_deg,
            check_up,
            yaml_block,
        }
    }
}
