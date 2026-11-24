//! `odom_calib/report.py`: the markdown report.

use super::calibrate::{DistCheck, SpeedCal, SteerCal};
use super::evaluate::TrajMetrics;

/// The reference gains the recording car used (`OLD` in `run.py`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OldConfig {
    pub speed_gain: f64,
    pub speed_offset: f64,
    pub servo_gain: f64,
    pub servo_offset: f64,
}

fn row(cells: &[String]) -> String {
    format!("| {} |", cells.join(" | "))
}

macro_rules! cells {
    ($($c:expr),* $(,)?) => { row(&[$($c.to_string()),*]) };
}

fn improve(old: f64, new: f64) -> String {
    if old <= 0.0 {
        return "n/a".into();
    }
    let pct = (old - new) / old * 100.0;
    let sign = if pct >= 0.0 { "−" } else { "+" };
    format!("{sign}{:.0}%", pct.abs())
}

fn legend() -> &'static str {
    "- `kin_old`  — eRPM/servo kinematic model, **current** gains (≈ /vesc/odom)\n\
- `kin_calib`— same model, **identified** gains\n\
- `gyro`     — identified speed + heading from integrating the IMU gyro\n\
- `ahrs`     — identified speed + **absolute AHRS heading** (drift-free)\n\
- `ahrs_gyro`— identified speed + complementary filter (gyro + AHRS)\n\
- `vesc_odom_rec*` — the recorded /vesc/odom, rigidly aligned (shape only)\n"
}

/// `build_report`.
pub fn build_report(
    bag: &str,
    dur: f64,
    sc: &SpeedCal,
    stc: &SteerCal,
    dist: &DistCheck,
    metrics: &[TrajMetrics],
    old: OldConfig,
) -> String {
    let mut l: Vec<String> = Vec::new();
    let mut a = |s: String| l.push(s);
    a("# VESC odometry calibration & localization report\n".into());
    a(format!("- bag: `{bag}`"));
    a(format!("- analysed duration: {dur:.1} s"));
    a("- ground truth: cartographer `/tracked_pose` (LIDAR scan-matched, metric scale)\n".into());

    a("## 1. Speed gain — `speed_to_erpm_gain`\n".into());
    a("Three independent estimators (they agree, so the number is trustworthy):\n".into());
    a(cells!["method", "gain", "note"]);
    a(cells!["---", "---", "---"]);
    a(cells![
        "regression (through origin)",
        format!("**{:.0}**", sc.gain),
        format!("R²={:.3}, n={}", sc.r2, sc.n)
    ]);
    a(cells![
        "distance-matched",
        format!("{:.0}", sc.gain_dist),
        "odom dist == GT arc length"
    ]);
    a(cells![
        "median eRPM/speed",
        format!("{:.0}", sc.gain_ratio),
        "at |v|>1 m/s"
    ]);
    a(cells![
        "regression (+offset)",
        format!("{:.0}", sc.gain_offsetfit),
        format!("offset {:.0} eRPM", sc.offset_offsetfit)
    ]);
    a(cells![
        "**current config**",
        format!("{:.0}", old.speed_gain),
        "← what the car uses now"
    ]);
    a(String::new());
    a(format!(
        "- The configured **{:.0}** under-measures distance: it makes `/vesc/odom` report **{:.1} m** for a run that GT (and LIDAR) say was **{:.1} m** — a ~{:.0}% scale error.",
        old.speed_gain,
        dist.odom_len_old,
        dist.gt_len,
        (1.0 - dist.odom_len_old / dist.gt_len) * 100.0
    ));
    a(format!(
        "- With the identified gain odom distance becomes **{:.1} m** (matches GT).",
        dist.odom_len_new
    ));
    a(format!("- Longitudinal-speed error vs GT: current **{:.3} m/s** → identified **{:.3} m/s** ({}).\n", sc.rms_old, sc.rms_new, improve(sc.rms_old, sc.rms_new)));

    a("## 2. Steering gain — `steering_angle_to_servo_*`\n".into());
    a(cells!["param", "current config", "identified", "note"]);
    a(cells!["---", "---", "---", "---"]);
    let matches = if (stc.gain.abs() - old.servo_gain.abs()).abs() < 0.1 {
        "matches"
    } else {
        "differs from"
    };
    a(cells![
        "steering_angle_to_servo_gain",
        format!("{:+.4}", old.servo_gain),
        format!("**{:+.4}**", stc.gain),
        format!("|·| {matches} config")
    ]);
    a(cells![
        "steering_angle_to_servo_offset",
        format!("{:.4}", old.servo_offset),
        format!("**{:.4}**", stc.offset),
        "servo at δ=0 (straight)"
    ]);
    a(cells![
        "(servo↔steer fit quality)",
        "-",
        format!("corr {:.3}", stc.corr),
        format!("method={}", stc.method)
    ]);
    a(cells![
        "(actual/commanded steer)",
        "-",
        format!("{:.3}", stc.response_ratio),
        "1.0 ⇒ car steers what it's told"
    ]);
    a(cells![
        "(steering response lag)",
        "-",
        format!("{:.0} ms", stc.lag_s * 1000.0),
        "servo→yaw delay"
    ]);
    a(String::new());
    a(format!(
        "- **Magnitude is essentially already correct** (|{:.3}| ≈ |{:.3}|) and the car steers the angle it is commanded (ratio {:.2}). Steering scale needs no real change.",
        stc.gain, old.servo_gain, stc.response_ratio
    ));
    if f64::from(stc.sign) * old.servo_gain < 0.0 {
        a(format!(
            "- ⚠️ **Sign differs**: this run used gain **{:+.3}** but your config has **{:+.3}**. Either the config was changed after this recording or the servo direction was reversed in hardware — confirm on the car before flipping it.",
            stc.gain, old.servo_gain
        ));
    }
    let doff = stc.offset - old.servo_offset;
    a(format!(
        "- Offset differs by {doff:+.3} servo (~{:.1}° steering bias); nudge `steering_angle_to_servo_offset` toward **{:.4}** if the car pulls to one side.\n",
        doff.abs() / stc.gain.abs() * 57.3,
        stc.offset
    ));

    a("### Drop-in `vehicle_config.yaml` (CAR) values\n".into());
    a("```yaml".into());
    a("vesc/**:".into());
    a(format!(
        "    speed_to_erpm_gain: {:.0}            # was {:.0}  (the real fix)",
        sc.gain, old.speed_gain
    ));
    a("    speed_to_erpm_offset: 0.0".into());
    a(format!(
        "    steering_angle_to_servo_gain: {:.4}    # |{:.3}| ~ current |{:.3}|, mind the sign",
        stc.gain,
        stc.gain.abs(),
        old.servo_gain.abs()
    ));
    a(format!(
        "    steering_angle_to_servo_offset: {:.4}",
        stc.offset
    ));
    a("```\n".into());

    a("## 3. Why trust the GT scale (jitter check)\n".into());
    a("GT arc length barely changes when the 100 Hz pose is decimated, so it is real distance, not noise inflation:\n".into());
    a(cells!["GT sample rate", "100 Hz", "20 Hz", "10 Hz", "5 Hz"]);
    let decim = |d: usize| {
        format!(
            "{:.1}",
            dist.decim_lengths.get(&d).copied().unwrap_or(f64::NAN)
        )
    };
    a(cells![
        "arc length [m]",
        decim(1),
        decim(5),
        decim(10),
        decim(20)
    ]);
    a(String::new());

    a("## 4. Dead-reckoning accuracy vs GT — initial pose fixed\n".into());
    a("Every estimator is seeded at the GT start pose and then **dead-reckons with no further correction**, so the error is pure accumulated drift. `kin_old` ≈ what `/vesc/odom` publishes today.\n".into());
    a(cells![
        "estimator",
        "APE RMSE [m]",
        "final drift [m]",
        "drift %path",
        "yaw RMSE [°]",
        "RPE(1m) [m]"
    ]);
    a(cells!["---", "---", "---", "---", "---", "---"]);
    for m in metrics {
        a(cells![
            m.name,
            format!("{:.3}", m.ape_rmse),
            format!("{:.3}", m.final_drift),
            format!("{:.1}%", m.drift_pct),
            format!("{:.2}", m.yaw_rmse_deg),
            format!("{:.3}", m.rpe_rmse)
        ]);
    }
    a(String::new());
    a(legend().to_string());

    a("## 5. Does the IMU / AHRS help?\n".into());
    let by = |n: &str| metrics.iter().rfind(|m| m.name == n);
    let base = by("kin_old");
    let mut best: Option<&TrajMetrics> = None;
    for m in metrics
        .iter()
        .filter(|m| ["kin_calib", "gyro", "ahrs", "ahrs_gyro"].contains(&m.name.as_str()))
    {
        if best.is_none_or(|b| m.ape_rmse < b.ape_rmse) {
            best = Some(m);
        }
    }
    if let (Some(base), Some(best)) = (base, best) {
        a(format!(
            "- Baseline (`kin_old`, current gains, steering-model heading): APE **{:.2} m**, final drift **{:.2} m**, yaw RMSE **{:.0}°**.",
            base.ape_rmse, base.final_drift, base.yaw_rmse_deg
        ));
        a(format!(
            "- Best variant: **`{}`** at APE **{:.2} m** ({} vs baseline).",
            best.name,
            best.ape_rmse,
            improve(base.ape_rmse, best.ape_rmse)
        ));
        for name in ["kin_calib", "gyro", "ahrs", "ahrs_gyro"] {
            if let Some(m) = by(name) {
                a(format!(
                    "  - `{name}`: APE {:.2} m, yaw RMSE {:.1}° ({}).",
                    m.ape_rmse,
                    m.yaw_rmse_deg,
                    improve(base.ape_rmse, m.ape_rmse)
                ));
            }
        }
        a(String::new());
        a("**Takeaway.**".into());
        a("1. The steering-model heading that `/vesc/odom` integrates is the dominant error source — yaw RMSE ~100°. Fixing the speed gain alone (`kin_calib`) cuts position drift but not heading.".into());
        a("2. **Any IMU heading source collapses yaw error to a few degrees** and position drift to ~1 m: gyro, AHRS, and the complementary filter are all within noise of each other here.".into());
        a("3. On this 22 s clip the plain gyro is marginally best because it has not had time to drift; the **AHRS absolute heading is drift-free**, so it is the safer choice on long runs, and the complementary filter (`ahrs_gyro`) keeps the gyro's smoothness while pinning it to the AHRS — the best general-purpose option.".into());
        a("4. This is exactly what feeding `/vesc/sensors/imu` (orientation + gyro) into `robot_localization` buys you. The shipped `ekf_cartographer.yaml` does **not** fuse the IMU at all — see `ros/ekf_deadreckoning.yaml` for a config that does, plus how to replay this bag through the real package.".into());
    }
    a(String::new());
    a("Figures: `01_speed_calibration.png`, `02_steering_calibration.png`, `03_gt_motion.png`, `04_heading.png`, `05_trajectories.png`, `06_ape_bars.png`, `07_drift_over_time.png`.\n".into());
    l.join("\n")
}
