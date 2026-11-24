//! `odom_calib/run.py` without the plots and the bag reader.

use super::calibrate::{
    calibrate_speed, calibrate_steering, distance_check, DistCheck, SpeedCal, SteerCal,
};
use super::evaluate::{evaluate, tum_text, Align, TrajMetrics};
use super::fusion::{build_estimators, Traj};
use super::gt::{compute_gt_motion, GtMotion};
use super::report::{build_report, OldConfig};
use super::{BagData, CalibError};

/// `run.py`'s defaults, from `stack_master/config/CAR/vehicle_config.yaml` at the time of writing.
pub const OLD_DEFAULTS: OldConfig = OldConfig {
    speed_gain: 4614.0,
    speed_offset: 0.0,
    servo_gain: -1.2135,
    servo_offset: 0.5304,
};
pub const WHEELBASE: f64 = 0.33;

#[derive(Debug, Clone)]
pub struct PipelineOutput {
    pub gtm: GtMotion,
    pub speed: SpeedCal,
    pub steer: SteerCal,
    pub dist: DistCheck,
    pub trajs: Vec<Traj>,
    pub metrics: Vec<TrajMetrics>,
    /// `traj_<name>.tum` contents for each estimator, then `traj_gt.tum`.
    pub tum: Vec<(String, String)>,
    /// `report.md`.
    pub report: String,
}

/// `main` from `run.py` after the bag has been read.
pub fn run_pipeline(
    bag: &str,
    data: &BagData,
    old: OldConfig,
    wheelbase: f64,
    find_lag: bool,
) -> Result<PipelineOutput, CalibError> {
    data.validate()?;
    let gtm = compute_gt_motion(&data.gt)?;
    let speed = calibrate_speed(data, &gtm, 0.3, old.speed_gain, old.speed_offset)?;
    let dist = distance_check(data, &gtm, old.speed_gain, speed.gain);
    let steer = calibrate_steering(
        data,
        &gtm,
        wheelbase,
        0.6,
        old.servo_gain,
        old.servo_offset,
        find_lag,
    )?;
    let trajs = build_estimators(
        data,
        &gtm,
        &speed,
        &steer,
        wheelbase,
        old.speed_gain,
        old.servo_gain,
        old.servo_offset,
    )?;
    let mut metrics = Vec::with_capacity(trajs.len() + 1);
    let mut tum = Vec::with_capacity(trajs.len() + 1);
    for tr in &trajs {
        metrics.push(evaluate(tr, &gtm, Align::Anchor)?);
        tum.push((
            format!("traj_{}.tum", tr.name),
            tum_text(&tr.t, &tr.x, &tr.y, &tr.yaw),
        ));
    }
    if !data.vo.t.is_empty() {
        let vo = Traj {
            name: "vesc_odom_rec".into(),
            t: data.vo.t.clone(),
            x: data.vo.x.clone(),
            y: data.vo.y.clone(),
            yaw: data.vo.yaw.clone(),
        };
        let mut m = evaluate(&vo, &gtm, Align::Umeyama)?;
        m.name = "vesc_odom_rec*".into();
        metrics.push(m);
    }
    tum.push((
        "traj_gt.tum".into(),
        tum_text(&gtm.t, &gtm.x, &gtm.y, &gtm.yaw),
    ));
    let report = build_report(bag, data.duration, &speed, &steer, &dist, &metrics, old);
    Ok(PipelineOutput {
        gtm,
        speed,
        steer,
        dist,
        trajs,
        metrics,
        tum,
        report,
    })
}
