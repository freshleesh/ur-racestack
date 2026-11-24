//! The stack's perception as a detector: `unicorn_perception::Detect` (adaptive breakpoint
//! clustering + L-shape fit, ported from ForzaETH/UNICORN `detect.cpp`, MIT) feeding
//! `unicorn_perception::StaticDynamic` (`multi_tracking.py`: static/dynamic
//! classification and the EKF), wired as `unicorn-stack`'s `race.rs` wires them:
//!
//! - both run on a 25 ms timer (`rate_detect`/`rate_tracking` 40 Hz), detect first;
//! - detect gets the latest scan and the laser pose as a TF; the tracker gets the scan,
//!   the car's map pose and its `s`;
//! - both take the reference line as `/global_waypoints_scaled` (here unscaled: only the
//!   geometry is read).
//!
//! The wall filter is a `GridFilter` built from the prior map (free = 255), eroded by
//! `filter_kernel_size` as in the original. The tracker's field-of-view check assumes the
//! stack's 2160-beam scan; run the benchmark with `--beams 2160`.
//!
//! Difference: the laser TF uses `SlotCtx::laser_x` (0.27 m in the sim, where the scan is
//! cast from), not the 0.275 m of `ego_racecar.xacro` that `race.rs` uses.

use crate::obs::{Obs, SlotCtx};
use crate::slots::Detector;
use unicorn_core::msgs::{LaserScan, Obstacle};
use unicorn_perception::detect::Transform;
use unicorn_perception::{
    Detect, DetectParams, GridFilter, PerceptionError, StaticDynamic, TrackerParams,
};

/// `stack_master/config/opponent_tracker_params.yaml` as shipped.
pub const DEFAULT_TRACKER_YAML: &str = r#"detect:
  ros__parameters:
    rate_detect: 40
    min_size_n: 4
    min_size_m: 0.29999999999999999
    max_size_m: 0.59999999999999998
    lambda_deg: 10
    sigma: 0.029999999999999999
    min_2_points_dist: 0.01
    new_cluster_threshold_m: 0.40000000000000002
    max_viewing_distance: 9
    boundaries_inflation: 0.10000000000000001
    filter_kernel_size: 7
    measure: false
    from_bag: false
    save_params: false
tracking:
  ros__parameters:
    save_params: false
    rate_tracking: 40
    P_vs: 0.2
    P_d: 0.02
    P_vd: 0.2
    measurment_var_s: 0.002
    measurment_var_d: 0.002
    measurment_var_vs: 0.2
    measurment_var_vd: 0.2
    process_var_vs: 2.0
    process_var_vd: 8.0
    max_dist: 0.5
    var_pub: 1.0
    aggro_multi: 2.0
    dist_deletion: 7.0
    dist_infront: 8.0
    max_std: 0.2
    min_std: 0.16
    min_nb_meas: 5
    noMemoryMode: true
    debug_mode: false
    publish_static: true
    ratio_to_glob_path: 0.6
    ttl_dynamic: 40
    ttl_static: 3
    vs_reset: 0.1
    measure: false
    from_bag: false"#;

const PERIOD: f64 = 0.025;

/// Beyond this many periods between the timer and the stamp, the timer jumps to the first
/// grid point after the stamp instead of stepping there one period at a time. A clock that
/// does not start at 0 (`zoo_driver` stamps with ROS wall-clock time, ~1.8e9 s) would
/// otherwise take ~7e10 steps (~52 s) on the first call. Below it the steps are as before,
/// bit for bit (a bench run starts at 0 and never gets near it).
const MAX_STEPS: f64 = 1e6;

pub struct AbdKf {
    detect_params: DetectParams,
    tracker_params: TrackerParams,
    detect: Option<Detect>,
    tracker: StaticDynamic,
    laser_x: f64,
    next_t: f64,
    last: Vec<Obstacle>,
    pub error: Option<String>,
}

impl AbdKf {
    /// From the text of an `opponent_tracker_params.yaml`.
    pub fn from_yaml(text: &str) -> Result<Self, PerceptionError> {
        let root: serde_yaml::Value =
            serde_yaml::from_str(text).map_err(|source| PerceptionError::Yaml {
                path: "<tracker yaml>".into(),
                source,
            })?;
        let block = root
            .get("detect")
            .and_then(|d| d.get("ros__parameters"))
            .cloned()
            .unwrap_or(serde_yaml::Value::Null);
        let detect_params = DetectParams::from_block(&block)?;
        let tracker_params = TrackerParams::from_yaml_str(text)?;
        Ok(Self {
            tracker: StaticDynamic::new(tracker_params.clone()),
            detect_params,
            tracker_params,
            detect: None,
            laser_x: 0.27,
            next_t: PERIOD,
            last: Vec::new(),
            error: None,
        })
    }

    /// Applies the stack's tracker `fix_*` flags (`fix_ttl_dynamic`, `fix_invalid_position`,
    /// `fix_static_flag`).
    pub fn set_fixes(&mut self, fixes: &[String]) {
        let has = |n: &str| fixes.iter().any(|f| f == n);
        self.tracker_params.fix_ttl_dynamic = has("fix_ttl_dynamic");
        self.tracker_params.fix_invalid_position = has("fix_invalid_position");
        self.tracker_params.fix_static_flag = has("fix_static_flag");
    }
}

impl Detector for AbdKf {
    fn name(&self) -> &'static str {
        "abd_kf"
    }

    fn reset(&mut self, ctx: &SlotCtx) {
        self.error = None;
        self.laser_x = ctx.laser_x;
        self.next_t = PERIOD;
        self.last.clear();
        self.tracker = StaticDynamic::new(self.tracker_params.clone());
        let Some(map) = ctx.prior_map else {
            self.error = Some("abd_kf needs the prior map".into());
            self.detect = None;
            return;
        };
        let image: Vec<u8> = map.free.iter().map(|&f| if f { 255 } else { 0 }).collect();
        let grid = match GridFilter::from_image(
            image,
            map.width,
            map.height,
            map.resolution,
            [map.origin_x, map.origin_y],
        ) {
            Ok(g) => g,
            Err(e) => {
                self.error = Some(e.to_string());
                self.detect = None;
                return;
            }
        };
        let mut d = Detect::new(self.detect_params.clone(), grid);
        let path = &ctx.refline.wpnts;
        if let Err(e) = d.path_cb(path) {
            self.error = Some(e.to_string());
        }
        if let Err(e) = self.tracker.path_callback(path) {
            self.error = Some(e.to_string());
        }
        self.detect = Some(d);
    }

    fn detect(&mut self, obs: &Obs, out: &mut Vec<Obstacle>) {
        let Some(det) = self.detect.as_mut() else {
            out.clear();
            return;
        };
        let o = obs.odom;
        let sc = obs.scan;
        // Inputs arrive every tick, as odometry and scans do on the stack.
        self.tracker.car_state_glob_callback(o.x, o.y, o.yaw);
        if let Some(f) = obs.frenet {
            self.tracker.car_state_callback(f.s);
        }
        self.tracker.scans_callback(&sc.ranges);
        det.laser_cb(LaserScan {
            stamp: obs.stamp,
            ..sc.clone()
        });
        // Timers fire on their own 25 ms grid.
        if obs.stamp + 1e-9 >= self.next_t {
            if (obs.stamp + 1e-9 - self.next_t) / PERIOD > MAX_STEPS {
                self.next_t = ((obs.stamp + 1e-9) / PERIOD).floor() * PERIOD;
            }
            while self.next_t <= obs.stamp + 1e-9 {
                self.next_t += PERIOD;
            }
            let (hs, hc) = (0.5 * o.yaw).sin_cos();
            let tf = Transform {
                translation: [
                    o.x + self.laser_x * o.yaw.cos(),
                    o.y + self.laser_x * o.yaw.sin(),
                    0.0,
                ],
                rotation: [0.0, 0.0, hs, hc],
            };
            if let Some(d) = det.timer_callback(Some(&tf)) {
                self.tracker.obstacle_callback(obs.stamp, &d.raw_obstacles);
            }
            if let Some(t) = self.tracker.timer_callback() {
                self.last.clone_from(&t.obstacles);
            }
        }
        out.clone_from(&self.last);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shipped_yaml_parses() {
        let a = AbdKf::from_yaml(DEFAULT_TRACKER_YAML).unwrap();
        assert_eq!(a.detect_params.min_size_n, 4);
        assert_eq!(a.detect_params.filter_kernel_size, 7);
        assert!((a.tracker_params.rate_tracking - 40.0).abs() < 1e-12);
    }

    /// Runs `detect` once per stamp on the synthetic stadium (car standing at the start of the
    /// line, every beam at 5 m) and returns the timer after each call.
    fn timer_after(stamps: &[f64]) -> Vec<f64> {
        use crate::obs::FrenetState;
        use crate::simio::{laser_scan_for, SIM_LASER_X};
        use unicorn_core::msgs::Odom;
        use unicorn_sim::SimulatorConfig;
        let track = crate::testing::default_track();
        let cfg = SimulatorConfig {
            num_beams: 2160,
            ..Default::default()
        };
        let ctx = SlotCtx {
            vehicle: &cfg.params,
            refline: &track.refline,
            track_name: "stadium",
            dt: 0.02,
            seed: 0,
            laser_x: SIM_LASER_X,
            prior_map: Some(&track.map),
            track_dir: None,
        };
        let mut a = AbdKf::from_yaml(DEFAULT_TRACKER_YAML).unwrap();
        a.reset(&ctx);
        assert!(a.error.is_none(), "{:?}", a.error);
        let w0 = track.refline.wpnts[0];
        let mut scan = laser_scan_for(&cfg);
        scan.ranges.fill(5.0);
        let mut out = Vec::new();
        stamps
            .iter()
            .map(|&t| {
                let odom = Odom {
                    stamp: t,
                    x: w0.x_m,
                    y: w0.y_m,
                    yaw: w0.psi_rad,
                    ..Default::default()
                };
                scan.stamp = t;
                let obs = Obs {
                    stamp: t,
                    odom: &odom,
                    frenet: Some(FrenetState::default()),
                    scan: &scan,
                    refline: &track.refline,
                    obstacles: &[],
                    steer: 0.0,
                    truth: &[],
                };
                a.detect(&obs, &mut out);
                a.next_t
            })
            .collect()
    }

    #[test]
    fn wall_clock_first_stamp_does_not_step_from_zero() {
        // zoo_driver's first stamp is ROS wall-clock time: stepping from 0.025 s took 7e10
        // steps (52 s in release) before the timer could fire.
        let t0 = 1_794_673_065.9;
        let stamps: Vec<f64> = (0..5).map(|k| t0 + 0.02 * k as f64).collect();
        let started = std::time::Instant::now();
        let timers = timer_after(&stamps);
        let took = started.elapsed().as_secs_f64();
        assert!(took < 10.0, "took {took} s");
        for (t, n) in stamps.iter().zip(&timers) {
            // The first grid point after the stamp.
            assert!(
                *n > t + 1e-9 && *n <= t + PERIOD + 1e-6,
                "stamp {t}, timer {n}"
            );
        }
    }

    #[test]
    fn timer_from_zero_steps_as_before() {
        // A clock that starts at 0 (the bench), with one long pause: the timer is the one the
        // stepping loop alone gave, bit for bit.
        let mut stamps: Vec<f64> = (0..1000).map(|k| 0.02 * k as f64).collect();
        stamps.extend((0..50).map(|k| 1000.0 + 0.0137 * k as f64));
        let timers = timer_after(&stamps);
        let mut next_t = PERIOD;
        for (t, n) in stamps.iter().zip(&timers) {
            if t + 1e-9 >= next_t {
                while next_t <= t + 1e-9 {
                    next_t += PERIOD;
                }
            }
            assert_eq!(n.to_bits(), next_t.to_bits(), "stamp {t}");
        }
    }
}
