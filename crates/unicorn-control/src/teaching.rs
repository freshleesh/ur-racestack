//! Reference implementations for `creating_autonomous_car`.
//!
//! The Python files there (`PP.py`, `gapfollow.py`, `wallfollow.py`, `estop.py`) are
//! student TODO skeletons with no behaviour to port. These follow the pseudo-code in
//! their comments, so they are new implementations and have no Python baseline.

use unicorn_core::math::np_clip;
use unicorn_core::Wpnt;

const PP_FALLBACK_SPEED: f64 = 1.5;

#[derive(Debug, Clone, Copy)]
pub struct PurePursuit {
    pub lookahead: f64,
    pub wheelbase: f64,
    pub max_steer: f64,
}

impl Default for PurePursuit {
    /// Values from `stack_master/config/ppc.yaml`.
    fn default() -> Self {
        Self {
            lookahead: 1.0,
            wheelbase: 0.33,
            max_steer: 0.4,
        }
    }
}

impl PurePursuit {
    /// Returns `(steer, speed, target waypoint index)`, or `None` with no point ahead.
    pub fn compute(&self, pose: [f64; 3], waypoints: &[Wpnt]) -> Option<(f64, f64, usize)> {
        let (sin, cos) = pose[2].sin_cos();
        let mut best: Option<(usize, f64, f64, f64)> = None;
        for (i, w) in waypoints.iter().enumerate() {
            let (dx, dy) = (w.x_m - pose[0], w.y_m - pose[1]);
            let lx = cos * dx + sin * dy;
            let ly = -sin * dx + cos * dy;
            if lx > 0.0 {
                let err = (lx.hypot(ly) - self.lookahead).abs();
                if best.is_none_or(|(_, e, _, _)| err < e) {
                    best = Some((i, err, lx, ly));
                }
            }
        }
        let (i, _, lx, ly) = best?;
        let l2 = lx * lx + ly * ly;
        let steer = np_clip(
            (self.wheelbase * 2.0 * ly / l2).atan(),
            -self.max_steer,
            self.max_steer,
        );
        let v = waypoints[i].vx_mps;
        Some((steer, if v > 0.0 { v } else { PP_FALLBACK_SPEED }, i))
    }
}

#[derive(Debug, Clone, Copy)]
pub struct GapFollow {
    pub bubble_radius: f64,
    pub speed: f64,
    pub max_steer: f64,
    pub max_range: f64,
    pub half_fov: f64,
}

impl Default for GapFollow {
    /// Values from `stack_master/config/reactive_controller.yaml`.
    fn default() -> Self {
        Self {
            bubble_radius: 0.3,
            speed: 2.0,
            max_steer: 0.4,
            max_range: 10.0,
            half_fov: std::f64::consts::FRAC_PI_2,
        }
    }
}

impl GapFollow {
    /// Returns `(steer, speed)`. Stops if no direction is free.
    pub fn compute(&self, ranges: &[f64], angle_min: f64, angle_inc: f64) -> (f64, f64) {
        let mut proc: Vec<f64> = ranges
            .iter()
            .enumerate()
            .map(|(i, &r)| {
                let angle = angle_min + i as f64 * angle_inc;
                if angle.abs() > self.half_fov {
                    0.0
                } else if r.is_finite() {
                    np_clip(r, 0.0, self.max_range)
                } else {
                    self.max_range
                }
            })
            .collect();

        let closest = proc
            .iter()
            .enumerate()
            .filter(|(_, &r)| r > 0.0)
            .min_by(|a, b| a.1.total_cmp(b.1));
        let Some((ci, &cr)) = closest else {
            return (0.0, 0.0);
        };
        let half = (self.bubble_radius.atan2(cr.max(0.05)) / angle_inc).ceil() as usize;
        proc[ci.saturating_sub(half)..(ci + half + 1).min(ranges.len())].fill(0.0);

        let (mut best_len, mut best_start, mut start) = (0, 0, None);
        for (i, &r) in proc.iter().chain(std::iter::once(&0.0)).enumerate() {
            match (r > 0.0, start) {
                (true, None) => start = Some(i),
                (false, Some(s)) => {
                    if i - s > best_len {
                        best_len = i - s;
                        best_start = s;
                    }
                    start = None;
                }
                _ => {}
            }
        }
        if best_len == 0 {
            return (0.0, 0.0);
        }
        let mid = best_start + best_len / 2;
        let steer = np_clip(
            angle_min + mid as f64 * angle_inc,
            -self.max_steer,
            self.max_steer,
        );
        (steer, self.speed)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct WallFollow {
    pub target_dist: f64,
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub speed: f64,
    pub max_steer: f64,
    pub lookahead: f64,
    prev_error: f64,
    integral: f64,
}

impl Default for WallFollow {
    /// Values from `stack_master/config/reactive_controller.yaml`. That file sets no
    /// `wf_ki`; the code default of 2.0 winds up in a closed loop, so this uses 0.
    fn default() -> Self {
        Self {
            target_dist: 0.8,
            kp: 1.0,
            ki: 0.0,
            kd: 0.1,
            speed: 1.5,
            max_steer: 0.4,
            lookahead: 0.5,
            prev_error: 0.0,
            integral: 0.0,
        }
    }
}

impl WallFollow {
    /// Follows the right wall from two beams at -90 and -45 degrees. Returns `(steer, speed)`.
    pub fn compute(
        &mut self,
        ranges: &[f64],
        angle_min: f64,
        angle_inc: f64,
        dt: f64,
    ) -> (f64, f64) {
        let at = |deg: f64| -> Option<f64> {
            let i = ((deg.to_radians() - angle_min) / angle_inc).round();
            if i < 0.0 {
                return None;
            }
            ranges.get(i as usize).copied().filter(|r| r.is_finite())
        };
        let (Some(b), Some(a)) = (at(-90.0), at(-45.0)) else {
            return (0.0, 0.0);
        };
        let theta = 45f64.to_radians();
        let alpha = ((a * theta.cos() - b) / (a * theta.sin())).atan();
        let dist = b * alpha.cos() + self.lookahead * alpha.sin();
        let error = dist - self.target_dist;

        self.integral += error * dt;
        let derivative = if dt > 0.0 {
            (error - self.prev_error) / dt
        } else {
            0.0
        };
        self.prev_error = error;

        // Too far from the right wall (positive error) steers right, which is negative.
        let steer = -(self.kp * error + self.ki * self.integral + self.kd * derivative);
        (np_clip(steer, -self.max_steer, self.max_steer), self.speed)
    }
}

/// Time-to-collision emergency stop. Same logic as UNICORN's `controller/estop.py`.
#[derive(Debug, Clone, Copy)]
pub struct EStop {
    pub ttc_thresh: f64,
    pub half_fov: f64,
}

impl Default for EStop {
    fn default() -> Self {
        Self {
            ttc_thresh: 0.35,
            half_fov: 70f64.to_radians(),
        }
    }
}

impl EStop {
    pub fn should_stop(&self, ranges: &[f64], angle_min: f64, angle_inc: f64, speed: f64) -> bool {
        if speed <= 0.1 {
            return false;
        }
        ranges.iter().enumerate().any(|(i, &r)| {
            let angle = angle_min + i as f64 * angle_inc;
            if angle.abs() >= self.half_fov || !r.is_finite() || r <= 0.05 {
                return false;
            }
            r / (speed * angle.cos()).max(0.01) < self.ttc_thresh
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(n: usize) -> Vec<Wpnt> {
        (0..n)
            .map(|i| Wpnt {
                x_m: i as f64 * 0.1,
                vx_mps: 3.0,
                ..Default::default()
            })
            .collect()
    }

    #[test]
    fn pure_pursuit_goes_straight_on_a_line() {
        let (steer, speed, _) = PurePursuit::default()
            .compute([0.0, 0.0, 0.0], &line(50))
            .unwrap();
        assert!(steer.abs() < 1e-9);
        assert_eq!(speed, 3.0);
    }

    #[test]
    fn pure_pursuit_corrects_towards_the_line() {
        let (steer, _, _) = PurePursuit::default()
            .compute([0.0, -0.5, 0.0], &line(50))
            .unwrap();
        assert!(steer > 0.0, "car right of the line must steer left");
    }

    #[test]
    fn pure_pursuit_has_no_target_when_all_points_are_behind() {
        assert!(PurePursuit::default()
            .compute([100.0, 0.0, 0.0], &line(50))
            .is_none());
    }

    #[test]
    fn wall_follow_steers_toward_a_distant_right_wall() {
        // A straight wall 1.5 m to the right, target 0.8 m.
        let n = 1081;
        let inc = 4.7 / (n - 1) as f64;
        let amin = -2.35;
        let ranges: Vec<f64> = (0..n)
            .map(|i| {
                let a: f64 = amin + i as f64 * inc;
                if a < 0.0 && a > -std::f64::consts::PI {
                    1.5 / (-a).sin()
                } else {
                    f64::INFINITY
                }
            })
            .collect();
        let (steer, _) = WallFollow::default().compute(&ranges, amin, inc, 0.02);
        assert!(steer < 0.0, "steer {steer}");
    }

    #[test]
    fn estop_triggers_only_when_close_and_moving() {
        let (n, inc, amin) = (361, 0.01, -1.8);
        assert!(EStop::default().should_stop(&vec![0.5; n], amin, inc, 3.0));
        assert!(!EStop::default().should_stop(&vec![5.0; n], amin, inc, 3.0));
        assert!(!EStop::default().should_stop(&vec![0.5; n], amin, inc, 0.0));
    }

    #[test]
    fn gap_follow_stops_when_blocked() {
        let (steer, speed) = GapFollow::default().compute(&[0.0; 11], -0.1, 0.02);
        assert_eq!((steer, speed), (0.0, 0.0));
    }
}
