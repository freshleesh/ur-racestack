//! Disparity extender.
//!
//! Source: N. Otterness, "The Disparity Extender Algorithm, and F1/Tenth" (blog post,
//! April 2019, https://www.nathanotterness.com/2019/04/the-disparity-extender-algorithm-and.html),
//! the UNC team's F1TENTH 2019 winning approach. The post has no code license, so this is
//! a reimplementation from its prose description:
//!
//! 1. Find disparities: adjacent beams whose ranges differ by more than a threshold.
//! 2. At each disparity, overwrite the beams on the far side with the near range, over
//!    the angle that half the car width (plus a tolerance) subtends at the near range,
//!    never lengthening a beam. The car then treats the gap edges as wider than they are.
//! 3. Drive towards the farthest beam within the forward field of view.
//! 4. If a wall is closer than a clearance on the side the car would turn towards, drive
//!    straight instead, so the car does not clip a corner it has not yet passed.
//! 5. Speed grows with the free distance straight ahead and drops with steering.

use crate::obs::{Obs, SlotCtx};
use crate::slots::Policy;
use serde::{Deserialize, Serialize};
use std::f64::consts::FRAC_PI_2;
use unicorn_core::math::np_clip;
use unicorn_core::msgs::AckermannCmd;

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DisparityParams {
    /// Car width [m]; half of it plus `tolerance` is the extension half-width.
    pub car_width: f64,
    pub tolerance: f64,
    pub disparity_threshold: f64,
    /// Half of the field of view searched for the target beam [rad].
    pub half_fov: f64,
    /// Side wall clearance below which the car will not turn towards that side [m].
    pub turn_clearance: f64,
    pub max_steer: f64,
    pub min_speed: f64,
    pub max_speed: f64,
    /// Free distance ahead at which `max_speed` is reached [m].
    pub full_speed_distance: f64,
    /// Fraction of speed removed at full steering lock.
    pub steer_slowdown: f64,
    pub max_range: f64,
}

impl Default for DisparityParams {
    fn default() -> Self {
        Self {
            car_width: 0.30,
            tolerance: 0.10,
            disparity_threshold: 0.3,
            half_fov: FRAC_PI_2,
            turn_clearance: 0.25,
            max_steer: 0.4189,
            min_speed: 1.5,
            max_speed: 5.0,
            full_speed_distance: 6.0,
            steer_slowdown: 0.5,
            max_range: 20.0,
        }
    }
}

pub struct DisparityExtender {
    pub params: DisparityParams,
    buf: Vec<f64>,
}

impl DisparityExtender {
    pub fn new(params: DisparityParams) -> Self {
        Self {
            params,
            buf: Vec::new(),
        }
    }

    /// Ranges after extension (valid after [`Self::compute`]).
    pub fn extended(&self) -> &[f64] {
        &self.buf
    }

    /// Returns `(steer, speed)`.
    pub fn compute(&mut self, ranges: &[f64], angle_min: f64, inc: f64) -> (f64, f64) {
        let p = self.params;
        let n = ranges.len();
        if n < 3 || inc <= 0.0 {
            return (0.0, 0.0);
        }
        self.buf.clear();
        self.buf.extend(ranges.iter().map(|&r| {
            if r.is_finite() {
                np_clip(r, 0.0, p.max_range)
            } else {
                p.max_range
            }
        }));
        let half_w = p.car_width / 2.0 + p.tolerance;
        // Disparities are found on the raw ranges and extended into the working copy,
        // so one extension does not create a new disparity for the next.
        for i in 0..n - 1 {
            let (a, b) = (
                clean(ranges[i], p.max_range),
                clean(ranges[i + 1], p.max_range),
            );
            if (a - b).abs() <= p.disparity_threshold {
                continue;
            }
            let near = a.min(b).max(0.05);
            let span = ((half_w / near).min(1.0).asin() / inc).ceil() as usize;
            if b > a {
                // Far side is to the left (increasing index).
                for r in &mut self.buf[i + 1..(i + 1 + span).min(n)] {
                    *r = r.min(near);
                }
            } else {
                for r in &mut self.buf[(i + 1).saturating_sub(span)..=i] {
                    *r = r.min(near);
                }
            }
        }

        let idx = |ang: f64| (((ang - angle_min) / inc).round().max(0.0) as usize).min(n - 1);
        let (lo, hi) = (idx(-p.half_fov), idx(p.half_fov));
        let centre = idx(0.0);
        // Farthest beam; ties go to the beam closest to straight ahead.
        let mut best = centre;
        for i in lo..=hi {
            let (r, rb) = (self.buf[i], self.buf[best]);
            if r > rb || (r == rb && i.abs_diff(centre) < best.abs_diff(centre)) {
                best = i;
            }
        }
        let target = angle_min + best as f64 * inc;
        let mut steer = np_clip(target, -p.max_steer, p.max_steer);

        // Side clearance check over the beams beside the car.
        let side_min = |from: f64, to: f64| -> f64 {
            let (a, b) = (idx(from), idx(to));
            ranges[a.min(b)..=a.max(b)]
                .iter()
                .map(|&r| clean(r, p.max_range))
                .fold(f64::INFINITY, f64::min)
        };
        let blocked = if steer > 0.0 {
            side_min(FRAC_PI_2 - 0.35, FRAC_PI_2 + 0.35) < p.turn_clearance
        } else if steer < 0.0 {
            side_min(-FRAC_PI_2 - 0.35, -FRAC_PI_2 + 0.35) < p.turn_clearance
        } else {
            false
        };
        if blocked {
            steer = 0.0;
        }

        let ahead = {
            let span = (half_w / 2.0f64).atan() / inc;
            let (a, b) = (
                centre.saturating_sub(span as usize),
                (centre + span as usize).min(n - 1),
            );
            self.buf[a..=b]
                .iter()
                .cloned()
                .fold(f64::INFINITY, f64::min)
        };
        let frac = (ahead / p.full_speed_distance).clamp(0.0, 1.0);
        let mut speed = p.min_speed + (p.max_speed - p.min_speed) * frac;
        speed *= 1.0 - p.steer_slowdown * (steer.abs() / p.max_steer.max(1e-6)).min(1.0);
        (steer, speed.max(0.0))
    }
}

fn clean(r: f64, max: f64) -> f64 {
    if r.is_finite() {
        np_clip(r, 0.0, max)
    } else {
        max
    }
}

impl Policy for DisparityExtender {
    fn name(&self) -> &'static str {
        "disparity"
    }
    fn reset(&mut self, _ctx: &SlotCtx) {}
    fn act(&mut self, obs: &Obs) -> AckermannCmd {
        let s = obs.scan;
        let (steer, speed) = self.compute(&s.ranges, s.angle_min, s.angle_increment);
        AckermannCmd {
            steering_angle: steer,
            speed,
            ..Default::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const N: usize = 1081;
    const FOV: f64 = 4.7;

    fn scan(f: impl Fn(f64) -> f64) -> (Vec<f64>, f64, f64) {
        let inc = FOV / (N - 1) as f64;
        let amin = -FOV / 2.0;
        (
            (0..N).map(|i| f(amin + i as f64 * inc)).collect(),
            amin,
            inc,
        )
    }

    #[test]
    fn open_space_drives_straight_at_full_speed() {
        let (r, a, i) = scan(|_| 30.0);
        let mut d = DisparityExtender::new(DisparityParams::default());
        let (steer, speed) = d.compute(&r, a, i);
        assert!(steer.abs() < 1e-9);
        assert!((speed - d.params.max_speed).abs() < 1e-9);
    }

    #[test]
    fn extension_widens_the_near_edge_and_never_lengthens() {
        // A 1 m near object to the right of centre, far wall elsewhere.
        let (r, a, i) = scan(|t| if (-0.4..-0.1).contains(&t) { 1.0 } else { 8.0 });
        let mut d = DisparityExtender::new(DisparityParams::default());
        d.compute(&r, a, i);
        let ext = d.extended();
        let edge = ((-0.1 - a) / i).ceil() as usize;
        // Beams just left of the object edge now read the near range.
        assert_eq!(ext[edge + 2], 1.0);
        assert!(ext.iter().zip(&r).all(|(e, o)| e <= o));
        // Half width 0.25 m at 1 m subtends ~0.2527 rad.
        let extended = ext[edge..].iter().take_while(|&&x| x == 1.0).count();
        let want = (0.25f64.asin() / i).ceil() as usize;
        assert!(extended.abs_diff(want) <= 1, "{extended} vs {want}");
    }

    #[test]
    fn steers_into_the_open_side_of_a_corner() {
        // Wall ahead at 2 m, open corridor to the left.
        let (r, a, i) = scan(|t| if t > 0.3 { 10.0 } else { 2.0 });
        let mut d = DisparityExtender::new(DisparityParams::default());
        let (steer, _) = d.compute(&r, a, i);
        assert!(steer > 0.1);
    }

    #[test]
    fn side_clearance_blocks_turning_into_a_close_wall() {
        // Opening to the left but a wall 0.15 m from the left side. Extension is turned
        // off (huge threshold), since a 0.15 m wall would otherwise blank the opening.
        let (r, a, i) = scan(|t| {
            if (1.2..1.9).contains(&t) {
                0.15
            } else if t > 0.3 {
                10.0
            } else {
                2.0
            }
        });
        let mut d = DisparityExtender::new(DisparityParams {
            disparity_threshold: 100.0,
            ..Default::default()
        });
        assert_eq!(d.compute(&r, a, i).0, 0.0);
        // Without the close side wall the same scan steers left.
        let (r2, _, _) = scan(|t| if t > 0.3 { 10.0 } else { 2.0 });
        assert!(d.compute(&r2, a, i).0 > 0.1);
    }

    #[test]
    fn bad_input_does_not_panic() {
        let mut d = DisparityExtender::new(DisparityParams::default());
        assert_eq!(d.compute(&[], -1.0, 0.01), (0.0, 0.0));
        let (r, a, i) = scan(|_| f64::NAN);
        let (s, v) = d.compute(&r, a, i);
        assert!(s.is_finite() && v.is_finite());
    }
}
