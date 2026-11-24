//! `planner/recovery_spliner/recovery_spliner/recovery_spliner_node.py`: Hermite spline from the
//! car (or from a point 1 m along the overtake path) back onto the raceline.

use crate::common::{
    converter_from, hermite_samples, samples_to_wpnts, unit_vector, wpnt_at, wpnt_spacing, GbMeta,
    PathSpeed,
};
use crate::error::PlannerError;
use crate::grid_filter::{GridFilter, OccupancyGrid};
use crate::np::{np_sign, py_imod, py_int};
use unicorn_core::math::{np_argmin, np_clip};
use unicorn_core::msgs::OtWpntArray;
use unicorn_core::{FrenetConverter, Wpnt};

#[derive(Debug, Clone, PartialEq)]
pub struct RecoveryParams {
    pub n_loc_wpnts: i64,
    pub blend_start_dist_m: f64,
    pub blend_hold_max_sec: f64,
    pub min_candidates_lookahead_n: i64,
    pub num_kappas: i64,
    pub spline_scale: f64,
    pub kernel_size: i64,
    pub smooth_len: f64,
    /// Scales the whole look-ahead offset by `smooth_len`, not just its y term
    /// (`recovery_spliner_node.py:402`). No effect at the default `smooth_len` of 1.0.
    pub fix_recovery_smooth: bool,
}

impl Default for RecoveryParams {
    fn default() -> Self {
        Self {
            n_loc_wpnts: 80,
            blend_start_dist_m: 1.0,
            blend_hold_max_sec: 0.5,
            min_candidates_lookahead_n: 20,
            num_kappas: 20,
            spline_scale: 0.8,
            kernel_size: 5,
            smooth_len: 1.0,
            fix_recovery_smooth: false,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct RecoveryOutput {
    /// `/planner/recovery/wpnts`
    pub recovery: Vec<Wpnt>,
    /// `/planner/ot_blended_recovery/wpnts`
    pub blended: Vec<Wpnt>,
    pub stamp: f64,
}

#[derive(Debug, Clone, Copy)]
struct Seed {
    x: f64,
    y: f64,
    yaw: f64,
    s: f64,
    d: f64,
}

pub struct RecoverySpliner {
    params: RecoveryParams,
    map: GridFilter,
    gb: Option<GbMeta>,
    converter: Option<FrenetConverter>,
    inflection_points: Vec<i64>,
    scaled: Vec<Wpnt>,
    cur_sd: Option<(f64, f64)>,
    pose: Option<[f64; 3]>,
    ot_wpnts: Vec<Wpnt>,
    ot_stamp: Option<f64>,
}

impl RecoverySpliner {
    pub fn new(params: &RecoveryParams) -> Result<Self, PlannerError> {
        let mut map = GridFilter::new();
        map.set_erosion_kernel_size(params.kernel_size)?;
        Ok(Self {
            params: params.clone(),
            map,
            gb: None,
            converter: None,
            inflection_points: Vec::new(),
            scaled: Vec::new(),
            cur_sd: None,
            pose: None,
            ot_wpnts: Vec::new(),
            ot_stamp: None,
        })
    }

    pub fn set_params(&mut self, params: &RecoveryParams) -> Result<(), PlannerError> {
        self.map.set_erosion_kernel_size(params.kernel_size)?;
        self.params = params.clone();
        Ok(())
    }

    pub fn on_map(&mut self, msg: &OccupancyGrid) -> Result<(), PlannerError> {
        self.map.map_callback(msg)
    }

    pub fn on_odom_frenet(&mut self, s: f64, d: f64) {
        self.cur_sd = Some((s, d));
    }

    pub fn on_odom(&mut self, x: f64, y: f64, yaw: f64) {
        self.pose = Some([x, y, yaw]);
    }

    /// Unlike the other nodes, this one recomputes the inflection points on every message.
    pub fn on_global_waypoints(&mut self, wpnts: &[Wpnt]) -> Result<(), PlannerError> {
        if self.gb.is_none() {
            self.gb = Some(GbMeta::from_wpnts(wpnts)?);
        }
        if self.converter.is_none() {
            self.converter = Some(converter_from(wpnts, false)?);
        }
        self.inflection_points = wpnts
            .windows(2)
            .enumerate()
            .filter(|(_, w)| {
                let diff = np_sign(w[1].kappa_radpm) - np_sign(w[0].kappa_radpm);
                diff != 0.0
            })
            .map(|(i, _)| i as i64)
            .collect();
        Ok(())
    }

    pub fn on_global_waypoints_scaled(&mut self, wpnts: Vec<Wpnt>) {
        self.scaled = wpnts;
    }

    /// `/planner/avoidance/otwpnts`. Paths with fewer than two points do not replace the held one.
    pub fn on_ot_wpnts(&mut self, msg: &OtWpntArray, now: f64) {
        if msg.wpnts.len() >= 2 {
            self.ot_wpnts = msg.wpnts.clone();
            self.ot_stamp = Some(now);
        }
    }

    /// The 40 Hz `loop`.
    pub fn step(&mut self, now: f64) -> Result<RecoveryOutput, PlannerError> {
        let (cur_s, cur_d) = self
            .cur_sd
            .ok_or(PlannerError::NotReady("/car_state/odom_frenet"))?;
        let pose = self.pose.ok_or(PlannerError::NotReady("/car_state/odom"))?;
        if self.gb.is_none() {
            return Err(PlannerError::NotReady("/global_waypoints"));
        }
        if self.scaled.is_empty() {
            return Err(PlannerError::NotReady("/global_waypoints_scaled"));
        }
        let car = Seed {
            x: pose[0],
            y: pose[1],
            yaw: pose[2],
            s: cur_s,
            d: cur_d,
        };
        let recovery = self.do_spline(car, &[])?;
        let blended = match self.ot_blend_seed(pose, now) {
            Some((seed, head)) => self.do_spline(seed, &head)?,
            None => Vec::new(),
        };
        Ok(RecoveryOutput {
            recovery,
            blended,
            stamp: now,
        })
    }

    fn ot_blend_seed(&self, pose: [f64; 3], now: f64) -> Option<(Seed, Vec<[f64; 2]>)> {
        let ot = &self.ot_wpnts;
        if ot.len() < 2 {
            return None;
        }
        if self
            .ot_stamp
            .is_some_and(|t| now - t > self.params.blend_hold_max_sec)
        {
            return None;
        }
        let near = np_argmin(ot.iter().map(|w| {
            let (dx, dy) = (w.x_m - pose[0], w.y_m - pose[1]);
            (dx * dx + dy * dy).sqrt()
        }))?;
        let mut acc = 0.0;
        let mut i = near;
        while i + 1 < ot.len() && acc < self.params.blend_start_dist_m {
            let (dx, dy) = (ot[i + 1].x_m - ot[i].x_m, ot[i + 1].y_m - ot[i].y_m);
            acc += (dx * dx + dy * dy).sqrt();
            i += 1;
        }
        if acc < self.params.blend_start_dist_m {
            return None;
        }
        let w = &ot[i];
        let wp = if i > 0 { &ot[i - 1] } else { w };
        let seed = Seed {
            x: w.x_m,
            y: w.y_m,
            yaw: (w.y_m - wp.y_m).atan2(w.x_m - wp.x_m),
            s: w.s_m,
            d: w.d_m,
        };
        Some((seed, ot[near..i].iter().map(|w| [w.x_m, w.y_m]).collect()))
    }

    fn do_spline(&self, seed: Seed, head: &[[f64; 2]]) -> Result<Vec<Wpnt>, PlannerError> {
        let gb = self.gb.ok_or(PlannerError::NotReady("/global_waypoints"))?;
        let converter = self
            .converter
            .as_ref()
            .ok_or(PlannerError::NotReady("/global_waypoints"))?;
        let wpnts = &self.scaled;
        let spacing = wpnt_spacing(wpnts)?;
        let cur_s_idx = py_int(seed.s / spacing, "cur_s_idx")?;

        let mut candidate_len = if self.inflection_points.is_empty() {
            gb.max_idx / 2
        } else {
            let n = self.inflection_points.len();
            let sector = self.inflection_points.partition_point(|&v| v < cur_s_idx);
            let next = self.inflection_points[sector % n];
            if sector == n {
                next - cur_s_idx + gb.max_idx
            } else {
                next - cur_s_idx
            }
        };
        if self.params.min_candidates_lookahead_n > candidate_len {
            candidate_len = self.params.min_candidates_lookahead_n;
        }

        let num_kappas = self
            .params
            .num_kappas
            .min(self.params.min_candidates_lookahead_n);
        let mut xy = Vec::with_capacity(candidate_len.max(0) as usize);
        let mut psi = Vec::with_capacity(candidate_len.max(0) as usize);
        let mut kappa_sum = 0.0;
        for i in 0..candidate_len {
            let idx = py_imod(cur_s_idx + i, gb.max_idx, "gb_idxs")?;
            let w = wpnt_at(wpnts, idx, "gb_wpnts[gb_idx]")?;
            xy.push([w.x_m, w.y_m]);
            psi.push(w.psi_rad);
            if i < num_kappas {
                kappa_sum += w.kappa_radpm;
            }
        }
        let outside = kappa_sum * seed.d < 0.0;

        let tangent_idx =
            self.find_tangent_idx(&xy, &psi, seed)
                .ok_or(PlannerError::TooFewPoints {
                    what: "find_tangent_idx candidates",
                    need: 1,
                    got: 0,
                })?;
        let points = [[seed.x, seed.y], xy[tangent_idx]];
        let tangents = [unit_vector(seed.yaw), unit_vector(psi[tangent_idx])];
        let spline = hermite_samples(&points, &tangents, self.params.spline_scale, spacing)?;

        let mut samples = Vec::with_capacity(head.len() + spline.len() + 80);
        samples.extend_from_slice(head);
        samples.extend_from_slice(&spline);
        for i in 0..80 {
            let gi = py_imod(
                tangent_idx as i64 + cur_s_idx + i + 1,
                gb.max_idx,
                "xy_additional",
            )?;
            let w = wpnt_at(wpnts, gi, "xy_additional")?;
            samples.push([w.x_m, w.y_m]);
        }
        let speed = PathSpeed::GlobalScaled(if outside { 1.0 } else { 0.9 });
        Ok(samples_to_wpnts(
            &samples, converter, &self.map, wpnts, spacing, gb.max_idx, speed,
        )?
        .unwrap_or_default())
    }

    /// As written, `smooth = cos(yaw), sin(yaw) * smooth_len` scales only the y term.
    fn find_tangent_idx(&self, xy: &[[f64; 2]], psi: &[f64], seed: Seed) -> Option<usize> {
        let x_scale = if self.params.fix_recovery_smooth {
            self.params.smooth_len
        } else {
            1.0
        };
        let (sx, sy) = (
            seed.yaw.cos() * x_scale,
            seed.yaw.sin() * self.params.smooth_len,
        );
        np_argmin(xy.iter().zip(psi).map(|(p, &a)| {
            let dx = p[0] - (seed.x + sx);
            let dy = p[1] - (seed.y + sy);
            let norm = (dx * dx + dy * dy).sqrt();
            np_clip(dx / norm * a.cos() + dy / norm * a.sin(), -1.0, 1.0).acos()
        }))
    }
}
