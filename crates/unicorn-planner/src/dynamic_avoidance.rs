//! `planner/spliner_planner/spliner_planner/dynamic_avoidance_node.py`: Hermite spline through
//! obstacle apexes, smoothed with CCMA. `race.launch.xml` does not start this node: its
//! `ot_planner` argument selects `lane_change_planner` or `sqp_planner`.

use crate::ccma::Ccma;
use crate::common::{converter_from, hermite_samples, unit_vector, wpnt_at};
use crate::error::PlannerError;
use crate::grid_filter::{GridFilter, OccupancyGrid};
use crate::np::{arange, cmp_f64, np_interp, py_imod, py_int};
use crate::spliner::Side;
use crate::tph::calc_head_curv_num;
use std::f64::consts::FRAC_PI_2;
use unicorn_core::math::{np_argmin, np_clip, np_mean, py_max, py_min, py_mod};
use unicorn_core::msgs::{Obstacle, OtWpntArray};
use unicorn_core::{FrenetConverter, Wpnt};

const WIDTH_CAR: f64 = 0.30;
const SAFETY_MARGIN: f64 = 0.1;
const DOWN_SAMPLED_DELTA_S: f64 = 0.1;
const KERNEL_SIZE: i64 = 1;

/// Declared parameter defaults.
#[derive(Debug, Clone, PartialEq)]
pub struct DynamicParams {
    pub evasion_dist: f64,
    pub obs_traj_tresh: f64,
    pub spline_bound_mindist: f64,
    pub lookahead_dist: f64,
    pub back_to_raceline_after: f64,
    /// Looks up the obstacle's waypoint in the `s` column, not the flattened `[s, d]` array
    /// (`dynamic_avoidance_node.py:401-402`).
    pub fix_dynamic_index: bool,
    /// Wraps `s` before converting to Cartesian, and keeps `(s, d)` paired with `(x, y)` instead of
    /// sorting them apart (`dynamic_avoidance_node.py:470,493,547`).
    pub fix_dynamic_wrap: bool,
}

impl Default for DynamicParams {
    fn default() -> Self {
        Self {
            evasion_dist: 0.3,
            obs_traj_tresh: 1.0,
            spline_bound_mindist: 0.3,
            lookahead_dist: 10.0,
            back_to_raceline_after: 8.0,
            fix_dynamic_index: false,
            fix_dynamic_wrap: false,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct DynamicOutput {
    /// `/planner/avoidance/otwpnts`. The original only publishes when it found a path.
    pub evasion: Option<OtWpntArray>,
    /// `/planner/avoidance/merger`: `[last obstacle s_end, last evasion s]`.
    pub merger: Option<[f64; 2]>,
}

#[derive(Debug, Clone, Copy)]
struct ScaledMeta {
    vmax: f64,
    max_idx: i64,
    max_s: f64,
    delta_s: f64,
}

pub struct DynamicAvoidance {
    params: DynamicParams,
    map: GridFilter,
    ccma: Ccma,
    converter: Option<FrenetConverter>,
    scaled: Vec<Wpnt>,
    scaled_meta: Option<ScaledMeta>,
    updated: Option<Vec<Wpnt>>,
    obs_perception: Vec<Obstacle>,
    obs_prediction: Vec<Obstacle>,
    prediction_id: i32,
    local_received: bool,
    ot_section_check: bool,
    frenet: Option<(f64, f64, f64)>,
    pose: Option<[f64; 3]>,
    last_ot_side: String,
    min_radius: f64,
    max_kappa: f64,
}

impl DynamicAvoidance {
    pub fn new(params: &DynamicParams) -> Result<Self, PlannerError> {
        let mut map = GridFilter::new();
        map.set_erosion_kernel_size(KERNEL_SIZE)?;
        let min_radius = 0.55;
        Ok(Self {
            params: params.clone(),
            map,
            ccma: Ccma::new(10, 3),
            converter: None,
            scaled: Vec::new(),
            scaled_meta: None,
            updated: None,
            obs_perception: Vec::new(),
            obs_prediction: Vec::new(),
            prediction_id: 0,
            local_received: false,
            ot_section_check: false,
            frenet: None,
            pose: None,
            last_ot_side: String::new(),
            min_radius,
            max_kappa: 1.0 / min_radius,
        })
    }

    pub fn set_params(&mut self, params: &DynamicParams) {
        self.params = params.clone();
    }

    pub fn on_map(&mut self, msg: &OccupancyGrid) -> Result<(), PlannerError> {
        self.map.map_callback(msg)
    }

    /// `/tracking/obstacles`: static obstacles are dropped.
    pub fn on_obstacles(&mut self, obstacles: Vec<Obstacle>) {
        self.obs_perception = obstacles.into_iter().filter(|o| !o.is_static).collect();
    }

    /// `/opponent_prediction/obstacles`.
    pub fn on_obstacle_prediction(&mut self, obstacles: Vec<Obstacle>) {
        self.obs_prediction = obstacles;
    }

    /// `/opponent_prediction/obstacles_pred`: only its `id` is read.
    pub fn on_prediction_id(&mut self, id: i32) {
        self.prediction_id = id;
    }

    pub fn on_odom_frenet(&mut self, s: f64, d: f64, vs: f64) {
        self.frenet = Some((s, d, vs));
    }

    pub fn on_odom(&mut self, x: f64, y: f64, yaw: f64) {
        self.pose = Some([x, y, yaw]);
    }

    /// `/global_waypoints`. The converter is built once.
    pub fn on_global_waypoints(&mut self, wpnts: &[Wpnt]) -> Result<(), PlannerError> {
        if self.converter.is_none() {
            self.converter = Some(converter_from(wpnts, false)?);
        }
        Ok(())
    }

    /// `/global_waypoints_scaled`. The latched values only refresh when the top speed changes.
    pub fn on_global_waypoints_scaled(&mut self, wpnts: Vec<Wpnt>) -> Result<(), PlannerError> {
        let last = wpnts
            .last()
            .ok_or(PlannerError::BadWaypoints("empty /global_waypoints_scaled"))?;
        let vmax = wpnts
            .iter()
            .map(|w| w.vx_mps)
            .fold(f64::NEG_INFINITY, f64::max);
        if self.scaled_meta.is_none_or(|m| m.vmax != vmax) {
            if wpnts.len() < 2 {
                return Err(PlannerError::BadWaypoints(
                    "/global_waypoints_scaled needs two waypoints",
                ));
            }
            self.scaled_meta = Some(ScaledMeta {
                vmax,
                max_idx: i64::from(last.id),
                max_s: last.s_m,
                delta_s: wpnts[1].s_m - wpnts[0].s_m,
            });
        }
        self.scaled = wpnts;
        Ok(())
    }

    /// `/global_waypoints_updated`: the last waypoint is dropped.
    pub fn on_updated_waypoints(&mut self, wpnts: &[Wpnt]) -> Result<(), PlannerError> {
        if wpnts.len() < 2 {
            return Err(PlannerError::BadWaypoints(
                "/global_waypoints_updated needs two waypoints",
            ));
        }
        self.updated = Some(wpnts[..wpnts.len() - 1].to_vec());
        Ok(())
    }

    /// `/behavior_strategy`: the original only waits for it.
    pub fn on_behavior(&mut self) {
        self.local_received = true;
    }

    /// `/ot_section_check`.
    pub fn on_ot_section_check(&mut self, v: bool) {
        self.ot_section_check = v;
    }

    pub fn last_ot_side(&self) -> &str {
        &self.last_ot_side
    }

    /// `(min_radius, max_kappa)`, kept as in the original although nothing reads them.
    pub fn radius_state(&self) -> (f64, f64) {
        (self.min_radius, self.max_kappa)
    }

    fn more_space(&self, obstacle: &Obstacle, wp: &Wpnt) -> Option<(Side, f64)> {
        let left_gap = (wp.d_left - obstacle.d_left).abs();
        let right_gap = (wp.d_right + obstacle.d_right).abs();
        let min_space = self.params.spline_bound_mindist + WIDTH_CAR / 2.0 + SAFETY_MARGIN;
        let clearance = WIDTH_CAR / 2.0 + SAFETY_MARGIN + self.params.evasion_dist;
        if right_gap > min_space && left_gap < min_space {
            let d = obstacle.d_right - clearance;
            Some((
                Side::Right,
                if d > 0.0 && right_gap < d.abs() {
                    0.0
                } else {
                    d
                },
            ))
        } else if left_gap > min_space && right_gap < min_space {
            let d = obstacle.d_left + clearance;
            Some((
                Side::Left,
                if d < 0.0 && left_gap < d.abs() {
                    0.0
                } else {
                    d
                },
            ))
        } else {
            None
        }
    }

    /// The 20 Hz `loop`.
    pub fn step(&mut self, now: f64) -> Result<DynamicOutput, PlannerError> {
        let (cur_s, cur_d, cur_vs) = self
            .frenet
            .ok_or(PlannerError::NotReady("/car_state/odom_frenet"))?;
        let pose = self.pose.ok_or(PlannerError::NotReady("/car_state/odom"))?;
        let meta = self
            .scaled_meta
            .ok_or(PlannerError::NotReady("/global_waypoints_scaled"))?;
        if !self.local_received {
            return Err(PlannerError::NotReady("/behavior_strategy"));
        }
        if self.converter.is_none() {
            return Err(PlannerError::NotReady("/global_waypoints"));
        }

        let mut considered = self.preprocess(cur_s, cur_d, meta.max_s);
        if considered.is_empty() || !self.ot_section_check {
            return Ok(DynamicOutput::default());
        }
        self.dynamic_spliner(&mut considered, now, cur_s, cur_vs, pose, meta)
    }

    fn preprocess(&self, cur_s: f64, cur_d: f64, max_s: f64) -> Vec<Obstacle> {
        let mut sorted: Vec<&Obstacle> = self.obs_perception.iter().collect();
        sorted.sort_by(|a, b| cmp_f64(a.s_start, b.s_start));
        let mut out = Vec::new();
        for obs in sorted {
            if py_mod(obs.s_start - cur_s, max_s) < self.params.lookahead_dist
                && (obs.d_center - cur_d).abs() < self.params.obs_traj_tresh
            {
                if obs.id == self.prediction_id && self.obs_prediction.len() == 20 {
                    out.extend(self.obs_prediction.iter().cloned());
                } else {
                    out.push(obs.clone());
                }
            }
        }
        out
    }

    /// `np.abs(self.scaled_wpnts - v).argmin()` on the `(n, 2)` `[s, d]` array. NumPy flattens,
    /// so this is an index into `[s0, d0, s1, d1, ...]`, as in the original.
    fn flat_argmin(&self, v: f64) -> i64 {
        if self.params.fix_dynamic_index {
            return np_argmin(self.scaled.iter().map(|w| (w.s_m - v).abs()))
                .map_or(0, |i| i as i64);
        }
        np_argmin(
            self.scaled
                .iter()
                .flat_map(|w| [(w.s_m - v).abs(), (w.d_m - v).abs()]),
        )
        .map_or(0, |i| i as i64)
    }

    fn dynamic_spliner(
        &mut self,
        considered: &mut [Obstacle],
        now: f64,
        cur_s: f64,
        cur_vs: f64,
        pose: [f64; 3],
        meta: ScaledMeta,
    ) -> Result<DynamicOutput, PlannerError> {
        let start_idx = self.flat_argmin(considered[0].s_start);
        let end_idx = self.flat_argmin(considered[considered.len() - 1].s_end);
        let span = py_imod(end_idx - start_idx, meta.max_idx, "gb_idxs")?;
        let gb_idxs: Vec<i64> = if span < 20 {
            let base = considered[0].s_center / meta.delta_s;
            (0..20)
                .map(|i| {
                    py_imod(
                        py_int(base + f64::from(i), "gb_idxs")?,
                        meta.max_idx,
                        "gb_idxs",
                    )
                })
                .collect::<Result<_, _>>()?
        } else {
            (start_idx..start_idx + span)
                .map(|i| py_imod(i, meta.max_idx, "gb_idxs"))
                .collect::<Result<_, _>>()?
        };
        let first = *wpnt_at(&self.scaled, gb_idxs[0], "gb_wpnts[gb_idxs[0]]")?;

        let side = self.more_space(&considered[0], &first).map(|(s, _)| s);
        let mut kappa_sum = 0.0;
        let mut max_kappa_abs = f64::NEG_INFINITY;
        for &i in &gb_idxs {
            let k = wpnt_at(&self.scaled, i, "gb_wpnts[gb_idx]")?.kappa_radpm;
            kappa_sum += k;
            max_kappa_abs = if k.is_nan() || max_kappa_abs.is_nan() {
                f64::NAN
            } else {
                max_kappa_abs.max(k.abs())
            };
        }
        let outside = if kappa_sum < 0.0 {
            Side::Left
        } else {
            Side::Right
        };

        if side == Some(outside) {
            let max_s_updated = self
                .updated
                .as_ref()
                .and_then(|u| u.last())
                .map(|w| w.s_m)
                .ok_or(PlannerError::MissingUpdatedWaypoints)?;
            for o in considered.iter_mut() {
                o.s_end += py_mod(o.s_end - o.s_start, max_s_updated)
                    * max_kappa_abs
                    * (WIDTH_CAR + self.params.evasion_dist);
            }
        }

        let (mut start, mut end) = (meta.max_s, 0.0);
        for o in considered.iter() {
            if o.s_start < start {
                start = o.s_start;
            }
            if o.s_end > end {
                end = o.s_end;
            }
        }
        let s_avoidance = arange(start, end + DOWN_SAMPLED_DELTA_S, DOWN_SAMPLED_DELTA_S)?;
        if s_avoidance.is_empty() {
            return Ok(DynamicOutput::default());
        }

        let updated = self
            .updated
            .as_ref()
            .ok_or(PlannerError::MissingUpdatedWaypoints)?;
        let first_scaled = np_argmin(
            self.scaled
                .iter()
                .map(|w| (w.s_m - py_mod(s_avoidance[0], meta.max_s)).abs()),
        )
        .map_or(0, |i| i as i64);
        let max_idx_updated = updated.last().map_or(0, |w| i64::from(w.id));
        let upd = wpnt_at(
            updated,
            py_imod(first_scaled, max_idx_updated, "max_idx_updated")?,
            "wpnts_updated",
        )?;
        let clipped = np_clip(cur_vs, 1.0, f64::INFINITY);
        self.min_radius = np_interp(
            py_min(clipped, upd.vx_mps),
            &[1.0, 6.0, 7.0],
            &[0.2, 2.0, 4.0],
        );
        self.max_kappa = 1.0 / self.min_radius;

        let mut guess = vec![0.0; s_avoidance.len()];
        for o in considered.iter() {
            let Some((_, apex)) = self.more_space(o, &first) else {
                continue;
            };
            let closest =
                |v: f64| np_argmin(s_avoidance.iter().map(|s| (s - v).abs())).unwrap_or(0);
            let (i_start, i_center, i_end) =
                (closest(o.s_start), closest(o.s_center), closest(o.s_end));
            if i_start >= i_end {
                continue;
            }
            guess[i_center] = apex;
        }

        let converter = self
            .converter
            .as_ref()
            .ok_or(PlannerError::NotReady("/global_waypoints"))?;
        let fix_wrap = self.params.fix_dynamic_wrap;
        let wrap = |s: f64| if fix_wrap { py_mod(s, meta.max_s) } else { s };
        let resp: Vec<[f64; 2]> = s_avoidance
            .iter()
            .zip(&guess)
            .map(|(&s, &d)| {
                let (x, y) = converter.get_cartesian(wrap(s), d);
                [x, y]
            })
            .collect();
        let (psi_resp, _) = calc_head_curv_num(&resp, 0.1)?;

        let mut points = vec![[pose[0], pose[1]]];
        let mut tangents = vec![unit_vector(pose[2])];
        for (i, g) in guess.iter().enumerate() {
            if *g != 0.0 {
                points.push(resp[i]);
                tangents.push(unit_vector(psi_resp[i] + FRAC_PI_2));
            }
        }
        let temp_s = s_avoidance[s_avoidance.len() - 1]
            + py_max(
                considered[0].s_start - cur_s,
                self.params.back_to_raceline_after,
            );
        let (tx, ty) = converter.get_cartesian(wrap(temp_s), 0.0);
        points.push([tx, ty]);
        let temp_mod = py_mod(temp_s, meta.max_s);
        let temp_idx = np_argmin(self.scaled.iter().map(|w| (w.s_m - temp_mod).abs())).unwrap_or(0);
        tangents.push(unit_vector(self.scaled[temp_idx].psi_rad));

        let samples = hermite_samples(&points, &tangents, 1.0, meta.delta_s)?;
        for p in &samples {
            if !self.map.is_point_inside(p[0], p[1])? {
                return Ok(DynamicOutput::default());
            }
        }

        let smoothed = self.ccma.filter(&samples)?;
        let mut sd: Vec<(f64, f64)> = smoothed
            .iter()
            .map(|p| converter.get_frenet(p[0], p[1]))
            .collect();
        // The original sorts (s, d) but not (x, y), so they disagree after a finish-line wrap.
        if !fix_wrap {
            sd.sort_by(|a, b| cmp_f64(a.0, b.0).then(cmp_f64(a.1, b.1)));
        }
        let (psi, kappa) = calc_head_curv_num(&smoothed, 0.1)?;

        let wpnts: Vec<Wpnt> = smoothed
            .iter()
            .enumerate()
            .map(|(i, p)| Wpnt {
                // `id=len(evasion_wpnts)` reads the empty list in the original, so every id is 0.
                id: 0,
                x_m: p[0],
                y_m: p[1],
                s_m: sd[i].0,
                d_m: sd[i].1,
                psi_rad: psi[i] + FRAC_PI_2,
                kappa_radpm: kappa[i],
                vx_mps: 0.0,
                ..Wpnt::default()
            })
            .collect();
        let ds: Vec<f64> = sd.iter().map(|v| v.1).collect();
        self.last_ot_side = if np_mean(&ds) > 0.0 { "left" } else { "right" }.to_string();
        let merger = [
            py_mod(considered[considered.len() - 1].s_end, meta.max_s),
            py_mod(sd[sd.len() - 1].0, meta.max_s),
        ];
        let _ = meta.vmax;
        Ok(DynamicOutput {
            evasion: Some(OtWpntArray {
                stamp: now,
                wpnts,
                ..OtWpntArray::default()
            }),
            merger: Some(merger),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn node(fix: bool) -> DynamicAvoidance {
        let params = DynamicParams {
            fix_dynamic_index: fix,
            ..DynamicParams::default()
        };
        let mut n = DynamicAvoidance::new(&params).unwrap();
        n.scaled = (0..778)
            .map(|i| Wpnt {
                s_m: f64::from(i) * 0.1,
                ..Wpnt::default()
            })
            .collect();
        n
    }

    #[test]
    fn index_is_doubled_with_the_flag_off_and_true_with_it_on() {
        assert_eq!(node(false).flat_argmin(14.0), 280);
        assert_eq!(node(true).flat_argmin(14.0), 140);
    }
}
