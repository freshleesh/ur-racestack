//! `opp_prediction.py` (launched as `opponent_propagation_predictor`): every tick, propagates
//! the first dynamic obstacle forward. It follows `/opponent_trajectory` if the opponent is on
//! it, and otherwise blends towards the centerline and asks the ego to trail.
//!
//! Markers are left out. That also removes `frenet2glob`, the blocking service call the original
//! makes once per predicted step in the off-trajectory branch, because only markers use it.

use crate::ObstacleArray;
use unicorn_core::math::{np_argmin, py_mod};
use unicorn_core::msgs::{Obstacle, OppWpnt, OpponentTrajectory, Prediction, PredictionArray};
use unicorn_core::Wpnt;

#[derive(Debug, Clone, Copy)]
pub struct Params {
    pub n_time_steps: i64,
    pub dt: f64,
    pub save_distance_front: f64,
    pub max_expire_counter: i64,
    /// Declared by the original, but never read by its prediction.
    pub speed_offset: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            n_time_steps: 200,
            dt: 0.02,
            save_distance_front: 6.0,
            max_expire_counter: 10,
            speed_offset: 0.0,
        }
    }
}

/// What one tick publishes. Reused between ticks so that the buffers keep their capacity.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct StepOutput {
    /// `/opponent_prediction/force_trailing`
    pub force_trailing: Option<bool>,
    /// `/opponent_prediction/obstacles`, when `obstacles_published`.
    pub obstacles: Vec<Obstacle>,
    pub obstacles_published: bool,
    /// `/opponent_prediction/obstacles_pred`. The tick always publishes this, and a second time
    /// (before the first, with the same contents) when `prediction_published_twice`.
    pub prediction: PredictionArray,
    pub prediction_published_twice: bool,
    /// `delete_all`: an empty `/opponent_prediction/obstacles`, published last.
    pub delete_all: bool,
}

pub struct OppTrajPredictor {
    pub params: Params,
    opponent: Option<Obstacle>,
    ego_s: f64,
    wpnts_opponent: Vec<OppWpnt>,
    max_s_opponent: f64,
    opponent_lap_count: Option<f64>,
    wpnts_updated: Vec<Wpnt>,
    max_s_updated: f64,
    center_wpnts: Vec<Wpnt>,
    expire_counter: i64,
}

impl OppTrajPredictor {
    pub fn new(params: Params) -> Self {
        Self {
            params,
            opponent: None,
            ego_s: 0.0,
            wpnts_opponent: Vec::new(),
            max_s_opponent: 0.0,
            opponent_lap_count: None,
            wpnts_updated: Vec::new(),
            max_s_updated: 0.0,
            center_wpnts: Vec::new(),
            expire_counter: 0,
        }
    }

    /// `/tracking/obstacles`. Only the first dynamic obstacle is used, as in the original.
    pub fn on_obstacles(&mut self, msg: &ObstacleArray) {
        self.opponent = msg.obstacles.iter().find(|o| !o.is_static).cloned();
    }

    /// `/car_state/odom_frenet`: `pose.position.x`.
    pub fn on_odom_frenet(&mut self, s: f64) {
        self.ego_s = s;
    }

    /// `/opponent_trajectory`. The original raises IndexError on an empty list; this ignores it.
    pub fn on_opponent_trajectory(&mut self, msg: &OpponentTrajectory) {
        let Some(last) = msg.oppwpnts.last() else {
            return;
        };
        self.max_s_opponent = last.s_m;
        self.wpnts_opponent.clear();
        self.wpnts_opponent.extend_from_slice(&msg.oppwpnts);
        self.opponent_lap_count = Some(msg.lap_count);
    }

    /// `/global_waypoints_updated`: stores all but the last waypoint.
    pub fn on_wpnts_updated(&mut self, wpnts: &[Wpnt]) {
        if wpnts.len() < 2 {
            return;
        }
        self.wpnts_updated.clear();
        self.wpnts_updated
            .extend_from_slice(&wpnts[..wpnts.len() - 1]);
        self.max_s_updated = self.wpnts_updated[self.wpnts_updated.len() - 1].s_m;
    }

    /// `/centerline_waypoints`
    pub fn on_center_wpnts(&mut self, wpnts: &[Wpnt]) {
        self.center_wpnts.clear();
        self.center_wpnts.extend_from_slice(wpnts);
    }

    /// `/init_opp_trajectory` with `data = true`: the trajectory to publish on
    /// `/opponent_trajectory`, built from the updated waypoints.
    pub fn init_opp_trajectory(&self) -> OpponentTrajectory {
        OpponentTrajectory {
            lap_count: 0.0,
            opp_is_on_trajectory: false,
            oppwpnts: self
                .wpnts_updated
                .iter()
                .map(|w| OppWpnt {
                    s_m: w.s_m,
                    d_m: w.d_m,
                    x_m: w.x_m,
                    y_m: w.y_m,
                    proj_vs_mps: w.vx_mps,
                    ..OppWpnt::default()
                })
                .collect(),
        }
    }

    /// True once the inputs the main loop reads are present. The original waits for the updated
    /// waypoints and the trajectory, but raises AttributeError if an obstacle arrives before
    /// `/centerline_waypoints`, which it does not wait for.
    pub fn ready(&self) -> bool {
        !self.wpnts_updated.is_empty()
            && !self.wpnts_opponent.is_empty()
            && !self.center_wpnts.is_empty()
    }

    /// One 10 Hz pass of the loop. Does nothing until [`Self::ready`].
    pub fn step(&mut self, out: &mut StepOutput) {
        out.force_trailing = None;
        out.obstacles.clear();
        out.obstacles_published = false;
        out.prediction.id = 0;
        out.prediction.dt = 0.0;
        out.prediction.predictions.clear();
        out.prediction_published_twice = false;
        out.delete_all = false;
        if !self.ready() {
            return;
        }
        if let Some(opp) = self.opponent.clone() {
            self.predict(&opp, out);
        }
        self.expire_counter += 1;
        if self.expire_counter >= self.params.max_expire_counter {
            self.expire_counter = self.params.max_expire_counter;
            out.delete_all = true;
        }
    }

    fn predict(&mut self, opp: &Obstacle, out: &mut StepOutput) {
        let dt = self.params.dt;
        let steps = self.params.n_time_steps;
        let ego_s = self.ego_s;
        let mut opp_s = opp.s_center;
        if ego_s > self.max_s_updated * (2.0 / 3.0) && opp_s < self.max_s_updated * (1.0 / 3.0) {
            opp_s += self.max_s_updated;
        }
        let opp_d = opp.d_center;
        let center_i = nearest(self.center_wpnts.iter().map(|w| w.s_m), opp_s);
        let center_d = self.center_wpnts[center_i].d_m;
        let opp_v = opp.vs;
        let raceline_i = nearest(self.wpnts_opponent.iter().map(|w| w.s_m), opp_s);
        let raceline_d = self.wpnts_opponent[raceline_i].d_m;
        // `opponent_lap_count` is set whenever `ready()` holds.
        let lap = self.opponent_lap_count.unwrap_or(0.0);

        if (opp_d - raceline_d).abs() > 0.25 || lap < 1.0 {
            out.force_trailing = Some(true);
            for i in 0..steps {
                // The original divides by zero for n_time_steps == 1; this takes w = 0 there.
                let w = if steps > 1 {
                    i as f64 / (steps - 1) as f64
                } else {
                    0.0
                };
                let d = (1.0 - w) * opp_d + w * center_d;
                let s = opp_s + i as f64 * opp_v * dt;
                self.push(out, i, opp, opp_s, opp_s, s, d, opp_v);
            }
            out.obstacles_published = true;
            self.finish_prediction(opp, out);
        } else {
            out.force_trailing = Some(false);
            let in_range = py_mod(opp_s - ego_s, self.max_s_updated)
                < self.params.save_distance_front
                || (opp_s - ego_s).abs() < self.params.save_distance_front;
            let mut s = opp_s;
            let mut buf = std::mem::take(&mut out.obstacles);
            let mut preds = std::mem::take(&mut out.prediction.predictions);
            for i in 0..steps {
                let q = py_mod(s, self.max_s_opponent);
                let idx = nearest(self.wpnts_opponent.iter().map(|w| w.s_m), q);
                let speed = self.wpnts_opponent[idx].proj_vs_mps;
                s += speed * dt;
                let d = self.wpnts_opponent[idx].d_m;
                let s_end = s + speed * dt;
                let center = (s + s_end) / 2.0;
                buf.push(obstacle(i, opp, s, s_end, center, d, speed));
                preds.push(Prediction {
                    id: i as i32,
                    pred_s: center,
                    pred_d: d,
                    ..Prediction::default()
                });
            }
            out.obstacles = buf;
            out.prediction.predictions = preds;
            if in_range {
                out.obstacles_published = true;
                out.prediction.id = opp.id;
                out.prediction.dt = dt;
                out.prediction_published_twice = true;
                self.expire_counter = 0;
            } else {
                // Computed but not published; the tick's final publish carries an empty array.
                out.obstacles.clear();
                out.prediction.predictions.clear();
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn push(
        &self,
        out: &mut StepOutput,
        i: i64,
        opp: &Obstacle,
        s_start: f64,
        s_end: f64,
        s_center: f64,
        d: f64,
        v: f64,
    ) {
        out.obstacles
            .push(obstacle(i, opp, s_start, s_end, s_center, d, v));
        out.prediction.predictions.push(Prediction {
            id: i as i32,
            pred_s: s_center,
            pred_d: d,
            ..Prediction::default()
        });
    }

    fn finish_prediction(&mut self, opp: &Obstacle, out: &mut StepOutput) {
        out.prediction.id = opp.id;
        out.prediction.dt = self.params.dt;
        out.prediction_published_twice = true;
        self.expire_counter = 0;
    }
}

fn nearest(values: impl Iterator<Item = f64>, target: f64) -> usize {
    // Callers pass non-empty lists: `ready()` checks them.
    np_argmin(values.map(|v| (v - target).abs())).unwrap_or(0)
}

fn obstacle(
    i: i64,
    opp: &Obstacle,
    s_start: f64,
    s_end: f64,
    s_center: f64,
    d: f64,
    v: f64,
) -> Obstacle {
    Obstacle {
        id: i as i32,
        s_start,
        s_end,
        s_center,
        d_center: d,
        d_left: d + 0.25,
        d_right: d - 0.25,
        size: opp.size,
        vs: v,
        vd: 0.0,
        is_actually_a_gap: false,
        is_static: false,
        ..Obstacle::default()
    }
}
