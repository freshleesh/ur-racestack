//! Planners. Stage 1 has only the global raceline planner.

use crate::obs::{Obs, SlotCtx};
use crate::slots::{LocalPlan, PlanMode, Planner};

/// Publishes the next `horizon` reference-line points starting at the nearest one,
/// with speeds scaled by `speed_scale`. This is what `unicorn-stack`'s time trial feeds
/// the controller (80 points from the nearest index).
#[derive(Debug, Clone)]
pub struct RacelinePlanner {
    pub horizon: usize,
    pub speed_scale: f64,
    hint: Option<usize>,
}

impl RacelinePlanner {
    pub fn new(horizon: usize, speed_scale: f64) -> Self {
        Self {
            horizon: horizon.max(2),
            speed_scale,
            hint: None,
        }
    }

    /// Index of the nearest reference point found on the last tick.
    pub fn last_index(&self) -> Option<usize> {
        self.hint
    }
}

impl Planner for RacelinePlanner {
    fn name(&self) -> &'static str {
        "raceline"
    }

    fn reset(&mut self, _ctx: &SlotCtx) {
        self.hint = None;
    }

    fn plan(&mut self, obs: &Obs, out: &mut LocalPlan) {
        let line = obs.refline;
        let (x, y) = (obs.odom.x, obs.odom.y);
        // A windowed search is enough at control rate; fall back to a full scan when the
        // car is far from the windowed best (first tick, or after a respawn).
        let i0 = match self.hint {
            Some(h) => {
                let i = line.nearest_from(x, y, h, 20, 60);
                let w = line.at(i);
                if (w.x_m - x).hypot(w.y_m - y) > 3.0 {
                    line.nearest(x, y)
                } else {
                    i
                }
            }
            None => line.nearest(x, y),
        };
        self.hint = Some(i0);
        out.mode = PlanMode::Race;
        out.wpnts.clear();
        out.wpnts.extend((0..self.horizon).map(|j| {
            let mut w = *line.at(i0 + j);
            w.vx_mps *= self.speed_scale;
            w
        }));
    }
}
