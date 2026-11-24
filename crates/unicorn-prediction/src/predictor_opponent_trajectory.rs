//! `predictor_opponent_trajectory.py`: predicts how an off-trajectory opponent rejoins its line.
//! **`race.launch.xml` does not start this node.** It is ported because it is a small user of the
//! same GP and because `opponent_trajectory` waits for its answer (see the report).

use crate::gaussian_process_opp_traj::PredictionError;
use crate::gp::{Gp, Kernel};
use crate::interp::np_interp;
use unicorn_core::math::py_mod;
use unicorn_core::msgs::{OppWpnt, OpponentTrajectory, ProjOppPoint, ProjOppTraj};
use unicorn_core::{FrenetConverter, Wpnt};

const NR_OF_POINTS_TO_MERGE: usize = 15;
const GAP: f64 = 7.0;

pub struct PredictorNode {
    converter: FrenetConverter,
    track_length: f64,
    ego_s_doublelap: Vec<f64>,
    opponent_trajectory: Option<OpponentTrajectory>,
    gp_d: Gp,
}

impl PredictorNode {
    pub fn new(wpnts: &[Wpnt]) -> Result<Self, PredictionError> {
        if wpnts.len() < 2 {
            return Err(PredictionError::NotEnoughWaypoints);
        }
        let x: Vec<f64> = wpnts.iter().map(|w| w.x_m).collect();
        let y: Vec<f64> = wpnts.iter().map(|w| w.y_m).collect();
        let track_length = wpnts[wpnts.len() - 1].s_m;
        let original: Vec<f64> = wpnts[..wpnts.len() - 1].iter().map(|w| w.s_m).collect();
        let mut ego_s_doublelap = original.clone();
        ego_s_doublelap.extend(original.iter().map(|s| s + track_length));
        Ok(Self {
            converter: FrenetConverter::new(&x, &y, None)?,
            track_length,
            ego_s_doublelap,
            opponent_trajectory: None,
            gp_d: Gp::new(Kernel::Matern32),
        })
    }

    /// `/opponent_trajectory`
    pub fn on_opponent_trajectory(&mut self, msg: OpponentTrajectory) {
        self.opponent_trajectory = Some(msg);
    }

    /// `/proj_opponent_trajectory`. Returns the `/opponent_trajectory` message to publish, if any.
    pub fn on_proj_opp_traj(
        &mut self,
        msg: &ProjOppTraj,
    ) -> Result<Option<OpponentTrajectory>, PredictionError> {
        if msg.opp_is_on_trajectory || msg.detections.is_empty() {
            return Ok(None);
        }
        let Some(mut traj) = self.opponent_trajectory.take() else {
            return Ok(None);
        };
        let result = self.predict(&msg.detections, &mut traj.oppwpnts);
        traj.lap_count = msg.lapcount;
        traj.opp_is_on_trajectory = msg.opp_is_on_trajectory;
        self.opponent_trajectory = Some(traj.clone());
        result.map(|()| Some(traj))
    }

    fn predict(
        &mut self,
        detections: &[ProjOppPoint],
        oppwpnts: &mut [OppWpnt],
    ) -> Result<(), PredictionError> {
        let l = self.track_length;
        let mut dets = detections.to_vec();
        let mut around_origin = false;
        for i in 0..dets.len() - 1 {
            if (dets[i].s - dets[i + 1].s).abs() > l / 2.0 || around_origin {
                dets[i + 1].s += l;
                around_origin = true;
            }
        }
        let n = dets.len();
        let last_s = dets[n - 1].s;
        let first_index = n - NR_OF_POINTS_TO_MERGE.min(n);
        let mut s: Vec<f64> = dets[first_index..].iter().map(|p| p.s).collect();
        let mut d: Vec<f64> = dets[first_index..].iter().map(|p| p.d).collect();
        let mut vd: Vec<f64> = dets[first_index..].iter().map(|p| p.vd).collect();
        let mut counter = 0;
        for lap in [0.0, l] {
            for w in oppwpnts.iter() {
                let w_s = w.s_m + lap;
                if w_s > last_s + GAP && counter < NR_OF_POINTS_TO_MERGE {
                    s.push(w_s);
                    d.push(w.d_m);
                    vd.push(w.vd_mps);
                    counter += 1;
                }
            }
        }
        let first_pred = s[0];
        let last_pred = s[s.len() - 1];
        let s_pred: Vec<f64> = self
            .ego_s_doublelap
            .iter()
            .copied()
            .filter(|&v| v <= last_pred && v >= first_pred)
            .collect();
        self.gp_d.fit(&s, &d)?;
        // The original raises ValueError from sklearn when the grid is empty.
        if s_pred.is_empty() {
            return Err(PredictionError::NoDetections);
        }
        let (mut d_pred, mut sigma) = (Vec::new(), Vec::new());
        self.gp_d.predict(&s_pred, &mut d_pred, &mut sigma)?;
        let vd_pred = np_interp(&s_pred, &s, &vd).ok_or(PredictionError::NoDetections)?;
        let ego_s: Vec<f64> = s_pred.iter().map(|&v| py_mod(v, l)).collect();
        for w in oppwpnts.iter_mut() {
            for j in 0..ego_s.len() {
                if (ego_s[j] - w.s_m).abs() < 1e-8 {
                    let (x, y) = self.converter.get_cartesian(ego_s[j], d_pred[j]);
                    w.x_m = x;
                    w.y_m = y;
                    w.d_m = d_pred[j];
                    w.vd_mps = vd_pred[j];
                    w.d_var = sigma[j];
                    w.vs_var = 69.0;
                }
            }
        }
        Ok(())
    }
}
