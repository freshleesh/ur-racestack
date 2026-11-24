//! `gaussian_process_opp_traj.py` (launched as `GP_trajectory`): turns half-lap detections into
//! `/opponent_trajectory` on the waypoint grid. `vs` always comes from the RBF GP; `d` comes from
//! the Matern GP during the first lap and from CCMA smoothing afterwards.
//!
//! The original mutates detection objects that several lists share. That sharing is observable
//! (see `apply_mod`), so detections live in an arena and lists hold indices into it.

use crate::ccma::{Ccma, CcmaError};
use crate::gp::{prediction_in_range, scaled_start, theta_bounds, FitReport, Gp, GpError, Kernel};
use crate::interp::np_interp;
use unicorn_core::math::py_mod;
use unicorn_core::msgs::{OppWpnt, OpponentTrajectory, ProjOppPoint, ProjOppTraj};
use unicorn_core::spline::SplineError;
use unicorn_core::{FrenetConverter, Wpnt};

#[derive(Debug, thiserror::Error)]
pub enum PredictionError {
    #[error("waypoint list has fewer than 2 points")]
    NotEnoughWaypoints,
    #[error("cannot build the Frenet converter: {0}")]
    Spline(#[from] SplineError),
    #[error(transparent)]
    Gp(#[from] GpError),
    #[error(transparent)]
    Ccma(#[from] CcmaError),
    #[error("no detections left to fit")]
    NoDetections,
    #[error("the half-lap prediction grid was never initialized")]
    NoHalfLapGrid,
}

/// Time and result of one `get_opponnent_wpnts`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UpdateInfo {
    pub whole_lap: bool,
    pub n_train: usize,
    pub n_pred: usize,
    pub vs: FitReport,
    pub d: Option<FitReport>,
    /// `fix_gp_sanity` kept the previous `vs` or `d`.
    pub vs_rejected: bool,
    /// Lowest and highest `vs` this fit predicted, on the grid with its wrap padding.
    pub vs_pred_range: (f64, f64),
    pub d_rejected: bool,
}

/// `proj_vs_mps` of a waypoint the opponent has not been seen on.
const UNSEEN_VS: f64 = 100.0;

/// Behaviour fixes, all off by default. See section 8 of `docs/reports/unicorn-prediction.md`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Params {
    /// Starts each GP fit from values scaled to the data, and keeps the previous result when a
    /// prediction leaves the observed range.
    pub fix_gp_sanity: bool,
    /// Trims `sigma_vs` along with `vs_pred` (`gaussian_process_opp_traj.py:364,398`).
    pub fix_gp_var_align: bool,
    /// Keeps the last bins, keeps the half lap past the finish line, and does not add the half lap
    /// at `lap_count == 1` twice (`:191-205`, `:142`).
    pub fix_gp_prune: bool,
}

/// How the whole-lap `d` is smoothed.
#[derive(Debug, Clone)]
pub enum PathSmoother {
    /// `CCMA(w_ma=5, w_cc=3)`, what the original uses.
    Ccma(Ccma),
    /// Returns the points unchanged. Parity tests use it with a matching stub on the Python side,
    /// because the `ccma` package is not available to the baseline.
    PassThrough,
}

pub struct GpOppTrajNode {
    converter: FrenetConverter,
    track_length: f64,
    ego_s_original: Vec<f64>,
    ego_s_doublelap: Vec<f64>,
    oppwpnts: Vec<OppWpnt>,
    arena: Vec<ProjOppPoint>,
    sorted: Vec<usize>,
    first_half_lap: bool,
    last_ego_s: Option<f64>,
    first_ego_s: f64,
    lap_count: f64,
    gp_vs: Gp,
    gp_d: Gp,
    smoother: PathSmoother,
    params: Params,
    last_updates: Vec<UpdateInfo>,
}

/// Mutable copies of the sorted detection fields, extended in place as in the original.
struct Track {
    s: Vec<f64>,
    d: Vec<f64>,
    vs: Vec<f64>,
    vd: Vec<f64>,
}

impl GpOppTrajNode {
    /// `wpnts` is the first `/global_waypoints` message, which the original waits for.
    pub fn new(wpnts: &[Wpnt]) -> Result<Self, PredictionError> {
        Self::with_smoother(wpnts, PathSmoother::Ccma(Ccma::new(5, 3)))
    }

    pub fn with_smoother(wpnts: &[Wpnt], smoother: PathSmoother) -> Result<Self, PredictionError> {
        Self::with_options(wpnts, smoother, Params::default())
    }

    pub fn with_params(wpnts: &[Wpnt], params: Params) -> Result<Self, PredictionError> {
        Self::with_options(wpnts, PathSmoother::Ccma(Ccma::new(5, 3)), params)
    }

    pub fn with_options(
        wpnts: &[Wpnt],
        smoother: PathSmoother,
        params: Params,
    ) -> Result<Self, PredictionError> {
        if wpnts.len() < 2 {
            return Err(PredictionError::NotEnoughWaypoints);
        }
        let x: Vec<f64> = wpnts.iter().map(|w| w.x_m).collect();
        let y: Vec<f64> = wpnts.iter().map(|w| w.y_m).collect();
        let converter = FrenetConverter::new(&x, &y, None)?;
        let track_length = wpnts[wpnts.len() - 1].s_m;
        // The last waypoint repeats the first.
        let ego_s_original: Vec<f64> = wpnts[..wpnts.len() - 1].iter().map(|w| w.s_m).collect();
        let mut ego_s_doublelap = ego_s_original.clone();
        ego_s_doublelap.extend(ego_s_original.iter().map(|s| s + track_length));
        // Velocity 100 marks a waypoint the opponent has not been seen on.
        let oppwpnts = ego_s_original
            .iter()
            .map(|&s| {
                let (x_m, y_m) = converter.get_cartesian(s, 0.0);
                OppWpnt {
                    s_m: s,
                    x_m,
                    y_m,
                    proj_vs_mps: UNSEEN_VS,
                    ..OppWpnt::default()
                }
            })
            .collect();
        Ok(Self {
            converter,
            track_length,
            ego_s_original,
            ego_s_doublelap,
            oppwpnts,
            arena: Vec::new(),
            sorted: Vec::new(),
            first_half_lap: true,
            last_ego_s: None,
            first_ego_s: 0.0,
            lap_count: 0.0,
            gp_vs: Gp::new(Kernel::Rbf),
            gp_d: Gp::new(Kernel::Matern32),
            smoother,
            params,
            last_updates: Vec::new(),
        })
    }

    /// Fits made by the latest [`Self::on_proj_opp_traj`] call.
    pub fn last_updates(&self) -> &[UpdateInfo] {
        &self.last_updates
    }

    /// The current trajectory.
    pub fn oppwpnts(&self) -> &[OppWpnt] {
        &self.oppwpnts
    }

    /// One pass of the main loop for one `/proj_opponent_trajectory` message. Returns the
    /// `/opponent_trajectory` messages to publish, in order. Where the original would crash its
    /// process on bad data, this returns `Err` and the node can go on with the next message.
    pub fn on_proj_opp_traj(
        &mut self,
        msg: &ProjOppTraj,
    ) -> Result<Vec<OpponentTrajectory>, PredictionError> {
        self.last_updates.clear();
        self.lap_count = msg.lapcount;
        let mut out = Vec::new();
        if !msg.opp_is_on_trajectory || msg.detections.is_empty() {
            return Ok(out);
        }
        let base = self.arena.len();
        self.arena.extend_from_slice(&msg.detections);
        let dets: Vec<usize> = (base..self.arena.len()).collect();
        let result = self.process(&dets, msg.opp_is_on_trajectory, &mut out);
        self.compact();
        result.map(|()| out)
    }

    fn process(
        &mut self,
        dets: &[usize],
        on_traj: bool,
        out: &mut Vec<OpponentTrajectory>,
    ) -> Result<(), PredictionError> {
        if self.lap_count <= 1.0 {
            let (first_lap, around_origin) =
                self.create_sorted_detection_list(dets, Vec::new(), true);
            self.sorted.extend_from_slice(&first_lap);
            let track = self.track_of(&first_lap);
            let s0 = *track.s.first().ok_or(PredictionError::NoDetections)?;
            let halflap: Vec<f64>;
            if self.first_half_lap {
                self.first_half_lap = false;
                let end = s0 + self.track_length / 2.0;
                halflap = self
                    .ego_s_doublelap
                    .iter()
                    .copied()
                    .filter(|&s| s > s0 && s < end)
                    .collect();
                let (Some(&first), Some(&last)) = (halflap.first(), halflap.last()) else {
                    return Ok(());
                };
                self.last_ego_s = Some(last);
                self.first_ego_s = first;
            } else {
                // The original raises NameError here if the first half lap found no grid.
                let last = self.last_ego_s.ok_or(PredictionError::NoHalfLapGrid)?;
                let last = py_mod(last, self.track_length);
                self.last_ego_s = Some(last);
                if last > self.first_ego_s {
                    self.first_ego_s += self.track_length;
                }
                let first = self.first_ego_s;
                halflap = self
                    .ego_s_doublelap
                    .iter()
                    .copied()
                    .filter(|&s| s >= last && s <= first)
                    .collect();
                let (Some(&h_first), Some(&h_last)) = (halflap.first(), halflap.last()) else {
                    return Ok(());
                };
                self.last_ego_s = Some(h_last);
                self.first_ego_s = h_first;
            }
            self.get_opponent_wpnts(false, &halflap, track, around_origin)?;
            let lap_count = self.lap_count;
            out.push(self.message(lap_count, on_traj));

            if around_origin {
                let l = self.track_length;
                let sorted = std::mem::take(&mut self.sorted);
                for &i in &sorted {
                    self.arena[i].s = py_mod(self.arena[i].s, l);
                }
                self.sorted = sorted;
                self.sort_by_s();
            }
            if self.lap_count == 1.0 {
                self.lap_count = 1.1;
                let sorted = std::mem::take(&mut self.sorted);
                // With `fix_gp_prune` this half lap is not added again: `sorted` already holds it.
                self.wrap_detections(dets);
                let again = if self.params.fix_gp_prune {
                    &[][..]
                } else {
                    dets
                };
                let sorted = self.sort_and_prune(again, sorted, false);
                self.sorted = sorted;
                let track = self.track_of(&self.sorted);
                let ego = std::mem::take(&mut self.ego_s_original);
                let result = self.get_opponent_wpnts(true, &ego, track, false);
                self.ego_s_original = ego;
                result?;
                // Publishes the first message object again. Its list was updated in place, its
                // lap_count was not.
                out.push(self.message(lap_count, on_traj));
            }
        } else {
            let sorted = std::mem::take(&mut self.sorted);
            let (sorted, _) = self.create_sorted_detection_list(dets, sorted, false);
            self.sorted = sorted;
            let track = self.track_of(&self.sorted);
            let ego = std::mem::take(&mut self.ego_s_original);
            let result = self.get_opponent_wpnts(true, &ego, track, false);
            self.ego_s_original = ego;
            result?;
            let lap_count = self.lap_count;
            out.push(self.message(lap_count, on_traj));
        }
        Ok(())
    }

    /// `get_opponnent_wpnts` alone, on sorted detection fields. For benchmarks.
    #[allow(clippy::too_many_arguments)]
    pub fn update_from_lists(
        &mut self,
        whole_lap: bool,
        ego: &[f64],
        s: &[f64],
        d: &[f64],
        vs: &[f64],
        vd: &[f64],
        around_origin: bool,
    ) -> Result<UpdateInfo, PredictionError> {
        self.last_updates.clear();
        let track = Track {
            s: s.to_vec(),
            d: d.to_vec(),
            vs: vs.to_vec(),
            vd: vd.to_vec(),
        };
        self.get_opponent_wpnts(whole_lap, ego, track, around_origin)?;
        self.last_updates
            .last()
            .copied()
            .ok_or(PredictionError::NoDetections)
    }

    fn message(&self, lap_count: f64, on_traj: bool) -> OpponentTrajectory {
        OpponentTrajectory {
            lap_count,
            opp_is_on_trajectory: on_traj,
            oppwpnts: self.oppwpnts.clone(),
        }
    }

    /// Drops detections no list refers to. Sharing between lists ends with the message, and the
    /// only later mutation is `% track_length`, which gives duplicates the same value either way.
    fn compact(&mut self) {
        let arena: Vec<ProjOppPoint> = self.sorted.iter().map(|&i| self.arena[i]).collect();
        self.arena = arena;
        self.sorted = (0..self.arena.len()).collect();
    }

    fn sort_by_s(&mut self) {
        let arena = &self.arena;
        self.sorted
            .sort_by(|&a, &b| arena[a].s.total_cmp(&arena[b].s));
    }

    fn track_of(&self, list: &[usize]) -> Track {
        Track {
            s: list.iter().map(|&i| self.arena[i].s).collect(),
            d: list.iter().map(|&i| self.arena[i].d).collect(),
            vs: list.iter().map(|&i| self.arena[i].vs).collect(),
            vd: list.iter().map(|&i| self.arena[i].vd).collect(),
        }
    }

    /// The `lap_count > 1` wrap handling. The first detection is skipped, as in the original.
    fn wrap_detections(&mut self, dets: &[usize]) {
        for &i in dets.iter().skip(1) {
            self.arena[i].s = py_mod(self.arena[i].s, self.track_length);
        }
    }

    /// `half_lap_fit` marks the original's call for the half-lap fit, with an empty `sorted`.
    fn create_sorted_detection_list(
        &mut self,
        dets: &[usize],
        sorted: Vec<usize>,
        half_lap_fit: bool,
    ) -> (Vec<usize>, bool) {
        let l = self.track_length;
        let mut around_origin = false;
        if self.lap_count <= 1.0 {
            for w in dets.windows(2) {
                if self.arena[w[0]].s > self.arena[w[1]].s {
                    around_origin = true;
                }
                if around_origin {
                    self.arena[w[1]].s += l;
                }
            }
        } else {
            self.wrap_detections(dets);
        }
        (
            self.sort_and_prune(dets, sorted, half_lap_fit),
            around_origin,
        )
    }

    fn sort_and_prune(
        &self,
        dets: &[usize],
        mut sorted: Vec<usize>,
        half_lap_fit: bool,
    ) -> Vec<usize> {
        let fix = self.params.fix_gp_prune;
        sorted.extend_from_slice(dets);
        let arena = &self.arena;
        sorted.sort_by(|&a, &b| arena[a].s.total_cmp(&arena[b].s));

        let l = self.track_length;
        let delta_s = 2.0 * (l / self.ego_s_original.len() as f64);
        // With the fix, the half-lap fit keeps its data: `s` can still be past the finish line there,
        // and the whole-lap list is pruned right after it.
        if sorted.len() > 200 && self.lap_count >= 1.0 && !(fix && half_lap_fit) {
            let mut pruned = Vec::new();
            let last_s = arena[sorted[sorted.len() - 1]].s;
            let mut i = 0;
            let bins = (l / delta_s) as i64;
            // The original stops short of `last_s` and of the end of the track, which drops the
            // detections there. The fix visits every bin, and a last one takes what remains.
            let passes = if fix { bins + 2 } else { bins };
            for x in 0..passes {
                if fix || last_s > (x + 1) as f64 * delta_s {
                    let bin_end = if fix && x == passes - 1 {
                        f64::INFINITY
                    } else {
                        x as f64 * delta_s
                    };
                    let start = i;
                    while i < sorted.len() && arena[sorted[i]].s < bin_end {
                        i += 1;
                    }
                    // The newest detection; the stable sort keeps the later of equal times.
                    let mut best: Option<usize> = None;
                    for &idx in &sorted[start..i] {
                        match best {
                            Some(b) if arena[idx].time < arena[b].time => {}
                            _ => best = Some(idx),
                        }
                    }
                    pruned.extend(best);
                }
            }
            sorted = pruned;
        }
        sorted
    }

    /// `get_opponnent_wpnts`: resamples onto `ego_s_sorted` and writes into `oppwpnts`.
    fn get_opponent_wpnts(
        &mut self,
        whole_lap: bool,
        ego_s_sorted: &[f64],
        mut t: Track,
        around_origin: bool,
    ) -> Result<(), PredictionError> {
        let l = self.track_length;
        if t.s.is_empty() {
            return Err(PredictionError::NoDetections);
        }
        let mut ego_copy = ego_s_sorted.to_vec();
        let mut d_pred_ccma = Vec::new();
        if whole_lap {
            d_pred_ccma = self.ccma_d(&t, ego_s_sorted)?;
            extend_around_origin(&mut t, &mut ego_copy, l);
        }

        let mut vs_pred = Vec::new();
        let mut sigma_vs = Vec::new();
        let sanity = self.params.fix_gp_sanity;
        let vs_report = fit_gp(&mut self.gp_vs, &t.s, &t.vs, sanity)?;
        self.gp_vs.predict(&ego_copy, &mut vs_pred, &mut sigma_vs)?;

        let mut d_pred = Vec::new();
        let mut sigma_d = Vec::new();
        let mut d_report = None;
        if !whole_lap {
            d_report = Some(fit_gp(&mut self.gp_d, &t.s, &t.d, sanity)?);
            self.gp_d.predict(&ego_copy, &mut d_pred, &mut sigma_d)?;
        }
        let n_pred = ego_copy.len();
        let vs_rejected = sanity && !prediction_in_range(&vs_pred, &ego_copy, &t.s, &t.vs);
        let d_rejected =
            sanity && !whole_lap && !prediction_in_range(&d_pred, &ego_copy, &t.s, &t.d);
        let (vs_low, vs_high) =
            t.vs.iter()
                .fold((f64::MAX, f64::MIN), |a, &v| (a.0.min(v), a.1.max(v)));
        let vs_pred_range = vs_pred
            .iter()
            .fold((f64::MAX, f64::MIN), |a, &v| (a.0.min(v), a.1.max(v)));

        if whole_lap {
            // Drops the wrap padding from the grid and vs_pred, but not from sigma_vs: the
            // indices of sigma_vs below stay those of the padded grid.
            let mut keep = 0;
            for i in 0..ego_copy.len() {
                if !(ego_copy[i] >= l || ego_copy[i] < 0.0) {
                    ego_copy[keep] = ego_copy[i];
                    vs_pred[keep] = vs_pred[i];
                    if self.params.fix_gp_var_align {
                        sigma_vs[keep] = sigma_vs[i];
                    }
                    keep += 1;
                }
            }
            ego_copy.truncate(keep);
            vs_pred.truncate(keep);
            d_pred = d_pred_ccma;
        }
        let vd = np_interp(ego_s_sorted, &t.s, &t.vd).ok_or(PredictionError::NoDetections)?;

        let ego_s: Vec<f64> = if around_origin {
            ego_s_sorted[..ego_copy.len()]
                .iter()
                .map(|&s| py_mod(s, l))
                .collect()
        } else {
            ego_copy
        };
        let xy: Vec<(f64, f64)> = ego_s
            .iter()
            .zip(&d_pred)
            .map(|(&s, &d)| self.converter.get_cartesian(s, d))
            .collect();

        for w in &mut self.oppwpnts {
            for (j, &s) in ego_s.iter().enumerate() {
                if (s - w.s_m).abs() < 1e-8 {
                    if !d_rejected {
                        w.x_m = xy[j].0;
                        w.y_m = xy[j].1;
                        w.d_m = d_pred[j];
                        w.d_var = if whole_lap { 0.0 } else { sigma_d[j] };
                    }
                    if !vs_rejected {
                        w.proj_vs_mps = vs_pred[j];
                        w.vs_var = sigma_vs[j];
                    } else if w.proj_vs_mps == UNSEEN_VS {
                        // No previous estimate to keep. The prediction limited to the observed
                        // speeds is better than the marker value, which reads as 100 m/s.
                        w.proj_vs_mps = vs_pred[j].max(vs_low).min(vs_high);
                        w.vs_var = sigma_vs[j];
                    }
                    w.vd_mps = vd[j];
                }
            }
        }
        self.last_updates.push(UpdateInfo {
            whole_lap,
            n_train: t.s.len(),
            n_pred,
            vs: vs_report,
            d: d_report,
            vs_rejected,
            vs_pred_range,
            d_rejected,
        });
        Ok(())
    }

    fn ccma_d(&self, t: &Track, ego_s: &[f64]) -> Result<Vec<f64>, PredictionError> {
        let n = t.s.len();
        // Closes the path: last point first, then the original first point last.
        let mut pts = Vec::with_capacity(n + 2);
        pts.push(self.converter.get_cartesian(t.s[n - 1], t.d[n - 1]));
        for i in 0..n {
            pts.push(self.converter.get_cartesian(t.s[i], t.d[i]));
        }
        pts.push(self.converter.get_cartesian(t.s[0], t.d[0]));
        let noisy: Vec<[f64; 2]> = pts.iter().map(|p| [p.0, p.1]).collect();
        let smoothed = match &self.smoother {
            PathSmoother::Ccma(c) => c.filter(&noisy)?,
            PathSmoother::PassThrough => noisy,
        };
        let mut sd: Vec<(f64, f64)> = smoothed
            .iter()
            .map(|p| self.converter.get_frenet(p[0], p[1]))
            .collect();
        sd.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
        let (ss, dd): (Vec<f64>, Vec<f64>) = sd.into_iter().unzip();
        np_interp(ego_s, &ss, &dd).ok_or(PredictionError::NoDetections)
    }
}

/// One fit: the original's, or from start values scaled to the data with `fix_gp_sanity`.
fn fit_gp(gp: &mut Gp, x: &[f64], y: &[f64], sanity: bool) -> Result<FitReport, GpError> {
    if sanity {
        let (lower, upper) = theta_bounds();
        gp.fit_from(x, y, &scaled_start(x, y), &lower, &upper)
    } else {
        gp.fit(x, y)
    }
}

/// Lines 266-320 of the original: repeats the last and first 3 m beyond each end of the track.
fn extend_around_origin(t: &mut Track, ego: &mut Vec<f64>, l: f64) {
    let n0 = t.s.len();
    let mut pre_s = Vec::new();
    for i in (0..n0).rev() {
        // The original's index only moves on a match and its loop has n0 passes. A miss repeats
        // the same test, so scanning stops at the first miss.
        if (t.s[i] - l).abs() < 3.0 {
            pre_s.push(t.s[i] - l);
        } else {
            break;
        }
    }
    let pre = pre_s.len();
    let prepend = |v: &mut Vec<f64>, extra: Vec<f64>| {
        let mut out = Vec::with_capacity(v.len() + extra.len());
        out.extend(extra.into_iter().rev());
        out.extend_from_slice(v);
        *v = out;
    };
    let tail = |v: &[f64]| -> Vec<f64> { v[v.len() - pre..].iter().rev().copied().collect() };
    let (d_extra, vs_extra, vd_extra) = (tail(&t.d), tail(&t.vs), tail(&t.vd));
    prepend(&mut t.s, pre_s);
    prepend(&mut t.d, d_extra);
    prepend(&mut t.vs, vs_extra);
    prepend(&mut t.vd, vd_extra);

    let mut ego_pre = Vec::new();
    for i in (0..ego.len()).rev() {
        if (ego[i] - l).abs() < 3.0 {
            ego_pre.push(ego[i] - l);
        } else {
            break;
        }
    }
    let n_ego_pre = ego_pre.len();
    prepend(ego, ego_pre);

    // The original's loops have one pass per element present when they start.
    let passes = t.s.len();
    let mut app = 0;
    while app < passes && t.s[pre + app].abs() < 3.0 {
        let s = t.s[pre + app] + l;
        t.s.push(s);
        app += 1;
    }
    for i in 0..app {
        let (d, vs, vd) = (t.d[pre + i], t.vs[pre + i], t.vd[pre + i]);
        t.d.push(d);
        t.vs.push(vs);
        t.vd.push(vd);
    }
    let passes = ego.len();
    let mut n = 0;
    while n < passes && ego[n_ego_pre + n].abs() < 3.0 {
        let s = ego[n_ego_pre + n] + l;
        ego.push(s);
        n += 1;
    }
}
