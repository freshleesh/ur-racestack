//! `opponent_trajectory.py` (launched as `OpponentHalflap`): follows the nearest dynamic
//! obstacle, projects its motion onto the waypoints and publishes it in half-lap pieces.
//!
//! The original is a blocking loop. Here one [`OpponentTrajectoryNode::step`] is one pass of it:
//! one pass of the outer loop, or one pass of the inner wait loop while
//! [`OpponentTrajectoryNode::period`] is 0.02 s. The caller supplies the time, so a node calls
//! `step` from a timer at `period()`.

use crate::ObstacleArray;
use unicorn_core::math::py_mod;
use unicorn_core::msgs::{OpponentTrajectory, ProjOppPoint, ProjOppTraj};
use unicorn_core::Wpnt;

#[derive(Debug, Clone, Copy)]
pub struct Params {
    pub loop_rate: f64,
    pub max_opponent_distance: f64,
    /// On a time gap, adds the distance covered in the half lap to `lap_count` rather than the last
    /// step's distance (`opponent_trajectory.py:146`). After a detection gap, drops the new point,
    /// whose velocity is unknown, rather than the oldest detection (`:193`).
    pub fix_lap_count_gap: bool,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            loop_rate: 25.0,
            max_opponent_distance: 30.0,
            fix_lap_count_gap: false,
        }
    }
}

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum NewNodeError {
    #[error("waypoint list is empty")]
    NoWaypoints,
}

/// `s, d, vs, vd, is_static, is_visible, timestamp, s_var, d_var, vs_var, vd_var`.
type Raw = [f64; 11];

struct Wait {
    count_old: u64,
    start: f64,
}

pub struct OpponentTrajectoryNode {
    params: Params,
    ego_s_sorted: Vec<f64>,
    bound_right: Vec<f64>,
    bound_left: Vec<f64>,
    track_length: f64,
    treshold: f64,

    overtake: bool,
    obstacles: ObstacleArray,
    position_in_map_frenet: Option<[f64; 4]>,
    opponent_trajectory: Option<OpponentTrajectory>,
    opp_traj_count: u64,

    lap_count: f64,
    raw: Vec<Raw>,
    projected: ProjOppTraj,
    first_point: bool,
    traversed_distance: f64,
    index: Option<usize>,
    points_in_lap: i64,
    initial_lap: bool,
    consecutive_points_off_opptraj: i64,
    trav_dist: f64,
    opponent: Option<Raw>,
    proj_opponent: ProjOppPoint,
    wait: Option<Wait>,
}

impl OpponentTrajectoryNode {
    /// `wpnts` is the first `/global_waypoints` message, which the original waits for.
    pub fn new(wpnts: &[Wpnt], params: Params) -> Result<Self, NewNodeError> {
        let last = wpnts.last().ok_or(NewNodeError::NoWaypoints)?;
        let track_length = last.s_m;
        Ok(Self {
            params,
            ego_s_sorted: wpnts.iter().map(|w| w.s_m).collect(),
            bound_right: wpnts.iter().map(|w| w.d_right).collect(),
            bound_left: wpnts.iter().map(|w| w.d_left).collect(),
            track_length,
            treshold: track_length / 2.0,
            overtake: false,
            obstacles: ObstacleArray::default(),
            position_in_map_frenet: None,
            opponent_trajectory: None,
            opp_traj_count: 0,
            lap_count: 0.0,
            raw: vec![[0.0; 11]; wpnts.len()],
            projected: ProjOppTraj::default(),
            first_point: true,
            traversed_distance: 0.0,
            index: None,
            points_in_lap: 0,
            initial_lap: true,
            consecutive_points_off_opptraj: 0,
            trav_dist: 0.0,
            opponent: None,
            proj_opponent: ProjOppPoint::default(),
            wait: None,
        })
    }

    /// Timer period for the next `step`: `1/loop_rate`, or 0.02 s inside the wait loop.
    pub fn period(&self) -> f64 {
        if self.wait.is_some() {
            0.02
        } else {
            1.0 / self.params.loop_rate
        }
    }

    /// Newest detection in the half lap being collected, for visualization.
    pub fn last_detection(&self) -> Option<&ProjOppPoint> {
        self.projected.detections.last()
    }

    pub fn lap_count(&self) -> f64 {
        self.lap_count
    }

    /// `/state_machine`
    pub fn on_state_machine(&mut self, state: &str) {
        self.overtake = state == "OVERTAKE";
    }

    /// `/tracking/obstacles`
    pub fn on_obstacles(&mut self, msg: ObstacleArray) {
        self.obstacles = msg;
    }

    /// `/car_state/odom_frenet`: `pose.position.{x, y}` and `twist.linear.{x, y}`.
    pub fn on_odom_frenet(&mut self, s: f64, d: f64, vs: f64, vd: f64) {
        self.position_in_map_frenet = Some([s, d, vs, vd]);
    }

    /// `/opponent_trajectory`
    pub fn on_opponent_trajectory(&mut self, msg: &OpponentTrajectory) {
        if !self.overtake {
            self.opponent_trajectory = Some(msg.clone());
        }
        self.opp_traj_count += 1;
    }

    /// One pass of the loop. Returns the `/proj_opponent_trajectory` messages to publish.
    pub fn step(&mut self, now: f64) -> Vec<ProjOppTraj> {
        let mut out = Vec::new();
        if self.wait.is_some() {
            self.wait_body();
            self.finish_wait_if_done(now, &mut out);
            return out;
        }
        if let (Some(index), true) = (self.index, self.lap_count >= 1.0) {
            let time_diff = now - self.raw[index][6];
            if time_diff > 0.5 {
                if self.points_in_lap > 5 {
                    self.projected.nrofpoints = self.points_in_lap as f64;
                    let distance = if self.params.fix_lap_count_gap {
                        self.traversed_distance
                    } else {
                        self.trav_dist
                    };
                    self.lap_count += distance / self.track_length;
                    self.projected.lapcount = self.lap_count;
                    self.projected.opp_is_on_trajectory = true;
                    out.push(std::mem::take(&mut self.projected));
                } else {
                    self.projected = ProjOppTraj::default();
                }
                self.clear_raw();
                self.traversed_distance = 0.0;
                self.points_in_lap = 1;
                self.first_point = true;
                self.index = None;
            }
        }

        self.opponent = self.find_nearest_dyn_obstacle();
        if let Some(opponent) = self.opponent {
            let old_index = self.index;
            let index = self.get_index(opponent[0]);
            self.index = Some(index);
            if Some(index) != old_index {
                self.raw[index] = opponent;
                let ignore = self.project_opponent_trajectory(old_index, index);
                if ignore {
                    self.index = old_index;
                } else {
                    if self.lap_count >= 1.0 && self.opp_traj_count > 1 {
                        self.check_if_opponent_is_on_predicted_trajectory();
                    }
                    self.accept_point();
                }
                if self.consecutive_points_off_opptraj > 5
                    && self.traversed_distance < self.track_length / 2.0
                {
                    self.projected.nrofpoints = self.points_in_lap as f64;
                    self.projected.lapcount = self.lap_count;
                    self.projected.opp_is_on_trajectory = false;
                    out.push(self.projected.clone());
                    self.wait = Some(Wait {
                        count_old: self.opp_traj_count,
                        start: now,
                    });
                    self.finish_wait_if_done(now, &mut out);
                    return out;
                }
                self.lap_complete(&mut out);
            }
        }
        out
    }

    fn clear_raw(&mut self) {
        self.raw.fill([0.0; 11]);
    }

    /// `projected.detections.append(...)` and the bookkeeping shared by both loops.
    fn accept_point(&mut self) {
        self.projected.detections.push(self.proj_opponent);
        if self.first_point {
            if self.params.fix_lap_count_gap {
                self.projected.detections.pop();
            } else {
                self.projected.detections.remove(0);
            }
        }
        self.traversed_distance += self.trav_dist;
        self.first_point = false;
        self.points_in_lap += 1;
    }

    /// Lines 221-247 of the original.
    fn wait_body(&mut self) {
        self.opponent = self.find_nearest_dyn_obstacle();
        if let Some(opponent) = self.opponent {
            let old_index = self.index;
            let index = self.get_index(opponent[0]);
            self.index = Some(index);
            if Some(index) != old_index {
                self.raw[index] = opponent;
                if self.project_opponent_trajectory(old_index, index) {
                    self.index = old_index;
                } else {
                    self.accept_point();
                }
            }
        }
    }

    fn finish_wait_if_done(&mut self, now: f64, out: &mut Vec<ProjOppTraj>) {
        if let Some(w) = &self.wait {
            if self.opp_traj_count == w.count_old && now - w.start < 3.0 {
                return;
            }
            self.wait = None;
            self.consecutive_points_off_opptraj = 0;
            self.lap_complete(out);
        }
    }

    /// Lines 268-316 of the original.
    fn lap_complete(&mut self, out: &mut Vec<ProjOppTraj>) {
        if self.traversed_distance <= self.track_length / 2.0 {
            return;
        }
        self.lap_count += 0.5;
        if self.initial_lap {
            self.initial_lap = false;
            let mut start_index = 0;
            let dets = &self.projected.detections;
            for i in 0..dets.len().saturating_sub(1) {
                if py_mod(dets[i + 1].s - dets[i].s, self.track_length) > 2.5 {
                    self.initial_lap = true;
                    start_index = i + 1;
                    break;
                }
            }
            if self.initial_lap {
                self.projected.detections.drain(..start_index);
                if let (Some(first), Some(last)) = (
                    self.projected.detections.first().copied(),
                    self.projected.detections.last().copied(),
                ) {
                    self.index = Some(self.get_index(last.s));
                    self.points_in_lap -= start_index as i64;
                    self.lap_count = 0.0;
                    self.traversed_distance = py_mod(last.s - first.s, self.track_length);
                } else {
                    self.projected = ProjOppTraj::default();
                    self.clear_raw();
                    self.traversed_distance = 0.0;
                    self.points_in_lap = 0;
                    self.lap_count = 0.0;
                    self.index = None;
                    self.first_point = true;
                }
            }
        }
        if !self.initial_lap {
            self.projected.nrofpoints = self.points_in_lap as f64;
            self.projected.lapcount = self.lap_count;
            self.projected.opp_is_on_trajectory = true;
            out.push(std::mem::take(&mut self.projected));
            self.projected.detections.push(self.proj_opponent);
            self.clear_raw();
            if let Some(index) = self.index {
                // `raw[index] = None` stores NaN in the original when the wait loop's last
                // sample had no opponent.
                self.raw[index] = self.opponent.unwrap_or([f64::NAN; 11]);
            }
            self.points_in_lap = 1;
            self.traversed_distance = 0.0;
        }
    }

    fn find_nearest_dyn_obstacle(&self) -> Option<Raw> {
        let position = self.position_in_map_frenet?;
        if self.obstacles.obstacles.is_empty() {
            return None;
        }
        let mut closest_opp = self.track_length;
        let mut opponent = None;
        for obstacle in &self.obstacles.obstacles {
            let dist = py_mod(obstacle.s_start - position[0], self.track_length);
            if dist <= closest_opp && !obstacle.is_static {
                closest_opp = dist;
                opponent = Some([
                    obstacle.s_center,
                    obstacle.d_center,
                    obstacle.vs,
                    obstacle.vd,
                    obstacle.is_static as u8 as f64,
                    obstacle.is_visible as u8 as f64,
                    self.obstacles.stamp,
                    obstacle.s_var,
                    obstacle.d_var,
                    obstacle.vs_var,
                    obstacle.vd_var,
                ]);
            }
        }
        if closest_opp > self.params.max_opponent_distance {
            return None;
        }
        opponent
    }

    fn check_if_opponent_is_on_predicted_trajectory(&mut self) {
        // The original raises AttributeError if every trajectory so far arrived during OVERTAKE.
        let Some(traj) = &self.opponent_trajectory else {
            return;
        };
        let closest = traj
            .oppwpnts
            .iter()
            .find(|w| w.s_m - self.proj_opponent.s > 0.0);
        if let Some(w) = closest {
            if (w.d_m - self.proj_opponent.d).abs() < 0.3 {
                self.consecutive_points_off_opptraj = 0;
            } else {
                self.consecutive_points_off_opptraj += 1;
            }
        }
    }

    fn get_index(&self, opponent_s: f64) -> usize {
        self.ego_s_sorted
            .iter()
            .position(|&s| s > opponent_s)
            .unwrap_or(0)
    }

    /// Returns the discard flag and sets `trav_dist`, `proj_opponent` and `first_point`.
    fn project_opponent_trajectory(&mut self, old_index: Option<usize>, index: usize) -> bool {
        let raw = self.raw[index];
        let mut point = ProjOppPoint {
            s: raw[0],
            d: raw[1],
            vs: 0.0,
            vd: 0.0,
            is_static: raw[4] as i64 != 0,
            is_visible: raw[5] as i64 != 0,
            time: raw[6],
            s_var: raw[7],
            d_var: raw[8],
            vs_var: raw[9],
            vd_var: raw[10],
        };
        let mut trav_dist = 0.0;
        let mut discard = false;
        // `old_index` is always set when `first_point` is false: both are reset together.
        if let (false, Some(old)) = (self.first_point, old_index) {
            let old_raw = self.raw[old];
            let mut diff_s = raw[0] - old_raw[0];
            let diff_d = raw[1] - old_raw[1];
            let mut delta_time = raw[6] - old_raw[6];
            if delta_time < 0.01 {
                discard = true;
                delta_time = 0.04;
            }
            let (mut opp_vs, mut opp_vd) = (0.0, 0.0);
            if diff_s < 0.0 && diff_s.abs() < self.treshold {
                discard = true;
            } else if diff_s < 0.0 && diff_s.abs() > self.treshold {
                diff_s = py_mod(diff_s, self.track_length);
                if let Some(last) = self.projected.detections.last() {
                    opp_vs = last.vs;
                } else {
                    discard = true;
                }
                opp_vd = diff_d / delta_time;
                trav_dist += diff_s;
            } else {
                opp_vs = diff_s / delta_time;
                opp_vd = diff_d / delta_time;
                trav_dist += diff_s;
            }
            point.vs = opp_vs;
            point.vd = opp_vd;
            if point.d < 0.0 {
                if point.d.abs() > self.bound_right[index] {
                    discard = true;
                }
            } else if point.d > self.bound_left[index] {
                discard = true;
            }
            let curr_vel = (raw[2] * raw[2] + raw[3] * raw[3]).sqrt();
            let old_vel = (old_raw[2] * old_raw[2] + old_raw[3] * old_raw[3]).sqrt();
            let delta_velocity = (curr_vel - old_vel).abs() / delta_time;
            if !discard
                && ((opp_vs * opp_vs + opp_vd * opp_vd).sqrt() > 15.0 || delta_velocity > 20.0)
            {
                discard = true;
            }
            if diff_s > 1.0 && self.lap_count >= 1.0 {
                discard = true;
                self.first_point = true;
            }
        }
        self.trav_dist = trav_dist;
        self.proj_opponent = point;
        discard
    }
}
