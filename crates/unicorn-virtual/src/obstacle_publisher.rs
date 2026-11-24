//! `ObstaclePublisher` (`f1tenth_gym_ros/obstacle_publisher.py`): a scripted dynamic obstacle along
//! a trajectory, either a virtual `Obstacle` or painted into the occupancy grid.

use crate::util::{abs_argmin, np_interp, py_floordiv};
use unicorn_core::math::py_mod;
use unicorn_core::msgs::{Obstacle, OppWpnt, OpponentTrajectory};
use unicorn_core::spline::SplineError;
use unicorn_core::{FrenetConverter, Wpnt};
use unicorn_pf::utils::MapInfo;

const OBSTACLE_SIZE: i64 = 2;
const OBJ_LEN: f64 = 0.5;
pub const LOOPTIME: f64 = 1.0 / 50.0;

#[derive(Debug, Clone)]
pub struct ObstaclePublisherParams {
    pub speed_scaler: f64,
    pub constant_speed: bool,
    pub trajectory: String,
    pub start_s: f64,
    /// `lidar` or `virtual`; the parameter is called `type`.
    pub opp_type: String,
}

impl Default for ObstaclePublisherParams {
    fn default() -> Self {
        Self {
            speed_scaler: 0.5,
            constant_speed: false,
            trajectory: "min_curv".into(),
            start_s: 0.0,
            opp_type: "lidar".into(),
        }
    }
}

impl ObstaclePublisherParams {
    /// Waypoint topic for `trajectory`; `None` is the original's "Invalid trajectory type".
    pub fn waypoints_topic(&self) -> Option<&'static str> {
        match self.trajectory.as_str() {
            "min_curv" => Some("/global_waypoints"),
            "shortest_path" => Some("/global_waypoints/shortest_path"),
            "centerline" => Some("/centerline_waypoints"),
            _ => None,
        }
    }
}

#[derive(Debug, thiserror::Error)]
pub enum ObstaclePublisherError {
    #[error(transparent)]
    Spline(#[from] SplineError),
    #[error("waypoint arrays need at least two points")]
    TooFewWaypoints,
}

/// Writable copy of the `/map` grid.
#[derive(Debug, Clone, PartialEq)]
pub struct MapGrid {
    pub width: i64,
    pub info: MapInfo,
    pub data: Vec<i8>,
}

/// What one 50 Hz tick publishes.
#[derive(Debug, Clone, PartialEq)]
pub struct ObstaclePublisherTick {
    /// `/perception/obstacles` (`virtual` only).
    pub obstacle: Option<Obstacle>,
    /// How many times the node publishes `/map` this tick (`lidar` only), from `map()`.
    pub map_publishes: u32,
    /// `/opponent_waypoints`, every 26th tick.
    pub trajectory: Option<OpponentTrajectory>,
}

#[derive(Debug, Clone)]
pub struct ObstaclePublisher {
    pub params: ObstaclePublisherParams,
    pub opponent: OpponentTrajectory,
    converter: FrenetConverter,
    s_array: Vec<f64>,
    max_s: f64,
    dynamic: Obstacle,
    map: Option<MapGrid>,
    last_ind: Option<i64>,
    counter: u32,
}

impl ObstaclePublisher {
    /// `loop_setup`, once the messages it waits for have arrived. `global` is `/global_waypoints`,
    /// `trajectory` is the topic chosen by the `trajectory` parameter, and `map` the `/map` grid
    /// (required by the `lidar` type).
    pub fn new(
        params: ObstaclePublisherParams,
        global: &[Wpnt],
        trajectory: &[Wpnt],
        map: Option<MapGrid>,
    ) -> Result<Self, ObstaclePublisherError> {
        if global.len() < 2 || trajectory.len() < 2 {
            return Err(ObstaclePublisherError::TooFewWaypoints);
        }
        let x: Vec<f64> = global.iter().map(|w| w.x_m).collect();
        let y: Vec<f64> = global.iter().map(|w| w.y_m).collect();
        let psi: Vec<f64> = global.iter().map(|w| w.psi_rad).collect();
        let converter = FrenetConverter::new(&x, &y, Some(&psi))?;
        let ego = &global[..global.len() - 1];
        let wpnts = &trajectory[..trajectory.len() - 1];
        let max_s = ego[ego.len() - 1].s_m;
        let s_array: Vec<f64> = ego.iter().map(|w| w.s_m).collect();
        let vs: Vec<f64> = ego
            .iter()
            .map(|w| {
                if params.constant_speed {
                    params.speed_scaler
                } else {
                    w.vx_mps * params.speed_scaler
                }
            })
            .collect();
        let mut sd: Vec<(f64, f64)> = wpnts
            .iter()
            .map(|w| converter.get_frenet(w.x_m, w.y_m))
            .collect();
        sd.sort_by(|a, b| a.0.total_cmp(&b.0));
        let so: Vec<f64> = sd.iter().map(|v| v.0).collect();
        let dd: Vec<f64> = sd.iter().map(|v| v.1).collect();
        let mut opponent = OpponentTrajectory::default();
        for (i, &s) in s_array.iter().enumerate() {
            let d = np_interp(s, &so, &dd);
            let (xc, yc) = converter.get_cartesian(s, d);
            opponent.oppwpnts.push(OppWpnt {
                x_m: xc,
                y_m: yc,
                proj_vs_mps: vs[i],
                s_m: s,
                d_m: d,
                ..Default::default()
            });
        }
        let dynamic = Obstacle {
            id: 1,
            d_right: -0.1,
            d_left: 0.1,
            is_actually_a_gap: false,
            s_center: params.start_s,
            ..Default::default()
        };
        Ok(Self {
            params,
            opponent,
            converter,
            s_array,
            max_s,
            dynamic,
            map,
            last_ind: None,
            counter: 0,
        })
    }

    /// `map_cb`: a later `/map` message replaces the grid data.
    pub fn map_cb(&mut self, data: &[i8]) {
        if let Some(m) = &mut self.map {
            m.data = data.to_vec();
        }
    }

    /// `converter.get_cartesian`, for the node's debug markers.
    pub fn cartesian(&self, s: f64, d: f64) -> (f64, f64) {
        self.converter.get_cartesian(s, d)
    }

    pub fn map(&self) -> Option<&MapGrid> {
        self.map.as_ref()
    }

    /// `timer_cb`.
    pub fn step(&mut self) -> ObstaclePublisherTick {
        let s = self.dynamic.s_center;
        let idx = abs_argmin(&self.s_array, s).unwrap_or(0);
        let wp = self.opponent.oppwpnts[idx];
        let speed = wp.proj_vs_mps;
        let o = &mut self.dynamic;
        o.s_center = py_mod(o.s_center + speed * LOOPTIME, self.max_s);
        o.s_start = py_mod(o.s_center - OBJ_LEN / 2.0, self.max_s);
        o.s_end = py_mod(o.s_center + OBJ_LEN / 2.0, self.max_s);
        o.d_center = wp.d_m;
        o.d_right = o.d_center - 0.1;
        o.d_left = o.d_center + 0.1;
        o.vs = speed;

        let mut tick = ObstaclePublisherTick {
            obstacle: None,
            map_publishes: 0,
            trajectory: None,
        };
        match self.params.opp_type.as_str() {
            "lidar" => {
                let (x, y) = self
                    .converter
                    .get_cartesian(self.dynamic.s_center, self.dynamic.d_center);
                if let Some(m) = &mut self.map {
                    let r = py_floordiv(y - m.info.origin_y, m.info.resolution) as i64;
                    let c = py_floordiv(x - m.info.origin_x, m.info.resolution) as i64;
                    let ind = r * m.width + c;
                    if let Some(last) = self.last_ind {
                        paint(m, last, 0);
                        tick.map_publishes += 1;
                    }
                    self.last_ind = Some(ind);
                    paint(m, ind, 100);
                    tick.map_publishes += 1;
                }
            }
            "virtual" => tick.obstacle = Some(self.dynamic.clone()),
            _ => {}
        }
        self.counter += 1;
        if self.counter > 25 {
            tick.trajectory = Some(OpponentTrajectory {
                lap_count: 2.0,
                opp_is_on_trajectory: false,
                oppwpnts: self.opponent.oppwpnts.clone(),
            });
            self.counter = 0;
        }
        tick
    }
}

/// `add_lidar_obs` / `clear_lidar_obs`: a square around the cell. Index arithmetic is Python's:
/// negative indices wrap, past-the-end raises IndexError in the original (the node dies) and is
/// skipped here.
fn paint(m: &mut MapGrid, ind: i64, value: i8) {
    let row = ind.div_euclid(m.width);
    let col = ind.rem_euclid(m.width);
    let len = m.data.len() as i64;
    for i in -OBSTACLE_SIZE..OBSTACLE_SIZE {
        for j in -OBSTACLE_SIZE..OBSTACLE_SIZE {
            let k = (row + i) * m.width + col + j;
            let wrapped = if k < 0 { k + len } else { k };
            if (0..len).contains(&wrapped) {
                m.data[wrapped as usize] = value;
            }
        }
    }
}
