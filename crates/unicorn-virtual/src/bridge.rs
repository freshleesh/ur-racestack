//! `GymBridge` (`f1tenth_gym_ros/gym_bridge.py`) without ROS: runs the simulator, makes the scans
//! with `RaycastEngine`, applies the geometric collision stop and respawn, and renders obstacles
//! into the published map. [`GymBridge::step`] is `drive_timer_callback`.
//!
//! Differences forced by reusing `unicorn_sim`: the bridge's Python gym has its internal scan
//! swapped for `range_libc` by `numba_free.py` and the vehicle-vehicle ray cast disabled, while
//! `unicorn_sim::Simulator` keeps f110_gym's. That scan only feeds the gym's wall collision check,
//! so the difference shows up as the timing of wall collisions; see the report.

use crate::draw::GreyImage;
use crate::msgs::{MarkerAction, StateMarker};
use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;
use rand_distr::{Distribution, Normal};
use serde::Deserialize;
use std::path::Path;
use std::sync::Arc;
use unicorn_core::math::{nearest_point, np_clip};
use unicorn_core::msgs::Obstacle;
use unicorn_core::Wpnt;
use unicorn_pf::raycaster::{load_map_yaml, RaycastEngine, ScanRequest};
use unicorn_pf::PfMapError;
use unicorn_sim::dynamics::VehicleParams;
use unicorn_sim::map::MapError;
use unicorn_sim::{GridMap, Simulator, SimulatorConfig};

const OPP_PARK_POSE: [f64; 3] = [1000.0, 1000.0, 0.0];
/// Physics ticks wedged against a virtual obstacle before the respawn.
const RESPAWN_TICKS: u32 = 150;

#[derive(Debug, thiserror::Error)]
pub enum BridgeError {
    #[error("num_agent must be 1 or 2, got {0}")]
    NumAgents(i64),
    #[error(transparent)]
    Map(#[from] MapError),
    #[error(transparent)]
    Raycaster(#[from] PfMapError),
    #[error("cannot read {0}: {1}")]
    Io(String, std::io::Error),
    #[error("bad map yaml: {0}")]
    Yaml(#[from] serde_yaml::Error),
    #[error("cannot decode map image: {0}")]
    Image(#[from] image::ImageError),
    #[error("map origin must have at least two values")]
    BadOrigin,
}

/// Node parameters under their original names (`stack_master/config/SIM/sim.yaml`) and the
/// defaults from `_param(...)`. Topic names stay in the node layer; see the report.
#[derive(Debug, Clone)]
pub struct BridgeParams {
    pub scan_distance_to_base_link: f64,
    pub scan_fov: f64,
    pub scan_beams: usize,
    pub map_img_ext: String,
    pub num_agent: i64,
    pub sx: f64,
    pub sy: f64,
    pub stheta: f64,
    pub sx1: f64,
    pub sy1: f64,
    pub stheta1: f64,
    pub kb_teleop: bool,
    pub sim_step_hz: f64,
    pub scan_hz: f64,
    pub use_external_opponent: bool,
    pub use_raycaster: bool,
    pub raycaster_max_range: f64,
    pub raycaster_nan_on_miss: bool,
    pub raycaster_scan_noise_std: f64,
    /// Noise of the gym's internal scan (`RaceCar.scan`, 0.01 in f110_gym).
    pub gym_scan_noise_std: f64,
    pub seed: u64,
    pub vehicle: VehicleParams,
    /// The launch parameter. Only read with `fix_publish_tf`; the original ignores it.
    pub publish_tf: bool,
    /// Publishes `map -> base_link` only when `publish_tf` is true.
    pub fix_publish_tf: bool,
    /// Adds `/dynamic_obstacle_state` to the raycaster's scan as a rotated box.
    pub fix_dynamic_obstacle_lidar: bool,
    /// Publishes the raycaster's range as `range_max`, not 30 m.
    pub fix_scan_range_max: bool,
    /// Moves the dynamic obstacle's polygon on `/map` to its true image row.
    pub fix_obstacle_row: bool,
    /// Opt-in (demos): after a wall collision leaves the ego stopped for `RESPAWN_TICKS`,
    /// respawn it on the raceline; after any respawn (wall or opponent contact), move an
    /// opponent that is within a few metres of the ego further ahead.
    /// Off by default, so runs keep the original crash semantics (stuck at the wall).
    pub respawn_after_wall_crash: bool,
}

impl Default for BridgeParams {
    fn default() -> Self {
        Self {
            scan_distance_to_base_link: 0.27,
            scan_fov: 4.7,
            scan_beams: 2160,
            map_img_ext: ".png".into(),
            num_agent: 1,
            sx: 0.5,
            sy: 1.25,
            stheta: -0.7,
            sx1: 2.0,
            sy1: 0.5,
            stheta1: 0.0,
            kb_teleop: false,
            sim_step_hz: 80.0,
            scan_hz: 40.0,
            use_external_opponent: false,
            use_raycaster: true,
            raycaster_max_range: 10.0,
            raycaster_nan_on_miss: true,
            raycaster_scan_noise_std: 0.01,
            gym_scan_noise_std: 0.01,
            seed: 0,
            vehicle: VehicleParams::default(),
            publish_tf: true,
            fix_publish_tf: false,
            fix_dynamic_obstacle_lidar: false,
            fix_scan_range_max: false,
            fix_obstacle_row: false,
            respawn_after_wall_crash: false,
        }
    }
}

/// Pose and speeds as `obs` reports them (`linear_vels_y` is always 0 in f110_gym).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct AgentObs {
    pub x: f64,
    pub y: f64,
    pub theta: f64,
    pub vx: f64,
    pub vy: f64,
    pub yaw_rate: f64,
}

/// One-shot events the node reports with `pitwall.event` or a log line.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BridgeEvent {
    /// Rising edge of the gym's wall collision flag.
    WallCollision,
    /// Rising edge of ego against `/sim/dynamic_obstacles`.
    OpponentCollision,
    /// Stopped by a virtual obstacle.
    VirtualObstacleStop,
    /// Respawned on the raceline.
    Respawn { x: f64, y: f64 },
    /// `respawn_after_wall_crash`: the external opponent should be moved here (`/goal_pose`).
    MoveOpponent { x: f64, y: f64, yaw: f64 },
    /// `respawn_after_wall_crash`: more than 3 respawns within 30 s; escalated (opponent moved).
    RespawnLoop,
}

/// `/map` contents, row 0 at the bottom, 0 free and 100 occupied.
#[derive(Debug, Clone, PartialEq)]
pub struct GridOut {
    pub width: usize,
    pub height: usize,
    pub resolution: f64,
    pub origin: (f64, f64),
    pub data: Vec<i8>,
}

/// What one physics tick publishes. Topics and frames are listed in the report.
#[derive(Debug, Clone, Default)]
pub struct BridgeTick {
    pub stamp: f64,
    /// Odometry and TF of the ego (`ego_odom_topic`, `/vesc/odom`, `map -> base_link`).
    pub ego: AgentObs,
    /// Whether to send the TF `map -> base_link` from `ego` on this tick.
    pub publish_ego_tf: bool,
    /// `range_max` of the scans in this tick.
    pub scan_range_max: f64,
    /// Commanded steering for the ego's wheel TF.
    pub ego_steer: f64,
    /// Opponent state, when the node publishes opponent odometry (`has_opp`).
    pub opp: Option<AgentObs>,
    pub opp_steer: f64,
    /// Opponent pose for the `map -> opp/base_link` TF. `None` with an external opponent.
    pub opp_tf: Option<AgentObs>,
    pub ego_scan: Option<Vec<f64>>,
    pub opp_scan: Option<Vec<f64>>,
    pub map: Option<GridOut>,
    pub events: Vec<BridgeEvent>,
    pub ego_collision: bool,
}

#[derive(Debug, Deserialize)]
struct MapMeta {
    image: String,
    resolution: f64,
    origin: Vec<f64>,
}

pub struct GymBridge {
    pub params: BridgeParams,
    sim: Simulator,
    engine: Option<RaycastEngine>,
    scan_rng: ChaCha8Rng,
    scan_noise: Option<Normal<f64>>,
    pub has_opp: bool,
    external_opp: bool,
    obs: [AgentObs; 2],
    wall_flag: bool,
    ego_pose_pub: AgentObs,
    opp_pose_pub: AgentObs,
    ego_requested_speed: f64,
    ego_steer: f64,
    opp_requested_speed: f64,
    opp_steer: f64,
    opp_max_speed: f64,
    pub ego_collision: bool,
    pub ego_lidar_on: bool,
    pub opp_lidar_on: bool,
    ego_half: f64,
    opp_center_offset: f64,
    dyn_obs: Vec<(f64, f64, f64)>,
    stat_obs: Vec<(f64, f64, f64)>,
    raceline: Option<Vec<[f64; 3]>>,
    collision_ticks: u32,
    /// `respawn_after_wall_crash`: stopped ticks since the last wall collision (None = not armed).
    wall_stuck_ticks: Option<u32>,
    /// `respawn_after_wall_crash`: recent respawn stamps (loop guard) and the current stamp.
    respawn_times: Vec<f64>,
    now: f64,
    wall_hit_latch: bool,
    opp_hit_latch: bool,
    opp_collision_now: bool,
    // Obstacle system (map rendering, overlay input).
    static_obstacles: Vec<(f64, f64, f64)>,
    dynamic_obstacle: Option<StateMarker>,
    map_needs_update: bool,
    base_map: GreyImage,
    current_map: GreyImage,
    map_resolution: f64,
    map_origin: (f64, f64),
    pub scan_decim: u32,
    scan_tick: u32,
    pub effective_scan_hz: f64,
    ego_scan: Vec<f64>,
    opp_scan: Vec<f64>,
    pending_initial_map: bool,
}

impl GymBridge {
    /// `yaml_path` is the map's `.yaml`.
    pub fn new(params: BridgeParams, yaml_path: &Path) -> Result<Self, BridgeError> {
        if params.num_agent < 1 || params.num_agent > 2 {
            return Err(BridgeError::NumAgents(params.num_agent));
        }
        let map = Arc::new(GridMap::load(yaml_path, Some(&params.map_img_ext))?);
        let cfg = SimulatorConfig {
            params: params.vehicle,
            num_agents: 2,
            seed: params.seed,
            time_step: 1.0 / params.sim_step_hz,
            num_beams: params.scan_beams,
            fov: params.scan_fov,
            scan_noise_std: params.gym_scan_noise_std,
            ..Default::default()
        };
        let mut sim = Simulator::new(cfg, map);
        let external_opp = params.use_external_opponent;
        let has_opp = params.num_agent == 2 && !external_opp;
        let init_opp = if has_opp {
            [params.sx1, params.sy1, params.stheta1]
        } else {
            OPP_PARK_POSE
        };
        sim.reset(&[[params.sx, params.sy, params.stheta], init_opp]);

        // _load_base_map.
        let text = std::fs::read_to_string(yaml_path)
            .map_err(|e| BridgeError::Io(yaml_path.display().to_string(), e))?;
        let meta: MapMeta = serde_yaml::from_str(&text)?;
        if meta.origin.len() < 2 {
            return Err(BridgeError::BadOrigin);
        }
        let img = image::open(yaml_path.with_file_name(&meta.image))?.into_luma8();
        let base_map = GreyImage {
            width: img.width() as usize,
            height: img.height() as usize,
            data: img.into_raw(),
        };

        // _init_raycaster. The original falls back to the gym scan when the build fails.
        let engine = if params.use_raycaster {
            load_map_yaml(yaml_path)
                .and_then(|m| RaycastEngine::new(&m, params.raycaster_max_range))
                .ok()
        } else {
            None
        };
        let scan_noise = (params.raycaster_scan_noise_std > 0.0)
            .then(|| Normal::new(0.0, params.raycaster_scan_noise_std).ok())
            .flatten();
        let scan_decim = ((params.sim_step_hz / params.scan_hz).round() as u32).max(1);
        let mut me = Self {
            sim,
            engine,
            scan_rng: ChaCha8Rng::seed_from_u64(params.seed.wrapping_add(7)),
            scan_noise,
            has_opp,
            external_opp,
            obs: [AgentObs::default(); 2],
            wall_flag: false,
            ego_pose_pub: AgentObs {
                x: params.sx,
                y: params.sy,
                theta: params.stheta,
                ..Default::default()
            },
            opp_pose_pub: AgentObs {
                x: params.sx1,
                y: params.sy1,
                theta: params.stheta1,
                ..Default::default()
            },
            ego_requested_speed: 0.0,
            ego_steer: 0.0,
            opp_requested_speed: 0.0,
            opp_steer: 0.0,
            opp_max_speed: params.vehicle.v_max,
            ego_collision: false,
            ego_lidar_on: true,
            opp_lidar_on: true,
            ego_half: 0.5 * params.vehicle.length,
            opp_center_offset: 0.5 * (params.vehicle.lf + params.vehicle.lr),
            dyn_obs: Vec::new(),
            stat_obs: Vec::new(),
            raceline: None,
            collision_ticks: 0,
            wall_stuck_ticks: None,
            respawn_times: Vec::new(),
            now: 0.0,
            wall_hit_latch: false,
            opp_hit_latch: false,
            opp_collision_now: false,
            static_obstacles: Vec::new(),
            dynamic_obstacle: None,
            map_needs_update: false,
            current_map: base_map.clone(),
            base_map,
            map_resolution: meta.resolution,
            map_origin: (meta.origin[0], meta.origin[1]),
            scan_decim,
            scan_tick: 0,
            effective_scan_hz: params.sim_step_hz / scan_decim as f64,
            ego_scan: Vec::new(),
            opp_scan: Vec::new(),
            pending_initial_map: true,
            params,
        };
        me.read_obs();
        me.ego_scan = me.sim.observation().scans[0].clone();
        me.opp_scan = me.sim.observation().scans[1].clone();
        Ok(me)
    }

    pub fn simulator(&self) -> &Simulator {
        &self.sim
    }

    fn read_obs(&mut self) {
        for (o, a) in self.obs.iter_mut().zip(&self.sim.agents) {
            *o = AgentObs {
                x: a.state[0],
                y: a.state[1],
                theta: a.state[4],
                vx: a.state[3],
                vy: 0.0,
                yaw_rate: a.state[5],
            };
        }
        self.wall_flag = self.sim.observation().collisions[0];
    }

    // ===== Callbacks =====

    pub fn drive_cb(&mut self, speed: f64, steering_angle: f64) {
        self.ego_requested_speed = speed;
        self.ego_steer = steering_angle;
    }

    pub fn opp_drive_cb(&mut self, speed: f64, steering_angle: f64) {
        self.opp_requested_speed = speed;
        self.opp_steer = steering_angle;
    }

    fn opp_reset_pose(&self) -> [f64; 3] {
        if self.has_opp {
            [self.obs[1].x, self.obs[1].y, self.obs[1].theta]
        } else {
            OPP_PARK_POSE
        }
    }

    /// `/initialpose` (`/sim/initialpose` under the launch file).
    pub fn ego_reset_cb(&mut self, x: f64, y: f64, yaw: f64) {
        let opp = self.opp_reset_pose();
        self.sim.reset(&[[x, y, yaw], opp]);
        self.read_obs();
    }

    /// `/goal_pose`: spawn or move the opponent without touching the ego.
    pub fn opp_reset_cb(&mut self, x: f64, y: f64, yaw: f64) {
        self.place_opponent(x, y, yaw);
        self.has_opp = true;
    }

    fn place_opponent(&mut self, x: f64, y: f64, theta: f64) {
        let agent = &mut self.sim.agents[1];
        agent.state = [0.0; 7];
        agent.state[0] = x;
        agent.state[1] = y;
        agent.state[4] = theta;
        agent.in_collision = false;
        self.opp_pose_pub.x = x;
        self.opp_pose_pub.y = y;
        self.opp_pose_pub.theta = theta;
        self.opp_requested_speed = 0.0;
        self.opp_steer = 0.0;
    }

    /// `/sim/remove_opponent`.
    pub fn remove_opponent_cb(&mut self) {
        if !self.has_opp {
            return;
        }
        self.has_opp = false;
        self.place_opponent(OPP_PARK_POSE[0], OPP_PARK_POSE[1], OPP_PARK_POSE[2]);
    }

    /// `/sim/opp_speed_delta`.
    pub fn opp_speed_delta_cb(&mut self, delta: f64) {
        if !self.has_opp {
            return;
        }
        self.opp_requested_speed =
            np_clip(self.opp_requested_speed + delta, 0.0, self.opp_max_speed);
    }

    /// `/sim/ego_lidar_enable`.
    pub fn ego_lidar_cb(&mut self, on: bool) {
        self.ego_lidar_on = on;
    }

    /// `/sim/opp_lidar_enable`.
    pub fn opp_lidar_cb(&mut self, on: bool) {
        self.opp_lidar_on = on;
    }

    /// `/cmd_vel`, only subscribed with `kb_teleop`.
    pub fn teleop_cb(&mut self, linear_x: f64, angular_z: f64) {
        self.ego_requested_speed = linear_x;
        self.ego_steer = if angular_z > 0.0 {
            0.3
        } else if angular_z < 0.0 {
            -0.3
        } else {
            0.0
        };
    }

    /// `/global_waypoints`.
    pub fn raceline_cb(&mut self, wpnts: &[Wpnt]) {
        if wpnts.len() >= 3 {
            self.raceline = Some(wpnts.iter().map(|w| [w.x_m, w.y_m, w.psi_rad]).collect());
        }
    }

    /// `/sim/dynamic_obstacles` (ego collision check).
    pub fn dyn_obs_cb(&mut self, obstacles: &[Obstacle]) {
        self.dyn_obs = obstacles
            .iter()
            .map(|o| (o.x_m, o.y_m, 0.5 * o.size))
            .collect();
    }

    /// `/sim/static_obstacles` (ego collision check).
    pub fn stat_obs_cb(&mut self, obstacles: &[Obstacle]) {
        self.stat_obs = obstacles
            .iter()
            .map(|o| (o.x_m, o.y_m, 0.5 * o.size))
            .collect();
    }

    /// `/static_obstacles`: overlay obstacles and map rendering input.
    pub fn static_obstacles_cb(&mut self, markers: &[StateMarker]) {
        let mut out = Vec::new();
        for m in markers {
            match m.action {
                MarkerAction::DeleteAll => {
                    out.clear();
                    break;
                }
                MarkerAction::Add => {
                    let radius = if m.scale_x > 0.0 {
                        m.scale_x / 2.0
                    } else {
                        0.25
                    };
                    out.push((m.x, m.y, radius));
                }
                MarkerAction::Delete => {}
            }
        }
        self.static_obstacles = out;
        self.map_needs_update = true;
    }

    /// `/dynamic_obstacle_state`.
    pub fn dynamic_obstacle_cb(&mut self, marker: &StateMarker) {
        self.dynamic_obstacle = match marker.action {
            MarkerAction::Delete | MarkerAction::DeleteAll => None,
            MarkerAction::Add => Some(*marker),
        };
        self.map_needs_update = true;
    }

    // ===== Map =====

    fn meters_to_pixels(&self, x: f64, y: f64) -> (i64, i64) {
        let px = ((x - self.map_origin.0) / self.map_resolution) as i64;
        let py = ((y - self.map_origin.1) / self.map_resolution) as i64;
        (px, self.base_map.height as i64 - py)
    }

    /// `_render_obstacles_on_map`.
    pub fn render_obstacles_on_map(&mut self) {
        self.current_map.data.clone_from(&self.base_map.data);
        let res = self.map_resolution;
        for i in 0..self.static_obstacles.len() {
            let (x, y, r) = self.static_obstacles[i];
            let (cx, cy) = self.meters_to_pixels(x, y);
            let half = py_round(r / res).max(1);
            self.current_map
                .fill_rect(cx - half, cy - half, cx + half - 1, cy + half - 1, 0);
        }
        if let Some(dyn_obs) = self.dynamic_obstacle {
            let heading = 2.0 * dyn_obs.qz.atan2(dyn_obs.qw);
            let (cx, mut cy) = self.meters_to_pixels(dyn_obs.x, dyn_obs.y);
            if self.params.fix_obstacle_row {
                cy -= 1;
            }
            let half_l = (dyn_obs.scale_x / res).trunc() / 2.0;
            let half_w = (dyn_obs.scale_y / res).trunc() / 2.0;
            let local = [
                [-half_w, -half_l],
                [-half_w, half_l],
                [half_w, half_l],
                [half_w, -half_l],
            ];
            let (sin_h, cos_h) = (heading - std::f64::consts::FRAC_PI_2).sin_cos();
            let corners: Vec<(i64, i64)> = local
                .iter()
                .map(|l| {
                    (
                        (cos_h * l[0] + sin_h * l[1] + cx as f64) as i64,
                        (-sin_h * l[0] + cos_h * l[1] + cy as f64) as i64,
                    )
                })
                .collect();
            self.current_map.fill_poly(&corners, 0);
        }
    }

    /// The image `_render_obstacles_on_map` produced, top row first.
    pub fn current_map(&self) -> &GreyImage {
        &self.current_map
    }

    /// `_publish_occupancy_grid`'s data.
    pub fn occupancy_grid(&self) -> GridOut {
        let (w, h) = (self.current_map.width, self.current_map.height);
        let mut data = Vec::with_capacity(w * h);
        for row in self.current_map.data.chunks_exact(w).rev() {
            data.extend(row.iter().map(|&v| if v < 128 { 100i8 } else { 0 }));
        }
        GridOut {
            width: w,
            height: h,
            resolution: self.map_resolution,
            origin: self.map_origin,
            data,
        }
    }

    /// `_update_gym_map`: returns the map to publish.
    fn update_gym_map(&mut self) -> GridOut {
        self.render_obstacles_on_map();
        self.map_needs_update = false;
        if !(self.params.use_raycaster && self.engine.is_some()) {
            let (w, h) = (self.current_map.width, self.current_map.height);
            let mut grey = Vec::with_capacity(w * h);
            for row in self.current_map.data.chunks_exact(w).rev() {
                grey.extend_from_slice(row);
            }
            let (ox, oy) = self.map_origin;
            if let Ok(m) = GridMap::from_grey(&grey, w, h, self.map_resolution, ox, oy, 0.0) {
                self.sim.set_map(Arc::new(m));
            }
        }
        self.occupancy_grid()
    }

    // ===== Physics tick =====

    /// `drive_timer_callback` (`sim_step_hz`). `stamp` is the clock reading for the messages.
    pub fn step(&mut self, stamp: f64) -> BridgeTick {
        self.now = stamp;
        let mut tick = BridgeTick {
            stamp,
            ..Default::default()
        };
        if self.pending_initial_map {
            self.pending_initial_map = false;
            tick.map = Some(self.occupancy_grid());
        }
        if self.map_needs_update {
            tick.map = Some(self.update_gym_map());
        }
        let ego_speed = if self.ego_collision {
            0.0
        } else {
            self.ego_requested_speed
        };
        let opp_act = if self.has_opp {
            [self.opp_steer, self.opp_requested_speed]
        } else {
            [0.0, 0.0]
        };
        self.sim.step(&[[self.ego_steer, ego_speed], opp_act]);
        self.read_obs();
        self.update_state();
        self.check_collision(&mut tick.events);
        self.report_collisions(&mut tick.events);
        if self.params.respawn_after_wall_crash {
            self.wall_crash_recovery(&mut tick.events);
        }

        tick.ego = self.ego_pose_pub;
        tick.publish_ego_tf = !self.params.fix_publish_tf || self.params.publish_tf;
        tick.scan_range_max = self.scan_range_max();
        tick.ego_steer = self.ego_steer;
        tick.ego_collision = self.ego_collision;
        if self.has_opp {
            tick.opp = Some(self.opp_pose_pub);
        }
        tick.opp_steer = self.opp_steer;
        if !self.external_opp {
            tick.opp_tf = Some(self.opp_pose_pub);
        }

        self.scan_tick += 1;
        if self.scan_tick >= self.scan_decim {
            self.scan_tick = 0;
            self.update_scans();
            if self.ego_lidar_on {
                tick.ego_scan = Some(self.ego_scan.clone());
            }
            if self.has_opp && self.opp_lidar_on {
                tick.opp_scan = Some(self.opp_scan.clone());
            }
        }
        tick
    }

    /// `scan.range_max`: 30 m in the original. With `fix_scan_range_max` and the raycaster on, its
    /// range, so a consumer does not treat 10 to 30 m as measurable.
    pub fn scan_range_max(&self) -> f64 {
        if self.params.fix_scan_range_max && self.engine.is_some() {
            self.params.raycaster_max_range
        } else {
            30.0
        }
    }

    fn update_state(&mut self) {
        // Opponent speeds only follow while it exists; its pose always does.
        let o = self.obs[1];
        self.opp_pose_pub.x = o.x;
        self.opp_pose_pub.y = o.y;
        self.opp_pose_pub.theta = o.theta;
        if self.has_opp {
            self.opp_pose_pub.vx = o.vx;
            self.opp_pose_pub.vy = o.vy;
            self.opp_pose_pub.yaw_rate = o.yaw_rate;
        }
        self.ego_pose_pub = self.obs[0];
    }

    /// `_check_collision`: ego centre against the virtual obstacles, circle model.
    fn check_collision(&mut self, events: &mut Vec<BridgeEvent>) {
        let (ex, ey) = (self.obs[0].x, self.obs[0].y);
        let half = self.ego_half;
        let near = |list: &[(f64, f64, f64)]| {
            list.iter()
                .any(|&(x, y, h)| (ex - x).hypot(ey - y) < half + h)
        };
        let opp_hit = near(&self.dyn_obs);
        let stat_hit = near(&self.stat_obs);
        self.opp_collision_now = opp_hit;
        let mut hit = opp_hit || stat_hit;
        if hit {
            self.sim.agents[0].state[3] = 0.0;
            self.ego_requested_speed = 0.0;
            if !self.ego_collision {
                events.push(BridgeEvent::VirtualObstacleStop);
            }
            self.collision_ticks += 1;
            if self.collision_ticks > RESPAWN_TICKS && self.raceline.is_some() {
                if self.params.respawn_after_wall_crash {
                    self.respawn_clear(ex, ey, events);
                } else {
                    self.respawn_on_raceline(ex, ey, events);
                }
                self.collision_ticks = 0;
                hit = false;
            }
        } else {
            self.collision_ticks = 0;
        }
        self.ego_collision = hit;
    }

    fn report_collisions(&mut self, events: &mut Vec<BridgeEvent>) {
        let wall = self.wall_flag;
        if wall && !self.wall_hit_latch {
            events.push(BridgeEvent::WallCollision);
        }
        self.wall_hit_latch = wall;
        if self.opp_collision_now && !self.opp_hit_latch {
            events.push(BridgeEvent::OpponentCollision);
        }
        self.opp_hit_latch = self.opp_collision_now;
    }

    /// Opt-in recovery from a wall crash: armed by a wall collision; counts ticks with the
    /// ego (nearly) stopped; disarmed once it drives again. After `RESPAWN_TICKS` stopped
    /// ticks the ego is respawned on the raceline and an opponent within 4 m of that point is
    /// moved 8 m further along the raceline.
    fn wall_crash_recovery(&mut self, events: &mut Vec<BridgeEvent>) {
        if events.contains(&BridgeEvent::WallCollision) {
            self.wall_stuck_ticks = Some(0);
        }
        let Some(n) = self.wall_stuck_ticks else {
            return;
        };
        let v = self.obs[0].vx.abs();
        if v > 0.5 {
            self.wall_stuck_ticks = None;
            return;
        }
        let n = if v < 0.1 { n + 1 } else { n };
        self.wall_stuck_ticks = Some(n);
        if n <= RESPAWN_TICKS || self.raceline.is_none() {
            return;
        }
        self.wall_stuck_ticks = None;
        let (ex, ey) = (self.obs[0].x, self.obs[0].y);
        self.respawn_clear(ex, ey, events);
    }

    /// Opt-in respawn: on a raceline point clear of every obstacle (dynamic, static, the
    /// internal opponent) by car length + 0.5 m, preferring ≥ 3 m behind the blocking one; if
    /// there is none within 20 m, the nearest point and the opponent is moved ahead. More than
    /// 3 respawns in 30 s escalate: the opponent is moved ahead and `RespawnLoop` reported.
    fn respawn_clear(&mut self, ex: f64, ey: f64, events: &mut Vec<BridgeEvent>) {
        let now = self.now;
        self.respawn_times.retain(|t| now - t < 30.0);
        self.respawn_times.push(now);
        let looped = self.respawn_times.len() > 3;
        let Some(rl) = self.raceline.clone() else {
            return;
        };
        let Some(i) = nearest_point(ex, ey, rl.iter().map(|p| [p[0], p[1]])) else {
            return;
        };
        let mut obstacles: Vec<(f64, f64, f64)> = self
            .dyn_obs
            .iter()
            .chain(self.stat_obs.iter())
            .cloned()
            .collect();
        if self.has_opp {
            obstacles.push((self.obs[1].x, self.obs[1].y, self.ego_half));
        }
        let need = 2.0 * self.ego_half + 0.5;
        let clear = |p: &[f64; 3]| {
            obstacles
                .iter()
                .all(|&(x, y, r)| (p[0] - x).hypot(p[1] - y) > need + r)
        };
        let mut pick = clear(&rl[i]).then_some(i);
        if pick.is_none() {
            let (mut j, mut d) = (i, 0.0);
            while d < 20.0 {
                let k = (j + rl.len() - 1) % rl.len();
                d += (rl[k][0] - rl[j][0]).hypot(rl[k][1] - rl[j][1]);
                j = k;
                if d >= 3.0 && clear(&rl[j]) {
                    pick = Some(j);
                    break;
                }
            }
        }
        let target = rl[pick.unwrap_or(i)];
        let opp = self.opp_reset_pose();
        self.sim.reset(&[target, opp]);
        self.read_obs();
        self.ego_requested_speed = 0.0;
        events.push(BridgeEvent::Respawn {
            x: target[0],
            y: target[1],
        });
        if pick.is_none() || looped {
            self.clear_opponent_after_respawn(events, if looped { 15.0 } else { 4.0 });
        }
        if looped {
            events.push(BridgeEvent::RespawnLoop);
            self.respawn_times.clear();
        }
    }

    /// Opt-in: an opponent within `radius` of the ego's respawn point is moved 8 m further along
    /// the raceline. Without this, a respawn next to a stopped opponent re-triggers the
    /// contact at once and the ego respawns in a loop.
    fn clear_opponent_after_respawn(&mut self, events: &mut Vec<BridgeEvent>, radius: f64) {
        let (rx, ry) = (self.obs[0].x, self.obs[0].y);
        let Some(rl) = &self.raceline else { return };
        let Some(i) = nearest_point(rx, ry, rl.iter().map(|p| [p[0], p[1]])) else {
            return;
        };
        // Opponent positions: the internal agent, or the external one's obstacle circle.
        let opp: Option<(f64, f64)> = if self.has_opp {
            Some((self.obs[1].x, self.obs[1].y))
        } else {
            self.dyn_obs.first().map(|o| (o.0, o.1))
        };
        let Some((ox, oy)) = opp else { return };
        if (ox - rx).hypot(oy - ry) > radius {
            return;
        }
        let (mut j, mut d) = (i, 0.0);
        while d < 8.0 {
            let k = (j + 1) % rl.len();
            d += (rl[k][0] - rl[j][0]).hypot(rl[k][1] - rl[j][1]);
            j = k;
            if j == i {
                break;
            }
        }
        let p = rl[j];
        if self.has_opp {
            self.place_opponent(p[0], p[1], p[2]);
        } else {
            // The external opponent moves on `/goal_pose`; drop its stale circle so the ego
            // is not stopped again before the new position arrives.
            self.dyn_obs.clear();
            events.push(BridgeEvent::MoveOpponent {
                x: p[0],
                y: p[1],
                yaw: p[2],
            });
        }
    }

    /// `_respawn_on_raceline`. `env.reset` resets every agent: an opponent keeps its pose but loses
    /// its speed, as in the original.
    fn respawn_on_raceline(&mut self, ex: f64, ey: f64, events: &mut Vec<BridgeEvent>) {
        let Some(rl) = &self.raceline else {
            return;
        };
        // argmin of the squared distance, the same index as the distance's.
        let Some(i) = nearest_point(ex, ey, rl.iter().map(|p| [p[0], p[1]])) else {
            return;
        };
        let target = rl[i];
        let opp = self.opp_reset_pose();
        self.sim.reset(&[target, opp]);
        self.read_obs();
        self.ego_requested_speed = 0.0;
        events.push(BridgeEvent::Respawn {
            x: target[0],
            y: target[1],
        });
    }

    fn lidar_pose(&self, agent: usize) -> [f64; 3] {
        let o = self.obs[agent];
        let d = self.params.scan_distance_to_base_link;
        [o.x + d * o.theta.cos(), o.y + d * o.theta.sin(), o.theta]
    }

    fn update_scans(&mut self) {
        if self.ego_lidar_on {
            if self.engine.is_some() {
                let other = self.has_opp.then_some(1);
                let mut buf = std::mem::take(&mut self.ego_scan);
                self.raycast_scan(0, other, &mut buf);
                self.ego_scan = buf;
            } else {
                self.ego_scan.clone_from(&self.sim.observation().scans[0]);
            }
        }
        if self.has_opp && self.opp_lidar_on {
            if self.engine.is_some() {
                let mut buf = std::mem::take(&mut self.opp_scan);
                self.raycast_scan(1, Some(0), &mut buf);
                self.opp_scan = buf;
            } else {
                self.opp_scan.clone_from(&self.sim.observation().scans[1]);
            }
        }
    }

    /// `_raycast_scan`: static map, other car, static obstacles, noise.
    fn raycast_scan(&mut self, agent: usize, other: Option<usize>, out: &mut Vec<f64>) {
        let res = self.map_resolution;
        let obstacles: Vec<[f64; 3]> = self
            .static_obstacles
            .iter()
            .map(|&(x, y, r)| [x, y, py_round(r / res).max(1) as f64 * res])
            .collect();
        let opp: Vec<[f64; 3]> = other
            .map(|o| {
                let ob = self.obs[o];
                let c = self.opp_center_offset;
                [
                    ob.x + c * ob.theta.cos(),
                    ob.y + c * ob.theta.sin(),
                    ob.theta,
                ]
            })
            .into_iter()
            .collect();
        let pose = self.lidar_pose(agent);
        let req = ScanRequest {
            num_beams: self.params.scan_beams,
            fov: self.params.scan_fov,
            max_range: None,
            miss: self.params.raycaster_nan_on_miss.then_some(f64::NAN),
        };
        let dynamic: Vec<([f64; 3], f64, f64)> = self
            .dynamic_obstacle
            .filter(|_| self.params.fix_dynamic_obstacle_lidar)
            .map(|m| ([m.x, m.y, 2.0 * m.qz.atan2(m.qw)], m.scale_x, m.scale_y))
            .into_iter()
            .collect();
        if let Some(engine) = self.engine.as_mut() {
            engine.scan_with_boxes_into(pose, &req, &opp, (0.58, 0.31), &obstacles, &dynamic, out);
        }
        if let Some(noise) = &self.scan_noise {
            for r in out.iter_mut() {
                *r += noise.sample(&mut self.scan_rng);
            }
        }
    }
}

/// Python's `round(x)` to an integer: halves to even.
fn py_round(x: f64) -> i64 {
    let r = x.round();
    if (x - x.trunc()).abs() == 0.5 && (r as i64) % 2 != 0 {
        (r - x.signum()) as i64
    } else {
        r as i64
    }
}
