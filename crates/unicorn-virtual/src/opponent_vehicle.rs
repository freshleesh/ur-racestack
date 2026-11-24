//! `OpponentVehicle` (`virtual_perception/opponent_vehicle.py`): a kinematic opponent independent
//! of any physics engine, with its own lidar.

use unicorn_core::msgs::{Obstacle, Odom};
use unicorn_pf::raycaster::{ObstacleSquare, RaycastEngine, ScanRequest};

const PARK: [f64; 3] = [1000.0, 1000.0, 0.0];

#[derive(Debug, Clone)]
pub struct OpponentVehicleParams {
    pub map_path: String,
    pub ego_odom_topic: String,
    pub opp_drive_topic: String,
    pub opp_scan_topic: String,
    pub opp_odom_topic: String,
    pub opp_frame: String,
    pub opp_laser_frame: String,
    pub wheelbase: f64,
    pub length: f64,
    pub width: f64,
    pub box_size: f64,
    pub dynamic_obstacles_topic: String,
    pub opp_lidar_default_on: bool,
    pub scan_beams: usize,
    pub scan_fov: f64,
    pub max_range: f64,
    pub scan_distance_to_base_link: f64,
    pub rate_hz: f64,
    pub start_with_opp: bool,
}

impl Default for OpponentVehicleParams {
    fn default() -> Self {
        Self {
            map_path: String::new(),
            ego_odom_topic: "/car_state/odom".into(),
            opp_drive_topic: "/opp_drive".into(),
            opp_scan_topic: "/opp_scan".into(),
            opp_odom_topic: "/opp_racecar/odom".into(),
            opp_frame: "opp_racecar/base_link".into(),
            opp_laser_frame: "opp_racecar/laser".into(),
            wheelbase: 0.33,
            length: 0.58,
            width: 0.31,
            box_size: 0.2,
            dynamic_obstacles_topic: "/sim/dynamic_obstacles".into(),
            opp_lidar_default_on: true,
            scan_beams: 1080,
            scan_fov: 4.7,
            max_range: 10.0,
            scan_distance_to_base_link: 0.27,
            rate_hz: 40.0,
            start_with_opp: false,
        }
    }
}

/// What one tick publishes.
#[derive(Debug, Clone, PartialEq)]
pub struct OpponentTick {
    /// `/sim/dynamic_obstacles`; empty while no opponent exists.
    pub obstacles: Vec<Obstacle>,
    /// `<opp>/odom` and the TF `map -> <opp_frame>`, when an opponent exists.
    pub odom: Option<Odom>,
    /// Steering for the front wheel TFs, when an opponent exists.
    pub wheel_steer: Option<f64>,
    /// `/opp_scan`, when the engine exists, an opponent exists, and its lidar is on.
    pub scan: Option<Vec<f32>>,
}

pub struct OpponentVehicle {
    pub params: OpponentVehicleParams,
    pub has_opp: bool,
    pub x: f64,
    pub y: f64,
    pub th: f64,
    pub v: f64,
    pub cmd_speed: f64,
    pub cmd_steer: f64,
    pub ego_pose: Option<[f64; 3]>,
    pub in_collision: bool,
    pub static_obs: Vec<ObstacleSquare>,
    pub opp_scan_on: bool,
    pub dt: f64,
    engine: Option<RaycastEngine>,
    buf: Vec<f64>,
}

impl OpponentVehicle {
    /// `engine` is the opponent's own `RaycastEngine('rm', max_range_m=max_range)`; `None` disables
    /// its lidar, as a missing map does in the original.
    pub fn new(params: OpponentVehicleParams, engine: Option<RaycastEngine>) -> Self {
        Self {
            has_opp: params.start_with_opp,
            x: PARK[0],
            y: PARK[1],
            th: PARK[2],
            v: 0.0,
            cmd_speed: 0.0,
            cmd_steer: 0.0,
            ego_pose: None,
            in_collision: false,
            static_obs: Vec::new(),
            opp_scan_on: params.opp_lidar_default_on,
            dt: 1.0 / params.rate_hz,
            engine,
            buf: Vec::new(),
            params,
        }
    }

    pub fn drive_cb(&mut self, speed: f64, steering_angle: f64) {
        self.cmd_speed = speed;
        self.cmd_steer = steering_angle;
    }

    pub fn ego_cb(&mut self, pose: [f64; 3]) {
        self.ego_pose = Some(pose);
    }

    /// `/goal_pose`: spawn or relocate.
    pub fn spawn_cb(&mut self, x: f64, y: f64, yaw: f64) {
        self.x = x;
        self.y = y;
        self.th = yaw;
        self.v = 0.0;
        self.cmd_speed = 0.0;
        self.cmd_steer = 0.0;
        self.has_opp = true;
    }

    /// `/sim/remove_opponent`.
    pub fn remove_cb(&mut self) {
        if !self.has_opp {
            return;
        }
        self.has_opp = false;
        self.x = PARK[0];
        self.y = PARK[1];
        self.th = PARK[2];
        self.v = 0.0;
    }

    /// `/sim/opp_lidar_enable`.
    pub fn lidar_cb(&mut self, data: bool) {
        self.opp_scan_on = data;
    }

    /// `/sim/static_obstacles`.
    pub fn static_cb(&mut self, obstacles: &[Obstacle]) {
        self.static_obs = obstacles
            .iter()
            .map(|o| {
                let size = if o.size > 0.05 { o.size } else { 0.05 };
                [o.x_m, o.y_m, 0.5 * size]
            })
            .collect();
    }

    /// `_opp_collides`: circle against circle.
    pub fn opp_collides(&self, x: f64, y: f64) -> bool {
        let half = 0.5 * self.params.length;
        for s in &self.static_obs {
            if (x - s[0]).hypot(y - s[1]) < half + s[2] {
                return true;
            }
        }
        if let Some(e) = self.ego_pose {
            if (x - e[0]).hypot(y - e[1]) < half + 0.5 * self.params.length {
                return true;
            }
        }
        false
    }

    /// `_loop`.
    pub fn step(&mut self, stamp: f64) -> OpponentTick {
        if self.has_opp {
            self.v = self.cmd_speed;
            let nx = self.x + self.v * self.th.cos() * self.dt;
            let ny = self.y + self.v * self.th.sin() * self.dt;
            let nth = self.th + self.v / self.params.wheelbase * self.cmd_steer.tan() * self.dt;
            if self.opp_collides(nx, ny) {
                self.v = 0.0;
                self.in_collision = true;
            } else {
                self.x = nx;
                self.y = ny;
                self.th = nth;
                self.in_collision = false;
            }
        }
        OpponentTick {
            obstacles: if self.has_opp {
                vec![self.obstacle()]
            } else {
                Vec::new()
            },
            odom: self.has_opp.then_some(Odom {
                stamp,
                x: self.x,
                y: self.y,
                yaw: self.th,
                vx: self.v,
                vy: 0.0,
                yaw_rate: 0.0,
            }),
            wheel_steer: self.has_opp.then_some(self.cmd_steer),
            scan: self.opp_scan(),
        }
    }

    fn obstacle(&self) -> Obstacle {
        Obstacle {
            id: 1,
            x_m: self.x,
            y_m: self.y,
            theta: self.th,
            size: self.params.box_size,
            vs: self.v,
            is_static: false,
            is_visible: true,
            ..Default::default()
        }
    }

    fn opp_scan(&mut self) -> Option<Vec<f32>> {
        if !(self.has_opp && self.opp_scan_on) {
            return None;
        }
        let engine = self.engine.as_mut()?;
        let d = self.params.scan_distance_to_base_link;
        let pose = [
            self.x + d * self.th.cos(),
            self.y + d * self.th.sin(),
            self.th,
        ];
        let boxes: Vec<[f64; 3]> = self.ego_pose.into_iter().collect();
        let req = ScanRequest {
            num_beams: self.params.scan_beams,
            fov: self.params.scan_fov,
            max_range: None,
            miss: None,
        };
        let size = (self.params.box_size, self.params.box_size);
        engine.scan_with_dynamics_into(pose, &req, &boxes, size, &self.static_obs, &mut self.buf);
        Some(self.buf.iter().map(|&r| r as f32).collect())
    }
}
