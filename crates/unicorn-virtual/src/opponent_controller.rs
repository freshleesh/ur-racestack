//! `OpponentController` (`virtual_perception/opponent_controller.py`).

use crate::follow_the_gap::FollowTheGap;
use std::path::Path;
use unicorn_core::math::{np_argmin, np_clip};
use unicorn_core::msgs::Odom;
use unicorn_core::{GlobalWaypoints, Wpnt};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Manual,
    Path,
    Ftg,
    /// A `mode` parameter other than the three known ones: the loop publishes nothing.
    Other,
}

impl Mode {
    pub fn parse(s: &str) -> Self {
        match s {
            "manual" => Self::Manual,
            "path" => Self::Path,
            "ftg" => Self::Ftg,
            _ => Self::Other,
        }
    }
}

/// Parameters under their original names.
#[derive(Debug, Clone)]
pub struct OpponentControllerParams {
    pub opp_scan_topic: String,
    pub opp_odom_topic: String,
    pub opp_drive_topic: String,
    pub global_wpnts_topic: String,
    pub map_path: String,
    pub centerline_csv: String,
    pub mode: String,
    pub max_speed: f64,
    pub wheelbase: f64,
    pub lookahead: f64,
    pub track_width: f64,
    pub teleop_steer_gain: f64,
    pub ftg_safety_radius: usize,
    pub ftg_max_lidar_dist: f64,
    pub ftg_range_offset: usize,
}

impl Default for OpponentControllerParams {
    fn default() -> Self {
        Self {
            opp_scan_topic: "/opp_scan".into(),
            opp_odom_topic: "/opp_racecar/odom".into(),
            opp_drive_topic: "/opp_drive".into(),
            global_wpnts_topic: "/global_waypoints".into(),
            map_path: String::new(),
            centerline_csv: "centerline.csv".into(),
            mode: "manual".into(),
            max_speed: 2.0,
            wheelbase: 0.33,
            lookahead: 1.2,
            track_width: 2.0,
            teleop_steer_gain: 1.0,
            ftg_safety_radius: 30,
            ftg_max_lidar_dist: 10.0,
            ftg_range_offset: 0,
        }
    }
}

#[derive(Debug, Clone)]
struct ScanData {
    ranges: Vec<f64>,
    angle_min: f64,
    angle_increment: f64,
}

#[derive(Debug, Clone)]
pub struct OpponentController {
    params: OpponentControllerParams,
    pub mode: Mode,
    pub max_speed: f64,
    /// `(x, y)` of the followed path.
    pub path_pts: Option<Vec<[f64; 2]>>,
    /// Speed per path point; `None` cruises at `max_speed`.
    pub path_speeds: Option<Vec<f64>>,
    ftg: FollowTheGap,
    scan: Option<ScanData>,
    odom: Option<Odom>,
    teleop: Option<(f64, f64)>,
}

impl OpponentController {
    pub fn new(params: OpponentControllerParams) -> Self {
        let ftg = FollowTheGap::new(
            params.ftg_safety_radius,
            params.ftg_max_lidar_dist,
            params.ftg_range_offset,
            params.track_width,
        );
        let mut me = Self {
            mode: Mode::parse(&params.mode),
            max_speed: params.max_speed,
            path_pts: None,
            path_speeds: None,
            ftg,
            scan: None,
            odom: None,
            teleop: None,
            params,
        };
        me.load_centerline();
        me
    }

    /// Whether startup in FTG mode must publish `/sim/opp_lidar_enable: true`.
    pub fn needs_lidar_at_start(&self) -> bool {
        self.mode == Mode::Ftg
    }

    pub fn scan_cb(&mut self, ranges: &[f64], angle_min: f64, angle_increment: f64) {
        self.scan = Some(ScanData {
            ranges: ranges.to_vec(),
            angle_min,
            angle_increment,
        });
    }

    pub fn odom_cb(&mut self, odom: Odom) {
        self.odom = Some(odom);
    }

    pub fn wp_cb(&mut self, wpnts: &[Wpnt]) {
        if wpnts.is_empty() {
            return;
        }
        self.path_pts = Some(wpnts.iter().map(|w| [w.x_m, w.y_m]).collect());
        self.path_speeds = Some(wpnts.iter().map(|w| w.vx_mps).collect());
    }

    /// `(Twist.linear.x, Twist.angular.z)` on `/opp_cmd_vel`.
    pub fn teleop_cb(&mut self, linear_x: f64, angular_z: f64) {
        self.teleop = Some((linear_x, angular_z));
    }

    /// `/sim/opp_mode`. Returns true when `/sim/opp_lidar_enable: true` must be published.
    pub fn mode_cb(&mut self, data: &str) -> bool {
        let m = data.trim().to_lowercase();
        match m.as_str() {
            "manual" | "path" | "ftg" => {
                self.mode = Mode::parse(&m);
                self.mode == Mode::Ftg
            }
            _ => false,
        }
    }

    /// `/sim/opp_speed_delta`.
    pub fn speed_cb(&mut self, delta: f64) {
        self.max_speed = np_clip(self.max_speed + delta, 0.0, 8.0);
    }

    fn load_centerline(&mut self) {
        if self.params.map_path.is_empty() {
            return;
        }
        let map_path = Path::new(&self.params.map_path);
        let map_dir = map_path.parent().unwrap_or_else(|| Path::new("."));
        if let Some(pts) = read_centerline_csv(&map_dir.join(&self.params.centerline_csv)) {
            if !pts.is_empty() {
                self.path_pts = Some(pts);
                self.path_speeds = None;
                return;
            }
        }
        let json = map_dir.join("global_waypoints.json");
        if let Ok(global) = GlobalWaypoints::load(&json) {
            if !global.iqp.is_empty() {
                self.path_pts = Some(global.iqp.iter().map(|w| [w.x_m, w.y_m]).collect());
                let spd: Vec<f64> = global.iqp.iter().map(|w| w.vx_mps).collect();
                self.path_speeds = spd.iter().any(|&v| v > 0.0).then_some(spd);
            }
        }
    }

    /// `_pure_pursuit`: `(speed, steer)`. `None` without odometry or path.
    pub fn pure_pursuit(&self) -> Option<(f64, f64)> {
        let odom = self.odom.as_ref()?;
        let pts = self.path_pts.as_deref().filter(|p| !p.is_empty())?;
        let (x, y, yaw) = (odom.x, odom.y, odom.yaw);
        let n = pts.len();
        let nearest = np_argmin(pts.iter().map(|p| (p[0] - x).hypot(p[1] - y)))?;
        let mut idx = nearest;
        for k in 0..n {
            let j = (nearest + k) % n;
            if (pts[j][0] - x).hypot(pts[j][1] - y) >= self.params.lookahead {
                idx = j;
                break;
            }
        }
        let (dx, dy) = (pts[idx][0] - x, pts[idx][1] - y);
        let lx = (-yaw).cos() * dx - (-yaw).sin() * dy;
        let ly = (-yaw).sin() * dx + (-yaw).cos() * dy;
        let l2 = lx * lx + ly * ly;
        if l2 < 1e-6 || lx <= 0.0 {
            return Some((0.5, 0.0));
        }
        let steer = np_clip((self.params.wheelbase * (2.0 * ly / l2)).atan(), -0.4, 0.4);
        let cruise = self.path_speeds.as_ref().map_or(self.max_speed, |s| s[idx]);
        Some((py_min(cruise, self.max_speed), steer))
    }

    /// `_loop` (40 Hz): `(speed, steering_angle)` for `opp_drive_topic`, or `None` when silent.
    pub fn step(&mut self) -> Option<(f64, f64)> {
        match self.mode {
            Mode::Manual => {
                let (lin, ang) = self.teleop?;
                Some((
                    np_clip(lin, -self.max_speed, self.max_speed),
                    np_clip(ang * self.params.teleop_steer_gain, -0.4, 0.4),
                ))
            }
            Mode::Ftg => {
                let v = self.odom.map_or(0.0, |o| o.vx.hypot(o.vy));
                self.ftg.set_vel(v);
                let scan = self.scan.as_ref()?;
                Some(self.ftg.process(
                    &scan.ranges,
                    scan.angle_min,
                    scan.angle_increment,
                    self.max_speed,
                ))
            }
            Mode::Path => self.pure_pursuit(),
            Mode::Other => None,
        }
    }
}

#[inline]
fn py_min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// `csv.DictReader` over `x_m` and `y_m`. `None` when the file is unreadable or a row is bad.
fn read_centerline_csv(path: &Path) -> Option<Vec<[f64; 2]>> {
    let text = std::fs::read_to_string(path).ok()?;
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next()?.split(',').collect();
    let xi = header.iter().position(|h| *h == "x_m")?;
    let yi = header.iter().position(|h| *h == "y_m")?;
    let mut pts = Vec::new();
    for line in lines {
        if line.is_empty() {
            continue;
        }
        let cols: Vec<&str> = line.split(',').collect();
        pts.push([
            cols.get(xi)?.trim().parse().ok()?,
            cols.get(yi)?.trim().parse().ok()?,
        ]);
    }
    Some(pts)
}
