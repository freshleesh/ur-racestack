//! `ScanOverlay` (`virtual_perception/scan_overlay.py`): adds virtual obstacles to a scan.

use unicorn_core::msgs::Obstacle;
use unicorn_pf::raycaster::overlay_polygon;

#[derive(Debug, Clone)]
pub struct ScanOverlayParams {
    pub in_topic: String,
    pub out_topic: String,
    pub obstacle_topics: Vec<String>,
    pub ego_odom_topic: String,
    pub scan_distance_to_base_link: f64,
    pub watchdog_sec: f64,
    pub inject_mode: String,
}

impl Default for ScanOverlayParams {
    fn default() -> Self {
        Self {
            in_topic: "/scan_raw".into(),
            out_topic: "/scan".into(),
            obstacle_topics: vec![
                "/sim/dynamic_obstacles".into(),
                "/sim/static_obstacles".into(),
            ],
            ego_odom_topic: "/car_state/odom".into(),
            scan_distance_to_base_link: 0.275,
            watchdog_sec: 0.5,
            inject_mode: "overlay".into(),
        }
    }
}

/// `sensor_msgs/LaserScan` input fields.
#[derive(Debug, Clone, Copy)]
pub struct ScanView<'a> {
    pub angle_min: f64,
    pub angle_increment: f64,
    pub range_max: f64,
    pub ranges: &'a [f32],
}

/// Corners of a square of half-side `half`, in `scan_overlay._overlay_box` order.
pub fn square_vertices(cx: f64, cy: f64, theta: f64, half: f64) -> [[f64; 2]; 4] {
    let (s, c) = theta.sin_cos();
    let loc = [[-half, -half], [half, -half], [half, half], [-half, half]];
    let mut v = [[0.0; 2]; 4];
    for (out, l) in v.iter_mut().zip(loc) {
        out[0] = l[0] * c + l[1] * -s + cx;
        out[1] = l[0] * s + l[1] * c + cy;
    }
    v
}

#[derive(Debug, Clone)]
pub struct ScanOverlay {
    pub params: ScanOverlayParams,
    pub enabled: bool,
    pub ego: Option<[f64; 3]>,
    obs: Vec<(String, Vec<Obstacle>, f64)>,
    rays: Vec<(f64, f64)>,
    work: Vec<f64>,
}

impl ScanOverlay {
    pub fn new(params: ScanOverlayParams) -> Self {
        Self {
            enabled: params.inject_mode.trim().to_lowercase() == "overlay",
            params,
            ego: None,
            obs: Vec::new(),
            rays: Vec::new(),
            work: Vec::new(),
        }
    }

    pub fn obs_cb(&mut self, topic: &str, obstacles: &[Obstacle], now: f64) {
        match self.obs.iter_mut().find(|(t, _, _)| t == topic) {
            Some(slot) => {
                slot.1 = obstacles.to_vec();
                slot.2 = now;
            }
            None => self.obs.push((topic.to_owned(), obstacles.to_vec(), now)),
        }
    }

    pub fn ego_cb(&mut self, pose: [f64; 3]) {
        self.ego = Some(pose);
    }

    /// `/vp/inject_mode`.
    pub fn mode_cb(&mut self, data: &str) {
        self.enabled = data.trim().to_lowercase() == "overlay";
    }

    /// True when the next scan will be overlaid rather than passed through (if a pose is known).
    pub fn has_fresh_obstacles(&self, now: f64) -> bool {
        self.enabled
            && self
                .obs
                .iter()
                .any(|(_, o, t)| now - t < self.params.watchdog_sec && !o.is_empty())
    }

    /// `_scan_cb`. `laser_tf` is the TF `map -> scan.frame_id` at the scan's stamp when the node's
    /// lookup succeeded. `None` in the result means publish the input unchanged.
    pub fn scan_cb(
        &mut self,
        scan: &ScanView<'_>,
        laser_tf: Option<[f64; 3]>,
        now: f64,
    ) -> Option<Vec<f32>> {
        if !self.has_fresh_obstacles(now) {
            return None;
        }
        let [px, py, yaw] = laser_tf.or_else(|| {
            self.ego.map(|[x, y, th]| {
                let d = self.params.scan_distance_to_base_link;
                [x + d * th.cos(), y + d * th.sin(), th]
            })
        })?;

        let n = scan.ranges.len();
        self.rays.clear();
        for i in 0..n {
            let (s, c) = (yaw + scan.angle_min + i as f64 * scan.angle_increment).sin_cos();
            self.rays.push((c, s));
        }
        self.work.clear();
        self.work.extend(scan.ranges.iter().map(|&r| {
            let r = r as f64;
            if r.is_finite() && r > 0.0 {
                r
            } else {
                scan.range_max
            }
        }));
        for (_, obstacles, t) in &self.obs {
            if now - t >= self.params.watchdog_sec {
                continue;
            }
            for o in obstacles {
                let size = if o.size > 0.01 { o.size } else { 0.01 };
                let v = square_vertices(o.x_m, o.y_m, o.theta, size / 2.0);
                overlay_polygon(&mut self.work, &v, px, py, &self.rays);
            }
        }
        Some(
            scan.ranges
                .iter()
                .zip(&self.work)
                .map(|(&orig, &w)| {
                    let o = orig as f64;
                    let eff = if o.is_finite() && o > 0.0 {
                        o
                    } else {
                        scan.range_max
                    };
                    if w < eff {
                        w as f32
                    } else {
                        orig
                    }
                })
                .collect(),
        )
    }
}
