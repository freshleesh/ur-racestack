//! `CollisionDetector` (`f1tenth_gym_ros/collision_detector.py`).

use unicorn_core::math::py_mod;
use unicorn_core::msgs::Obstacle;

/// `collision_check`: `(collision, dist_s, dist_d)`, with `(false, 100, 100)` when none. `track_s`
/// is `glb_waypoints[-2].s_m`. Ahead: `ds < 0.55`, `|dd| < 0.35`; behind: `ds < 0.25`, `|dd| < 0.30`.
pub fn collision_check(
    obstacles: &[Obstacle],
    car_s: f64,
    car_d: f64,
    track_s: f64,
) -> (bool, f64, f64) {
    for obs in obstacles {
        let dd = (car_d - obs.d_center).abs();
        let ahead = py_mod(obs.s_center - car_s, track_s);
        if ahead < 0.55 && dd < 0.35 {
            return (true, ahead, dd);
        }
        let behind = py_mod(car_s - obs.s_center, track_s);
        if behind < 0.25 && dd < 0.30 {
            return (true, behind, dd);
        }
    }
    (false, 100.0, 100.0)
}

/// What one 50 Hz tick publishes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CollisionTick {
    /// `/opponent_collision`.
    pub collision: bool,
    /// `/opponent_dist`.
    pub distance: f32,
    pub dist_s: f64,
    pub dist_d: f64,
    /// The node should clear its RViz text marker this tick.
    pub clear_marker: bool,
}

/// Node state. Waits for waypoints before ticking, as the constructor does.
#[derive(Debug, Clone, Default)]
pub struct CollisionDetector {
    obstacles: Vec<Obstacle>,
    car_s: f64,
    car_d: f64,
    track_s: Option<f64>,
    viz_counter: u32,
}

impl CollisionDetector {
    pub fn new() -> Self {
        Self::default()
    }

    /// `/perception/obstacles`.
    pub fn od_cb(&mut self, obstacles: &[Obstacle]) {
        self.obstacles = obstacles.to_vec();
    }

    /// `/car_state/odom_frenet`: `position.x` is s and `position.y` is d.
    pub fn odom_cb(&mut self, s: f64, d: f64) {
        self.car_s = s;
        self.car_d = d;
    }

    /// `/global_waypoints`: `s_m` of the second to last waypoint. A shorter array keeps the old
    /// value; the original raises IndexError in its timer on it.
    pub fn glb_wpnts_cb(&mut self, s_m: &[f64]) {
        if s_m.len() >= 2 {
            self.track_s = Some(s_m[s_m.len() - 2]);
        }
    }

    /// `loop`. `None` until waypoints have arrived.
    pub fn step(&mut self) -> Option<CollisionTick> {
        let track_s = self.track_s?;
        let (collision, dist_s, dist_d) =
            collision_check(&self.obstacles, self.car_s, self.car_d, track_s);
        let mut clear_marker = false;
        if self.viz_counter > 0 {
            self.viz_counter -= 1;
            clear_marker = self.viz_counter == 0;
        }
        if collision {
            self.viz_counter = 100;
        }
        Some(CollisionTick {
            collision,
            distance: (dist_s * dist_s + dist_d * dist_d).sqrt() as f32,
            dist_s,
            dist_d,
            clear_marker,
        })
    }
}
