//! The two click-to-place obstacle managers: `virtual_perception/static_obstacle_manager.py`
//! publishes `f110_msgs/Obstacle`, `creating_autonomous_car/simulator/obstacle_publisher/
//! static_obstacle_manager.py` publishes position markers for `gym_bridge`.

use crate::msgs::{MarkerAction, StateMarker};
use unicorn_core::msgs::Obstacle;

/// `virtual_perception` version. 10 Hz timer: [`Self::publish`].
#[derive(Debug, Clone)]
pub struct StaticObstacleManager {
    pub size: f64,
    pub topic: String,
    pub obstacles: Vec<(f64, f64)>,
}

impl Default for StaticObstacleManager {
    fn default() -> Self {
        Self::new(0.3, "/sim/static_obstacles")
    }
}

impl StaticObstacleManager {
    pub fn new(size: f64, topic: &str) -> Self {
        Self {
            size,
            topic: topic.into(),
            obstacles: Vec::new(),
        }
    }

    /// `/clicked_point`.
    pub fn click_cb(&mut self, x: f64, y: f64) {
        self.obstacles.push((x, y));
    }

    /// `/sim/clear_obstacles`.
    pub fn clear_cb(&mut self) {
        self.obstacles.clear();
    }

    pub fn publish(&self) -> Vec<Obstacle> {
        self.obstacles
            .iter()
            .enumerate()
            .map(|(i, &(x, y))| Obstacle {
                id: 100 + i as i32,
                x_m: x,
                y_m: y,
                theta: 0.0,
                size: self.size,
                is_static: true,
                is_visible: true,
                ..Default::default()
            })
            .collect()
    }
}

/// `creating_autonomous_car` version: `/static_obstacles` positions at 10 Hz and on each change.
#[derive(Debug, Clone)]
pub struct CacStaticObstacleManager {
    pub obstacle_diameter_m: f64,
    pub static_obstacles: Vec<(f64, f64)>,
}

impl Default for CacStaticObstacleManager {
    fn default() -> Self {
        Self::new(0.5)
    }
}

impl CacStaticObstacleManager {
    pub fn new(obstacle_diameter_m: f64) -> Self {
        Self {
            obstacle_diameter_m,
            static_obstacles: Vec::new(),
        }
    }

    /// `/clicked_point`. The caller publishes [`Self::publish_obstacles`] right after.
    pub fn clicked_point_cb(&mut self, x: f64, y: f64) {
        self.static_obstacles.push((x, y));
    }

    /// Clear button click. The caller publishes [`Self::publish_obstacles`] right after.
    pub fn clear(&mut self) {
        self.static_obstacles.clear();
    }

    /// `/static_obstacles`: one `Add` per obstacle, or a single `DeleteAll` when there are none.
    pub fn publish_obstacles(&self) -> Vec<StateMarker> {
        if self.static_obstacles.is_empty() {
            return vec![StateMarker {
                action: MarkerAction::DeleteAll,
                ..Default::default()
            }];
        }
        self.static_obstacles
            .iter()
            .enumerate()
            .map(|(i, &(x, y))| StateMarker {
                action: MarkerAction::Add,
                id: i as i32,
                x,
                y,
                qz: 0.0,
                qw: 1.0,
                scale_x: self.obstacle_diameter_m,
                scale_y: self.obstacle_diameter_m,
            })
            .collect()
    }
}
