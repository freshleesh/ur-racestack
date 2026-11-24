//! `TrackingMerger` (`virtual_perception/tracking_merger.py`): real and virtual obstacles as one
//! array, with Frenet fields filled in.

use unicorn_core::msgs::Obstacle;
use unicorn_core::{FrenetConverter, Wpnt};

#[derive(Debug, Clone)]
pub struct TrackingMergerParams {
    pub in_topic: String,
    pub out_topic: String,
    pub virtual_topics: Vec<String>,
    pub rate_hz: f64,
    pub watchdog_sec: f64,
    pub max_obstacle_d: f64,
    pub inject_mode: String,
}

impl Default for TrackingMergerParams {
    fn default() -> Self {
        Self {
            in_topic: "/tracking/obstacles_raw".into(),
            out_topic: "/tracking/obstacles".into(),
            virtual_topics: vec![
                "/sim/dynamic_obstacles".into(),
                "/sim/static_obstacles".into(),
            ],
            rate_hz: 25.0,
            watchdog_sec: 0.5,
            max_obstacle_d: 1.0,
            inject_mode: "overlay".into(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct TrackingMerger {
    pub params: TrackingMergerParams,
    pub merge_enabled: bool,
    real: Option<(Vec<Obstacle>, f64)>,
    virt: Vec<(String, Vec<Obstacle>, f64)>,
    converter: Option<FrenetConverter>,
}

impl TrackingMerger {
    pub fn new(params: TrackingMergerParams) -> Self {
        Self {
            merge_enabled: params.inject_mode.trim().to_lowercase() == "merge",
            params,
            real: None,
            virt: Vec::new(),
            converter: None,
        }
    }

    pub fn real_cb(&mut self, obstacles: &[Obstacle], now: f64) {
        self.real = Some((obstacles.to_vec(), now));
    }

    pub fn virt_cb(&mut self, topic: &str, obstacles: &[Obstacle], now: f64) {
        match self.virt.iter_mut().find(|(t, _, _)| t == topic) {
            Some(slot) => {
                slot.1 = obstacles.to_vec();
                slot.2 = now;
            }
            None => self.virt.push((topic.to_owned(), obstacles.to_vec(), now)),
        }
    }

    pub fn mode_cb(&mut self, data: &str) {
        self.merge_enabled = data.trim().to_lowercase() == "merge";
    }

    /// `/global_waypoints`. A converter that fails to build keeps the previous one.
    pub fn gb_cb(&mut self, wpnts: &[Wpnt]) {
        if wpnts.len() < 3 {
            return;
        }
        let x: Vec<f64> = wpnts.iter().map(|w| w.x_m).collect();
        let y: Vec<f64> = wpnts.iter().map(|w| w.y_m).collect();
        let psi: Vec<f64> = wpnts.iter().map(|w| w.psi_rad).collect();
        if let Ok(c) = FrenetConverter::new(&x, &y, Some(&psi)) {
            self.converter = Some(c);
        }
    }

    /// `_tick`: the merged array for `out_topic`. Frenet fields are written to the stored messages,
    /// as the original mutates the objects it keeps.
    pub fn tick(&mut self, now: f64) -> Vec<Obstacle> {
        let watchdog = self.params.watchdog_sec;
        let mut out = Vec::new();
        let conv = self.converter.as_ref();
        let max_d = self.params.max_obstacle_d;
        let mut take = |list: &mut Vec<Obstacle>| {
            for o in list.iter_mut() {
                if let Some(c) = conv {
                    fill_frenet(o, c);
                    if max_d > 0.0 && o.d_center.abs() > max_d {
                        continue;
                    }
                }
                out.push(o.clone());
            }
        };
        if let Some((list, t)) = &mut self.real {
            if now - *t < watchdog {
                take(list);
            }
        }
        if self.merge_enabled {
            for (_, list, t) in &mut self.virt {
                if now - *t < watchdog {
                    take(list);
                }
            }
        }
        out
    }
}

fn fill_frenet(o: &mut Obstacle, c: &FrenetConverter) {
    let already = o.s_center != 0.0 || o.s_start != 0.0 || o.d_center != 0.0;
    if already {
        return;
    }
    let (s, d) = c.get_frenet(o.x_m, o.y_m);
    let half = (if o.size > 0.05 { o.size } else { 0.05 }) * 0.5;
    o.s_center = s;
    o.d_center = d;
    o.s_start = s - half;
    o.s_end = s + half;
    o.d_left = d + half;
    o.d_right = d - half;
}
