//! The C++ Frenet converter (`libs/frenet_conversion/src/frenet_conversion.cc`), used by
//! `detect.cpp`. It projects onto the nearest waypoint's tangent, without a spline.

use crate::PerceptionError;
use unicorn_core::Wpnt;

const SEARCH_AHEAD_RADIUS: usize = 20;
const PROXIMITY_MAX_DIST_SQ: f64 = 4.0;

#[derive(Debug, Clone)]
pub struct CppFrenetConverter {
    wpt_array: Vec<Wpnt>,
    global_trajectory_length: f64,
    is_closed_contour: bool,
    closest_idx: usize,
}

impl CppFrenetConverter {
    /// `SetGlobalTrajectory`. A closed contour drops the first waypoint, which leaves at least one.
    /// An empty list, or a closed contour of one waypoint, is undefined or aborts in C++.
    pub fn new(wpnts: &[Wpnt], is_closed_contour: bool) -> Result<Self, PerceptionError> {
        let min = if is_closed_contour { 2 } else { 1 };
        if wpnts.len() < min {
            return Err(PerceptionError::PathTooShort(wpnts.len()));
        }
        let wpt_array = if is_closed_contour {
            wpnts[1..].to_vec()
        } else {
            wpnts.to_vec()
        };
        Ok(Self {
            global_trajectory_length: wpnts[wpnts.len() - 1].s_m,
            wpt_array,
            is_closed_contour,
            closest_idx: 0,
        })
    }

    /// `GetFrenetPoint`. `idx` is the search seed and returns the closest index plus one, as in
    /// the original. `s` is `fmod`ed, so it can be slightly negative near the seam.
    pub fn get_frenet_point(
        &mut self,
        x: f64,
        y: f64,
        idx: &mut i32,
        full_search: bool,
    ) -> (f64, f64) {
        self.update_closest_index_xy(x, y, idx, full_search);
        self.calc_frenet_point(x, y)
    }

    /// `GetFrenetOdometry`: returns `(s, d, v_s, v_d)`.
    pub fn get_frenet_odometry(
        &mut self,
        x: f64,
        y: f64,
        theta: f64,
        v_x: f64,
        v_y: f64,
        idx: &mut i32,
    ) -> (f64, f64, f64, f64) {
        self.update_closest_index_xy(x, y, idx, false);
        let (s, d) = self.calc_frenet_point(x, y);
        let delta_psi = theta - self.wpt_array[self.closest_idx].psi_rad;
        (
            s,
            d,
            v_x * delta_psi.cos() - v_y * delta_psi.sin(),
            v_x * delta_psi.sin() + v_y * delta_psi.cos(),
        )
    }

    /// `GetGlobalPoint`.
    pub fn get_global_point(&mut self, s: f64, d: f64) -> (f64, f64) {
        self.update_closest_index_s(s);
        let w = &self.wpt_array[self.closest_idx];
        let d_s = s - w.s_m;
        (
            w.x_m + d_s * w.psi_rad.cos() - d * w.psi_rad.sin(),
            w.y_m + d * w.psi_rad.cos() + d_s * w.psi_rad.sin(),
        )
    }

    /// `GetClosestIndex(x, y, idx)`.
    pub fn get_closest_index_xy(&mut self, x: f64, y: f64, idx: &mut i32) {
        self.update_closest_index_xy(x, y, idx, false);
    }

    /// `GetClosestIndex(s, idx)`.
    pub fn get_closest_index_s(&mut self, s: f64) -> i32 {
        self.update_closest_index_s(s);
        self.closest_idx as i32 + 1
    }

    fn calc_frenet_point(&self, x: f64, y: f64) -> (f64, f64) {
        let w = &self.wpt_array[self.closest_idx];
        let (d_x, d_y) = (x - w.x_m, y - w.y_m);
        let (sin, cos) = (w.psi_rad.sin(), w.psi_rad.cos());
        let mut s = d_x * cos + d_y * sin + w.s_m;
        if self.is_closed_contour {
            s %= self.global_trajectory_length;
        }
        (s, -d_x * sin + d_y * cos)
    }

    fn update_closest_index_xy(&mut self, x: f64, y: f64, idx: &mut i32, full_search: bool) {
        let n = self.wpt_array.len();
        let mut min_dist = f64::INFINITY;
        let mut scan = |range: std::ops::Range<usize>, closest: &mut usize, wpts: &[Wpnt]| {
            for (i, w) in wpts[range.clone()].iter().enumerate() {
                let (dx, dy) = (x - w.x_m, y - w.y_m);
                let d_squared = dx * dx + dy * dy;
                if d_squared < min_dist {
                    min_dist = d_squared;
                    *closest = range.start + i;
                }
            }
            min_dist
        };
        let mut closest = self.closest_idx;
        let mut best = f64::INFINITY;
        if !full_search {
            // `(size + idx - 1) % size` in the original's unsigned arithmetic.
            let start = n.wrapping_add(*idx as isize as usize).wrapping_sub(1) % n;
            let end_idx = (start + SEARCH_AHEAD_RADIUS) % n;
            if end_idx < start {
                scan(start..n, &mut closest, &self.wpt_array);
                best = scan(0..end_idx, &mut closest, &self.wpt_array);
            } else {
                best = scan(start..end_idx, &mut closest, &self.wpt_array);
            }
        }
        if best > PROXIMITY_MAX_DIST_SQ || full_search {
            scan(0..n, &mut closest, &self.wpt_array);
        }
        self.closest_idx = closest;
        *idx = closest as i32 + 1;
    }

    fn update_closest_index_s(&mut self, s: f64) {
        self.closest_idx = self.wpt_array.len() - 1;
        for i in 1..self.wpt_array.len() {
            let (cur, prev) = (self.wpt_array[i].s_m, self.wpt_array[i - 1].s_m);
            if cur > s {
                self.closest_idx = if cur - s > s - prev { i - 1 } else { i };
                break;
            }
        }
    }
}
