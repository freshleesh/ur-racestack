//! `states.py` and the slicing helpers it calls. Every function fills `self.out.local_wpnts`;
//! leaving it empty means "no path", which `step` turns into the global fallback.

use crate::debug::{RecoverySlice, SpliniSlice};
use crate::machine::{trunc_i64, StateMachine};
use crate::types::WpntSource;
use crate::waypoint_data::CacheId;
use unicorn_core::math::np_argmin;

impl StateMachine {
    /// The dictionary lookup `self.states[src]`, as an exhaustive match.
    pub(crate) fn fill_local_wpnts(&mut self, src: WpntSource) {
        self.out.local_wpnts.clear();
        match src {
            WpntSource::GbTrack => self.global_tracking_state(),
            WpntSource::Overtake => self.overtaking_state(),
            WpntSource::Recovery => self.recovery_state(),
            WpntSource::Start => self.start_state(),
            // "No waypoints are generated": `step`'s fallback then publishes the raceline.
            WpntSource::FtgOnly => {}
        }
    }

    fn extend_from_global(&mut self, glb_start_idx: i64, count: usize) -> usize {
        let list = std::sync::Arc::clone(&self.cache(CacheId::Gb).list);
        if list.is_empty() {
            return 0;
        }
        let len = list.len() as i64;
        let start = glb_start_idx.rem_euclid(len) as usize;
        self.out
            .local_wpnts
            .extend((0..count).map(|i| list[(start + i) % list.len()]));
        count
    }

    fn global_tracking_state(&mut self) {
        let start = trunc_i64(self.cur_s / self.waypoints_dist + 0.5);
        self.extend_from_global(start, self.n_loc_wpnts);
    }

    fn overtaking_state(&mut self) {
        if matches!(self.ot_planner.as_str(), "spliner" | "sqp" | "lane_change") {
            self.splini_wpts();
        } else if self.num_ot_points != 0 {
            let list = std::sync::Arc::clone(&self.overtake_wpnts);
            let start = self.cur_id_ot.rem_euclid(self.num_ot_points as i64) as usize;
            self.out
                .local_wpnts
                .extend((0..self.n_loc_wpnts).map(|i| list[(start + i) % list.len()]));
        }
        // num_ot_points == 0 raises ZeroDivisionError in the original; here it is "no path".
    }

    fn splini_wpts(&mut self) {
        let is_static = self.static_overtaking_mode;
        let id = if is_static {
            CacheId::StaticAvoidance
        } else {
            CacheId::Avoidance
        };
        if !self.cache(id).is_init {
            self.splini_dbg = Some(SpliniSlice::InvalidCache { is_static });
            return;
        }
        let (min_idx, min_dist, n_from_avoid) = self.slice_cache(id);
        let mut glb_extended = 0;
        if self.out.local_wpnts.len() < self.n_loc_wpnts {
            let start = self.global_index_after(id).saturating_add(1);
            let missing = self.n_loc_wpnts - self.out.local_wpnts.len();
            glb_extended = self.extend_from_global(start, missing);
        }
        let c = self.cache(id);
        self.splini_dbg = Some(SpliniSlice::Slice {
            is_static,
            min_idx,
            min_dist,
            pick_s: c.array[min_idx][2],
            cache_n: c.list.len(),
            cache_s0: c.array[0][2],
            cache_slast: c.array[c.array.len() - 1][2],
            n_from_avoid,
            glb_extended,
        });
    }

    fn recovery_state(&mut self) {
        if !self.cache(CacheId::Recovery).is_init {
            return;
        }
        let (min_idx, min_dist, n_from_rec) = self.slice_cache(CacheId::Recovery);
        let mut glb_extended = 0;
        if self.out.local_wpnts.len() < self.n_loc_wpnts {
            // Unlike the avoidance and start paths this has no `+ 1`, so the fill repeats the
            // last waypoint's global index.
            let start = self.global_index_after(CacheId::Recovery);
            let missing = self.n_loc_wpnts - self.out.local_wpnts.len();
            glb_extended = self.extend_from_global(start, missing);
        }
        let c = self.cache(CacheId::Recovery);
        self.recovery_dbg = Some(RecoverySlice {
            min_idx,
            min_dist,
            pick_s: c.array[min_idx][2],
            cache_n: c.list.len(),
            cache_s0: c.array[0][2],
            cache_slast: c.array[c.array.len() - 1][2],
            n_from_rec,
            glb_extended,
        });
    }

    fn start_state(&mut self) {
        if !self.cache(CacheId::Start).is_init {
            return;
        }
        self.slice_cache(CacheId::Start);
        if self.out.local_wpnts.len() < self.n_loc_wpnts {
            let start = self.global_index_after(CacheId::Start).saturating_add(1);
            let missing = self.n_loc_wpnts - self.out.local_wpnts.len();
            self.extend_from_global(start, missing);
        }
    }

    /// `list[min_idx:min_idx + n]` around the nearest waypoint. `is_init` implies a non-empty cache.
    fn slice_cache(&mut self, id: CacheId) -> (usize, f64, usize) {
        let p = self.current_xy();
        let c = &self.caches[id as usize];
        let min_idx = np_argmin(c.distances(p)).unwrap_or(0);
        let min_dist = c.distances(p).nth(min_idx).unwrap_or(f64::NAN);
        let list = &c.list;
        let end = min_idx.saturating_add(self.n_loc_wpnts).min(list.len());
        let slice = list.get(min_idx..end).unwrap_or(&[]);
        self.out.local_wpnts.extend_from_slice(slice);
        (min_idx, min_dist, slice.len())
    }

    fn global_index_after(&self, id: CacheId) -> i64 {
        let last_s = self.cache(id).list.last().map_or(0.0, |w| w.s_m);
        trunc_i64(last_s / self.wpnt_dist)
    }
}
