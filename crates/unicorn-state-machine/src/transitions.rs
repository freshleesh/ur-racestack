//! `state_transitions.py`. Each function returns what the original returns, plus the return site.
//! Evaluation order and short-circuiting matter: the checks mutate caches, `closest_target` and
//! `static_overtaking_mode`.

use crate::machine::{SourceSlot, StateMachine};
use crate::types::{StateType as S, TransitionRecord as R, TransitionSite as T, WpntSource as W};
use crate::waypoint_data::CacheId;

fn rec(state: S, src: W, site: T) -> R {
    R { state, src, site }
}

impl StateMachine {
    /// The dictionary lookup `self.state_transitions[self.cur_state]`, as an exhaustive match.
    pub(crate) fn run_transition(&mut self, now: f64) -> R {
        match self.cur_state {
            S::GbTrack => self.global_tracking_transition(None, now),
            S::Recovery => self.recovery_transition(now),
            S::Trailing | S::Attack => self.trailing_transition(now),
            S::Overtake => self.overtaking_transition(now),
            S::FtgOnly => self.ftg_only_transition(now),
            S::Start => self.start_transition(now),
            // The table has no LOSTLINE key, so the original would raise KeyError here; `step` maps
            // LOSTLINE to GB_TRACK before the next tick, so this arm cannot run. GB_TRACK is what
            // that mapping would have produced.
            S::LostLine => self.global_tracking_transition(None, now),
        }
    }

    fn global_tracking_transition(&mut self, close: Option<bool>, now: f64) -> R {
        let close = close.unwrap_or_else(|| self.check_close_to_raceline(None));
        if self.obstacles_in_interest.is_empty() {
            self.non_obstacle_transition(close, now)
        } else {
            self.obstacle_transition(close, now)
        }
    }

    fn recovery_transition(&mut self, now: f64) -> R {
        let sustained = self.check_sustainability(SourceSlot::Recovery, CacheId::Recovery, now);
        let close = self.close_and_heading();
        if sustained && !close {
            return rec(S::Recovery, W::Recovery, T::RecoveryHold);
        }
        self.global_tracking_transition(Some(close), now)
    }

    fn trailing_transition(&mut self, now: f64) -> R {
        let close = self.close_and_heading();
        if self.obstacles_in_interest.is_empty() {
            self.non_obstacle_transition(close, now)
        } else {
            if self.check_ftg() {
                return rec(S::FtgOnly, W::FtgOnly, T::TrailingFtg);
            }
            self.obstacle_transition(close, now)
        }
    }

    fn overtaking_transition(&mut self, now: f64) -> R {
        let sustained = self.check_overtaking_mode_sustainability(now);
        let enemy = self.check_enemy_in_front();
        if sustained && enemy {
            self.overtaking_ttl_count = 0;
            return rec(S::Overtake, W::Overtake, T::OvertakeHoldEnemy);
        }
        if sustained && self.overtaking_ttl_count < self.overtaking_ttl_count_threshold {
            self.overtaking_ttl_count += 1;
            return rec(S::Overtake, W::Overtake, T::OvertakeHoldTtl);
        }
        self.overtaking_ttl_count = 0;
        let close = self.close_and_heading();
        self.global_tracking_transition(Some(close), now)
    }

    fn start_transition(&mut self, now: f64) -> R {
        let free = self.check_free_cartesian(CacheId::Start);
        let on_spline = self.check_on_spline(CacheId::Start);
        if free && on_spline {
            rec(S::Start, W::Start, T::StartHold)
        } else {
            let close = self.close_and_heading();
            self.cache_mut(CacheId::Start).is_init = false;
            self.global_tracking_transition(Some(close), now)
        }
    }

    fn ftg_only_transition(&mut self, now: f64) -> R {
        let close = self.close_and_heading();
        if self.obstacles_in_interest.is_empty() {
            return self.non_obstacle_transition(close, now);
        }
        if close && self.check_free_frenet(CacheId::Gb) {
            return rec(S::GbTrack, W::GbTrack, T::FtgToGb);
        }
        let available = self.check_latest_wpnts(SourceSlot::Recovery, CacheId::Recovery, now);
        if available && self.check_free_frenet(CacheId::Recovery) {
            return rec(S::Recovery, W::Recovery, T::FtgToRecovery);
        }
        if self.check_overtaking_mode(now) || self.check_static_overtaking_mode(now) {
            rec(S::Overtake, W::Overtake, T::FtgToOvertake)
        } else {
            rec(S::FtgOnly, W::FtgOnly, T::FtgHold)
        }
    }

    fn non_obstacle_transition(&mut self, close: bool, now: f64) -> R {
        if close {
            return rec(S::GbTrack, W::GbTrack, T::NoObstacleGb);
        }
        if self.check_latest_wpnts(SourceSlot::Recovery, CacheId::Recovery, now)
            && self.check_on_spline(CacheId::Recovery)
        {
            return rec(S::Recovery, W::Recovery, T::NoObstacleRecovery);
        }
        rec(S::LostLine, W::GbTrack, T::NoObstacleLost)
    }

    fn obstacle_transition(&mut self, close: bool, now: f64) -> R {
        let mut recovery_available = false;
        if close && self.check_free_frenet(CacheId::Gb) {
            return rec(S::GbTrack, W::GbTrack, T::ObstacleGb);
        }
        let can_overtake =
            self.check_overtaking_mode(now) || self.check_static_overtaking_mode(now);
        if !close {
            let fresh = self.check_latest_wpnts(SourceSlot::Recovery, CacheId::Recovery, now);
            let hold = self.local_wpnts_src == W::Recovery
                && self.cache(CacheId::Recovery).is_init
                && !can_overtake;
            recovery_available = fresh || hold;
            if recovery_available && self.check_free_frenet(CacheId::Recovery) {
                return rec(S::Recovery, W::Recovery, T::ObstacleRecovery);
            }
        }
        if can_overtake {
            rec(S::Overtake, W::Overtake, T::ObstacleOvertake)
        } else if close {
            rec(S::Trailing, W::GbTrack, T::ObstacleTrailingClose)
        } else if recovery_available {
            rec(S::Trailing, W::Recovery, T::ObstacleTrailingRecovery)
        } else if self.check_free_frenet(CacheId::Gb) {
            // Both arms return the same pair in the original, but this check is still needed: it
            // sets the global cache's closest_target, which becomes the trailing target.
            rec(S::Trailing, W::GbTrack, T::ObstacleTrailingGbFree)
        } else {
            rec(S::Trailing, W::GbTrack, T::ObstacleTrailingGbBlocked)
        }
    }
}
