//! The per-loop snapshot published as JSON on `/state_machine/debug`, as a typed value. Numbers are
//! not rounded; the original rounds to 3 places (`cur_d` to 4) while serializing, and `to_json` does
//! the same.

use serde_json::{json, Value};

/// One `rec` of `_check_free_frenet`. `branch` uses the original's strings.
#[derive(Debug, Clone, PartialEq)]
pub struct FreeRecord {
    pub id: i32,
    pub is_static: bool,
    pub gap: f64,
    pub d: f64,
    pub branch: &'static str,
    pub free_dist: Option<f64>,
    pub blocked: bool,
    pub pred_n: Option<i64>,
    pub pred_id: Option<i32>,
    pub pred_len: Option<usize>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct FreeDebug {
    pub is_init: bool,
    pub n_obs: usize,
    pub obs: Vec<FreeRecord>,
    pub is_free: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SpliniSlice {
    InvalidCache {
        is_static: bool,
    },
    Slice {
        is_static: bool,
        min_idx: usize,
        min_dist: f64,
        pick_s: f64,
        cache_n: usize,
        cache_s0: f64,
        cache_slast: f64,
        n_from_avoid: usize,
        glb_extended: usize,
    },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecoverySlice {
    pub min_idx: usize,
    pub min_dist: f64,
    pub pick_s: f64,
    pub cache_n: usize,
    pub cache_s0: f64,
    pub cache_slast: f64,
    pub n_from_rec: usize,
    pub glb_extended: usize,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CacheDebug {
    pub topic_s: Option<f64>,
    pub cache_s: Option<f64>,
    pub cache_last_s: Option<f64>,
    pub cache_age: Option<f64>,
    pub reinit_age: Option<f64>,
    pub reinit_count: u64,
    pub is_init: bool,
}

/// Python's `round(x, dp)`; both round the exact binary value to the nearest decimal.
fn round(x: f64, dp: usize) -> f64 {
    format!("{x:.dp$}").parse().unwrap_or(x)
}

fn round_opt(x: Option<f64>, dp: usize) -> Option<f64> {
    x.map(|v| round(v, dp))
}

impl FreeDebug {
    fn to_json(&self) -> Value {
        let obs: Vec<Value> = self
            .obs
            .iter()
            .map(|r| {
                let mut rec = json!({
                    "id": r.id,
                    "static": r.is_static,
                    "gap": round(r.gap, 2),
                    "d": round(r.d, 3),
                    "branch": r.branch,
                    "free_dist": round_opt(r.free_dist, 3),
                    "blocked": r.blocked,
                });
                if let Some(n) = r.pred_n {
                    rec["pred_n"] = json!(n);
                }
                if let Some(len) = r.pred_len {
                    rec["pred_id"] = json!(r.pred_id);
                    rec["pred_len"] = json!(len);
                }
                rec
            })
            .collect();
        json!({"is_init": self.is_init, "n_obs": self.n_obs, "obs": obs, "is_free": self.is_free})
    }
}

impl CacheDebug {
    fn to_json(self) -> Value {
        json!({
            "topic_s": round_opt(self.topic_s, 3),
            "cache_s": round_opt(self.cache_s, 3),
            "cache_last_s": round_opt(self.cache_last_s, 3),
            "cache_age": round_opt(self.cache_age, 3),
            "reinit_age": round_opt(self.reinit_age, 3),
            "reinit_count": self.reinit_count,
            "is_init": self.is_init,
        })
    }
}

impl SpliniSlice {
    fn to_json(self) -> Value {
        match self {
            SpliniSlice::InvalidCache { is_static } => {
                json!({"static": is_static, "invalid_cache": true})
            }
            SpliniSlice::Slice {
                is_static,
                min_idx,
                min_dist,
                pick_s,
                cache_n,
                cache_s0,
                cache_slast,
                n_from_avoid,
                glb_extended,
            } => json!({
                "static": is_static,
                "min_idx": min_idx,
                "min_dist": round(min_dist, 3),
                "pick_s": round(pick_s, 3),
                "cache_n": cache_n,
                "cache_s0": round(cache_s0, 3),
                "cache_slast": round(cache_slast, 3),
                "n_from_avoid": n_from_avoid,
                "glb_extended": glb_extended,
            }),
        }
    }
}

impl RecoverySlice {
    fn to_json(self) -> Value {
        json!({
            "min_idx": self.min_idx,
            "min_dist": round(self.min_dist, 3),
            "pick_s": round(self.pick_s, 3),
            "cache_n": self.cache_n,
            "cache_s0": round(self.cache_s0, 3),
            "cache_slast": round(self.cache_slast, 3),
            "n_from_rec": self.n_from_rec,
            "glb_extended": self.glb_extended,
        })
    }
}

impl DebugSnapshot {
    /// The `/state_machine/debug` payload: same keys and rounding as `_publish_debug`. NaN becomes
    /// `null`, where `json.dumps` writes a bare `NaN`, which is not valid JSON.
    pub fn to_json(&self) -> Value {
        json!({
            "t": round(self.t, 3),
            "src": self.src,
            "state": self.state,
            "cur_s": round(self.cur_s, 3),
            "cur_d": round(self.cur_d, 4),
            "cur_vs": round(self.cur_vs, 3),
            "close_to_raceline": self.close_to_raceline,
            "n_obs": self.n_obs,
            "local_first_s": round_opt(self.local_first_s, 3),
            "local_last_s": round_opt(self.local_last_s, 3),
            "local_n": self.local_n,
            "start_gap_m": round_opt(self.start_gap_m, 3),
            "recovery": self.recovery.to_json(),
            "avoidance": self.avoidance.to_json(),
            "splini_slice": self.splini_slice.map(SpliniSlice::to_json),
            "recovery_slice": self.recovery_slice.map(RecoverySlice::to_json),
            "gb_free": self.gb_free.as_ref().map(FreeDebug::to_json),
            "recovery_free": self.recovery_free.as_ref().map(FreeDebug::to_json),
        })
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct DebugSnapshot {
    pub t: f64,
    pub src: &'static str,
    /// Before LOSTLINE is mapped to GB_TRACK; this is the only place LOSTLINE can be seen.
    pub state: &'static str,
    pub cur_s: f64,
    pub cur_d: f64,
    pub cur_vs: f64,
    pub close_to_raceline: bool,
    pub n_obs: usize,
    pub local_first_s: Option<f64>,
    pub local_last_s: Option<f64>,
    pub local_n: usize,
    pub start_gap_m: Option<f64>,
    pub recovery: CacheDebug,
    pub avoidance: CacheDebug,
    pub splini_slice: Option<SpliniSlice>,
    pub recovery_slice: Option<RecoverySlice>,
    pub gb_free: Option<FreeDebug>,
    pub recovery_free: Option<FreeDebug>,
}
