//! Learned policies for the zoo's `Policy` slot, run with tract (`tract-onnx`, MIT OR
//! Apache-2.0).
//!
//! Two input layouts, matching `zoo/learn/*.py`:
//!
//! - [`Layout::Scan1d`] (TinyLidarNet-style 1D CNN): input `[1, 1, n_bins]`, the scan
//!   resampled to `n_bins` angular bins (bin centre beam), clipped to `range_clip` and
//!   divided by it.
//! - [`Layout::Mlp`] (PPO policy): input `[1, n_bins + 2]`, the scan min-pooled into
//!   `n_bins` bins (clipped and divided by `range_clip`), then the speed divided by
//!   `v_max` and the last steering command divided by `s_max`.
//!
//! Both output `[1, 2]` in `[-1, 1]`: steering as a fraction of `s_max`, and speed mapped
//! linearly onto `[v_min, v_max]`. The resampling is by angle (bin `k` covers the same
//! fraction of the field of view for any beam count), so a model trained on 1080-beam scans
//! reads 2160-beam scans the same way.

use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::path::PathBuf;
use tract_onnx::prelude::*;
use unicorn_core::msgs::AckermannCmd;
use unicorn_zoo::{Driver, DriverSpec, Obs, Policy, RegistryError, SlotCtx};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Layout {
    Scan1d,
    Mlp,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OnnxPolicyParams {
    pub model: PathBuf,
    pub layout: Layout,
    pub n_bins: usize,
    #[serde(default = "d_clip")]
    pub range_clip: f64,
    #[serde(default = "d_vmin")]
    pub v_min: f64,
    #[serde(default = "d_vmax")]
    pub v_max: f64,
    /// Steering limit the model's output is scaled by; 0 uses the vehicle's.
    #[serde(default)]
    pub s_max: f64,
}

fn d_clip() -> f64 {
    10.0
}
fn d_vmin() -> f64 {
    0.0
}
fn d_vmax() -> f64 {
    8.0
}

type Plan = std::sync::Arc<TypedSimplePlan>;

pub struct OnnxPolicy {
    pub params: OnnxPolicyParams,
    plan: Plan,
    name: &'static str,
    input: Vec<f32>,
    s_max: f64,
    last_steer: f64,
}

/// Fills `out` with `n_bins` values from `ranges`, by angle bins over the whole scan:
/// `min` pooling, or the bin's centre beam.
pub fn bin_scan(ranges: &[f64], n_bins: usize, clip: f64, min_pool: bool, out: &mut Vec<f32>) {
    let n = ranges.len();
    for k in 0..n_bins {
        let (lo, hi) = (
            k * n / n_bins,
            ((k + 1) * n / n_bins).max(k * n / n_bins + 1).min(n),
        );
        let clean = |r: f64| {
            if r.is_finite() {
                r.clamp(0.0, clip)
            } else {
                clip
            }
        };
        let v = if n == 0 {
            clip
        } else if min_pool {
            ranges[lo..hi]
                .iter()
                .map(|&r| clean(r))
                .fold(clip, f64::min)
        } else {
            clean(ranges[((lo + hi) / 2).min(n - 1)])
        };
        out.push((v / clip) as f32);
    }
}

impl OnnxPolicy {
    pub fn load(params: OnnxPolicyParams, name: &'static str) -> Result<Self, String> {
        let shape: Vec<usize> = match params.layout {
            Layout::Scan1d => vec![1, 1, params.n_bins],
            Layout::Mlp => vec![1, params.n_bins + 2],
        };
        let plan = tract_onnx::onnx()
            .model_for_path(&params.model)
            .and_then(|m| m.with_input_fact(0, f32::fact(&shape).into()))
            .and_then(|m| m.into_optimized())
            .and_then(|m| m.into_runnable())
            .map_err(|e| format!("{}: {e}", params.model.display()))?;
        Ok(Self {
            params,
            plan,
            name,
            input: Vec::new(),
            s_max: 0.4189,
            last_steer: 0.0,
        })
    }

    /// Runs the model on one observation; returns the raw `[-1, 1]` outputs.
    pub fn infer(&mut self, ranges: &[f64], speed: f64) -> Result<[f32; 2], String> {
        let p = &self.params;
        self.input.clear();
        let shape: Vec<usize> = match p.layout {
            Layout::Scan1d => {
                bin_scan(ranges, p.n_bins, p.range_clip, false, &mut self.input);
                vec![1, 1, p.n_bins]
            }
            Layout::Mlp => {
                bin_scan(ranges, p.n_bins, p.range_clip, true, &mut self.input);
                self.input.push((speed / p.v_max) as f32);
                self.input.push((self.last_steer / self.s_max) as f32);
                vec![1, p.n_bins + 2]
            }
        };
        let input = std::mem::take(&mut self.input);
        let r = self.run_raw(&shape, &input);
        self.input = input;
        let v = r?;
        match v.as_slice() {
            [a, b, ..] => Ok([*a, *b]),
            _ => Err("model output has fewer than 2 values".into()),
        }
    }

    /// Runs the model on an already-prepared input of `shape`.
    pub fn run_raw(&self, shape: &[usize], input: &[f32]) -> Result<Vec<f32>, String> {
        let t = Tensor::from_shape(shape, input).map_err(|e| e.to_string())?;
        let out = self.plan.run(tvec!(t.into())).map_err(|e| e.to_string())?;
        let v = out[0]
            .to_plain_array_view::<f32>()
            .map_err(|e| e.to_string())?;
        Ok(v.iter().copied().collect())
    }
}

impl Policy for OnnxPolicy {
    fn name(&self) -> &'static str {
        self.name
    }

    fn reset(&mut self, ctx: &SlotCtx) {
        self.s_max = if self.params.s_max > 0.0 {
            self.params.s_max
        } else {
            ctx.vehicle.s_max
        };
        self.last_steer = 0.0;
    }

    fn act(&mut self, obs: &Obs) -> AckermannCmd {
        let speed = obs.odom.vx.hypot(obs.odom.vy);
        let Ok([a, b]) = self.infer(&obs.scan.ranges, speed) else {
            return AckermannCmd::default();
        };
        let (a, b) = (f64::from(a).clamp(-1.0, 1.0), f64::from(b).clamp(-1.0, 1.0));
        let steer = a * self.s_max;
        self.last_steer = steer;
        let p = &self.params;
        AckermannCmd {
            steering_angle: steer,
            speed: p.v_min + 0.5 * (b + 1.0) * (p.v_max - p.v_min),
            ..Default::default()
        }
    }
}

/// Driver names this crate adds.
pub const LEARNED_DRIVER_NAMES: &[&str] = &["tinylidarnet", "ppo"];

/// Builds `tinylidarnet` or `ppo` (params: [`OnnxPolicyParams`]; `layout` and `n_bins`
/// default to 1080-bin `scan1d` and 108-bin `mlp`). `None` for other names.
pub fn build_learned(spec: &DriverSpec) -> Option<Result<(Driver, Value), RegistryError>> {
    let (layout, n_bins, name): (Layout, usize, &'static str) = match spec.name.as_str() {
        "tinylidarnet" => (Layout::Scan1d, 1080, "tinylidarnet"),
        "ppo" => (Layout::Mlp, 108, "ppo"),
        _ => return None,
    };
    let err = |e: String| RegistryError::Params(spec.name.clone(), e);
    let mut obj = match &spec.params {
        Value::Object(m) => m.clone(),
        _ => return Some(Err(err("needs {\"model\": \"<path>.onnx\"}".into()))),
    };
    obj.entry("layout").or_insert(serde_json::json!(layout));
    obj.entry("n_bins").or_insert(serde_json::json!(n_bins));
    let p: OnnxPolicyParams = match serde_json::from_value(Value::Object(obj)) {
        Ok(p) => p,
        Err(e) => return Some(Err(err(e.to_string()))),
    };
    let echo = serde_json::to_value(&p).unwrap_or(Value::Null);
    Some(
        OnnxPolicy::load(p, name)
            .map(|pol| (Driver::EndToEnd(Box::new(pol)), echo))
            .map_err(err),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn binning_is_by_angle_and_independent_of_beam_count() {
        let a: Vec<f64> = (0..2160).map(|i| (i / 2) as f64 * 0.01).collect();
        let b: Vec<f64> = (0..1080).map(|i| i as f64 * 0.01).collect();
        let (mut x, mut y) = (Vec::new(), Vec::new());
        bin_scan(&a, 108, 100.0, true, &mut x);
        bin_scan(&b, 108, 100.0, true, &mut y);
        assert_eq!(x, y);
        let mut z = Vec::new();
        bin_scan(&[f64::NAN, 50.0, -1.0], 3, 10.0, false, &mut z);
        assert_eq!(z, vec![1.0, 1.0, 0.0]);
    }
}
