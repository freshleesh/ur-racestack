//! Oracle detector: true objects from the simulator, as `SURVEY.md` §7's "oracle" switch.
//! It sees every object within `max_range` of the car (no occlusion), with exact position
//! and velocity and a stable id.

use super::frenet_box;
use crate::obs::{Obs, SlotCtx};
use crate::slots::Detector;
use serde::{Deserialize, Serialize};
use unicorn_core::msgs::Obstacle;
use unicorn_core::FrenetConverter;

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct OracleParams {
    pub max_range: f64,
    /// Only objects ahead of the car (positive projection on its heading), like a LiDAR
    /// with a 270 degree field of view would mostly see.
    pub only_front: bool,
}

impl Default for OracleParams {
    fn default() -> Self {
        // The stack's tracker range ahead (`dist_infront` 8 m); objects behind are not
        // reported, as the tracker deletes them (`dist_deletion`).
        Self {
            max_range: 8.0,
            only_front: true,
        }
    }
}

pub struct Oracle {
    pub params: OracleParams,
    conv: Option<FrenetConverter>,
}

impl Oracle {
    pub fn new(params: OracleParams) -> Self {
        Self { params, conv: None }
    }
}

impl Detector for Oracle {
    fn name(&self) -> &'static str {
        "oracle"
    }

    fn reset(&mut self, ctx: &SlotCtx) {
        self.conv = Some(ctx.refline.conv.clone());
    }

    fn detect(&mut self, obs: &Obs, out: &mut Vec<Obstacle>) {
        out.clear();
        let Some(conv) = &self.conv else { return };
        let o = obs.odom;
        let (sy, cy) = o.yaw.sin_cos();
        for t in obs.truth {
            let (dx, dy) = (t.x - o.x, t.y - o.y);
            if dx.hypot(dy) > self.params.max_range {
                continue;
            }
            if self.params.only_front && dx * cy + dy * sy < 0.0 {
                continue;
            }
            let mut ob = Obstacle {
                id: t.id,
                x_m: t.x,
                y_m: t.y,
                theta: t.yaw,
                size: t.length.max(t.width),
                is_static: t.is_static,
                is_visible: true,
                ..Default::default()
            };
            frenet_box(&mut ob, conv, None);
            // Frenet velocity from the heading relative to the line tangent.
            let (tx, ty) = conv.derivative(ob.s_center);
            let psi = ty.atan2(tx);
            let (sd, cd) = (t.yaw - psi).sin_cos();
            ob.vs = t.v * cd;
            ob.vd = t.v * sd;
            out.push(ob);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::obs::{RefLine, TruthObject};
    use crate::testing::default_track;
    use unicorn_core::msgs::{LaserScan, Odom};

    #[test]
    fn reports_exact_frenet_state_within_the_gate_only() {
        let t = default_track();
        let line: &RefLine = &t.refline;
        let veh = unicorn_sim::VehicleParams::default();
        let mut o = Oracle::new(OracleParams::default());
        o.reset(&SlotCtx {
            vehicle: &veh,
            refline: line,
            track_name: "stadium",
            dt: 0.02,
            seed: 0,
            laser_x: 0.27,
            prior_map: None,
            track_dir: None,
        });
        // Bottom straight runs +x at y = -radius.
        let w = line.wpnts[0];
        let ahead = |dx: f64, d: f64, v: f64, id: i32| TruthObject {
            id,
            x: w.x_m + dx,
            y: w.y_m + d,
            yaw: 0.0,
            v,
            length: 0.58,
            width: 0.2,
            is_static: v == 0.0,
        };
        let truth = [
            ahead(3.0, 0.2, 2.0, 1),
            ahead(-3.0, 0.0, 0.0, 2),
            ahead(20.0, 0.0, 0.0, 3),
        ];
        let odom = Odom {
            x: w.x_m,
            y: w.y_m,
            yaw: 0.0,
            ..Default::default()
        };
        let scan = LaserScan::default();
        let obs = Obs {
            stamp: 0.0,
            odom: &odom,
            frenet: None,
            scan: &scan,
            refline: line,
            obstacles: &[],
            steer: 0.0,
            truth: &truth,
        };
        let mut out = Vec::new();
        o.detect(&obs, &mut out);
        // Only the object 3 m ahead: the one behind and the one 20 m ahead are gated out.
        assert_eq!(out.len(), 1);
        let d = &out[0];
        assert_eq!(d.id, 1);
        assert!((d.d_center - 0.2).abs() < 0.02, "{}", d.d_center);
        assert!((d.vs - 2.0).abs() < 0.02 && d.vd.abs() < 0.05);
        assert!(!d.is_static);
        assert!(d.s_start <= d.s_center && d.s_center <= d.s_end);
    }
}
