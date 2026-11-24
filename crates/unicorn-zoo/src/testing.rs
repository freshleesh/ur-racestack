//! Synthetic track and a minimal closed loop, for smoke tests that do not depend on
//! external map files. The full runner with metrics is in `unicorn-bench`.

use crate::obs::{FrenetState, Obs, RefLine, SlotCtx};
use crate::simio::{laser_scan_for, odom_from_state, SIM_LASER_X};
use crate::slots::Driver;
use crate::track::{apply_speed_profile, wpnts_from_centerline, SpeedProfile};
use std::sync::Arc;
use unicorn_sim::{GridMap, Simulator, SimulatorConfig};

/// A stadium-shaped track: two straights joined by semicircles, driven counter-clockwise.
pub struct SynthTrack {
    pub map: Arc<GridMap>,
    pub refline: RefLine,
    pub straight: f64,
    pub radius: f64,
    pub width: f64,
}

fn stadium_point(straight: f64, radius: f64, u: f64) -> (f64, f64) {
    let (l, r) = (straight, radius);
    let arc = std::f64::consts::PI * r;
    let total = 2.0 * l + 2.0 * arc;
    let u = u.rem_euclid(total);
    if u < l {
        (-l / 2.0 + u, -r)
    } else if u < l + arc {
        let a = -std::f64::consts::FRAC_PI_2 + (u - l) / r;
        (l / 2.0 + r * a.cos(), r * a.sin())
    } else if u < 2.0 * l + arc {
        (l / 2.0 - (u - l - arc), r)
    } else {
        let a = std::f64::consts::FRAC_PI_2 + (u - 2.0 * l - arc) / r;
        (-l / 2.0 + r * a.cos(), r * a.sin())
    }
}

fn stadium_distance(straight: f64, radius: f64, x: f64, y: f64) -> f64 {
    let h = straight / 2.0;
    if x.abs() <= h {
        (y.abs() - radius).abs()
    } else {
        let cx = if x > 0.0 { h } else { -h };
        ((x - cx).hypot(y) - radius).abs()
    }
}

/// Builds the stadium map (0.05 m cells) and a curvature-limited centreline.
pub fn stadium(straight: f64, radius: f64, width: f64) -> SynthTrack {
    let res = 0.05;
    let margin = width + 1.0;
    let (x0, y0) = (-straight / 2.0 - radius - margin, -radius - margin);
    let w = ((straight + 2.0 * (radius + margin)) / res).ceil() as usize;
    let h = ((2.0 * (radius + margin)) / res).ceil() as usize;
    let mut grey = vec![0u8; w * h];
    for r in 0..h {
        for c in 0..w {
            let (x, y) = (x0 + (c as f64 + 0.5) * res, y0 + (r as f64 + 0.5) * res);
            if stadium_distance(straight, radius, x, y) < width / 2.0 {
                grey[r * w + c] = 255;
            }
        }
    }
    let map = GridMap::from_grey(&grey, w, h, res, x0, y0, 0.0).expect("stadium has walls");
    let total = 2.0 * straight + 2.0 * std::f64::consts::PI * radius;
    let n = (total / 0.1).round() as usize;
    let (xs, ys): (Vec<f64>, Vec<f64>) = (0..n)
        .map(|i| stadium_point(straight, radius, i as f64 * total / n as f64))
        .unzip();
    let half = vec![width / 2.0; n];
    let mut wp = wpnts_from_centerline(&xs, &ys, &half, &half, 5).expect("valid stadium");
    apply_speed_profile(
        &mut wp,
        SpeedProfile::CurvatureLimited {
            v_max: 6.0,
            a_lat: 5.0,
            a_acc: 4.0,
            a_dec: 5.0,
        },
    );
    SynthTrack {
        map: Arc::new(map),
        refline: RefLine::new(wp).expect("valid stadium line"),
        straight,
        radius,
        width,
    }
}

/// Default smoke-test track: 12 m straights, 4 m radius, 2.2 m wide (like the
/// f1tenth_racetracks corridors).
pub fn default_track() -> SynthTrack {
    stadium(12.0, 4.0, 2.2)
}

#[derive(Debug, Clone, Copy)]
pub struct SmokeResult {
    /// Distance travelled along the reference line [m].
    pub progress: f64,
    pub collided: bool,
    pub sim_time: f64,
    pub max_abs_d: f64,
}

/// Drives `driver` from the start of the reference line for `seconds` (sim at 100 Hz,
/// control at 50 Hz, 1080 beams, scan noise 0.01). Stops at the first collision.
pub fn drive(driver: &mut Driver, track: &SynthTrack, seconds: f64, seed: u64) -> SmokeResult {
    let cfg = SimulatorConfig {
        time_step: 0.01,
        num_beams: 1080,
        seed,
        ..Default::default()
    };
    let ctrl_every = 2usize;
    let mut sim = Simulator::new(cfg.clone(), track.map.clone());
    let line = &track.refline;
    let w0 = line.wpnts[0];
    sim.reset(&[[w0.x_m, w0.y_m, w0.psi_rad]]);
    let ctx = SlotCtx {
        vehicle: &cfg.params,
        refline: line,
        track_name: "stadium",
        dt: cfg.time_step * ctrl_every as f64,
        seed,
        laser_x: SIM_LASER_X,
        prior_map: Some(&track.map),
        track_dir: None,
    };
    driver.reset(&ctx);
    let mut scan = laser_scan_for(&cfg);
    let steps = (seconds / cfg.time_step).round() as usize;
    let (mut cmd, mut progress, mut prev_s, mut max_d) = ([0.0, 0.0], 0.0, 0.0, 0.0f64);
    let mut collided = false;
    let mut t = 0.0;
    for k in 0..steps {
        t = k as f64 * cfg.time_step;
        let st = sim.agents[0].state;
        let (s, d) = line.conv.get_frenet(st[0], st[1]);
        let mut ds = s - prev_s;
        if ds < -line.length / 2.0 {
            ds += line.length;
        } else if ds > line.length / 2.0 {
            ds -= line.length;
        }
        if k > 0 {
            progress += ds;
        }
        prev_s = s;
        max_d = max_d.max(d.abs());
        if k % ctrl_every == 0 {
            scan.ranges.copy_from_slice(&sim.observation().scans[0]);
            scan.stamp = t;
            let odom = odom_from_state(&st, t);
            let obs = Obs {
                stamp: t,
                odom: &odom,
                frenet: Some(FrenetState {
                    s,
                    d,
                    vs: st[3],
                    vd: 0.0,
                }),
                scan: &scan,
                refline: line,
                obstacles: &[],
                steer: st[2],
                truth: &[],
            };
            let c = driver.act(&obs);
            cmd = [c.steering_angle, c.speed];
        }
        if sim.step(&[cmd]).collisions[0] {
            collided = true;
            break;
        }
    }
    SmokeResult {
        progress,
        collided,
        sim_time: t,
        max_abs_d: max_d,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stadium_centreline_is_free_and_walls_are_at_half_width() {
        let t = default_track();
        for w in &t.refline.wpnts {
            assert!(t.map.distance_at(w.x_m, w.y_m) > 1.0, "{w:?}");
        }
        let total = 2.0 * 12.0 + 2.0 * std::f64::consts::PI * 4.0;
        assert!((t.refline.length - total).abs() < 0.05);
        // Straight speed reaches v_max; the turn is limited by a_lat / kappa.
        let vmax = t.refline.wpnts.iter().fold(0.0f64, |m, w| m.max(w.vx_mps));
        assert!((vmax - 6.0).abs() < 1e-9);
        let vmin = t.refline.wpnts.iter().fold(9.0f64, |m, w| m.min(w.vx_mps));
        assert!((vmin - (5.0f64 * 4.0).sqrt()).abs() < 0.15, "{vmin}");
    }
}
