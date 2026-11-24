//! DBSCAN baseline detector.
//!
//! Clustering: M. Ester, H.-P. Kriegel, J. Sander, X. Xu, "A Density-Based Algorithm for
//! Discovering Clusters in Large Spatial Databases with Noise", KDD 1996, reimplemented
//! (O(n²) neighbour search; n is the few hundred in-track points).
//!
//! Pipeline per tick:
//! 1. scan endpoints in the map frame, closer than `max_range`;
//! 2. drop wall points: those within `wall_margin` of an occupied cell of the prior map
//!    (without a map, those outside the reference line's `d_left`/`d_right` minus the margin);
//! 3. DBSCAN (`eps`, `min_pts`); clusters whose extent is outside `[min_size, max_size]`
//!    are dropped;
//! 4. greedy nearest-neighbour association to existing tracks within `gate`, an α-β filter
//!    on position and velocity, deletion after `ttl` seconds unseen, publication after
//!    `min_hits` hits. A track is static when its filtered speed is below `static_speed`.

use super::frenet_box;
use crate::obs::{Obs, SlotCtx};
use crate::slots::Detector;
use serde::{Deserialize, Serialize};
use unicorn_core::msgs::Obstacle;
use unicorn_core::FrenetConverter;
use unicorn_sim::GridMap;

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DbscanParams {
    pub max_range: f64,
    pub wall_margin: f64,
    pub eps: f64,
    pub min_pts: usize,
    pub min_size: f64,
    pub max_size: f64,
    pub gate: f64,
    pub alpha: f64,
    pub beta: f64,
    pub ttl: f64,
    pub min_hits: u32,
    pub static_speed: f64,
}

impl Default for DbscanParams {
    fn default() -> Self {
        Self {
            max_range: 8.0,
            wall_margin: 0.25,
            eps: 0.25,
            min_pts: 4,
            min_size: 0.05,
            max_size: 0.9,
            gate: 0.8,
            alpha: 0.5,
            beta: 0.2,
            ttl: 0.5,
            min_hits: 3,
            static_speed: 0.5,
        }
    }
}

#[derive(Debug, Clone)]
struct Track {
    id: i32,
    x: f64,
    y: f64,
    vx: f64,
    vy: f64,
    size: f64,
    hits: u32,
    last_seen: f64,
    last_update: f64,
}

pub struct Dbscan {
    pub params: DbscanParams,
    conv: Option<FrenetConverter>,
    map: Option<GridMap>,
    bounds: Vec<(f64, f64)>,
    laser_x: f64,
    pts: Vec<[f64; 2]>,
    labels: Vec<i32>,
    neigh: Vec<usize>,
    queue: Vec<usize>,
    clusters: Vec<([f64; 2], f64)>,
    tracks: Vec<Track>,
    next_id: i32,
}

impl Dbscan {
    pub fn new(params: DbscanParams) -> Self {
        Self {
            params,
            conv: None,
            map: None,
            bounds: Vec::new(),
            laser_x: 0.27,
            pts: Vec::new(),
            labels: Vec::new(),
            neigh: Vec::new(),
            queue: Vec::new(),
            clusters: Vec::new(),
            tracks: Vec::new(),
            next_id: 1,
        }
    }

    /// Cluster centres and extents of the last tick, before tracking.
    pub fn clusters(&self) -> &[([f64; 2], f64)] {
        &self.clusters
    }

    fn in_track(&self, x: f64, y: f64, s_hint: f64) -> bool {
        let m = self.params.wall_margin;
        if let Some(map) = &self.map {
            return map.world_to_cell(x, y).is_some() && map.distance_at(x, y) > m;
        }
        let Some(conv) = &self.conv else { return true };
        let (s, d) = conv.get_frenet_seeded(x, y, s_hint);
        let n = self.bounds.len();
        if n == 0 {
            return true;
        }
        let i = ((s / conv.length()) * n as f64) as usize % n;
        let (dr, dl) = self.bounds[i];
        d < dl - m && d > -(dr - m)
    }

    /// DBSCAN over `self.pts` into `self.clusters`.
    fn cluster(&mut self) {
        let p = self.params;
        let n = self.pts.len();
        self.labels.clear();
        self.labels.resize(n, -2); // -2 unvisited, -1 noise, >= 0 cluster
        self.clusters.clear();
        let eps2 = p.eps * p.eps;
        let mut c = 0;
        for i in 0..n {
            if self.labels[i] != -2 {
                continue;
            }
            neighbours(&self.pts, i, eps2, &mut self.neigh);
            if self.neigh.len() < p.min_pts {
                self.labels[i] = -1;
                continue;
            }
            self.labels[i] = c;
            self.queue.clear();
            self.queue
                .extend(self.neigh.iter().copied().filter(|&j| j != i));
            let mut k = 0;
            while k < self.queue.len() {
                let j = self.queue[k];
                k += 1;
                if self.labels[j] == -1 {
                    self.labels[j] = c;
                }
                if self.labels[j] != -2 {
                    continue;
                }
                self.labels[j] = c;
                neighbours(&self.pts, j, eps2, &mut self.neigh);
                if self.neigh.len() >= p.min_pts {
                    self.queue.extend_from_slice(&self.neigh);
                }
            }
            c += 1;
        }
        for ci in 0..c {
            let (mut sx, mut sy, mut cnt) = (0.0, 0.0, 0.0);
            let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
            for (q, &l) in self.pts.iter().zip(&self.labels) {
                if l == ci {
                    sx += q[0];
                    sy += q[1];
                    cnt += 1.0;
                    for a in 0..2 {
                        lo[a] = lo[a].min(q[a]);
                        hi[a] = hi[a].max(q[a]);
                    }
                }
            }
            let size = (hi[0] - lo[0]).hypot(hi[1] - lo[1]);
            if cnt > 0.0 && size >= p.min_size && size <= p.max_size {
                self.clusters.push(([sx / cnt, sy / cnt], size));
            }
        }
    }

    fn track(&mut self, t: f64) {
        let p = self.params;
        let mut used = vec![false; self.clusters.len()];
        for tr in &mut self.tracks {
            let dt = (t - tr.last_update).max(1e-3);
            let (px, py) = (tr.x + tr.vx * dt, tr.y + tr.vy * dt);
            let mut best: Option<(usize, f64)> = None;
            for (k, (c, _)) in self.clusters.iter().enumerate() {
                if used[k] {
                    continue;
                }
                let d = (c[0] - px).hypot(c[1] - py);
                if d < p.gate && best.is_none_or(|b| d < b.1) {
                    best = Some((k, d));
                }
            }
            match best {
                Some((k, _)) => {
                    used[k] = true;
                    let (c, size) = self.clusters[k];
                    let (rx, ry) = (c[0] - px, c[1] - py);
                    tr.x = px + p.alpha * rx;
                    tr.y = py + p.alpha * ry;
                    tr.vx += p.beta * rx / dt;
                    tr.vy += p.beta * ry / dt;
                    tr.size = 0.7 * tr.size + 0.3 * size;
                    tr.hits += 1;
                    tr.last_seen = t;
                }
                None => {
                    tr.x = px;
                    tr.y = py;
                }
            }
            tr.last_update = t;
        }
        self.tracks.retain(|tr| t - tr.last_seen <= p.ttl);
        for (k, (c, size)) in self.clusters.iter().enumerate() {
            if !used[k] {
                self.tracks.push(Track {
                    id: self.next_id,
                    x: c[0],
                    y: c[1],
                    vx: 0.0,
                    vy: 0.0,
                    size: *size,
                    hits: 1,
                    last_seen: t,
                    last_update: t,
                });
                self.next_id += 1;
            }
        }
    }
}

fn neighbours(pts: &[[f64; 2]], i: usize, eps2: f64, out: &mut Vec<usize>) {
    out.clear();
    let a = pts[i];
    for (j, b) in pts.iter().enumerate() {
        if (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) <= eps2 {
            out.push(j);
        }
    }
}

impl Detector for Dbscan {
    fn name(&self) -> &'static str {
        "dbscan"
    }

    fn reset(&mut self, ctx: &SlotCtx) {
        self.conv = Some(ctx.refline.conv.clone());
        self.map = ctx.prior_map.cloned();
        self.bounds = ctx
            .refline
            .wpnts
            .iter()
            .map(|w| (w.d_right, w.d_left))
            .collect();
        self.laser_x = ctx.laser_x;
        self.tracks.clear();
        self.next_id = 1;
    }

    fn detect(&mut self, obs: &Obs, out: &mut Vec<Obstacle>) {
        let o = obs.odom;
        let sc = obs.scan;
        let (sy, cy) = o.yaw.sin_cos();
        let (lx, ly) = (o.x + self.laser_x * cy, o.y + self.laser_x * sy);
        let s_hint = obs.frenet.map_or(0.0, |f| f.s);
        let mut pts = std::mem::take(&mut self.pts);
        pts.clear();
        for (i, &r) in sc.ranges.iter().enumerate() {
            if !r.is_finite() || r <= 0.05 || r > self.params.max_range {
                continue;
            }
            let a = o.yaw + sc.angle_min + i as f64 * sc.angle_increment;
            let (x, y) = (lx + r * a.cos(), ly + r * a.sin());
            if self.in_track(x, y, s_hint) {
                pts.push([x, y]);
            }
        }
        self.pts = pts;
        self.cluster();
        self.track(obs.stamp);

        out.clear();
        let Some(conv) = &self.conv else { return };
        for tr in &self.tracks {
            if tr.hits < self.params.min_hits || tr.last_seen < obs.stamp - 1e-9 {
                continue;
            }
            let mut ob = Obstacle {
                id: tr.id,
                x_m: tr.x,
                y_m: tr.y,
                size: tr.size,
                is_visible: true,
                ..Default::default()
            };
            frenet_box(&mut ob, conv, Some(s_hint));
            let (tx, ty) = conv.derivative(ob.s_center);
            let n = tx.hypot(ty).max(1e-9);
            let (tx, ty) = (tx / n, ty / n);
            ob.vs = tr.vx * tx + tr.vy * ty;
            ob.vd = -tr.vx * ty + tr.vy * tx;
            ob.is_static = tr.vx.hypot(tr.vy) < self.params.static_speed;
            out.push(ob);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dbscan_separates_two_blobs_and_marks_noise() {
        let mut d = Dbscan::new(DbscanParams::default());
        for k in 0..6 {
            d.pts.push([1.0 + 0.02 * k as f64, 0.0]);
            d.pts.push([3.0, 0.02 * k as f64]);
        }
        d.pts.push([10.0, 10.0]);
        d.cluster();
        assert_eq!(d.clusters.len(), 2);
        assert_eq!(*d.labels.last().unwrap(), -1);
        let mut xs: Vec<f64> = d.clusters.iter().map(|c| c.0[0]).collect();
        xs.sort_by(f64::total_cmp);
        assert!((xs[0] - 1.05).abs() < 1e-9 && (xs[1] - 3.0).abs() < 1e-9);
    }

    #[test]
    fn tracker_keeps_ids_and_estimates_velocity() {
        let mut d = Dbscan::new(DbscanParams::default());
        for k in 0..50 {
            let t = k as f64 * 0.02;
            d.clusters = vec![([2.0 * t, 1.0], 0.4)];
            d.track(t);
        }
        assert_eq!(d.tracks.len(), 1);
        let tr = &d.tracks[0];
        assert_eq!(tr.id, 1);
        assert!((tr.vx - 2.0).abs() < 0.1, "{}", tr.vx);
        // A gap longer than the ttl deletes the track.
        d.clusters.clear();
        d.track(2.0);
        assert!(d.tracks.is_empty());
    }
}
