//! Reference implementations for `creating_autonomous_car/perception`.
//!
//! `perception/detect.py` and `perception/tracking.py` there are student skeletons: every method
//! is a TODO that returns an empty result or a placeholder. There is no behaviour to port. This
//! module is NEW code following the numbered steps in their docstrings. It keeps their names,
//! defaults and types, and has no Python baseline to compare with.

use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Point2 {
    pub x: f64,
    pub y: f64,
}

/// `DetectedObstacle`, in the sensor frame.
#[derive(Debug, Clone, PartialEq)]
pub struct DetectedObstacle {
    pub cx: f64,
    pub cy: f64,
    pub width: f64,
    pub height: f64,
    pub num_points: usize,
    pub points: Vec<Point2>,
    pub id: i32,
}

fn scan_to_cartesian(
    ranges: &[f64],
    angle_min: f64,
    angle_increment: f64,
    min_range: f64,
    max_range: f64,
) -> Vec<Point2> {
    ranges
        .iter()
        .enumerate()
        .filter(|(_, r)| r.is_finite() && **r >= min_range && **r <= max_range)
        .map(|(i, &r)| {
            let a = angle_min + i as f64 * angle_increment;
            Point2 {
                x: r * a.cos(),
                y: r * a.sin(),
            }
        })
        .collect()
}

/// `_cluster_to_obstacle`: centroid and axis-aligned box. `cluster` must not be empty.
fn cluster_to_obstacle(cluster: Vec<Point2>, id: i32) -> DetectedObstacle {
    let n = cluster.len() as f64;
    let (mut sx, mut sy) = (0.0, 0.0);
    let (mut lo_x, mut hi_x) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut lo_y, mut hi_y) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in &cluster {
        sx += p.x;
        sy += p.y;
        lo_x = lo_x.min(p.x);
        hi_x = hi_x.max(p.x);
        lo_y = lo_y.min(p.y);
        hi_y = hi_y.max(p.y);
    }
    DetectedObstacle {
        cx: sx / n,
        cy: sy / n,
        width: hi_x - lo_x,
        height: hi_y - lo_y,
        num_points: cluster.len(),
        points: cluster,
        id,
    }
}

/// `LidarDetector`: splits the ordered points wherever consecutive ones jump apart.
#[derive(Debug, Clone, Copy)]
pub struct LidarDetector {
    pub cluster_threshold: f64,
    pub min_points: usize,
    pub max_range: f64,
    pub min_range: f64,
}

impl Default for LidarDetector {
    fn default() -> Self {
        Self {
            cluster_threshold: 0.3,
            min_points: 3,
            max_range: 10.0,
            min_range: 0.05,
        }
    }
}

impl LidarDetector {
    pub fn detect(
        &self,
        ranges: &[f64],
        angle_min: f64,
        angle_increment: f64,
    ) -> Vec<DetectedObstacle> {
        let points = scan_to_cartesian(
            ranges,
            angle_min,
            angle_increment,
            self.min_range,
            self.max_range,
        );
        let mut clusters: Vec<Vec<Point2>> = Vec::new();
        for p in points {
            match clusters.last_mut() {
                Some(c)
                    if c.last().is_some_and(|q| {
                        (p.x - q.x).hypot(p.y - q.y) <= self.cluster_threshold
                    }) =>
                {
                    c.push(p)
                }
                _ => clusters.push(vec![p]),
            }
        }
        clusters
            .into_iter()
            .filter(|c| c.len() >= self.min_points)
            .enumerate()
            .map(|(i, c)| cluster_to_obstacle(c, i as i32))
            .collect()
    }
}

/// `DBSCANDetector`. Quadratic in the number of points.
#[derive(Debug, Clone, Copy)]
pub struct DbscanDetector {
    pub eps: f64,
    pub min_samples: usize,
    pub max_range: f64,
    pub min_range: f64,
}

impl Default for DbscanDetector {
    fn default() -> Self {
        Self {
            eps: 0.3,
            min_samples: 3,
            max_range: 10.0,
            min_range: 0.05,
        }
    }
}

impl DbscanDetector {
    pub fn detect(
        &self,
        ranges: &[f64],
        angle_min: f64,
        angle_increment: f64,
    ) -> Vec<DetectedObstacle> {
        let points = scan_to_cartesian(
            ranges,
            angle_min,
            angle_increment,
            self.min_range,
            self.max_range,
        );
        let neighbours = |i: usize| -> Vec<usize> {
            (0..points.len())
                .filter(|&j| {
                    (points[i].x - points[j].x).hypot(points[i].y - points[j].y) <= self.eps
                })
                .collect()
        };
        let mut label: Vec<Option<usize>> = vec![None; points.len()];
        let mut visited = vec![false; points.len()];
        let mut clusters: Vec<Vec<Point2>> = Vec::new();
        for i in 0..points.len() {
            if visited[i] {
                continue;
            }
            visited[i] = true;
            let seeds = neighbours(i);
            if seeds.len() < self.min_samples {
                continue; // noise, unless a later core point claims it
            }
            let id = clusters.len();
            clusters.push(Vec::new());
            label[i] = Some(id);
            let mut stack = seeds;
            while let Some(j) = stack.pop() {
                if !visited[j] {
                    visited[j] = true;
                    let more = neighbours(j);
                    if more.len() >= self.min_samples {
                        stack.extend(more);
                    }
                }
                if label[j].is_none() {
                    label[j] = Some(id);
                }
            }
        }
        for (i, l) in label.iter().enumerate() {
            if let Some(id) = l {
                clusters[*id].push(points[i]);
            }
        }
        clusters
            .into_iter()
            .enumerate()
            .map(|(i, c)| cluster_to_obstacle(c, i as i32))
            .collect()
    }
}

/// `TrackedObstacle`.
#[derive(Debug, Clone, PartialEq)]
pub struct TrackedObstacle {
    pub track_id: i32,
    pub cx: f64,
    pub cy: f64,
    pub vx: f64,
    pub vy: f64,
    pub width: f64,
    pub height: f64,
    pub hits: u32,
    pub coasted: u32,
}

/// `ObstacleTracker`: constant-velocity prediction with greedy nearest-neighbour association.
/// Ids belong to the tracker instance, unlike the skeleton's class-level `_Track._next_id`.
#[derive(Debug, Clone)]
pub struct ObstacleTracker {
    pub max_coasting: u32,
    pub association_threshold: f64,
    pub min_hits: u32,
    next_id: i32,
    tracks: BTreeMap<i32, TrackedObstacle>,
}

impl ObstacleTracker {
    pub fn new(max_coasting: u32, association_threshold: f64, min_hits: u32) -> Self {
        Self {
            max_coasting,
            association_threshold,
            min_hits,
            next_id: 0,
            tracks: BTreeMap::new(),
        }
    }

    /// Runs the seven steps listed in the skeleton's `update` docstring.
    pub fn update(&mut self, detections: &[DetectedObstacle], dt: f64) -> Vec<TrackedObstacle> {
        for t in self.tracks.values_mut() {
            t.cx += t.vx * dt;
            t.cy += t.vy * dt;
        }

        let mut pairs: Vec<(f64, i32, usize)> = Vec::new();
        for (&id, t) in &self.tracks {
            for (j, d) in detections.iter().enumerate() {
                let dist = (t.cx - d.cx).hypot(t.cy - d.cy);
                if dist <= self.association_threshold {
                    pairs.push((dist, id, j));
                }
            }
        }
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));

        let mut det_used = vec![false; detections.len()];
        let mut matched: Vec<i32> = Vec::new();
        for &(_, id, j) in &pairs {
            if det_used[j] || matched.contains(&id) {
                continue;
            }
            det_used[j] = true;
            matched.push(id);
            if let Some(t) = self.tracks.get_mut(&id) {
                let d = &detections[j];
                if dt > 0.0 {
                    // `t` was predicted forward, so this is its previous position plus a velocity
                    // correction: the measured displacement over `dt`.
                    t.vx += (d.cx - t.cx) / dt;
                    t.vy += (d.cy - t.cy) / dt;
                }
                t.cx = d.cx;
                t.cy = d.cy;
                t.width = d.width;
                t.height = d.height;
                t.hits += 1;
                t.coasted = 0;
            }
        }

        let max_coasting = self.max_coasting;
        self.tracks.retain(|id, t| {
            if !matched.contains(id) {
                t.coasted += 1;
            }
            t.coasted <= max_coasting
        });

        for (j, d) in detections.iter().enumerate() {
            if !det_used[j] {
                let track_id = self.next_id;
                self.next_id += 1;
                self.tracks.insert(
                    track_id,
                    TrackedObstacle {
                        track_id,
                        cx: d.cx,
                        cy: d.cy,
                        vx: 0.0,
                        vy: 0.0,
                        width: d.width,
                        height: d.height,
                        hits: 1,
                        coasted: 0,
                    },
                );
            }
        }

        self.tracks
            .values()
            .filter(|t| t.hits >= self.min_hits)
            .cloned()
            .collect()
    }

    pub fn reset(&mut self) {
        self.tracks.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A wall of 40 beams at 2 m, a gap, then a blob of 5 beams at 1 m, on a 0.25 degree scan.
    fn scan() -> Vec<f64> {
        let mut r = vec![f64::INFINITY; 100];
        r[0..40].fill(2.0);
        r[60..65].fill(1.0);
        r
    }

    #[test]
    fn jump_detector_separates_clusters_and_rejects_invalid_ranges() {
        let dets = LidarDetector::default().detect(&scan(), 0.0, 0.25f64.to_radians());
        assert_eq!(dets.len(), 2);
        assert_eq!((dets[0].num_points, dets[1].num_points), (40, 5));
        assert_eq!((dets[0].id, dets[1].id), (0, 1));
    }

    #[test]
    fn dbscan_finds_the_same_clusters() {
        let dets = DbscanDetector::default().detect(&scan(), 0.0, 0.25f64.to_radians());
        assert_eq!(dets.len(), 2);
        let mut sizes: Vec<usize> = dets.iter().map(|d| d.num_points).collect();
        sizes.sort();
        assert_eq!(sizes, vec![5, 40]);
    }

    #[test]
    fn empty_scan_gives_no_detections() {
        assert!(LidarDetector::default().detect(&[], 0.0, 0.01).is_empty());
        assert!(DbscanDetector::default()
            .detect(&[f64::NAN; 4], 0.0, 0.01)
            .is_empty());
    }

    fn det(cx: f64, cy: f64) -> DetectedObstacle {
        DetectedObstacle {
            cx,
            cy,
            width: 0.1,
            height: 0.1,
            num_points: 3,
            points: Vec::new(),
            id: 0,
        }
    }

    #[test]
    fn tracker_keeps_id_estimates_velocity_and_deletes_after_coasting() {
        let mut t = ObstacleTracker::new(2, 1.0, 1);
        let first = t.update(&[det(0.0, 0.0)], 0.1);
        let id = first[0].track_id;
        t.update(&[det(0.1, 0.0)], 0.1);
        let third = t.update(&[det(0.2, 0.0)], 0.1);
        assert_eq!(third.len(), 1);
        assert_eq!(third[0].track_id, id);
        assert!((third[0].vx - 1.0).abs() < 1e-9, "vx {}", third[0].vx);

        // Coasts along its velocity for max_coasting ticks, then disappears.
        let coast = t.update(&[], 0.1);
        assert!((coast[0].cx - 0.3).abs() < 1e-9);
        assert_eq!(t.update(&[], 0.1).len(), 1);
        assert!(t.update(&[], 0.1).is_empty());
    }

    #[test]
    fn tracker_opens_a_new_track_beyond_the_gate() {
        let mut t = ObstacleTracker::new(5, 1.0, 1);
        t.update(&[det(0.0, 0.0)], 0.1);
        let out = t.update(&[det(5.0, 0.0)], 0.1);
        assert_eq!(out.len(), 2);
    }
}
