//! The part of `tf2::BufferCore` needed for `lookupTransform(target, source, TimePointZero)`.
//!
//! As in tf2, a zero time means the latest common time: the oldest of the newest stamps along the
//! path between the two frames, ignoring static edges. Every edge is then read at that time, with
//! linear interpolation and slerp between samples. Dynamic samples are kept for 10 s, tf2's default
//! cache time, and the lookup fails when an edge has no data at the common time.
//! `baseline/gen_tf_fixtures.py` records the expected results from the real `tf2_ros.Buffer`.

use crate::detect::Transform;
use std::collections::{HashMap, VecDeque};

const CACHE_TIME_NS: i64 = 10_000_000_000;
const MAX_GRAPH_DEPTH: usize = 1000;
/// tf2's `QUATERNION_NORMALIZATION_TOLERANCE`, on the squared norm.
const QUATERNION_TOLERANCE: f64 = 10e-3;

type Quat = [f64; 4];
type V3 = [f64; 3];

#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum TfError {
    #[error("rejected transform: {0}")]
    Rejected(&'static str),
    #[error("frame `{0}` does not exist")]
    UnknownFrame(String),
    #[error("frames `{0}` and `{1}` are not connected")]
    NotConnected(String, String),
    #[error("no data for `{0}` at the latest common time")]
    Extrapolation(String),
    #[error("loop in the transform tree at `{0}`")]
    Loop(String),
}

#[derive(Debug, Clone)]
struct Sample {
    stamp: i64,
    parent: String,
    translation: V3,
    rotation: Quat,
}

#[derive(Debug, Clone)]
enum Cache {
    /// Time-insensitive: holds one sample, and a new one replaces it whatever its stamp.
    Static(Sample),
    /// Oldest first.
    Dynamic(VecDeque<Sample>),
}

impl Cache {
    fn latest(&self) -> Option<(i64, &str)> {
        match self {
            Cache::Static(s) => Some((0, &s.parent)),
            Cache::Dynamic(q) => q.back().map(|s| (s.stamp, s.parent.as_str())),
        }
    }

    /// `TimeCache::getData` / `StaticCache::getData`. `time` of 0 means the newest sample.
    fn at(&self, time: i64, frame: &str) -> Result<Sample, TfError> {
        let q = match self {
            Cache::Static(s) => return Ok(s.clone()),
            Cache::Dynamic(q) => q,
        };
        let extrapolation = || TfError::Extrapolation(frame.to_owned());
        let (first, last) = (
            q.front().ok_or_else(extrapolation)?,
            q.back().ok_or_else(extrapolation)?,
        );
        if time == 0 || time == last.stamp {
            return Ok(last.clone());
        }
        if time == first.stamp {
            return Ok(first.clone());
        }
        if q.len() == 1 || time > last.stamp || time < first.stamp {
            return Err(extrapolation());
        }
        let after = q.partition_point(|s| s.stamp < time);
        let (a, b) = (&q[after - 1], &q[after]);
        if a.parent != b.parent {
            // tf2 does not interpolate across a change of parent.
            return Ok(a.clone());
        }
        let ratio = ((time - a.stamp) as f64 * 1e-9) / ((b.stamp - a.stamp) as f64 * 1e-9);
        let translation = std::array::from_fn(|i| {
            a.translation[i] + ratio * (b.translation[i] - a.translation[i])
        });
        Ok(Sample {
            stamp: time,
            parent: a.parent.clone(),
            translation,
            rotation: slerp(&a.rotation, &b.rotation, ratio),
        })
    }
}

/// `tf2::Quaternion::slerp`.
fn slerp(a: &Quat, b: &Quat, t: f64) -> Quat {
    let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    let norm = |q: &Quat| (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    let cos = (dot / (norm(a) * norm(b))).clamp(-1.0, 1.0);
    let theta = cos.acos();
    if theta == 0.0 {
        return *a;
    }
    // tf2 takes `angle` from |dot| and flips the second endpoint when dot < 0.
    let theta = if dot < 0.0 { (-cos).acos() } else { theta };
    if theta == 0.0 {
        return *a;
    }
    let d = 1.0 / theta.sin();
    let (s0, mut s1) = (((1.0 - t) * theta).sin() * d, (t * theta).sin() * d);
    if dot < 0.0 {
        s1 = -s1;
    }
    let mut out = [0.0; 4];
    for i in 0..4 {
        out[i] = a[i] * s0 + b[i] * s1;
    }
    out
}

fn quat_mul(a: &Quat, b: &Quat) -> Quat {
    [
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] + a[1] * b[3] + a[2] * b[0] - a[0] * b[2],
        a[3] * b[2] + a[2] * b[3] + a[0] * b[1] - a[1] * b[0],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ]
}

fn quat_conj(q: &Quat) -> Quat {
    [-q[0], -q[1], -q[2], q[3]]
}

fn rotate(q: &Quat, v: &V3) -> V3 {
    let r = quat_mul(&quat_mul(q, &[v[0], v[1], v[2], 0.0]), &quat_conj(q));
    [r[0], r[1], r[2]]
}

/// Strips one leading `/`, as tf2 does.
fn strip(frame: &str) -> &str {
    frame.strip_prefix('/').unwrap_or(frame)
}

/// Transform buffer keyed by child frame. `stamp_ns` is the header stamp in nanoseconds.
#[derive(Debug, Clone, Default)]
pub struct TfTree {
    frames: HashMap<String, Cache>,
}

impl TfTree {
    pub fn new() -> Self {
        Self::default()
    }

    /// `BufferCore::setTransform`.
    /// Rejections are the ones tf2 applies; a too-old stamp is dropped without error.
    pub fn set_transform(
        &mut self,
        parent: &str,
        child: &str,
        stamp_ns: i64,
        translation: V3,
        rotation: Quat,
        is_static: bool,
    ) -> Result<(), TfError> {
        let (parent, child) = (strip(parent), strip(child));
        if child.is_empty() {
            return Err(TfError::Rejected("empty child frame"));
        }
        if parent.is_empty() {
            return Err(TfError::Rejected("empty parent frame"));
        }
        if parent == child {
            return Err(TfError::Rejected("child frame equals its parent"));
        }
        if translation
            .iter()
            .chain(rotation.iter())
            .any(|v| !v.is_finite())
        {
            return Err(TfError::Rejected("non-finite value"));
        }
        let norm2: f64 = rotation.iter().map(|v| v * v).sum();
        if (norm2 - 1.0).abs() > QUATERNION_TOLERANCE {
            return Err(TfError::Rejected("quaternion is not normalized"));
        }
        let sample = Sample {
            stamp: stamp_ns,
            parent: parent.to_owned(),
            translation,
            rotation,
        };
        // A sample of the other kind replaces the frame's cache (checked against the real buffer).
        let cache = self
            .frames
            .entry(child.to_owned())
            .or_insert_with(|| Cache::Dynamic(VecDeque::new()));
        match (&*cache, is_static) {
            (Cache::Dynamic(_), true) => *cache = Cache::Static(sample.clone()),
            (Cache::Static(_), false) => *cache = Cache::Dynamic(VecDeque::new()),
            _ => {}
        }
        match cache {
            Cache::Static(s) => *s = sample,
            Cache::Dynamic(q) => {
                if let Some(last) = q.back() {
                    if stamp_ns + CACHE_TIME_NS < last.stamp {
                        return Ok(());
                    }
                }
                let at = q.partition_point(|s| s.stamp < stamp_ns);
                // The real Jazzy buffer replaces a sample with a repeated stamp (checked by fixture).
                if q.get(at).is_some_and(|s| s.stamp == stamp_ns) {
                    q[at] = sample;
                } else {
                    q.insert(at, sample);
                }
                if let Some(newest) = q.back().map(|s| s.stamp) {
                    while q.front().is_some_and(|s| s.stamp + CACHE_TIME_NS < newest) {
                        q.pop_front();
                    }
                }
            }
        }
        Ok(())
    }

    /// `(child frame, parent frame, stamp)` of each edge from `frame` up to its root, using the
    /// newest sample of each edge.
    fn latest_path(&self, frame: &str) -> Result<Vec<(String, i64)>, TfError> {
        let mut path = Vec::new();
        let mut cur = frame.to_owned();
        for _ in 0..MAX_GRAPH_DEPTH {
            let Some((stamp, parent)) = self.frames.get(&cur).and_then(Cache::latest) else {
                return Ok(path);
            };
            let parent = parent.to_owned();
            path.push((cur, stamp));
            cur = parent;
        }
        Err(TfError::Loop(frame.to_owned()))
    }

    fn known(&self, frame: &str) -> bool {
        self.frames.contains_key(frame)
            || self
                .frames
                .values()
                .any(|c| c.latest().is_some_and(|(_, p)| p == frame))
    }

    /// Root frame reached from `frame` by following `path`.
    fn root_of(&self, frame: &str, path: &[(String, i64)]) -> String {
        match path.last() {
            Some((child, _)) => self
                .frames
                .get(child)
                .and_then(Cache::latest)
                .map_or_else(|| frame.to_owned(), |(_, p)| p.to_owned()),
            None => frame.to_owned(),
        }
    }

    /// `BufferCore::lookupTransform(target, source, TimePointZero)`: the pose of `source` in `target`.
    pub fn lookup_latest(&self, target: &str, source: &str) -> Result<Transform, TfError> {
        let (target, source) = (strip(target), strip(source));
        if target == source {
            return Ok(Transform {
                translation: [0.0; 3],
                rotation: [0.0, 0.0, 0.0, 1.0],
            });
        }
        for f in [target, source] {
            if !self.known(f) {
                return Err(TfError::UnknownFrame(f.to_owned()));
            }
        }
        let (mut up_s, mut up_t) = (self.latest_path(source)?, self.latest_path(target)?);
        if self.root_of(source, &up_s) != self.root_of(target, &up_t) {
            return Err(TfError::NotConnected(target.to_owned(), source.to_owned()));
        }
        // Edges above the common ancestor do not affect the common time.
        while let (Some(a), Some(b)) = (up_s.last(), up_t.last()) {
            if a.0 == b.0 {
                up_s.pop();
                up_t.pop();
            } else {
                break;
            }
        }
        let common = up_s
            .iter()
            .chain(up_t.iter())
            .map(|e| e.1)
            .filter(|&t| t != 0)
            .min()
            .unwrap_or(0);

        let (source_pos, source_rot) = self.accumulate(&up_s, common)?;
        let (target_pos, target_rot) = self.accumulate(&up_t, common)?;
        let inv = quat_conj(&target_rot);
        let delta = [
            source_pos[0] - target_pos[0],
            source_pos[1] - target_pos[1],
            source_pos[2] - target_pos[2],
        ];
        Ok(Transform {
            translation: rotate(&inv, &delta),
            rotation: quat_mul(&inv, &source_rot),
        })
    }

    /// Pose of the first frame of `edges` in the frame above the last edge, read at `time`.
    fn accumulate(&self, edges: &[(String, i64)], time: i64) -> Result<(V3, Quat), TfError> {
        let mut pos = [0.0; 3];
        let mut rot = [0.0, 0.0, 0.0, 1.0];
        for (child, _) in edges {
            let cache = self
                .frames
                .get(child)
                .ok_or_else(|| TfError::UnknownFrame(child.clone()))?;
            let s = cache.at(time, child)?;
            let moved = rotate(&s.rotation, &pos);
            pos = [
                moved[0] + s.translation[0],
                moved[1] + s.translation[1],
                moved[2] + s.translation[2],
            ];
            rot = quat_mul(&s.rotation, &rot);
        }
        Ok((pos, rot))
    }
}
