//! Telemetry store: runs (one per replay file, or the live stream), each with cars, stack
//! frames, obstacles and events, plus derived race metrics. Times are the producer's clock;
//! every run is shown relative to its own start `t0`, so bench episodes overlay.

use std::collections::BTreeMap;
use ur_telemetry::{
    CarState as Car, CommandAck, Event, MapImage, Meta, Msg, Obstacles, StackState as Stack, Track,
};

#[derive(Debug, Default, Clone)]
pub struct CarSeries {
    pub frames: Vec<Car>,
    /// Distance driven since the first frame plus the first `s` (so cars that start apart
    /// keep their order), per frame.
    pub dist: Vec<f64>,
    pub stack: Vec<Stack>,
    pub obstacles: Vec<Obstacles>,
    /// Driver metrics (`Msg::Metrics`), kept for later display.
    pub metrics: Vec<ur_telemetry::Metrics>,
}

fn sorted_insert<T>(v: &mut Vec<T>, x: T, t: impl Fn(&T) -> f64) -> usize {
    let tx = t(&x);
    if v.last().is_none_or(|l| t(l) <= tx) {
        v.push(x);
        v.len() - 1
    } else {
        let i = v.partition_point(|f| t(f) <= tx);
        v.insert(i, x);
        i
    }
}

impl CarSeries {
    /// Index of the last frame at or before `t`.
    pub fn idx_at(&self, t: f64) -> Option<usize> {
        let i = self.frames.partition_point(|f| f.t <= t);
        (i > 0).then(|| i - 1)
    }

    pub fn at(&self, t: f64) -> Option<&Car> {
        self.idx_at(t).map(|i| &self.frames[i])
    }

    pub fn dist_at(&self, t: f64) -> Option<f64> {
        self.idx_at(t).map(|i| self.dist[i])
    }

    pub fn stack_at(&self, t: f64) -> Option<&Stack> {
        let i = self.stack.partition_point(|f| f.t <= t);
        (i > 0).then(|| &self.stack[i - 1])
    }

    pub fn obstacles_at(&self, t: f64) -> Option<&Obstacles> {
        let i = self.obstacles.partition_point(|f| f.t <= t);
        (i > 0).then(|| &self.obstacles[i - 1])
    }

    /// Frames with `a <= t <= b`.
    pub fn window(&self, a: f64, b: f64) -> &[Car] {
        let i = self.frames.partition_point(|f| f.t < a);
        let j = self.frames.partition_point(|f| f.t <= b);
        &self.frames[i..j.max(i)]
    }

    fn recompute_dist(&mut self, from: usize, len: f64) {
        self.dist.truncate(from);
        for k in from..self.frames.len() {
            let d = if k == 0 {
                f64::from(self.frames[0].s)
            } else {
                self.dist[k - 1] + wrap_gap(f64::from(self.frames[k].s - self.frames[k - 1].s), len)
            };
            self.dist.push(d);
        }
    }
}

#[derive(Debug, Default, Clone)]
pub struct Run {
    pub label: String,
    pub source: String,
    pub meta: Option<Meta>,
    pub track: Option<Track>,
    pub map: Option<MapImage>,
    pub cars: BTreeMap<String, CarSeries>,
    pub events: Vec<Event>,
    pub acks: Vec<CommandAck>,
    /// First timestamp; the run is shown on `t - t0`.
    pub t0: Option<f64>,
    /// Bumped when static data (track, map) changes, for caches.
    pub static_rev: u64,
}

impl Run {
    pub fn new(label: &str) -> Self {
        Self {
            label: label.into(),
            ..Default::default()
        }
    }

    pub fn push(&mut self, m: Msg) {
        if let Some(t) = m.t() {
            if matches!(m, Msg::Car(_)) && self.t0.is_none_or(|t0| t < t0) {
                self.t0 = Some(t);
            }
        }
        let len = self.length();
        match m {
            Msg::Meta(m) => {
                if !m.label.is_empty() {
                    self.label = m.label.clone();
                }
                self.source = m.source.clone();
                self.meta = Some(m);
            }
            Msg::Track(t) => {
                if self.track.as_ref() != Some(&t) {
                    self.track = Some(t);
                    self.static_rev += 1;
                    let len = self.length();
                    for c in self.cars.values_mut() {
                        c.recompute_dist(0, len);
                    }
                }
            }
            Msg::Map(m) => {
                if self.map.as_ref() != Some(&m) {
                    self.map = Some(m);
                    self.static_rev += 1;
                }
            }
            Msg::Car(c) => {
                let s = self.cars.entry(c.car.clone()).or_default();
                let i = sorted_insert(&mut s.frames, c, |f| f.t);
                s.recompute_dist(i, len);
            }
            Msg::Stack(st) => {
                let s = self.cars.entry(st.car.clone()).or_default();
                sorted_insert(&mut s.stack, st, |f| f.t);
            }
            Msg::Obstacles(o) => {
                let s = self.cars.entry(o.car.clone()).or_default();
                sorted_insert(&mut s.obstacles, o, |f| f.t);
            }
            Msg::Event(e) => self.events.push(e),
            Msg::Ack(a) => self.acks.push(a),
            Msg::Metrics(m) => {
                let s = self.cars.entry(m.car.clone()).or_default();
                sorted_insert(&mut s.metrics, m, |f| f.t);
            }
            Msg::Hello(_) | Msg::Pong(_) | Msg::Stats(_) | Msg::Scan(_) => {}
        }
    }

    pub fn t0(&self) -> f64 {
        self.t0.unwrap_or(0.0)
    }

    /// Run-relative time span `[0, end]`.
    pub fn duration(&self) -> f64 {
        let end = self
            .cars
            .values()
            .filter_map(|c| c.frames.last())
            .map(|f| f.t)
            .fold(f64::NEG_INFINITY, f64::max);
        if end.is_finite() {
            end - self.t0()
        } else {
            0.0
        }
    }

    pub fn length(&self) -> f64 {
        self.track.as_ref().map_or(0.0, |t| f64::from(t.length))
    }

    /// The other car of the run (opponent / rival), if any.
    pub fn other(&self, car: &str) -> Option<&str> {
        self.cars
            .keys()
            .find(|k| k.as_str() != car)
            .map(String::as_str)
    }

    /// Completed laps of `car` up to `t`: `(end time, lap time)`.
    pub fn laps(&self, car: &str, t: f64) -> Vec<(f64, f64)> {
        self.events
            .iter()
            .filter(|e| e.car == car && e.kind == "lap" && e.t <= t)
            .filter_map(|e| e.value.map(|v| (e.t, v)))
            .collect()
    }

    /// Start time of the lap `car` is on at `t`.
    pub fn lap_start(&self, car: &str, t: f64) -> Option<f64> {
        let laps = self.laps(car, t);
        laps.last()
            .map(|l| l.0)
            .or_else(|| self.cars.get(car)?.frames.first().map(|f| f.t))
    }
}

/// A crash or a recovery, from the event stream (live: `/pitwall/events`; bench: crash/contact).
#[derive(Debug, Clone, PartialEq)]
pub enum Incident {
    /// Short cause: `wall`, `opponent`, `contact`, …
    Crash(String),
    Respawn,
    /// The sim's loop guard fired (more than 3 respawns in 30 s).
    RespawnLoop,
}

pub fn incident(e: &Event) -> Option<Incident> {
    let low = e.text.to_lowercase();
    if low.contains("respawn loop") {
        return Some(Incident::RespawnLoop);
    }
    match e.kind.as_str() {
        "collision" | "crash" => Some(Incident::Crash(
            if low.contains("wall") {
                "wall"
            } else if low.contains("opponent") || low.contains("opp") {
                "opponent"
            } else if e.kind == "crash" {
                "crash"
            } else {
                "collision"
            }
            .into(),
        )),
        "contact" => Some(Incident::Crash("contact".into())),
        "respawn" => Some(Incident::Respawn),
        _ if low.contains("respawn") => Some(Incident::Respawn),
        _ => None,
    }
}

impl Run {
    /// Crashes and respawns of `car` up to `t` (absolute), in time order.
    pub fn incidents(&self, car: &str, t: f64) -> Vec<(f64, Incident)> {
        let mut v: Vec<(f64, Incident)> = self
            .events
            .iter()
            .filter(|e| e.car == car && e.t <= t)
            .filter_map(|e| incident(e).map(|i| (e.t, i)))
            .collect();
        v.sort_by(|a, b| a.0.total_cmp(&b.0));
        v
    }
}

/// A safety-filter intervention event (unicorn-next: kind `filter`, or "safety filter: …").
pub fn is_filter(e: &Event) -> bool {
    e.kind == "filter" || e.text.to_lowercase().starts_with("safety filter")
}

impl CarSeries {
    /// `[t, value]` of metric `name` in `[a, b]` (absolute times), shifted by `-off`.
    pub fn metric_series(&self, name: &str, a: f64, b: f64, off: f64) -> Vec<[f64; 2]> {
        let i = self.metrics.partition_point(|m| m.t < a);
        let j = self.metrics.partition_point(|m| m.t <= b);
        self.metrics[i..j.max(i)]
            .iter()
            .filter_map(|m| {
                m.values
                    .iter()
                    .find(|(n, _)| n == name)
                    .map(|(_, v)| [m.t - off, f64::from(*v)])
            })
            .collect()
    }

    /// Latest value of metric `name` at or before `t`.
    pub fn metric_at(&self, name: &str, t: f64) -> Option<f32> {
        let i = self.metrics.partition_point(|m| m.t <= t);
        self.metrics
            .get(i.checked_sub(1)?)?
            .values
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, v)| *v)
    }
}

/// Metric names seen so far, kept up to date by scanning only new entries.
#[derive(Debug, Clone, Default)]
pub struct MetricNames {
    key: (usize, String),
    seen: usize,
    pub names: Vec<String>,
}

impl MetricNames {
    pub fn update(&mut self, ri: usize, run: &Run, car: &str) {
        let key = (ri, car.to_string());
        if key != self.key {
            *self = Self {
                key,
                ..Default::default()
            };
        }
        let Some(s) = run.cars.get(car) else { return };
        if s.metrics.len() < self.seen {
            self.seen = 0;
            self.names.clear();
        }
        for m in &s.metrics[self.seen..] {
            for (n, _) in &m.values {
                if !self.names.iter().any(|x| x == n) {
                    self.names.push(n.clone());
                }
            }
        }
        self.seen = s.metrics.len();
    }
}

/// Tracks how long a car has been standing still, appending only new frames.
#[derive(Debug, Clone, Default)]
pub struct StopTracker {
    key: (usize, String),
    next: usize,
    last_t: f64,
    /// Last time the car moved (> 0.05 m/s).
    pub moving_until: f64,
    /// The car has driven (> 0.5 m/s) at some point: "stopped" only means something after.
    pub engaged: bool,
}

impl StopTracker {
    /// Seconds stopped at `t` (absolute), if engaged.
    pub fn update(&mut self, ri: usize, run: &Run, car: &str, t: f64) -> Option<f64> {
        let key = (ri, car.to_string());
        if key != self.key || t < self.last_t {
            *self = Self {
                key,
                ..Default::default()
            };
        }
        let s = run.cars.get(car)?;
        let end = s.frames.partition_point(|f| f.t <= t);
        for f in &s.frames[self.next.min(end)..end] {
            let v = f.speed();
            if v > 0.05 {
                self.moving_until = f.t;
            }
            if v > 0.5 {
                self.engaged = true;
            }
        }
        self.next = end;
        self.last_t = t;
        let last = s.frames.get(end.checked_sub(1)?)?.t;
        self.engaged.then_some(last - self.moving_until)
    }
}

/// Wraps an `s` difference into `(-len/2, len/2]`.
pub fn wrap_gap(ds: f64, len: f64) -> f64 {
    if len <= 0.0 {
        return ds;
    }
    let mut g = ds % len;
    if g > len / 2.0 {
        g -= len;
    } else if g <= -len / 2.0 {
        g += len;
    }
    g
}

/// Frenet gap `s_other − s_ego` wrapped to ±L/2 (positive: the other car is ahead).
pub fn gap_series(run: &Run, ego: &str, other: &str, a: f64, b: f64) -> Vec<(f64, f64)> {
    let (Some(e), Some(o)) = (run.cars.get(ego), run.cars.get(other)) else {
        return Vec::new();
    };
    let len = run.length();
    e.window(a, b)
        .iter()
        .filter_map(|f| {
            o.at(f.t)
                .map(|g| (f.t, wrap_gap(f64::from(g.s - f.s), len)))
        })
        .collect()
}

/// Interval in seconds between two cars at `t`: how long ago the car ahead was where the
/// car behind is now (positive = the other car is ahead, i.e. `ego` is behind). Falls back
/// to `gap / speed` when the history does not reach back far enough.
pub fn interval(run: &Run, ego: &str, other: &str, t: f64) -> Option<f64> {
    let (e, o) = (run.cars.get(ego)?, run.cars.get(other)?);
    let (fe, fo) = (e.at(t)?, o.at(t)?);
    let len = run.length();
    let g = wrap_gap(f64::from(fo.s - fe.s), len);
    let (ahead, behind_s, sign) = if g >= 0.0 {
        (o, fe.s, 1.0)
    } else {
        (e, fo.s, -1.0)
    };
    // Walk the leader's history back until it was at the follower's current s.
    let i = ahead.idx_at(t)?;
    for k in (0..=i).rev() {
        let f = &ahead.frames[k];
        if t - f.t > 60.0 {
            break;
        }
        if wrap_gap(f64::from(f.s - behind_s), len) <= 0.0 {
            return Some(sign * (t - f.t));
        }
    }
    let v = f64::from(if g >= 0.0 { fe.speed() } else { fo.speed() }).max(0.5);
    Some(g / v)
}

/// Times where the gap changes sign while the cars are close (|gap| < `near`), with
/// hysteresis `hyst`: `(t, true)` when the ego passed the other car, `false` when passed.
/// The side is forgotten once the cars separate (|gap| > `near`), so meeting the other car
/// again from behind a lap later (lapping) is not counted as being passed.
pub fn overtakes(gaps: &[(f64, f64)], near: f64, hyst: f64) -> Vec<(f64, bool)> {
    let mut d = PassDetector::default();
    gaps.iter()
        .filter_map(|&(t, g)| d.step(t, g, near, hyst))
        .collect()
}

/// Distance driven since `t0` along the track (unwrapped `s`), and the time, per frame.
pub fn lap_profile(series: &CarSeries, t0: f64, t1: f64, len: f64) -> Vec<(f64, f64, &Car)> {
    let w = series.window(t0, t1);
    let mut out = Vec::with_capacity(w.len());
    let mut dist = 0.0;
    let mut prev: Option<f64> = None;
    for f in w {
        if let Some(p) = prev {
            dist += wrap_gap(f64::from(f.s) - p, len);
        }
        prev = Some(f64::from(f.s));
        out.push((dist, f.t - t0, f));
    }
    out
}

/// Live delta to the best lap at the same distance: positive = slower than best.
pub fn delta_to_best(run: &Run, car: &str, t: f64) -> Option<f64> {
    let s = run.cars.get(car)?;
    let laps = run.laps(car, t);
    let (best_end, best) = laps.iter().cloned().min_by(|a, b| a.1.total_cmp(&b.1))?;
    let cur_start = laps.last().map_or(s.frames.first()?.t, |l| l.0);
    let len = run.length();
    let best_prof = lap_profile(s, best_end - best, best_end, len);
    let cur = lap_profile(s, cur_start, t, len);
    let (dist, el, _) = *cur.last()?;
    let i = best_prof.partition_point(|p| p.0 < dist);
    let (_, bt, _) = best_prof.get(i).or(best_prof.last())?;
    Some(el - bt)
}

/// Mini-sector timing colour.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mini {
    /// Not reached yet on this lap.
    Pending,
    /// Done, but there is no completed lap to compare with yet.
    NoRef,
    /// Fastest of the session (all laps of all cars of all runs so far).
    SessionBest,
    /// The car's own best.
    PersonalBest,
    Slower,
}

/// Times of `n` equal-distance mini-sectors of the lap starting at `t0` (up to `t1`).
fn sector_times(series: &CarSeries, t0: f64, t1: f64, len: f64, n: usize) -> Vec<f64> {
    let prof = lap_profile(series, t0, t1, len);
    let mut out = Vec::with_capacity(n);
    let mut last_t = 0.0;
    let mut k = 1;
    for (d, t, _) in prof {
        while k <= n && d >= len * k as f64 / n as f64 {
            out.push(t - last_t);
            last_t = t;
            k += 1;
        }
    }
    out
}

/// Mini-sector bests from completed laps up to session time `t_rel`: `(session, personal)`.
/// Only changes when a lap completes, so callers cache it by [`laps_done`].
pub fn sector_bests(
    runs: &[Run],
    ri: usize,
    car: &str,
    t_rel: f64,
    n: usize,
) -> (Vec<f64>, Vec<f64>) {
    let mut session = vec![f64::INFINITY; n];
    let mut personal = vec![f64::INFINITY; n];
    for (rj, r) in runs.iter().enumerate() {
        let tr = r.t0() + t_rel;
        for (c, s) in &r.cars {
            for (end, lt) in r.laps(c, tr) {
                let st = sector_times(s, end - lt, end, r.length(), n);
                for (k, &x) in st.iter().enumerate().take(n) {
                    session[k] = session[k].min(x);
                    if rj == ri && c == car {
                        personal[k] = personal[k].min(x);
                    }
                }
            }
        }
    }
    (session, personal)
}

/// Number of completed laps over all runs at session time `t_rel` (cache key for bests).
pub fn laps_done(runs: &[Run], t_rel: f64) -> usize {
    runs.iter()
        .map(|r| {
            r.events
                .iter()
                .filter(|e| e.kind == "lap" && e.t <= r.t0() + t_rel)
                .count()
        })
        .sum()
}

/// Mini-sector colours of the current lap of `car` at `t_rel`, given the bests. Only the
/// current lap is scanned.
pub fn mini_colours(run: &Run, car: &str, t_rel: f64, bests: &(Vec<f64>, Vec<f64>)) -> Vec<Mini> {
    let (session, personal) = bests;
    let n = session.len();
    let len = run.length();
    let Some(series) = run.cars.get(car) else {
        return vec![Mini::Pending; n];
    };
    if len <= 0.0 {
        return vec![Mini::Pending; n];
    }
    let t = run.t0() + t_rel;
    let start = run.lap_start(car, t).unwrap_or(t);
    let cur = sector_times(series, start, t, len, n);
    (0..n)
        .map(|k| match cur.get(k) {
            None => Mini::Pending,
            Some(_) if !session[k].is_finite() => Mini::NoRef,
            Some(&x) if x <= session[k] + 1e-6 => Mini::SessionBest,
            Some(&x) if x <= personal[k] + 1e-6 => Mini::PersonalBest,
            Some(_) => Mini::Slower,
        })
        .collect()
}

/// Mini-sector colours of the current lap of `car` at `t_rel` (`n` sectors).
#[cfg(test)]
pub fn mini_sectors(runs: &[Run], ri: usize, car: &str, t_rel: f64, n: usize) -> Vec<Mini> {
    mini_colours(
        &runs[ri],
        car,
        t_rel,
        &sector_bests(runs, ri, car, t_rel, n),
    )
}

/// Incremental pass detector (the streaming form of [`overtakes`]): feed gap samples in
/// time order; it returns a pass when the sign flips while the cars are close.
#[derive(Debug, Clone, Default)]
pub struct PassDetector {
    side: Option<bool>,
}

impl PassDetector {
    pub fn step(&mut self, t: f64, g: f64, near: f64, hyst: f64) -> Option<(f64, bool)> {
        if g.abs() > near {
            self.side = None;
            return None;
        }
        let now = if g < -hyst {
            Some(true)
        } else if g > hyst {
            Some(false)
        } else {
            None
        };
        let mut out = None;
        if let Some(n) = now {
            if self.side.is_some_and(|p| p != n) {
                out = Some((t, n));
            }
            self.side = Some(n);
        }
        out
    }
}

/// Passes of `ego` against `other`, kept up to date by appending only new frames.
#[derive(Debug, Clone, Default)]
pub struct PassTracker {
    key: (usize, String, String),
    last_t: f64,
    det: PassDetector,
    pub passes: Vec<(f64, bool)>,
}

impl PassTracker {
    /// Brings the passes up to time `t` (absolute). Resets on a different run/car or when
    /// time goes backwards (replay seek).
    pub fn update(&mut self, ri: usize, run: &Run, ego: &str, t: f64) {
        let Some(other) = run.other(ego) else {
            self.passes.clear();
            return;
        };
        let key = (ri, ego.to_string(), other.to_string());
        if key != self.key || t < self.last_t {
            *self = Self {
                key,
                last_t: f64::NEG_INFINITY,
                ..Default::default()
            };
        }
        let (Some(e), Some(o)) = (run.cars.get(ego), run.cars.get(other)) else {
            return;
        };
        let len = run.length();
        let i0 = e.frames.partition_point(|f| f.t <= self.last_t);
        let i1 = e.frames.partition_point(|f| f.t <= t);
        for f in &e.frames[i0..i1.max(i0)] {
            if let Some(g) = o.at(f.t) {
                if let Some(p) = self
                    .det
                    .step(f.t, wrap_gap(f64::from(g.s - f.s), len), 10.0, 0.3)
                {
                    self.passes.push(p);
                }
            }
        }
        if i1 > i0 {
            self.last_t = e.frames[i1 - 1].t;
        }
    }
}

/// All runs.
#[derive(Debug, Default)]
pub struct Store {
    pub runs: Vec<Run>,
}

impl Store {
    /// Loads one recording (`.urtel`, or a first-version JSON-lines file) as a run.
    pub fn load_file(&mut self, path: &std::path::Path) -> Result<(), String> {
        let msgs =
            ur_telemetry::file::read_file(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut run = Run::new(
            &path
                .file_stem()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_default(),
        );
        for m in msgs {
            run.push(m);
        }
        self.runs.push(run);
        Ok(())
    }

    /// Longest run duration.
    pub fn duration(&self) -> f64 {
        self.runs.iter().map(Run::duration).fold(0.0, f64::max)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gap_wraps_and_overtakes_flip() {
        assert!((wrap_gap(75.0, 80.0) + 5.0).abs() < 1e-9);
        assert!((wrap_gap(-75.0, 80.0) - 5.0).abs() < 1e-9);
        let g: Vec<(f64, f64)> = (0..100)
            .map(|k| (k as f64, 3.0 - 0.06 * k as f64))
            .collect();
        let o = overtakes(&g, 10.0, 0.5);
        assert_eq!(o.len(), 1);
        assert!(o[0].1 && (o[0].0 - 59.0).abs() < 1.5);
        // Far apart (wrap side), no overtake.
        let far: Vec<(f64, f64)> = vec![(0.0, 39.0), (1.0, -39.0)];
        assert!(overtakes(&far, 10.0, 0.5).is_empty());
        // Pass, pull away, then close up again from behind a lap later: one pass, no loss.
        let lapping: Vec<(f64, f64)> = vec![
            (0.0, 2.0),
            (1.0, -2.0),
            (2.0, -20.0),
            (3.0, 20.0),
            (4.0, 2.0),
        ];
        assert_eq!(overtakes(&lapping, 10.0, 0.5), vec![(1.0, true)]);
    }

    #[test]
    fn pass_tracker_matches_batch_and_survives_seek() {
        let mut r = Run::new("x");
        r.push(Msg::Track(Track {
            length: 100.0,
            ..Default::default()
        }));
        for k in 0..400 {
            let t = k as f64 * 0.1;
            // ego closes from 5 m behind at 0.5 m/s relative, passes at t = 10 s.
            r.push(Msg::Car(Car {
                t,
                car: "ego".into(),
                s: (2.0 * t) as f32,
                ..Default::default()
            }));
            r.push(Msg::Car(Car {
                t,
                car: "opp".into(),
                s: (5.0 + 1.5 * t) as f32,
                ..Default::default()
            }));
        }
        let batch = overtakes(
            &gap_series(&r, "ego", "opp", f64::NEG_INFINITY, 40.0),
            10.0,
            0.3,
        );
        let mut tr = PassTracker::default();
        for k in 0..=40 {
            tr.update(0, &r, "ego", k as f64);
        }
        assert_eq!(tr.passes, batch);
        assert_eq!(batch.len(), 1);
        tr.update(0, &r, "ego", 5.0);
        assert!(tr.passes.is_empty());
    }

    fn lap_run() -> Run {
        let mut r = Run::new("x");
        r.push(Msg::Track(Track {
            length: 10.0,
            ..Default::default()
        }));
        for k in 0..=200 {
            let t = k as f64 * 0.1;
            r.push(Msg::Car(Car {
                t,
                car: "ego".into(),
                s: ((t * 1.0) % 10.0) as f32,
                ..Default::default()
            }));
        }
        r.events.push(Event {
            t: 10.0,
            car: "ego".into(),
            kind: "lap".into(),
            text: String::new(),
            value: Some(10.0),
        });
        r
    }

    #[test]
    fn delta_to_best_is_zero_on_an_identical_lap() {
        let r = lap_run();
        let d = delta_to_best(&r, "ego", 15.0).unwrap();
        assert!(d.abs() < 0.11, "{d}");
        // Distance is unwrapped across the line.
        assert!((r.cars["ego"].dist_at(15.0).unwrap() - 15.0).abs() < 0.11);
    }

    #[test]
    fn mini_sectors_on_identical_laps_are_bests() {
        let runs = vec![lap_run()];
        let m = mini_sectors(&runs, 0, "ego", 15.05, 4);
        assert_eq!(m[0], Mini::SessionBest);
        assert_eq!(m[1], Mini::SessionBest);
        assert_eq!(m[3], Mini::Pending);
    }
}
