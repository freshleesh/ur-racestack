//! Writes UR Pitwall replay files (`ur-telemetry` `.urtel` recordings) from bench episodes.
//!
//! One file per episode, enabled by `BenchConfig::pitwall_dir`. Car frames every control
//! tick, stack frames every `STACK_EVERY` control ticks, events for laps, crashes and
//! car contacts.

use crate::tracks::Track;
use std::path::{Path, PathBuf};
use unicorn_core::msgs::AckermannCmd;
use unicorn_zoo::Driver;
use ur_telemetry::{
    decimate, AccelEstimator, CarState, Event, Meta, Msg, Obstacles, Sector, StackState,
};

/// Stack frames per control tick divisor (50 Hz control → 10 Hz stack frames).
pub const STACK_EVERY: usize = 5;

/// The `Track` message for a bench track: raceline, bounds from `d_left`/`d_right`, and
/// overtaking sectors from `ot_sectors.yaml` when the track is a stack map.
pub fn track_msg(track: &Track) -> ur_telemetry::Track {
    let w = &track.refline.wpnts;
    let mut raceline = Vec::with_capacity(w.len());
    let (mut left, mut right) = (Vec::with_capacity(w.len()), Vec::with_capacity(w.len()));
    for p in w {
        raceline.push([p.x_m as f32, p.y_m as f32, p.s_m as f32, p.vx_mps as f32]);
        let (s, c) = p.psi_rad.sin_cos();
        let n = [-s, c];
        left.push([
            (p.x_m + n[0] * p.d_left) as f32,
            (p.y_m + n[1] * p.d_left) as f32,
        ]);
        right.push([
            (p.x_m - n[0] * p.d_right) as f32,
            (p.y_m - n[1] * p.d_right) as f32,
        ]);
    }
    let mut ot = Vec::new();
    if let Some(dir) = &track.stack_dir {
        if let Ok(text) = std::fs::read_to_string(dir.join("ot_sectors.yaml")) {
            ot = ot_sectors(&text, w);
        }
    }
    ur_telemetry::Track {
        name: track.name.clone(),
        raceline,
        left,
        right,
        length: track.refline.length as f32,
        sectors: ot,
        boxes: Vec::new(),
    }
}

/// Every `Overtaking_sector*` of an `ot_sectors.yaml` (indices into the raceline) as `s` ranges.
pub fn ot_sectors(text: &str, w: &[unicorn_core::Wpnt]) -> Vec<Sector> {
    let Ok(doc) = serde_yaml::from_str::<serde_yaml::Value>(text) else {
        return Vec::new();
    };
    let Some(m) = doc
        .get("ot_sector_tuner")
        .and_then(|n| n.get("ros__parameters"))
        .and_then(serde_yaml::Value::as_mapping)
    else {
        return Vec::new();
    };
    let s_at = |i: i64| {
        w.get((i.max(0) as usize).min(w.len().saturating_sub(1)))
            .map_or(0.0, |p| p.s_m)
    };
    let mut out: Vec<Sector> = m
        .iter()
        .filter(|(k, _)| {
            k.as_str()
                .is_some_and(|k| k.starts_with("Overtaking_sector"))
        })
        .filter_map(|(_, v)| {
            let a = v.get("start")?.as_i64()?;
            let b = v.get("end")?.as_i64()?;
            let f = v
                .get("ot_flag")
                .and_then(serde_yaml::Value::as_bool)
                .unwrap_or(false);
            Some(Sector {
                s0: s_at(a) as f32,
                s1: s_at(b) as f32,
                kind: ur_telemetry::sector::OVERTAKE,
                flag: f,
            })
        })
        .collect();
    out.sort_by(|a, b| a.s0.total_cmp(&b.s0));
    out
}

/// Collects one episode's messages.
pub struct Recorder {
    msgs: Vec<Msg>,
    accel: Vec<AccelEstimator>,
    names: Vec<String>,
    laps_seen: Vec<usize>,
}

impl Recorder {
    pub fn new(
        label: &str,
        info: serde_json::Value,
        track: &Track,
        names: Vec<String>,
        boxes: &[[f64; 3]],
        box_size: (f64, f64),
    ) -> Self {
        let mut tm = track_msg(track);
        tm.boxes = boxes
            .iter()
            .map(|b| {
                [
                    b[0] as f32,
                    b[1] as f32,
                    b[2] as f32,
                    box_size.0 as f32,
                    box_size.1 as f32,
                ]
            })
            .collect();
        let msgs = vec![
            Msg::Meta(Meta {
                source: "bench".into(),
                label: label.into(),
                info: info.to_string(),
            }),
            Msg::Track(tm),
        ];
        Self {
            msgs,
            accel: names.iter().map(|_| AccelEstimator::new(0.05)).collect(),
            laps_seen: vec![0; names.len()],
            names,
        }
    }

    /// One control tick of car `i`: sim state `[x, y, steer, v, yaw, r, slip]`.
    #[allow(clippy::too_many_arguments)]
    pub fn car(
        &mut self,
        i: usize,
        t: f64,
        st: &[f64; 7],
        cmd: &AckermannCmd,
        driver: &Driver,
        s: f64,
        d: f64,
    ) {
        let (vx, vy) = (st[3] * st[6].cos(), st[3] * st[6].sin());
        let (ax, ay) = self.accel[i].update(t, vx, vy, st[5]);
        let target = driver
            .plan()
            .and_then(|p| p.wpnts.first())
            .map_or(f32::NAN, |w| w.vx_mps as f32);
        self.msgs.push(Msg::Car(CarState {
            t,
            car: self.names[i].clone(),
            x: st[0] as f32,
            y: st[1] as f32,
            yaw: st[4] as f32,
            vx: vx as f32,
            vy: vy as f32,
            r: st[5] as f32,
            ax: ax as f32,
            ay: ay as f32,
            steer: st[2] as f32,
            cmd_steer: cmd.steering_angle as f32,
            cmd_speed: cmd.speed as f32,
            target_speed: target,
            s: s as f32,
            d: d as f32,
        }));
    }

    /// Stack internals of car `i` (call every `STACK_EVERY` control ticks).
    pub fn stack(&mut self, i: usize, t: f64, driver: &Driver) {
        let plan = driver.plan();
        let b = plan.and_then(|p| p.behaviour.as_ref());
        let state = match b {
            Some(b) => b.state.clone(),
            None if plan.is_some() => "TRACK".into(),
            None => "REACTIVE".into(),
        };
        let local: Vec<[f32; 3]> = plan
            .map(|p| {
                let v: Vec<[f32; 3]> = p
                    .wpnts
                    .iter()
                    .map(|w| [w.x_m as f32, w.y_m as f32, w.vx_mps as f32])
                    .collect();
                decimate(&v, 40)
            })
            .unwrap_or_default();
        let xy = |v: &[[f64; 2]]| -> Vec<[f32; 2]> {
            decimate(
                &v.iter()
                    .map(|p| [p[0] as f32, p[1] as f32])
                    .collect::<Vec<_>>(),
                40,
            )
        };
        let dets = driver
            .detections()
            .iter()
            .map(|o| {
                [
                    o.x_m as f32,
                    o.y_m as f32,
                    o.size as f32,
                    if o.is_static { 1.0 } else { 0.0 },
                ]
            })
            .collect();
        let diag = driver.diagnostics();
        self.msgs.push(Msg::Obstacles(Obstacles {
            t,
            car: self.names[i].clone(),
            dets,
        }));
        self.msgs.push(Msg::Stack(StackState {
            t,
            car: self.names[i].clone(),
            state,
            local,
            avoid: b.map(|b| xy(&b.avoid)).unwrap_or_default(),
            recovery: b.map(|b| xy(&b.recovery)).unwrap_or_default(),
            pred: b.map(|b| xy(&b.pred)).unwrap_or_default(),
            ego_pred: xy(&diag.predicted),
        }));
    }

    /// Lap events from the car's lap list (call after each lap update).
    pub fn laps(&mut self, i: usize, t: f64, laps: &[f64]) {
        while self.laps_seen[i] < laps.len() {
            let n = self.laps_seen[i];
            self.msgs.push(Msg::Event(Event {
                t,
                car: self.names[i].clone(),
                kind: "lap".into(),
                text: format!("lap {}", n + 1),
                value: Some(laps[n]),
            }));
            self.laps_seen[i] += 1;
        }
    }

    /// Named driver metrics of car `i` (e.g. the safety filter's intervention size).
    pub fn metrics(&mut self, i: usize, t: f64, values: Vec<(String, f32)>) {
        self.msgs.push(Msg::Metrics(ur_telemetry::Metrics {
            t,
            car: self.names[i].clone(),
            values,
        }));
    }

    pub fn event(&mut self, i: usize, t: f64, kind: &str, text: String) {
        self.msgs.push(Msg::Event(Event {
            t,
            car: self.names[i].clone(),
            kind: kind.into(),
            text,
            value: None,
        }));
    }

    pub fn write(&self, path: &Path) -> std::io::Result<()> {
        let mut f = ur_telemetry::file::Writer::create(path)?;
        for m in &self.msgs {
            f.write(m)?;
        }
        f.flush()
    }
}

/// `<dir>/<scenario>__<track>__<label>__s<seed>.urtel`, with the label made filename-safe.
pub fn file_for(
    dir: &Path,
    scenario: &str,
    track: &str,
    label: &str,
    seed: u64,
    rival: Option<&str>,
) -> PathBuf {
    let safe = |s: &str| -> String {
        s.chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || c == '.' || c == '-' {
                    c
                } else {
                    '_'
                }
            })
            .collect::<String>()
            .chars()
            .take(80)
            .collect()
    };
    let vs = rival
        .map(|r| format!("__vs_{}", safe(r)))
        .unwrap_or_default();
    dir.join(format!(
        "{}__{}__{}{}__s{seed}.urtel",
        safe(scenario),
        safe(track),
        safe(label),
        vs
    ))
}
