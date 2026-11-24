//! The Pitwall window: header, replay transport, map + right column of cards, bottom band
//! of plot cards. Layout scales from 1920×1080 down to 1366×768 (the bottom band collapses
//! to two scrollable columns, the right column to two sub-columns).

use crate::cards;
use crate::map::{CarDraw, MapView, SentPose};
use crate::plots::{self, Chart, Series, XFmt};
use crate::source::Source;
use crate::store::{self, Run, Store};
use crate::theme::{self, *};
use egui::{pos2, vec2, Align2, Color32, CornerRadius, Rect, Sense, Stroke, Ui};
use std::time::Instant;

pub struct Options {
    pub tau: f64,
    pub playing: bool,
    pub speed: f64,
    pub focus: usize,
    pub follow: bool,
    pub mu: f32,
    /// `(delay s, path, exit after)`: save a screenshot (PPM) after the delay.
    pub shot: Option<(f64, String, bool)>,
    /// Test hook: `(pose, delay s)` pre-fills the pose tool and confirms it 3 s later.
    pub pose_demo: Option<([f32; 3], f64)>,
}

/// `--perf`: frame intervals and per-section CPU times, logged every 10 s.
pub struct Perf {
    since: Instant,
    frames: Vec<f64>,
    /// pump, aggregates, header, plots, map + cards, total ui
    sections: [Vec<f64>; 6],
    /// Whole previous frame on the CPU (ui + tessellation + paint), from eframe.
    frame_cpu: Vec<f64>,
    t: Instant,
}

impl Perf {
    pub fn new() -> Self {
        Self {
            since: Instant::now(),
            frames: Vec::new(),
            sections: Default::default(),
            frame_cpu: Vec::new(),
            t: Instant::now(),
        }
    }
    fn lap(&mut self, k: usize) {
        self.sections[k].push(self.t.elapsed().as_secs_f64() * 1000.0);
        self.t = Instant::now();
    }
    fn report(&mut self, extra: &str) {
        if self.since.elapsed().as_secs_f64() < 10.0 {
            return;
        }
        let q = |v: &mut Vec<f64>, p: f64| -> f64 {
            if v.is_empty() {
                return f64::NAN;
            }
            v.sort_by(f64::total_cmp);
            v[((v.len() - 1) as f64 * p).round() as usize]
        };
        let names = ["pump", "agg", "header", "plots", "central", "ui"];
        let mut sec = String::new();
        for (k, n) in names.iter().enumerate() {
            let v = &mut self.sections[k];
            sec += &format!(" {n} {:.2}/{:.2}", q(v, 0.99), q(v, 1.0));
        }
        let fc = &mut self.frame_cpu;
        sec += &format!(" frame-cpu {:.2}/{:.2}", q(fc, 0.99), q(fc, 1.0));
        let f = &mut self.frames;
        eprintln!(
            "[perf] frames {} · frame ms p50 {:.1} p99 {:.1} max {:.1} · cpu ms p99/max:{sec} · {extra}",
            f.len(),
            q(f, 0.5),
            q(f, 0.99),
            q(f, 1.0)
        );
        *self = Self::new();
    }
}

/// `(run index, car)` of the focused car.
type FocusKey = (usize, String);
/// State segment `(t0, t1, state)`.
type Segment = (f64, f64, String);

#[derive(Default)]
struct LinkDisplay {
    samples: std::collections::VecDeque<(Instant, f64)>,
    updated: Option<Instant>,
    shown: Option<LinkShown>,
}

struct LinkShown {
    connected: bool,
    p50: Option<f64>,
    p95: Option<f64>,
    rtt: Option<f64>,
    drop: f64,
    rx: f64,
}

#[derive(Default)]
struct Agg {
    key: (usize, String, i64, usize),
    /// Appended incrementally; never rescans the history.
    tracker: store::PassTracker,
    passes: Vec<(f64, bool)>,
    /// Mini-sector bests, recomputed only when a lap completes.
    bests_key: Option<(usize, String, usize)>,
    bests: (Vec<f64>, Vec<f64>),
    minis: Vec<store::Mini>,
    /// Standing-still tracker of the focused car, and the time it has been stopped.
    stop: store::StopTracker,
    stopped_for: Option<f64>,
    /// Crashes and respawns of the focused car up to the cursor.
    incidents: Vec<(f64, store::Incident)>,
    /// Scrubber state segments of the focused run (replay data does not change).
    scrub: Option<(FocusKey, Vec<Segment>)>,
    /// Safety-filter event times on the scrubber (run-relative), cached with `scrub`.
    scrub_filters: Vec<f64>,
    /// Metric names of the focused car (incremental).
    mnames: store::MetricNames,
    /// Event indices of the focused run sorted by time, rebuilt when the event count changes.
    ev_order: (usize, usize, Vec<usize>),
    /// Safety-filter event times (absolute) of the focused car up to the cursor.
    filters: Vec<f64>,
    /// Latest events for the events card: (t, colour, kind, text), newest first.
    recent: Vec<(f64, Color32, String, String)>,
}

pub struct App {
    pub store: Store,
    pub source: Source,
    tau: f64,
    playing: bool,
    speed: f64,
    window_s: f64,
    trail_s: f64,
    focus: (usize, String),
    map: MapView,
    kmh: bool,
    hover: Option<f64>,
    hover_next: Option<f64>,
    pub adapter: String,
    logo: Option<egui::TextureHandle>,
    last: Instant,
    cpu_ms: f32,
    frame_ms: f32,
    started: Instant,
    mu: f32,
    shot: Option<(f64, String, bool)>,
    shot_sent: bool,
    pose_demo: Option<([f32; 3], f64)>,
    /// Aggregates over the whole history (passes, mini-sector colours), refreshed when the
    /// focus changes or every 0.25 s of session time.
    agg: Agg,
    /// PITWALL_FRAMESTATS=1: (frames, sum of frame ms, sum of ui cpu ms, window start).
    stats: Option<(u32, f64, f64, Instant)>,
    pub perf: Option<Perf>,
    /// Metrics shown in the metrics card (toggled by its chips).
    metric_sel: Vec<String>,
    link: LinkDisplay,
    /// Frame time shown in the header, refreshed twice a second.
    frame_shown: (f32, Option<Instant>, f32),
}

/// Short display name of a run (driver name for bench runs).
pub fn short(run: &Run) -> String {
    if let Some(m) = &run.meta {
        if let Ok(v) = serde_json::from_str::<serde_json::Value>(&m.info) {
            if let Some(d) = v.get("driver").and_then(|d| d.as_str()) {
                let base = d.split(['{', ':']).next().unwrap_or(d).trim().to_string();
                return if d.contains("ot_sectors") {
                    format!("{base} (OT all)")
                } else {
                    base
                };
            }
        }
        if m.source == "ros" {
            return "live".into();
        }
    }
    let l = run.label.split(" · ").next().unwrap_or(&run.label);
    l.split("__").nth(2).unwrap_or(l).chars().take(24).collect()
}

fn load_rgba(bytes: &[u8]) -> Option<egui::ColorImage> {
    let w = u32::from_le_bytes(bytes.get(0..4)?.try_into().ok()?) as usize;
    let h = u32::from_le_bytes(bytes.get(4..8)?.try_into().ok()?) as usize;
    let px = bytes.get(8..8 + w * h * 4)?;
    Some(egui::ColorImage::from_rgba_unmultiplied([w, h], px))
}

pub fn icon() -> Option<egui::IconData> {
    let b = include_bytes!("../../../assets/brand/app_icon_128.rgba");
    let w = u32::from_le_bytes(b[0..4].try_into().ok()?);
    let h = u32::from_le_bytes(b[4..8].try_into().ok()?);
    Some(egui::IconData {
        rgba: b[8..].to_vec(),
        width: w,
        height: h,
    })
}

impl App {
    pub fn new(
        cc: &eframe::CreationContext<'_>,
        store: Store,
        source: Source,
        o: Options,
        adapter: String,
    ) -> Self {
        theme::install(&cc.egui_ctx);
        let logo = load_rgba(include_bytes!(
            "../../../assets/brand/logo_dark_mark_96.rgba"
        ))
        .map(|img| {
            cc.egui_ctx
                .load_texture("logo", img, egui::TextureOptions::LINEAR)
        });
        let focus_car = store
            .runs
            .get(o.focus)
            .and_then(|r| {
                if r.cars.contains_key("ego") {
                    Some("ego".to_string())
                } else {
                    r.cars.keys().next().cloned()
                }
            })
            .unwrap_or_else(|| "ego".into());
        let mut map = MapView::default();
        map.follow = o.follow;
        map.zoom = if o.follow { 45.0 } else { 20.0 };
        Self {
            store,
            source,
            tau: o.tau,
            playing: o.playing,
            speed: o.speed,
            window_s: 20.0,
            trail_s: 8.0,
            focus: (o.focus, focus_car),
            map,
            kmh: false,
            hover: None,
            hover_next: None,
            adapter,
            logo,
            last: Instant::now(),
            cpu_ms: 0.0,
            frame_ms: 16.7,
            started: Instant::now(),
            mu: o.mu,
            shot: o.shot,
            shot_sent: false,
            pose_demo: o.pose_demo,
            agg: Agg::default(),
            perf: None,
            metric_sel: Vec::new(),
            link: LinkDisplay::default(),
            frame_shown: (0.0, None, 0.0),
            stats: std::env::var("PITWALL_FRAMESTATS")
                .is_ok_and(|v| v == "1")
                .then(|| (0, 0.0, 0.0, Instant::now())),
        }
    }

    fn live(&self) -> bool {
        self.source.is_live()
    }

    fn vmax(&self) -> f32 {
        self.store
            .runs
            .get(self.focus.0)
            .and_then(|r| r.track.as_ref())
            .map(|t| t.raceline.iter().map(|p| p[3]).fold(0.0f32, f32::max))
            .filter(|v| *v > 1.0)
            .map_or(8.0, |v| (v * 1.1).ceil())
    }

    /// Advance time, apply command acks, handle screenshots.
    fn tick(&mut self, ui: &Ui) {
        let dt = self.last.elapsed().as_secs_f64();
        self.last = Instant::now();
        self.frame_ms = 0.9 * self.frame_ms + 0.1 * (dt * 1000.0) as f32;
        if let Some((n, fsum, csum, since)) = self.stats.as_mut() {
            *n += 1;
            *fsum += dt * 1000.0;
            *csum += f64::from(self.cpu_ms);
            if since.elapsed().as_secs_f64() >= 5.0 {
                let r = ui.ctx().content_rect();
                eprintln!(
                    "[pitwall] frames {} · mean frame {:.2} ms ({:.0} fps) · ui cpu {:.2} ms · {}x{} px",
                    n, *fsum / f64::from(*n), 1000.0 * f64::from(*n) / *fsum, *csum / f64::from(*n), r.width(), r.height()
                );
                *n = 0;
                *fsum = 0.0;
                *csum = 0.0;
                *since = Instant::now();
            }
        }
        if let Some(p) = self.perf.as_mut() {
            p.frames.push(dt * 1000.0);
            p.t = Instant::now();
        }
        self.source.pump(&mut self.store);
        if let Some(p) = self.perf.as_mut() {
            p.lap(0);
        }
        if self.focus.0 >= self.store.runs.len() {
            self.focus.0 = 0;
        }
        if let Some(r) = self.store.runs.get(self.focus.0) {
            if !r.cars.contains_key(&self.focus.1) {
                if let Some(c) = r.cars.keys().find(|k| *k == "ego").or(r.cars.keys().next()) {
                    self.focus.1 = c.clone();
                }
            }
        }
        if self.live() {
            self.tau = self.store.runs.first().map_or(0.0, Run::duration);
        } else if self.playing {
            self.tau += dt.min(0.1) * self.speed;
            let d = self.store.duration();
            if self.tau >= d {
                self.tau = d;
                self.playing = false;
            }
        }
        self.refresh_agg();
        self.sample_link();
        if self
            .frame_shown
            .1
            .is_none_or(|t| t.elapsed().as_secs_f32() >= 0.5)
        {
            self.frame_shown = (self.frame_ms, Some(Instant::now()), self.cpu_ms);
        }
        if let Some(p) = self.perf.as_mut() {
            p.lap(1);
        }
        if ui.input(|i| i.key_pressed(egui::Key::Space)) && !self.live() {
            self.playing = !self.playing;
        }
        // Initial-pose bookkeeping: ack, then the pose 1 s later.
        if let (Some(s), Some(run)) = (self.map.pose.sent.as_mut(), self.store.runs.first()) {
            if s.ack.is_none() {
                if let Some(a) = run.acks.iter().rev().find(|a| a.id == s.id) {
                    s.ack = Some((a.ok, a.message.clone()));
                    s.ack_at = Some(Instant::now());
                }
            }
            if s.after.is_none()
                && s.ack.as_ref().is_some_and(|a| a.0)
                && s.ack_at.is_some_and(|t| t.elapsed().as_secs_f32() > 1.0)
            {
                s.after = run
                    .cars
                    .get("ego")
                    .and_then(|c| c.frames.last())
                    .map(|f| [f.x, f.y, f.yaw]);
            }
        }
        if let Some((p, d)) = self.pose_demo {
            let el = self.started.elapsed().as_secs_f64();
            if el >= d && self.map.pose.pending.is_none() && self.map.pose.sent.is_none() {
                self.map.pose.pending = Some(p);
            }
            if el >= d + 3.0 && self.map.pose.pending.is_some() {
                self.map.pose.pending = None;
                self.pose_demo = None;
                self.send_pose(p);
            }
        }
        if let Some((delay, path, exit)) = self.shot.clone() {
            if !self.shot_sent && self.started.elapsed().as_secs_f64() >= delay {
                self.shot_sent = true;
                let ctx = ui.ctx().clone();
                ui.ctx().request_screenshot(move |img| {
                    let _ = save_ppm(&path, &img);
                    eprintln!(
                        "[pitwall] screenshot {} ({}x{})",
                        path, img.size[0], img.size[1]
                    );
                    if exit {
                        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                    }
                    ctx.request_repaint();
                });
            }
        }
    }

    fn refresh_agg(&mut self) {
        let (ri, car) = (self.focus.0, self.focus.1.clone());
        let key = (
            ri,
            car.clone(),
            (self.tau * 4.0).floor() as i64,
            self.store.runs.len(),
        );
        if self.agg.key == key && !self.agg.minis.is_empty() {
            return;
        }
        let Some(run) = self.store.runs.get(ri) else {
            return;
        };
        let t = run.t0() + self.tau;
        self.agg.tracker.update(ri, run, &car, t);
        self.agg.stopped_for = self.agg.stop.update(ri, run, &car, t);
        self.agg.incidents = run.incidents(&car, t);
        self.agg.mnames.update(ri, run, &car);
        if self.metric_sel.is_empty() && !self.agg.mnames.names.is_empty() {
            let names = &self.agg.mnames.names;
            let pref = ["filter_amount", "gap_to_opp_m", "d_target"];
            let mut sel: Vec<String> = pref
                .iter()
                .filter(|p| names.iter().any(|n| n == *p))
                .map(|p| p.to_string())
                .collect();
            for n in names {
                if sel.len() >= 3 {
                    break;
                }
                if !sel.contains(n) {
                    sel.push(n.clone());
                }
            }
            self.metric_sel = sel;
        }
        // Events sorted once per change of the event count, then cut at the cursor.
        if self.agg.ev_order.0 != ri || self.agg.ev_order.1 != run.events.len() {
            let mut idx: Vec<usize> = (0..run.events.len()).collect();
            idx.sort_by(|&a, &b| run.events[a].t.total_cmp(&run.events[b].t));
            self.agg.ev_order = (ri, run.events.len(), idx);
        }
        let order = &self.agg.ev_order.2;
        let upto = order.partition_point(|&k| run.events[k].t <= t);
        self.agg.filters = order[..upto]
            .iter()
            .map(|&k| &run.events[k])
            .filter(|e| e.car == car && store::is_filter(e))
            .map(|e| e.t)
            .collect();
        let mut recent: Vec<(f64, Color32, String, String)> = order[..upto]
            .iter()
            .rev()
            .map(|&k| &run.events[k])
            .filter(|e| e.car == car || e.kind == "command")
            .take(8)
            .map(|e| {
                let (col, kind) = if store::is_filter(e) {
                    (FILTER, "FILTER")
                } else {
                    match (e.kind.as_str(), store::incident(e)) {
                        (_, Some(store::Incident::Crash(_))) => (BAD, "CRASH"),
                        (_, Some(store::Incident::Respawn)) => (TEAL, "RESPAWN"),
                        (_, Some(store::Incident::RespawnLoop)) => (BAD, "LOOP"),
                        ("lap", _) => (TEXT_MUTED, "LAP"),
                        ("command", _) => (ACCENT_BRIGHT, "CMD"),
                        _ => (TEXT_FAINT, "INFO"),
                    }
                };
                let text = match (e.kind.as_str(), e.value) {
                    ("lap", Some(v)) => format!("{} · {}", e.text, fmt_lap(v)),
                    _ => e.text.clone(),
                };
                (e.t, col, kind.to_string(), text)
            })
            .collect();
        for (pt, made) in self.agg.tracker.passes.iter().rev().take(4) {
            recent.push((
                *pt,
                if *made { GOOD } else { OPP },
                if *made { "PASS".into() } else { "LOST".into() },
                if *made {
                    "passed the opponent".into()
                } else {
                    "passed by the opponent".into()
                },
            ));
        }
        recent.sort_by(|a, b| b.0.total_cmp(&a.0));
        recent.truncate(7);
        self.agg.recent = recent;
        self.agg.passes = self.agg.tracker.passes.clone();
        let bk = (
            ri,
            car.clone(),
            store::laps_done(&self.store.runs, self.tau),
        );
        if self.agg.bests_key.as_ref() != Some(&bk) {
            self.agg.bests = store::sector_bests(&self.store.runs, ri, &car, self.tau, 12);
            self.agg.bests_key = Some(bk);
        }
        self.agg.minis = store::mini_colours(run, &car, self.tau, &self.agg.bests);
        self.agg.key = key;
    }

    /// Timing-card banner: STOPPED (> 3 s while engaged) beats a recent CRASH beats a recent
    /// RESPAWNED. Times are car time.
    fn banner(&self) -> Option<(Color32, String)> {
        let run = self.store.runs.get(self.focus.0)?;
        let t = run.t0() + self.tau;
        let last_crash = self.agg.incidents.iter().rev().find_map(|(et, i)| match i {
            store::Incident::Crash(c) => Some((*et, c.clone())),
            _ => None,
        });
        if let Some(st) = self.agg.stopped_for.filter(|s| *s > 3.0) {
            let since = t - st;
            let why = match &last_crash {
                Some((et, c)) if *et >= since - 2.0 => {
                    let a = if c.starts_with(['a', 'e', 'i', 'o', 'u']) {
                        "an"
                    } else {
                        "a"
                    };
                    format!("after {a} {c} crash")
                }
                _ => "no crash reported (planner / controller stopped?)".into(),
            };
            return Some((BAD, format!("STOPPED {:>4.0} s · {why}", st.min(9999.0))));
        }
        // A respawn loop stays on the banner for 30 s.
        if let Some((et, _)) = self
            .agg
            .incidents
            .iter()
            .rev()
            .find(|i| matches!(i.1, store::Incident::RespawnLoop))
        {
            if t - et >= 0.0 && t - et < 30.0 {
                return Some((BAD, "RESPAWN LOOP · opponent moved ahead".into()));
            }
        }
        let recent = |et: f64| t - et >= 0.0 && t - et < 6.0;
        if let Some((et, i)) = self.agg.incidents.last() {
            if recent(*et) {
                return Some(match i {
                    store::Incident::Crash(c) => (BAD, format!("CRASH – {c}")),
                    store::Incident::Respawn => (GOOD, "RESPAWNED on the raceline".into()),
                    store::Incident::RespawnLoop => {
                        (BAD, "RESPAWN LOOP · opponent moved ahead".into())
                    }
                });
            }
        }
        None
    }

    fn crash_count(&self) -> usize {
        self.agg
            .incidents
            .iter()
            .filter(|i| matches!(i.1, store::Incident::Crash(_)))
            .count()
    }

    fn send_pose(&mut self, p: [f32; 3]) {
        let before = self
            .store
            .runs
            .first()
            .and_then(|r| r.cars.get("ego"))
            .and_then(|c| c.frames.last())
            .map(|f| [f.x, f.y, f.yaw]);
        if let Some(l) = self.source.live() {
            // Covariance as RViz's tool: 0.5 m and ~15° standard deviations.
            let id = l.command(ur_telemetry::Command::SetInitialPose {
                x: p[0],
                y: p[1],
                yaw: p[2],
                cov: [0.25, 0.25, 0.0685],
            });
            self.map.pose.sent = Some(SentPose {
                id,
                pose: p,
                at: Instant::now(),
                before,
                ack: None,
                ack_at: None,
                after: None,
            });
        }
    }

    fn header(&mut self, ui: &mut Ui) {
        let r = ui.max_rect();
        ui.painter().rect_filled(r, CornerRadius::ZERO, BG);
        ui.painter().line_segment(
            [r.left_bottom(), r.right_bottom()],
            Stroke::new(1.0, HAIRLINE),
        );
        ui.horizontal_centered(|ui| {
            ui.add_space(SP_L);
            if let Some(l) = &self.logo {
                let s = l.size_vec2();
                ui.image((l.id(), vec2(32.0 * s.x / s.y, 32.0)));
            }
            ui.add_space(4.0);
            ui.label(theme::tracked("UR PITWALL", title_bold(18.0), TEXT, 0.12));
            ui.add_space(6.0);
            ui.label(
                egui::RichText::new("Unicorn Racing")
                    .font(body(12.0))
                    .color(TEXT_FAINT),
            );

            // Right side first so the centre gets what is left.
            let right_w = 560.0f32.min(ui.available_width() * 0.5);
            let centre_w = ui.available_width() - right_w;
            ui.allocate_ui_with_layout(
                vec2(centre_w, 40.0),
                egui::Layout::left_to_right(egui::Align::Center),
                |ui| {
                    ui.add_space((centre_w * 0.08).min(60.0));
                    self.session_chip(ui);
                },
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.add_space(SP_L);
                let gpu = self
                    .adapter
                    .split(" · ")
                    .next()
                    .unwrap_or("")
                    .replace("NVIDIA GeForce ", "")
                    .replace("NVIDIA ", "");
                let backend = self.adapter.split(" · ").nth(1).unwrap_or("");
                // GPU and backend only; frame-time stats (refreshed at 2 Hz) are in the tooltip.
                let tip = format!(
                    "{}\nframe {:.1} ms ({:.0} fps) · ui {:.2} ms cpu per frame",
                    self.adapter,
                    self.frame_shown.0,
                    1000.0 / self.frame_shown.0.max(0.01),
                    self.frame_shown.2
                );
                ui.label(
                    egui::RichText::new(format!("{gpu} · {backend}"))
                        .font(body(11.0))
                        .color(TEXT_FAINT),
                )
                .on_hover_text(tip);
                ui.spacing_mut().item_spacing.x = SP_S;
                ui.add_space(8.0);
                self.link_chip(ui);
            });
        });
    }

    fn session_chip(&mut self, ui: &mut Ui) {
        if self.live() {
            let map = self
                .store
                .runs
                .first()
                .and_then(|r| r.track.as_ref())
                .map_or("–".to_string(), |t| t.name.clone());
            theme::status_chip(
                ui,
                Some(BAD),
                &format!(
                    "LIVE · {map} · {}{}",
                    fmt_clock(self.tau),
                    crash_suffix(self.crash_count())
                ),
            );
            return;
        }
        let n = self.store.runs.len();
        let what = if n == 1 {
            short(&self.store.runs[0])
        } else {
            format!("{n} drivers")
        };
        theme::status_chip(
            ui,
            None,
            &format!(
                "REPLAY · {what} · {}{}",
                fmt_clock(self.store.duration()),
                crash_suffix(self.crash_count())
            ),
        );
        if n < 2 {
            return;
        }
        // Driver chips: click to focus.
        for (k, r) in self.store.runs.iter().enumerate() {
            let col = if k == self.focus.0 {
                EGO
            } else {
                RUN_COLORS[run_color_idx(k, self.focus.0)]
            };
            let sel = k == self.focus.0;
            let b = egui::Button::new(
                egui::RichText::new(format!("   {}", short(r)))
                    .font(semi(11.0))
                    .color(if sel { TEXT } else { TEXT_MUTED }),
            )
            .fill(if sel { CARD_RAISED } else { BG })
            .stroke(Stroke::new(1.0, if sel { col } else { HAIRLINE }))
            .corner_radius(CornerRadius::same(255));
            let resp = ui.add(b);
            ui.painter()
                .circle_filled(resp.rect.left_center() + vec2(12.0, 0.0), 3.5, col);
            if resp.clicked() {
                self.focus.0 = k;
                self.map.fit();
                self.map.follow = false;
            }
        }
    }

    /// Samples the frame age every frame; the header shows a summary refreshed twice a
    /// second (p95 over the last second) so the readout does not flicker.
    fn sample_link(&mut self) {
        let Some(st) = self.source.status() else {
            return;
        };
        let now = Instant::now();
        let last_t = self
            .store
            .runs
            .first()
            .and_then(|r| r.cars.get("ego"))
            .and_then(|c| c.frames.last())
            .map(|f| f.t);
        if let (true, Some(cn), Some(t)) = (st.connected, st.car_now(), last_t) {
            self.link.samples.push_back((now, (cn - t).max(0.0)));
        }
        while self
            .link
            .samples
            .front()
            .is_some_and(|s| now.duration_since(s.0).as_secs_f32() > 1.0)
        {
            self.link.samples.pop_front();
        }
        if self
            .link
            .updated
            .is_some_and(|u| now.duration_since(u).as_secs_f32() < 0.5)
        {
            return;
        }
        self.link.updated = Some(now);
        let mut v: Vec<f64> = self.link.samples.iter().map(|s| s.1 * 1000.0).collect();
        v.sort_by(f64::total_cmp);
        let q = |p: f64| {
            v.get(((v.len().max(1) - 1) as f64 * p).round() as usize)
                .copied()
        };
        self.link.shown = Some(LinkShown {
            connected: st.connected,
            p50: q(0.5),
            p95: q(0.95),
            rtt: st.rtt.map(|r| r * 1000.0),
            drop: st.drop_rate().unwrap_or(0.0) * 100.0,
            rx: st.rx_rate / 1000.0,
        });
    }

    fn link_chip(&self, ui: &mut Ui) {
        let Some(st) = self.source.status() else {
            return;
        };
        let host = st.addr.trim_end_matches(":7400").to_string();
        let Some(sh) = self
            .link
            .shown
            .as_ref()
            .filter(|s| s.connected && st.connected)
        else {
            let why = if !st.connected && !st.last_error.is_empty() {
                st.last_error.clone()
            } else {
                "connecting…".to_string()
            };
            theme::link_chip(ui, BAD, &host, "  –   ").on_hover_text(why);
            return;
        };
        // Status dot is the signal: green < 50 ms, yellow < 150 ms, red ≥ 150 ms (p95 age).
        let p95 = sh.p95.unwrap_or(f64::INFINITY);
        let dot = if p95 < 50.0 {
            GOOD
        } else if p95 < 150.0 {
            TARGET
        } else {
            BAD
        };
        let num = if p95.is_finite() {
            format!("{:>4.0} ms", p95.min(9999.0))
        } else {
            "   – ms".into()
        };
        theme::link_chip(ui, dot, &host, &num).on_hover_text(format!(
            "frame age (car → screen) p50 {} / p95 {}\nround trip {}\ndropped on the car {:.1} %\nreceiving {:.1} kB/s\ncar {} · connects {} · commands {:?} (authenticated: {})",
            sh.p50.map_or("–".into(), |v| format!("{v:.0} ms")),
            sh.p95.map_or("–".into(), |v| format!("{v:.0} ms")),
            sh.rtt.map_or("–".into(), |v| format!("{v:.0} ms")),
            sh.drop,
            sh.rx,
            st.hello.as_ref().map_or("", |h| h.car.as_str()),
            st.connects,
            st.hello.as_ref().map(|h| h.commands.clone()).unwrap_or_default(),
            st.hello.as_ref().is_some_and(|h| h.authenticated)
        ));
    }

    fn transport(&mut self, ui: &mut Ui) {
        let dur = self.store.duration();
        ui.horizontal_centered(|ui| {
            ui.add_space(SP_L);
            // Play / pause icon button.
            let (r, resp) = ui.allocate_exact_size(vec2(32.0, 28.0), Sense::click());
            ui.painter().rect_filled(
                r,
                CornerRadius::same(6),
                if resp.hovered() {
                    HAIRLINE
                } else {
                    CARD_RAISED
                },
            );
            let c = r.center();
            if self.playing {
                for dx in [-4.0, 4.0] {
                    ui.painter().rect_filled(
                        Rect::from_center_size(c + vec2(dx, 0.0), vec2(4.0, 12.0)),
                        CornerRadius::same(1),
                        TEXT,
                    );
                }
            } else {
                ui.painter().add(egui::Shape::convex_polygon(
                    vec![
                        c + vec2(-4.0, -7.0),
                        c + vec2(7.0, 0.0),
                        c + vec2(-4.0, 7.0),
                    ],
                    TEXT,
                    Stroke::NONE,
                ));
            }
            if resp.on_hover_text("Play / pause [space]").clicked() {
                if self.tau >= dur {
                    self.tau = 0.0;
                }
                self.playing = !self.playing;
            }
            // Speed segmented control.
            ui.spacing_mut().item_spacing.x = 0.0;
            for s in [0.25, 0.5, 1.0, 2.0, 4.0, 8.0] {
                let sel = (self.speed - s).abs() < 1e-6;
                let b = egui::Button::new(
                    egui::RichText::new(format!("{s}×"))
                        .font(mono(11.0))
                        .color(if sel { TEXT } else { TEXT_MUTED }),
                )
                .fill(if sel { ACCENT } else { CARD_RAISED })
                .corner_radius(CornerRadius::ZERO)
                .min_size(vec2(40.0, 24.0));
                if ui.add(b).clicked() {
                    self.speed = s;
                }
            }
            ui.spacing_mut().item_spacing.x = SP_S;
            ui.add_space(SP_M);
            ui.label(
                egui::RichText::new(format!("{} / {}", fmt_clock(self.tau), fmt_clock(dur)))
                    .font(mono(13.0)),
            );
            ui.add_space(SP_M);
            // Scrubber: state segments under the rail, lap ticks, handle.
            let w = ui.available_width() - SP_L;
            let (r, resp) = ui.allocate_exact_size(vec2(w, 28.0), Sense::click_and_drag());
            let rail = Rect::from_min_max(
                pos2(r.left(), r.center().y - 3.0),
                pos2(r.right(), r.center().y + 3.0),
            );
            let p = ui.painter();
            p.rect_filled(rail, CornerRadius::same(255), CARD_RAISED);
            let sx = |t: f64| rail.left() + (t / dur.max(1e-6)) as f32 * rail.width();
            if let Some(run) = self.store.runs.get(self.focus.0) {
                let sk = (self.focus.0, self.focus.1.clone());
                if self.agg.scrub.as_ref().is_none_or(|c| c.0 != sk) {
                    let segs = run
                        .cars
                        .get(&self.focus.1)
                        .map(|s| plots::segments(&s.stack, run.t0()))
                        .unwrap_or_default();
                    self.agg.scrub_filters = run
                        .events
                        .iter()
                        .filter(|e| e.car == self.focus.1 && store::is_filter(e))
                        .map(|e| e.t - run.t0())
                        .collect();
                    self.agg.scrub = Some((sk, segs));
                }
                for ft in &self.agg.scrub_filters {
                    let x = sx(*ft);
                    p.line_segment(
                        [pos2(x, rail.bottom() + 6.0), pos2(x, rail.bottom() + 11.0)],
                        Stroke::new(1.5, FILTER),
                    );
                }
                if let Some((_, segs)) = &self.agg.scrub {
                    for (a, b, st) in segs.iter().cloned() {
                        let rr = Rect::from_min_max(
                            pos2(sx(a), rail.bottom() + 2.0),
                            pos2(sx(b).max(sx(a) + 1.0), rail.bottom() + 6.0),
                        );
                        p.rect_filled(
                            rr,
                            CornerRadius::ZERO,
                            state_color(&st).gamma_multiply(0.85),
                        );
                    }
                }
                for (et, i) in run.incidents(&self.focus.1, f64::INFINITY) {
                    let x = sx(et - run.t0());
                    let col = if !matches!(i, store::Incident::Respawn) {
                        BAD
                    } else {
                        TEAL
                    };
                    p.line_segment(
                        [pos2(x, rail.top() - 6.0), pos2(x, rail.bottom() + 6.0)],
                        Stroke::new(2.5, col),
                    );
                }
                for (k, (end, _)) in run.laps(&self.focus.1, f64::INFINITY).iter().enumerate() {
                    let x = sx(end - run.t0());
                    p.line_segment(
                        [pos2(x, rail.top() - 5.0), pos2(x, rail.bottom())],
                        Stroke::new(1.0, TEXT_MUTED),
                    );
                    p.text(
                        pos2(x + 2.0, rail.top() - 5.0),
                        Align2::LEFT_BOTTOM,
                        format!("L{}", k + 1),
                        mono(9.0),
                        TEXT_FAINT,
                    );
                }
            }
            let played = Rect::from_min_max(rail.min, pos2(sx(self.tau), rail.max.y));
            p.rect_filled(played, CornerRadius::same(255), ACCENT);
            p.circle_filled(pos2(sx(self.tau), rail.center().y), 7.0, TEXT);
            p.circle_stroke(
                pos2(sx(self.tau), rail.center().y),
                7.0,
                Stroke::new(2.0, ACCENT_BRIGHT),
            );
            if let Some(pos) = resp.interact_pointer_pos() {
                if resp.dragged() || resp.clicked() {
                    self.tau =
                        (f64::from((pos.x - rail.left()) / rail.width()) * dur).clamp(0.0, dur);
                }
            }
        });
    }

    fn central(&mut self, ui: &mut Ui) {
        let area = ui.max_rect().shrink2(vec2(SP_L, SP_M));
        let map_w = (area.width() * 0.62).floor();
        let map_rect = Rect::from_min_size(area.min, vec2(map_w - SP_M / 2.0, area.height()));
        let right = Rect::from_min_max(pos2(map_rect.right() + SP_M, area.top()), area.max);
        let vmax = self.vmax();
        let ri = self.focus.0;
        let live = self.live();
        let (send, stack_owned, obs_owned);
        {
            let run = self.store.runs.get(ri);
            let t = run.map_or(0.0, |r| r.t0() + self.tau);
            let series = run.and_then(|r| r.cars.get(&self.focus.1));
            stack_owned = series
                .and_then(|s| s.stack_at(t))
                .filter(|s| t - s.t < 2.0)
                .cloned();
            obs_owned = series
                .and_then(|s| s.obstacles_at(t))
                .filter(|s| t - s.t < 2.0)
                .cloned();
            let cars = cars_to_draw(&self.store, &self.focus, self.tau, self.trail_s, live);
            // Filter active: the mode says so, the latest filter_amount is non-zero, or a
            // filter event is less than a second old.
            let filter_active = stack_owned.as_ref().is_some_and(|st| {
                let m = theme::state_mode(&st.state);
                m.contains("FILTER") || m.contains("|SF")
            }) || series
                .and_then(|s| s.metric_at("filter_amount", t))
                .is_some_and(|v| v > 0.01)
                || self
                    .agg
                    .filters
                    .last()
                    .is_some_and(|ft| t - ft >= 0.0 && t - ft < 1.0);
            let out = self.map.show(
                ui,
                map_rect,
                ri,
                run,
                &cars,
                stack_owned.as_ref(),
                obs_owned.as_ref(),
                live,
                vmax,
                filter_active,
            );
            send = out.send_pose;
        }
        if let Some(p) = send {
            self.send_pose(p);
        }

        // Right column.
        self.refresh_agg();
        let banner = self.banner();
        let Some(run) = self.store.runs.get(ri) else {
            return;
        };
        let t = run.t0() + self.tau;
        let car = self.focus.1.clone();
        let frame = run.cars.get(&car).and_then(|s| s.at(t));
        let two_cols = right.height() < 640.0;
        let mut child = ui.new_child(
            egui::UiBuilder::new()
                .max_rect(right)
                .layout(egui::Layout::top_down(egui::Align::Min)),
        );
        child.spacing_mut().item_spacing = vec2(SP_M, SP_M);
        let (store, kmh, mu) = (&self.store, &mut self.kmh, self.mu);
        if two_cols {
            let half = (right.width() - SP_M) / 2.0;
            child.horizontal_top(|ui| {
                ui.allocate_ui_with_layout(
                    vec2(half, right.height()),
                    egui::Layout::top_down(egui::Align::Min),
                    |ui| {
                        cards::timing(
                            ui,
                            store,
                            ri,
                            &car,
                            self.tau,
                            &self.agg.minis,
                            banner.as_ref(),
                        );
                        cards::speed(ui, frame, vmax, kmh);
                        cards::events(ui, &self.agg.recent, run.t0());
                    },
                );
                ui.allocate_ui_with_layout(
                    vec2(half, right.height()),
                    egui::Layout::top_down(egui::Align::Min),
                    |ui| {
                        cards::gap(ui, run, &car, t, &self.agg.passes);
                        let side = (ui.available_height() - 60.0).clamp(140.0, half - 2.0 * SP_M);
                        cards::gg(ui, run, &car, t, mu, side);
                    },
                );
            });
        } else {
            cards::timing(
                &mut child,
                store,
                ri,
                &car,
                self.tau,
                &self.agg.minis,
                banner.as_ref(),
            );
            cards::speed(&mut child, frame, vmax, kmh);
            cards::gap(&mut child, run, &car, t, &self.agg.passes);
            if child.available_height() > 420.0 {
                cards::events(&mut child, &self.agg.recent, run.t0());
            }
            let side = (child.available_height() - 52.0).clamp(140.0, right.width() - 2.0 * SP_M);
            cards::gg(&mut child, run, &car, t, mu, side);
        }
    }

    fn bottom(&mut self, ui: &mut Ui) {
        let area = ui.max_rect().shrink2(vec2(SP_L, 0.0));
        let cols = if area.width() >= 1500.0 { 3 } else { 2 };
        let rows = 6usize.div_ceil(cols);
        let card_h = if cols == 3 {
            ((area.height() - SP_M * 2.0) / 2.0).max(120.0)
        } else {
            150.0
        };
        let card_w = (area.width() - SP_M * (cols as f32 - 1.0)) / cols as f32;
        let Some(run) = self.store.runs.get(self.focus.0) else {
            return;
        };
        let car = self.focus.1.clone();
        let t0 = run.t0();
        let live = self.live();
        // x axis: live = seconds before now; replay = session clock around the cursor.
        let (x, fmt, off) = if live {
            ((-self.window_s, 0.0), XFmt::Live, t0 + self.tau)
        } else {
            (
                (
                    self.tau - 0.75 * self.window_s,
                    self.tau + 0.25 * self.window_s,
                ),
                XFmt::Clock,
                t0,
            )
        };
        let cursor = if live { 0.0 } else { self.tau };
        let (ta, tb) = (x.0 + off - 1.0, x.1 + off + 1.0);
        let s = run.cars.get(&car);
        let frames = s.map_or(&[][..], |s| s.window(ta, tb));
        let pts = |f: &dyn Fn(&ur_telemetry::CarState) -> f32| -> Vec<[f64; 2]> {
            frames
                .iter()
                .map(|c| [c.t - off, f64::from(f(c))])
                .collect()
        };
        let other = run.other(&car).map(str::to_string);
        let opp_frames = other
            .as_ref()
            .and_then(|o| run.cars.get(o))
            .map_or(&[][..], |s| s.window(ta, tb));
        let hover = self.hover;
        let mut hover_next = None;
        let passes = &self.agg.passes;
        let chart =
            |ui: &mut Ui, r: Rect, c: Chart<'_>, series: Vec<Series>, hn: &mut Option<f64>| {
                if let Some(h) = plots::chart(ui, r, &c, &series) {
                    *hn = Some(h);
                }
            };
        // Crash (red) and respawn (teal) markers in every time plot.
        let mut inc: Vec<(f64, Color32)> = self
            .agg
            .incidents
            .iter()
            .map(|(t, i)| {
                (
                    t - off,
                    if !matches!(i, store::Incident::Respawn) {
                        BAD
                    } else {
                        TEAL
                    },
                )
            })
            .collect();
        // Safety-filter interventions (pink) in every time plot too.
        inc.extend(self.agg.filters.iter().map(|t| (t - off, FILTER)));
        // Driver metrics (unicorn-next replays): replaces the acceleration card when present.
        let mnames = self.agg.mnames.names.clone();
        let msel = self.metric_sel.clone();
        let mtoggle: std::cell::RefCell<Option<String>> = std::cell::RefCell::new(None);
        let base = || Chart {
            x,
            x_fmt: fmt,
            cursor: Some(cursor),
            hover,
            vlines: inc.clone(),
            ..Default::default()
        };
        let vmax = self.vmax();
        let multi = self.store.runs.len() > 1;
        let others: Vec<(Color32, Vec<[f64; 2]>)> = if multi {
            self.store
                .runs
                .iter()
                .enumerate()
                .filter(|(k, _)| *k != self.focus.0)
                .filter_map(|(k, r)| {
                    let o = r.t0();
                    let s = r.cars.get("ego")?;
                    Some((
                        RUN_COLORS[run_color_idx(k, self.focus.0)],
                        s.window(x.0 + o - 1.0, x.1 + o + 1.0)
                            .iter()
                            .map(|c| [c.t - o, f64::from(c.speed())])
                            .collect(),
                    ))
                })
                .collect()
        } else {
            Vec::new()
        };

        let draw = |ui: &mut Ui, idx: usize, size: egui::Vec2, hn: &mut Option<f64>| match idx {
            0 => {
                let mut leg = vec![(EGO, "speed", false), (TARGET, "target", true)];
                if !opp_frames.is_empty() && !multi {
                    leg.push((OPP, "opponent", false));
                }
                if multi {
                    leg.push((TEAL, "other runs", false));
                }
                plots::plot_card(ui, size, "Speed · m/s", &leg, |ui, r| {
                    let mut ser: Vec<Series> = others
                        .iter()
                        .map(|(c, p)| Series::new(p.clone(), c.gamma_multiply(0.8), 1.5))
                        .collect();
                    if !multi {
                        ser.push(Series::new(
                            opp_frames
                                .iter()
                                .map(|c| [c.t - off, f64::from(c.speed())])
                                .collect(),
                            OPP,
                            1.5,
                        ));
                    }
                    ser.push(Series::new(pts(&|c| c.target_speed), TARGET, 1.5).dashed());
                    ser.push(Series::new(pts(&|c| c.speed()), EGO, 2.0));
                    chart(
                        ui,
                        r,
                        Chart {
                            y: Some((0.0, f64::from(vmax))),
                            ..base()
                        },
                        ser,
                        hn,
                    );
                });
            }
            1 => {
                plots::plot_card(
                    ui,
                    size,
                    "Speed over lap distance · m/s vs m",
                    &[
                        (EGO, "this lap", false),
                        (PURPLE, "best lap", false),
                        (TARGET, "target", true),
                    ],
                    |ui, r| {
                        let len = run.length();
                        let t = t0 + self.tau;
                        let Some(series) = s else { return };
                        let start = run.lap_start(&car, t).unwrap_or(t);
                        let cur = store::lap_profile(series, start, t, len);
                        let laps = run.laps(&car, t);
                        let best = laps.iter().cloned().min_by(|a, b| a.1.total_cmp(&b.1));
                        let mut ser = Vec::new();
                        if let Some((end, lt)) = best {
                            ser.push(Series::new(
                                store::lap_profile(series, end - lt, end, len)
                                    .iter()
                                    .map(|p| [p.0, f64::from(p.2.speed())])
                                    .collect(),
                                PURPLE,
                                1.5,
                            ));
                        }
                        ser.push(
                            Series::new(
                                cur.iter()
                                    .map(|p| [p.0, f64::from(p.2.target_speed)])
                                    .collect(),
                                TARGET,
                                1.5,
                            )
                            .dashed(),
                        );
                        ser.push(Series::new(
                            cur.iter().map(|p| [p.0, f64::from(p.2.speed())]).collect(),
                            EGO,
                            2.0,
                        ));
                        let c = Chart {
                            x: (0.0, len.max(1.0)),
                            y: Some((0.0, f64::from(vmax))),
                            x_fmt: XFmt::Metres,
                            cursor: cur.last().map(|p| p.0),
                            empty: if len <= 0.0 {
                                Some("no track length")
                            } else {
                                None
                            },
                            ..Default::default()
                        };
                        plots::chart(ui, r, &c, &ser);
                    },
                );
            }
            2 => {
                plots::plot_card(
                    ui,
                    size,
                    "Steering · deg",
                    &[(EGO, "actual", false), (TARGET, "command", true)],
                    |ui, r| {
                        let ser = vec![
                            Series::new(pts(&|c| c.cmd_steer.to_degrees()), TARGET, 1.5).dashed(),
                            Series::new(pts(&|c| c.steer.to_degrees()), EGO, 2.0),
                        ];
                        chart(
                            ui,
                            r,
                            Chart {
                                zero_line: true,
                                ..base()
                            },
                            ser,
                            hn,
                        );
                    },
                );
            }
            3 if !mnames.is_empty() => {
                plots::plot_card(ui, size, "Driver metrics", &[], |ui, r| {
                    // Toggle chips: every metric name in the file.
                    let mut cx = r.left();
                    let chip_y = r.top();
                    for (k, n) in mnames.iter().enumerate() {
                        let on = msel.contains(n);
                        let col = METRIC_COLORS[k % METRIC_COLORS.len()];
                        let g = ui.painter().layout_no_wrap(
                            n.clone(),
                            mono(10.0),
                            if on { TEXT } else { TEXT_FAINT },
                        );
                        let cr =
                            Rect::from_min_size(pos2(cx, chip_y), vec2(g.size().x + 20.0, 18.0));
                        if cr.right() > r.right() {
                            break;
                        }
                        let resp =
                            ui.interact(cr, ui.scope_id().with(("mchip", k)), Sense::click());
                        ui.painter().rect(
                            cr,
                            CornerRadius::same(255),
                            if on { CARD_RAISED } else { BG },
                            Stroke::new(1.0, if on { col } else { HAIRLINE }),
                            egui::StrokeKind::Inside,
                        );
                        ui.painter()
                            .circle_filled(pos2(cr.left() + 9.0, cr.center().y), 3.0, col);
                        ui.painter().galley(
                            pos2(cr.left() + 15.0, cr.center().y - g.size().y / 2.0),
                            g,
                            TEXT,
                        );
                        if resp.clicked() {
                            *mtoggle.borrow_mut() = Some(n.clone());
                        }
                        cx = cr.right() + 6.0;
                    }
                    let rows: Vec<&String> = mnames.iter().filter(|n| msel.contains(n)).collect();
                    let body = Rect::from_min_max(pos2(r.left(), chip_y + 24.0), r.max);
                    let Some(series) = s else { return };
                    if rows.is_empty() {
                        theme::empty_state(ui.painter(), body, "select a metric above");
                        return;
                    }
                    let rh = body.height() / rows.len() as f32;
                    for (j, n) in rows.iter().enumerate() {
                        let k = mnames.iter().position(|m| m == *n).unwrap_or(0);
                        let rr = Rect::from_min_size(
                            pos2(body.left(), body.top() + j as f32 * rh),
                            vec2(body.width(), rh - 2.0),
                        );
                        let pts = series.metric_series(n, ta, tb, off);
                        plots::sparkline(
                            ui,
                            rr,
                            n,
                            &pts,
                            x,
                            METRIC_COLORS[k % METRIC_COLORS.len()],
                            Some(cursor),
                            &inc,
                        );
                    }
                });
            }
            3 => {
                plots::plot_card(
                    ui,
                    size,
                    "Acceleration · g",
                    &[(EGO, "longitudinal", false), (TEAL, "lateral", false)],
                    |ui, r| {
                        let ser = vec![
                            Series::new(pts(&|c| c.ay / 9.81), TEAL, 1.5),
                            Series::new(pts(&|c| c.ax / 9.81), EGO, 2.0),
                        ];
                        chart(
                            ui,
                            r,
                            Chart {
                                zero_line: true,
                                ..base()
                            },
                            ser,
                            hn,
                        );
                    },
                );
            }
            4 => {
                plots::plot_card(
                    ui,
                    size,
                    "Gap to opponent · m (+ behind)",
                    &[
                        (TEXT, "gap", false),
                        (GOOD, "pass", false),
                        (OPP, "lost", false),
                        (BAD, "crash", false),
                    ],
                    |ui, r| {
                        let Some(o) = other.as_deref() else {
                            chart(
                                ui,
                                r,
                                Chart {
                                    empty: Some("no opponent in this run"),
                                    ..base()
                                },
                                Vec::new(),
                                hn,
                            );
                            return;
                        };
                        let g = store::gap_series(run, &car, o, ta, tb);
                        let mut vl: Vec<(f64, Color32)> = passes
                            .iter()
                            .map(|(t, made)| (t - off, if *made { GOOD } else { OPP }))
                            .collect();
                        vl.extend(inc.iter().cloned());
                        let ser = vec![Series::new(
                            g.iter().map(|p| [p.0 - off, p.1]).collect(),
                            TEXT,
                            2.0,
                        )];
                        chart(
                            ui,
                            r,
                            Chart {
                                zero_line: true,
                                vlines: vl,
                                ..base()
                            },
                            ser,
                            hn,
                        );
                    },
                );
            }
            _ => {
                let leg = [
                    (GOOD, "GB track", false),
                    (TARGET, "trailing", false),
                    (PURPLE, "overtake", false),
                    (OPP, "recovery", false),
                    (BAD, "crash", false),
                ];
                plots::plot_card(ui, size, "State machine", &leg, |ui, r| {
                    let runs: Vec<(usize, &Run)> = if multi {
                        self.store.runs.iter().enumerate().collect()
                    } else {
                        vec![(self.focus.0, run)]
                    };
                    let label_w = if multi { 110.0 } else { 0.0 };
                    let n = runs.len().max(1) as f32;
                    let row_h = ((r.height() - 16.0) / n).min(30.0);
                    let mut any = false;
                    for (j, (k, rr)) in runs.iter().enumerate() {
                        let y = r.top() + j as f32 * row_h;
                        let strip = Rect::from_min_size(
                            pos2(r.left() + label_w, y + (row_h - 18.0).max(0.0) / 2.0),
                            vec2(r.width() - label_w, 18.0f32.min(row_h - 2.0)),
                        );
                        if multi {
                            let col = if *k == self.focus.0 {
                                EGO
                            } else {
                                RUN_COLORS[run_color_idx(*k, self.focus.0)]
                            };
                            ui.painter().text(
                                pos2(r.left(), strip.center().y),
                                Align2::LEFT_CENTER,
                                short(rr),
                                semi(11.0),
                                col,
                            );
                        }
                        let ego = if *k == self.focus.0 {
                            car.as_str()
                        } else {
                            "ego"
                        };
                        let Some(sx) = rr.cars.get(ego) else { continue };
                        let o = if live { rr.t0() + self.tau } else { rr.t0() };
                        // Only the stack frames in the visible window (plus one before it).
                        let (wa, wb) = (x.0 + o, x.1 + o);
                        let i0 = sx.stack.partition_point(|f| f.t < wa).saturating_sub(1);
                        let i1 = sx.stack.partition_point(|f| f.t <= wb);
                        let segs = plots::segments(&sx.stack[i0..i1.max(i0)], o);
                        any |= !segs.is_empty();
                        plots::state_strip(ui, strip, &segs, x, Some(cursor));
                        if *k == self.focus.0 {
                            for (ct, c) in inc.iter() {
                                if *ct >= x.0 && *ct <= x.1 {
                                    let px = strip.left()
                                        + ((ct - x.0) / (x.1 - x.0)) as f32 * strip.width();
                                    ui.painter().line_segment(
                                        [
                                            pos2(px, strip.top() - 3.0),
                                            pos2(px, strip.bottom() + 3.0),
                                        ],
                                        Stroke::new(3.0, *c),
                                    );
                                }
                            }
                        }
                    }
                    if !any {
                        theme::empty_state(
                            ui.painter(),
                            r,
                            "no state machine (driver without one)",
                        );
                    }
                });
            }
        };
        let mut body = |ui: &mut Ui| {
            for row in 0..rows {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = SP_M;
                    for c in 0..cols {
                        let i = row * cols + c;
                        if i < 6 {
                            draw(ui, i, vec2(card_w, card_h), &mut hover_next);
                        }
                    }
                });
            }
        };
        let mut child = ui.new_child(
            egui::UiBuilder::new()
                .max_rect(area)
                .layout(egui::Layout::top_down(egui::Align::Min)),
        );
        child.spacing_mut().item_spacing.y = SP_M;
        if cols == 3 {
            body(&mut child);
        } else {
            egui::ScrollArea::vertical()
                .auto_shrink([false, false])
                .show(&mut child, |ui| body(ui));
        }
        self.hover_next = hover_next;
        if let Some(n) = mtoggle.into_inner() {
            if let Some(i) = self.metric_sel.iter().position(|m| *m == n) {
                self.metric_sel.remove(i);
            } else {
                self.metric_sel.push(n);
            }
        }
    }
}

fn cars_to_draw<'a>(
    store: &'a Store,
    focus: &(usize, String),
    tau: f64,
    trail_s: f64,
    live: bool,
) -> Vec<CarDraw<'a>> {
    let mut out = Vec::new();
    for (k, run) in store.runs.iter().enumerate() {
        let t = run.t0() + tau;
        let multi = store.runs.len() > 1;
        for (name, s) in &run.cars {
            let Some(f) = s.at(t) else { continue };
            if t - f.t > 2.0 && !live {
                continue; // run ended
            }
            let focused = k == focus.0 && *name == focus.1;
            let is_ego = name == "ego";
            let color = if focused {
                EGO
            } else if !is_ego {
                if k == focus.0 {
                    OPP
                } else {
                    OPP.gamma_multiply(0.55)
                }
            } else {
                RUN_COLORS[run_color_idx(k, focus.0)]
            };
            // Skip other runs' opponents when they duplicate the focus run's (same scenario).
            if multi && k != focus.0 && !is_ego {
                continue;
            }
            let label = if multi && is_ego {
                short(run)
            } else {
                name.to_uppercase()
            };
            let trail: Vec<[f32; 3]> = s
                .window(t - trail_s, t)
                .iter()
                .map(|f| [f.x, f.y, f.speed()])
                .collect();
            out.push(CarDraw {
                label,
                color,
                frame: f,
                trail,
                gradient: focused,
                focused,
            });
        }
    }
    out
}

/// Colours of metric rows, in order of first appearance in the file.
const METRIC_COLORS: [Color32; 6] = [FILTER, TARGET, TEAL, EGO, OPP, GOOD];

fn crash_suffix(n: usize) -> String {
    match n {
        0 => String::new(),
        1 => " · 1 crash".into(),
        n => format!(" · {n} crashes"),
    }
}

fn run_color_idx(k: usize, focus: usize) -> usize {
    // The focused run is EGO (index 0); the others take the next colours in order.
    let j = if k < focus { k + 1 } else { k };
    j.clamp(1, RUN_COLORS.len() - 1)
}

fn save_ppm(path: &str, img: &egui::ColorImage) -> std::io::Result<()> {
    use std::io::Write;
    let mut f = std::io::BufWriter::new(std::fs::File::create(path)?);
    write!(f, "P6\n{} {}\n255\n", img.size[0], img.size[1])?;
    for p in &img.pixels {
        f.write_all(&[p.r(), p.g(), p.b()])?;
    }
    f.flush()
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, frame: &mut eframe::Frame) {
        let t_cpu = Instant::now();
        if let (Some(p), Some(c)) = (self.perf.as_mut(), frame.info().cpu_usage) {
            p.frame_cpu.push(f64::from(c) * 1000.0);
        }
        self.tick(ui);
        self.hover = self.hover_next.take();
        let full = ui.max_rect();
        let h = full.height();
        egui::Panel::top("header")
            .exact_size(56.0)
            .frame(egui::Frame::NONE)
            .show(ui, |ui| self.header(ui));
        if let Some(p) = self.perf.as_mut() {
            p.lap(2);
        }
        if !self.live() {
            egui::Panel::top("transport")
                .exact_size(44.0)
                .frame(egui::Frame::NONE.fill(BG))
                .show(ui, |ui| self.transport(ui));
        }
        let bottom_h = (h * 0.30).clamp(200.0, 340.0);
        egui::Panel::bottom("plots")
            .exact_size(bottom_h)
            .frame(egui::Frame::NONE.fill(BG))
            .show(ui, |ui| self.bottom(ui));
        if let Some(p) = self.perf.as_mut() {
            p.lap(3);
        }
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE.fill(BG))
            .show(ui, |ui| self.central(ui));
        if let Some(p) = self.perf.as_mut() {
            p.lap(4);
            p.sections[5].push(t_cpu.elapsed().as_secs_f64() * 1000.0);
            let n: usize = self
                .store
                .runs
                .iter()
                .flat_map(|r| r.cars.values())
                .map(|c| c.frames.len())
                .sum();
            p.report(&format!("session {:.0} s, {n} car frames", self.tau));
        }
        self.cpu_ms = 0.9 * self.cpu_ms + 0.1 * t_cpu.elapsed().as_secs_f32() * 1000.0;
        if self.live() || self.playing || self.shot.is_some() {
            ui.ctx().request_repaint();
        } else {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(250));
        }
    }
}
