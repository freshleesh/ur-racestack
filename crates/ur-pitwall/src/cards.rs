//! Right-column cards: timing, speed, gap, G-G.

use crate::store::{self, Mini, Run, Store};
use crate::theme::*;
use egui::{pos2, vec2, Align2, Color32, CornerRadius, Rect, Sense, Stroke, Ui};

/// Readout sizes scale with the card width (1366 px laptops get smaller hero numbers).
fn hero(ui: &Ui) -> f32 {
    (ui.available_width() / 9.0).clamp(26.0, 40.0)
}

pub fn timing(
    ui: &mut Ui,
    store: &Store,
    ri: usize,
    car: &str,
    tau: f64,
    minis: &[Mini],
    banner: Option<&(Color32, String)>,
) {
    let run = &store.runs[ri];
    let t = run.t0() + tau;
    let series = run.cars.get(car);
    let state = series
        .and_then(|s| s.stack_at(t))
        .map(|s| s.state.clone())
        .unwrap_or_default();
    let laps = run.laps(car, t);
    let lap_no = laps.len() + 1;
    let start = run.lap_start(car, t).unwrap_or(t);
    let best = laps.iter().map(|l| l.1).fold(f64::INFINITY, f64::min);
    let last = laps.last().map_or(f64::NAN, |l| l.1);
    let delta = store::delta_to_best(run, car, t);
    card(ui, "Timing", &[], |ui| {
        let narrow = ui.available_width() < 330.0;
        // LAP n · POS Pk/2 as (text, font, colour) items, in reading order.
        let mut items: Vec<(String, egui::FontId, Color32)> = vec![
            ("LAP".into(), semi(11.0), TEXT_MUTED),
            (format!("{lap_no}"), title_bold(18.0), TEXT),
        ];
        if let Some(o) = run.other(car) {
            if let (Some(a), Some(b)) = (
                series.and_then(|s| s.dist_at(t)),
                run.cars.get(o).and_then(|s| s.dist_at(t)),
            ) {
                items.push(("   POS".into(), semi(11.0), TEXT_MUTED));
                items.push((
                    format!("{}/2", if a >= b { "P1" } else { "P2" }),
                    title_bold(18.0),
                    if a >= b { GOOD } else { TEXT },
                ));
            }
        }
        let add = |ui: &mut Ui, it: &[(String, egui::FontId, Color32)]| {
            for (txt, f, c) in it {
                ui.label(egui::RichText::new(txt).font(f.clone()).color(*c));
            }
        };
        let row = ui.horizontal(|ui| {
            let label = if state.is_empty() {
                "NO STATE".to_string()
            } else {
                state_mode(&state).replace('_', " ")
            };
            pill(ui, &label, state_color(&state), title(15.0));
            if !narrow {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let rev: Vec<_> = items.iter().rev().cloned().collect();
                    add(ui, &rev);
                });
            }
        });
        if narrow {
            ui.horizontal(|ui| add(ui, &items));
        }
        // Transient banner (crash / respawn / stopped) drawn over the state row, so the
        // card layout never moves.
        if let Some((col, text)) = banner {
            let r = row
                .response
                .rect
                .expand2(egui::vec2(0.0, 2.0))
                .with_max_x(ui.max_rect().right());
            let p = ui.painter();
            p.rect_filled(r, CornerRadius::same(8), CARD_RAISED);
            p.rect_filled(r, CornerRadius::same(8), col.gamma_multiply(0.22));
            p.rect_filled(
                Rect::from_min_size(r.min, egui::vec2(4.0, r.height())),
                CornerRadius::same(2),
                *col,
            );
            p.text(
                pos2(r.left() + 14.0, r.center().y),
                Align2::LEFT_CENTER,
                text,
                title_bold(15.0),
                *col,
            );
        }
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new(fmt_lap(t - start)).font(mono(hero(ui))));
            ui.add_space(8.0);
            if let Some(d) = delta {
                let c = if d <= 0.0 { GOOD } else { BAD };
                ui.vertical(|ui| {
                    ui.add_space(6.0);
                    ui.label(
                        egui::RichText::new("Δ BEST")
                            .font(semi(10.0))
                            .color(TEXT_MUTED),
                    );
                    ui.label(
                        egui::RichText::new(format!("{d:>+6.2} s"))
                            .font(mono(20.0))
                            .color(c),
                    );
                });
            }
        });
        ui.horizontal(|ui| {
            for (k, v, c) in [("LAST", last, TEXT_MUTED), ("BEST", best, PURPLE)] {
                ui.label(egui::RichText::new(k).font(semi(10.0)).color(TEXT_FAINT));
                ui.label(
                    egui::RichText::new(fmt_lap(v))
                        .font(mono(13.0))
                        .color(if v.is_finite() { c } else { TEXT_FAINT }),
                );
                ui.add_space(12.0);
            }
        });
        // Mini-sectors.
        let ms = minis;
        let sectors = ms.len().max(1);
        let (r, _) = ui.allocate_exact_size(vec2(ui.available_width(), 8.0), Sense::hover());
        let gap = 3.0;
        let wseg = (r.width() - gap * (sectors as f32 - 1.0)) / sectors as f32;
        for (k, m) in ms.iter().enumerate() {
            let x = r.left() + k as f32 * (wseg + gap);
            let c = match m {
                Mini::Pending => HAIRLINE,
                Mini::NoRef => TEXT_MUTED,
                Mini::SessionBest => PURPLE,
                Mini::PersonalBest => GOOD,
                Mini::Slower => TARGET,
            };
            ui.painter().rect_filled(
                Rect::from_min_size(pos2(x, r.top()), vec2(wseg, r.height())),
                CornerRadius::same(2),
                c,
            );
        }
    });
}

pub fn speed(ui: &mut Ui, frame: Option<&ur_telemetry::CarState>, vmax: f32, kmh: &mut bool) {
    egui::Frame::new()
        .fill(CARD)
        .corner_radius(CornerRadius::same(R_CARD))
        .inner_margin(egui::Margin::same(SP_M as i8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.label(caption_job("Speed"));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.spacing_mut().item_spacing.x = 2.0;
                    for (label, on) in [("m/s", false), ("km/h", true)] {
                        let sel = *kmh == on;
                        let b = egui::Button::new(
                            egui::RichText::new(label).font(semi(10.0)).color(if sel {
                                TEXT
                            } else {
                                TEXT_FAINT
                            }),
                        )
                        .fill(if sel { ACCENT } else { CARD_RAISED })
                        .corner_radius(CornerRadius::same(255))
                        .min_size(vec2(0.0, 18.0));
                        if ui.add(b).clicked() {
                            *kmh = on;
                        }
                    }
                });
            });
            let Some(f) = frame else {
                ui.label(egui::RichText::new("no data").color(TEXT_FAINT));
                return;
            };
            let k = if *kmh { 3.6 } else { 1.0 };
            let unit = if *kmh { "km/h" } else { "m/s" };
            let v = f.speed();
            let tgt = f.target_speed;
            let big = hero(ui);
            let (r, _) = ui.allocate_exact_size(
                vec2(ui.available_width(), (big + 6.0).max(44.0)),
                Sense::hover(),
            );
            let p = ui.painter();
            let g = p.layout_no_wrap(format!("{:>4.1}", v * k), mono(big), TEXT);
            let gw = g.size().x;
            p.galley(pos2(r.left(), r.center().y - g.size().y / 2.0), g, TEXT);
            p.text(
                pos2(r.left() + gw + 6.0, r.bottom() - 8.0),
                Align2::LEFT_BOTTOM,
                unit,
                semi(11.0),
                TEXT_MUTED,
            );
            let mini = |x: f32, label: &str, val: String, col: Color32| {
                p.text(
                    pos2(x, r.top() + 6.0),
                    Align2::RIGHT_TOP,
                    label,
                    semi(10.0),
                    TEXT_FAINT,
                );
                p.text(
                    pos2(x, r.bottom() - 4.0),
                    Align2::RIGHT_BOTTOM,
                    val,
                    mono(18.0),
                    col,
                );
            };
            let ts = if tgt.is_finite() {
                format!("{:>5.1}", tgt * k)
            } else {
                "–".into()
            };
            mini(r.right(), "TARGET", ts, TARGET);
            mini(
                r.right() - 72.0,
                "CMD",
                format!("{:>5.1}", f.cmd_speed * k),
                TEXT_MUTED,
            );
            // Bar gauge: speed fill, tick at the target.
            let (r, _) = ui.allocate_exact_size(vec2(ui.available_width(), 10.0), Sense::hover());
            let p = ui.painter();
            p.rect_filled(r, CornerRadius::same(255), CARD_RAISED);
            let fx = (v / vmax).clamp(0.0, 1.0);
            p.rect_filled(
                Rect::from_min_size(r.min, vec2(r.width() * fx, r.height())),
                CornerRadius::same(255),
                EGO,
            );
            if tgt.is_finite() {
                let x = r.left() + r.width() * (tgt / vmax).clamp(0.0, 1.0);
                p.line_segment(
                    [pos2(x, r.top() - 3.0), pos2(x, r.bottom() + 3.0)],
                    Stroke::new(2.0, TARGET),
                );
            }
        });
}

pub fn gap(ui: &mut Ui, run: &Run, car: &str, t: f64, ot: &[(f64, bool)]) {
    card(ui, "Gap to opponent", &[], |ui| {
        let Some(other) = run.other(car) else {
            ui.add_space(4.0);
            ui.label(egui::RichText::new("no opponent in this run").color(TEXT_FAINT));
            return;
        };
        let len = run.length();
        let (Some(e), Some(o)) = (
            run.cars.get(car).and_then(|s| s.at(t)),
            run.cars.get(other).and_then(|s| s.at(t)),
        ) else {
            ui.label(egui::RichText::new("waiting for both cars").color(TEXT_FAINT));
            return;
        };
        let g = store::wrap_gap(f64::from(o.s - e.s), len);
        let secs = store::interval(run, car, other, t).unwrap_or(g / f64::from(e.speed()).max(0.5));
        let ahead = g < 0.0;
        let col = if ahead { GOOD } else { TARGET };
        let made = ot.iter().filter(|o| o.1).count();
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new(format!("{:>+7.2} s", secs.clamp(-999.0, 999.0)))
                    .font(mono(28.0))
                    .color(col),
            );
            ui.label(
                egui::RichText::new(if ahead { "AHEAD" } else { "BEHIND" })
                    .font(title_bold(15.0))
                    .color(col),
            );
        });
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new(format!("{g:>+7.2} m"))
                    .font(mono(12.0))
                    .color(TEXT_MUTED),
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                stat_chip(ui, "LOST", ot.len() - made, OPP);
                stat_chip(ui, "PASSES", made, GOOD);
            });
        });
    });
}

fn stat_chip(ui: &mut Ui, k: &str, n: usize, c: Color32) {
    let text = format!("{k} {n}");
    let g = ui
        .painter()
        .layout_no_wrap(text, semi(11.0), if n > 0 { c } else { TEXT_MUTED });
    let (r, _) = ui.allocate_exact_size(g.size() + vec2(16.0, 8.0), Sense::hover());
    ui.painter().rect(
        r,
        CornerRadius::same(255),
        CARD_RAISED,
        Stroke::new(1.0, HAIRLINE),
        egui::StrokeKind::Inside,
    );
    ui.painter().galley(r.min + vec2(8.0, 4.0), g, TEXT);
}

/// G-G diagram: friction circle at μ·g, 0.5/1.0 g rings, fading 3 s trail, current point,
/// lap peaks as numbers at the edges.
pub fn gg(ui: &mut Ui, run: &Run, car: &str, t: f64, mu: f32, side: f32) {
    card(ui, "G-G · lateral × longitudinal", &[], |ui| {
        let Some(s) = run.cars.get(car) else { return };
        let (r, _) = ui.allocate_exact_size(vec2(ui.available_width(), side), Sense::hover());
        let p = ui.painter_at(r);
        let lim = (mu * 1.15).max(1.2);
        let plot = Rect::from_center_size(
            r.center(),
            vec2(side - 36.0, side - 36.0).min(vec2(r.width() - 80.0, side - 36.0)),
        );
        let sc = plot.width() / 2.0 / lim;
        let c = plot.center();
        let to = |ay: f32, ax: f32| pos2(c.x + ay * sc, c.y - ax * sc);
        p.line_segment(
            [pos2(plot.left(), c.y), pos2(plot.right(), c.y)],
            Stroke::new(1.0, HAIRLINE),
        );
        p.line_segment(
            [pos2(c.x, plot.top()), pos2(c.x, plot.bottom())],
            Stroke::new(1.0, HAIRLINE),
        );
        for g in [0.5, 1.0] {
            p.circle_stroke(c, g * sc, Stroke::new(1.0, HAIRLINE));
            p.text(
                pos2(c.x + g * sc * 0.707 + 3.0, c.y - g * sc * 0.707 - 3.0),
                Align2::LEFT_BOTTOM,
                format!("{g:.1}"),
                mono(9.0),
                TEXT_FAINT,
            );
        }
        p.circle_stroke(
            c,
            mu * sc,
            Stroke::new(1.5, ACCENT_BRIGHT.gamma_multiply(0.6)),
        );
        p.text(
            pos2(c.x - mu * sc * 0.707 - 3.0, c.y - mu * sc * 0.707 - 3.0),
            Align2::RIGHT_BOTTOM,
            format!("μg {mu:.2}"),
            mono(9.0),
            ACCENT_BRIGHT,
        );
        const G: f32 = 9.81;
        let trail = s.window(t - 3.0, t);
        let n = trail.len().max(1) as f32;
        for (k, w) in trail.windows(2).enumerate() {
            let a = (k as f32 / n).powf(1.5);
            p.line_segment(
                [to(w[0].ay / G, w[0].ax / G), to(w[1].ay / G, w[1].ax / G)],
                Stroke::new(2.0, EGO.gamma_multiply(0.15 + 0.85 * a)),
            );
        }
        if let Some(f) = s.at(t) {
            let q = to(f.ay / G, f.ax / G);
            p.circle_stroke(q, 7.0, Stroke::new(2.0, EGO.gamma_multiply(0.6)));
            p.circle_filled(q, 3.0, TEXT);
        }
        // Lap peaks.
        let start = run.lap_start(car, t).unwrap_or(t);
        let lap = s.window(start, t);
        let fold = |f: &dyn Fn(&ur_telemetry::CarState) -> f32| {
            lap.iter().map(f).fold(0.0f32, f32::max) / G
        };
        let lat_l = fold(&|f| f.ay);
        let lat_r = fold(&|f| -f.ay);
        let acc = fold(&|f| f.ax);
        let brk = fold(&|f| -f.ax);
        let num = |pos: egui::Pos2, al: Align2, k: &str, v: f32| {
            p.text(
                pos,
                al,
                format!("{k} {:>4.2}", v.max(0.0)),
                mono(11.0),
                TEXT_MUTED,
            );
        };
        num(
            pos2(r.left() + 2.0, c.y),
            Align2::LEFT_CENTER,
            "LAT R",
            lat_r,
        );
        num(
            pos2(r.right() - 2.0, c.y),
            Align2::RIGHT_CENTER,
            "LAT L",
            lat_l,
        );
        num(pos2(c.x, r.top() + 2.0), Align2::CENTER_TOP, "ACC", acc);
        num(
            pos2(c.x, r.bottom() - 2.0),
            Align2::CENTER_BOTTOM,
            "BRK",
            brk,
        );
    });
}

/// Latest events (laps, passes, crashes, respawns, safety-filter interventions, commands),
/// newest first, in fixed-width rows. The list is prepared at 4 Hz by the app.
pub fn events(ui: &mut Ui, recent: &[(f64, Color32, String, String)], t0: f64) {
    card(ui, "Events", &[], |ui| {
        if recent.is_empty() {
            ui.label(egui::RichText::new("no events yet").color(TEXT_FAINT));
            return;
        }
        let w = ui.available_width();
        for (t, col, kind, text) in recent.iter().take(6) {
            let (r, _) = ui.allocate_exact_size(vec2(w, 17.0), Sense::hover());
            let p = ui.painter_at(r);
            p.text(
                pos2(r.left(), r.center().y),
                Align2::LEFT_CENTER,
                fmt_clock(t - t0),
                mono(11.0),
                TEXT_FAINT,
            );
            p.text(
                pos2(r.left() + 52.0, r.center().y),
                Align2::LEFT_CENTER,
                format!("{kind:<7}"),
                mono(11.0),
                *col,
            );
            // Ellipsis instead of clipping at the card edge.
            let max = ((w - 118.0) / 6.0).max(4.0) as usize;
            let shown: String = if text.chars().count() > max {
                text.chars()
                    .take(max.saturating_sub(1))
                    .chain(std::iter::once('…'))
                    .collect()
            } else {
                text.clone()
            };
            p.text(
                pos2(r.left() + 118.0, r.center().y),
                Align2::LEFT_CENTER,
                shown,
                body(11.0),
                TEXT_MUTED,
            );
        }
    });
}
