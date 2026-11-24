//! Bottom plot cards, drawn directly with the painter: hairline grid with few lines, faint
//! 10 px axis labels, no frame, legends as chips in the caption row, one shared time
//! cursor, explicit empty states.

use crate::theme::*;
use egui::epaint::{PathShape, PathStroke};
use egui::{pos2, Align2, Color32, CornerRadius, Pos2, Rect, Sense, Shape, Stroke, Ui};

pub struct Series {
    pub pts: Vec<[f64; 2]>,
    pub color: Color32,
    pub width: f32,
    pub dashed: bool,
}

impl Series {
    pub fn new(pts: Vec<[f64; 2]>, color: Color32, width: f32) -> Self {
        Self {
            pts,
            color,
            width,
            dashed: false,
        }
    }
    pub fn dashed(mut self) -> Self {
        self.dashed = true;
        self
    }
}

#[derive(Clone, Copy)]
pub enum XFmt {
    /// Seconds relative to "now" (live): "−20 s", "now".
    Live,
    /// Session clock mm:ss (replay).
    Clock,
    /// Plain metres.
    Metres,
}

pub struct Chart<'a> {
    pub x: (f64, f64),
    pub y: Option<(f64, f64)>,
    pub x_fmt: XFmt,
    /// Playback / "now" cursor.
    pub cursor: Option<f64>,
    /// Shared hover position (in x units), drawn in every chart.
    pub hover: Option<f64>,
    pub vlines: Vec<(f64, Color32)>,
    pub zero_line: bool,
    pub empty: Option<&'a str>,
}

impl Default for Chart<'_> {
    fn default() -> Self {
        Self {
            x: (0.0, 1.0),
            y: None,
            x_fmt: XFmt::Clock,
            cursor: None,
            hover: None,
            vlines: Vec::new(),
            zero_line: false,
            empty: None,
        }
    }
}

/// "Nice" tick step for about `n` intervals.
fn nice_step(range: f64, n: f64) -> f64 {
    let raw = (range / n).max(1e-9);
    let mag = 10f64.powf(raw.log10().floor());
    let f = raw / mag;
    let nf = if f < 1.5 {
        1.0
    } else if f < 3.5 {
        2.0
    } else if f < 7.5 {
        5.0
    } else {
        10.0
    };
    nf * mag
}

fn fmt_x(x: f64, f: XFmt, step: f64) -> String {
    match f {
        XFmt::Live => {
            if x.abs() < step * 0.25 {
                "now".into()
            } else {
                format!("{:.0} s", x)
            }
        }
        XFmt::Clock => fmt_clock(x),
        XFmt::Metres => format!("{x:.0}"),
    }
}

/// Draws a chart in `rect`; returns the hovered x, if any.
pub fn chart(ui: &mut Ui, rect: Rect, c: &Chart<'_>, series: &[Series]) -> Option<f64> {
    let resp = ui.interact(
        rect,
        ui.scope_id()
            .with(("chart", rect.min.x as i32, rect.min.y as i32)),
        Sense::hover(),
    );
    let p = ui.painter_at(rect);
    let left_gutter = 34.0;
    let bottom_gutter = 14.0;
    let plot = Rect::from_min_max(
        pos2(rect.left() + left_gutter, rect.top() + 4.0),
        pos2(rect.right() - 6.0, rect.bottom() - bottom_gutter),
    );
    let (x0, x1) = c.x;
    let any = series
        .iter()
        .any(|s| s.pts.iter().any(|q| q[0] >= x0 && q[0] <= x1));
    if !any || c.empty.is_some() && !any {
        p.rect_stroke(
            plot,
            CornerRadius::same(6),
            Stroke::new(1.0, HAIRLINE.gamma_multiply(0.6)),
            egui::StrokeKind::Inside,
        );
        empty_state(&p, plot, c.empty.unwrap_or("no data in this window"));
        return None;
    }
    let (mut y0, mut y1) = c.y.unwrap_or((f64::INFINITY, f64::NEG_INFINITY));
    if c.y.is_none() {
        for s in series {
            for q in s
                .pts
                .iter()
                .filter(|q| q[0] >= x0 && q[0] <= x1 && q[1].is_finite())
            {
                y0 = y0.min(q[1]);
                y1 = y1.max(q[1]);
            }
        }
        if c.zero_line {
            y0 = y0.min(0.0);
            y1 = y1.max(0.0);
        }
        let pad = ((y1 - y0) * 0.1).max(0.1);
        y0 -= pad;
        y1 += pad;
        // Snap the auto range outwards to whole grid steps, so the axis labels and grid
        // only move when the data crosses a step, not every frame.
        let st = nice_step(y1 - y0, 3.0);
        y0 = (y0 / st).floor() * st;
        y1 = (y1 / st).ceil() * st;
    }
    let sx = |x: f64| plot.left() + ((x - x0) / (x1 - x0)) as f32 * plot.width();
    let sy = |y: f64| plot.bottom() - ((y - y0) / (y1 - y0)) as f32 * plot.height();
    // Grid: about 3 y lines, 4–5 x lines.
    let ys = nice_step(y1 - y0, 3.0);
    let mut y = (y0 / ys).ceil() * ys;
    while y <= y1 {
        let py = sy(y);
        p.line_segment(
            [pos2(plot.left(), py), pos2(plot.right(), py)],
            Stroke::new(1.0, HAIRLINE.gamma_multiply(0.55)),
        );
        let lbl = if ys < 1.0 {
            format!("{y:.1}")
        } else {
            format!("{y:.0}")
        };
        p.text(
            pos2(plot.left() - 6.0, py),
            Align2::RIGHT_CENTER,
            lbl,
            mono(10.0),
            TEXT_FAINT,
        );
        y += ys;
    }
    let xs = nice_step(x1 - x0, 4.0);
    let mut x = (x0 / xs).ceil() * xs;
    while x <= x1 + 1e-9 {
        let px = sx(x);
        p.line_segment(
            [pos2(px, plot.top()), pos2(px, plot.bottom())],
            Stroke::new(1.0, HAIRLINE.gamma_multiply(0.35)),
        );
        // Edge labels align inwards so the card never clips them.
        let al = if px > plot.right() - 18.0 {
            Align2::RIGHT_TOP
        } else if px < plot.left() + 18.0 {
            Align2::LEFT_TOP
        } else {
            Align2::CENTER_TOP
        };
        p.text(
            pos2(px, plot.bottom() + 2.0),
            al,
            fmt_x(x, c.x_fmt, xs),
            mono(10.0),
            TEXT_FAINT,
        );
        x += xs;
    }
    if c.zero_line && y0 < 0.0 && y1 > 0.0 {
        p.line_segment(
            [pos2(plot.left(), sy(0.0)), pos2(plot.right(), sy(0.0))],
            Stroke::new(1.0, TEXT_FAINT),
        );
    }
    for (vx, col) in &c.vlines {
        if *vx >= x0 && *vx <= x1 {
            let px = sx(*vx);
            p.line_segment(
                [pos2(px, plot.top()), pos2(px, plot.bottom())],
                Stroke::new(1.5, *col),
            );
            p.circle_filled(pos2(px, plot.top() + 3.0), 3.0, *col);
        }
    }
    // Series, decimated to two points per pixel column.
    let clip = ui.painter_at(plot.expand(2.0));
    for s in series {
        let pts = decimate_px(&s.pts, x0, x1, plot.width() as usize * 2);
        let v: Vec<Pos2> = pts
            .iter()
            .filter(|q| q[1].is_finite())
            .map(|q| pos2(sx(q[0]), sy(q[1])))
            .collect();
        if v.len() < 2 {
            continue;
        }
        if s.dashed {
            for sh in Shape::dashed_line(&v, Stroke::new(s.width, s.color), 5.0, 4.0) {
                clip.add(sh);
            }
        } else {
            clip.add(PathShape::line(v, PathStroke::new(s.width, s.color)));
        }
    }
    if let Some(cx) = c.cursor {
        if cx >= x0 && cx <= x1 {
            let px = sx(cx);
            p.line_segment(
                [pos2(px, plot.top()), pos2(px, plot.bottom())],
                Stroke::new(1.0, TEXT.gamma_multiply(0.85)),
            );
        }
    }
    if let Some(hx) = c.hover {
        if hx >= x0 && hx <= x1 {
            let px = sx(hx);
            p.line_segment(
                [pos2(px, plot.top()), pos2(px, plot.bottom())],
                Stroke::new(1.0, TEXT_MUTED.gamma_multiply(0.5)),
            );
            // Values at the hover position.
            let mut ty = plot.top() + 2.0;
            for s in series {
                let i = s.pts.partition_point(|q| q[0] < hx);
                if let Some(q) = s
                    .pts
                    .get(i)
                    .filter(|q| (q[0] - hx).abs() < (x1 - x0) * 0.02)
                {
                    p.text(
                        pos2(px + 6.0, ty),
                        Align2::LEFT_TOP,
                        format!("{:.2}", q[1]),
                        mono(10.0),
                        s.color,
                    );
                    ty += 12.0;
                }
            }
        }
    }
    resp.hover_pos()
        .filter(|h| plot.contains(*h))
        .map(|h| x0 + f64::from((h.x - plot.left()) / plot.width()) * (x1 - x0))
}

fn decimate_px(pts: &[[f64; 2]], x0: f64, x1: f64, cols: usize) -> Vec<[f64; 2]> {
    let i0 = pts.partition_point(|q| q[0] < x0).saturating_sub(1);
    let i1 = (pts.partition_point(|q| q[0] <= x1) + 1).min(pts.len());
    let w = &pts[i0..i1.max(i0)];
    if w.len() <= cols.max(2) * 2 {
        return w.to_vec();
    }
    let mut out = Vec::with_capacity(cols * 2);
    let bin = (x1 - x0) / cols as f64;
    let mut k = 0;
    while k < w.len() {
        let b = ((w[k][0] - x0) / bin).floor();
        let (mut lo, mut hi) = (w[k], w[k]);
        let mut j = k;
        while j < w.len() && ((w[j][0] - x0) / bin).floor() == b {
            if w[j][1] < lo[1] {
                lo = w[j];
            }
            if w[j][1] > hi[1] {
                hi = w[j];
            }
            j += 1;
        }
        if lo[0] <= hi[0] {
            out.push(lo);
            out.push(hi);
        } else {
            out.push(hi);
            out.push(lo);
        }
        k = j;
    }
    out
}

/// One run's state timeline: an 18 px strip of state segments, names where they fit.
pub fn state_strip(
    ui: &Ui,
    rect: Rect,
    segs: &[(f64, f64, String)],
    x: (f64, f64),
    cursor: Option<f64>,
) {
    let p = ui.painter_at(rect);
    p.rect_filled(rect, CornerRadius::same(4), CARD_RAISED);
    let sx = |t: f64| rect.left() + ((t - x.0) / (x.1 - x.0)) as f32 * rect.width();
    for (a, b, s) in segs {
        if *b < x.0 || *a > x.1 {
            continue;
        }
        let r = Rect::from_min_max(
            pos2(sx(a.max(x.0)), rect.top()),
            pos2(sx(b.min(x.1)), rect.bottom()),
        );
        let col = state_color(s);
        p.rect_filled(r, CornerRadius::ZERO, col.gamma_multiply(0.8));
        let g = p.layout_no_wrap(s.replace('_', " "), semi(10.0), BG);
        if g.size().x + 8.0 < r.width() {
            p.galley(pos2(r.left() + 4.0, r.center().y - g.size().y / 2.0), g, BG);
        }
    }
    if let Some(c) = cursor {
        if c >= x.0 && c <= x.1 {
            p.line_segment(
                [
                    pos2(sx(c), rect.top() - 2.0),
                    pos2(sx(c), rect.bottom() + 2.0),
                ],
                Stroke::new(1.5, TEXT),
            );
        }
    }
}

/// Segments `(t0, t1, state)` from stack frames (run-relative times).
pub fn segments(stack: &[ur_telemetry::StackState], t0: f64) -> Vec<(f64, f64, String)> {
    let mut out: Vec<(f64, f64, String)> = Vec::new();
    for s in stack {
        let t = s.t - t0;
        let mode = state_mode(&s.state);
        match out.last_mut() {
            Some(l) if l.2 == mode && t - l.1 < 1.0 => l.1 = t,
            Some(l) => {
                l.1 = t;
                out.push((t, t, mode.to_string()));
            }
            None => out.push((t, t, mode.to_string())),
        }
    }
    out
}

pub fn plot_card(
    ui: &mut Ui,
    size: egui::Vec2,
    title: &str,
    legend: &[(Color32, &str, bool)],
    f: impl FnOnce(&mut Ui, Rect),
) {
    let (r, _) = ui.allocate_exact_size(size, Sense::hover());
    ui.painter()
        .rect_filled(r, CornerRadius::same(R_CARD), CARD);
    let inner = r.shrink(SP_M);
    let mut child = ui.new_child(
        egui::UiBuilder::new()
            .max_rect(inner)
            .layout(egui::Layout::top_down(egui::Align::Min)),
    );
    caption_row(&mut child, title, legend);
    let rest = Rect::from_min_max(
        pos2(inner.left(), child.min_rect().bottom() + 6.0),
        inner.max,
    );
    f(&mut child, rest);
}

/// A one-series sparkline row: name (fixed width) on the left, the value at the cursor in a
/// fixed-width slot on the right, the trace with its own scale in between, plus markers.
#[allow(clippy::too_many_arguments)]
pub fn sparkline(
    ui: &Ui,
    rect: Rect,
    name: &str,
    pts: &[[f64; 2]],
    x: (f64, f64),
    color: Color32,
    cursor: Option<f64>,
    markers: &[(f64, Color32)],
) {
    let p = ui.painter_at(rect);
    let name_w = 112.0;
    let val_w = 64.0;
    let plot = Rect::from_min_max(
        pos2(rect.left() + name_w, rect.top() + 2.0),
        pos2(rect.right() - val_w, rect.bottom() - 2.0),
    );
    p.text(
        pos2(rect.left(), rect.center().y),
        Align2::LEFT_CENTER,
        name,
        mono(10.0),
        TEXT_MUTED,
    );
    p.rect_filled(plot, CornerRadius::same(3), CARD_RAISED.gamma_multiply(0.6));
    let vis: Vec<[f64; 2]> = pts
        .iter()
        .filter(|q| q[0] >= x.0 && q[0] <= x.1 && q[1].is_finite())
        .cloned()
        .collect();
    let sx = |t: f64| plot.left() + ((t - x.0) / (x.1 - x.0)) as f32 * plot.width();
    for (mt, mc) in markers {
        if *mt >= x.0 && *mt <= x.1 {
            p.line_segment(
                [pos2(sx(*mt), plot.top()), pos2(sx(*mt), plot.bottom())],
                Stroke::new(1.0, mc.gamma_multiply(0.8)),
            );
        }
    }
    if vis.len() >= 2 {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for q in &vis {
            lo = lo.min(q[1]);
            hi = hi.max(q[1]);
        }
        if hi - lo < 1e-6 {
            hi += 0.5;
            lo -= 0.5;
        }
        // Snap to a grid step so the scale does not breathe every frame.
        let st = nice_step(hi - lo, 2.0);
        let (lo, hi) = ((lo / st).floor() * st, (hi / st).ceil() * st);
        let sy = |v: f64| plot.bottom() - ((v - lo) / (hi - lo)) as f32 * plot.height();
        if lo < 0.0 && hi > 0.0 {
            p.line_segment(
                [pos2(plot.left(), sy(0.0)), pos2(plot.right(), sy(0.0))],
                Stroke::new(1.0, HAIRLINE),
            );
        }
        let v: Vec<Pos2> = vis.iter().map(|q| pos2(sx(q[0]), sy(q[1]))).collect();
        p.add(PathShape::line(v, PathStroke::new(1.5, color)));
        // Scale labels only where they fit.
        if plot.height() >= 26.0 {
            p.text(
                plot.left_top() + egui::vec2(3.0, 0.0),
                Align2::LEFT_TOP,
                format!("{hi:.1}"),
                mono(8.0),
                TEXT_FAINT,
            );
            p.text(
                plot.left_bottom() + egui::vec2(3.0, 0.0),
                Align2::LEFT_BOTTOM,
                format!("{lo:.1}"),
                mono(8.0),
                TEXT_FAINT,
            );
        }
    }
    if let Some(c) = cursor {
        if c >= x.0 && c <= x.1 {
            p.line_segment(
                [pos2(sx(c), plot.top()), pos2(sx(c), plot.bottom())],
                Stroke::new(1.0, TEXT.gamma_multiply(0.8)),
            );
        }
        let i = pts.partition_point(|q| q[0] <= c);
        let val = i.checked_sub(1).and_then(|k| pts.get(k)).map(|q| q[1]);
        let txt = val.map_or("     –".to_string(), |v| {
            format!("{:>8.2}", v.clamp(-99999.0, 99999.0))
        });
        p.text(
            pos2(rect.right(), rect.center().y),
            Align2::RIGHT_CENTER,
            txt,
            mono(11.0),
            color,
        );
    }
}
