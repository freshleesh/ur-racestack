//! Track map: static geometry (surface, soft edges, OT sector bands, kerb ticks, chequered
//! line, dashed raceline, occupancy map) is built once into world-space meshes and only
//! transformed per frame (rebuilt when the track or the zoom octave changes). Cars, trails,
//! paths and labels are drawn per frame. Pan (drag), zoom (wheel), follow, fit, and the
//! RViz-style initial-pose tool (press = position, drag = heading).

use crate::store::Run;
use crate::theme::{self, *};
use egui::emath::TSTransform;
use egui::epaint::{Mesh, PathShape, PathStroke};
use egui::{pos2, vec2, Align2, Color32, CornerRadius, Pos2, Rect, Sense, Shape, Stroke, Ui, Vec2};
use std::time::Instant;
use ur_telemetry::{CarState, MapImage, Track};

/// Real car size (F1TENTH) [m]; chevrons are drawn 1.2× this, at least 16 px long.
const CAR_L: f32 = 0.51;
const CAR_W: f32 = 0.27;

#[derive(Default)]
pub struct Layers {
    pub map_image: bool,
    pub sectors: bool,
    pub raceline: bool,
    pub trails: bool,
    pub local: bool,
    pub avoid: bool,
    pub recovery: bool,
    pub pred: bool,
    pub ego_pred: bool,
    pub dets: bool,
}

impl Layers {
    pub fn all() -> Self {
        Self {
            map_image: true,
            sectors: true,
            raceline: true,
            trails: true,
            local: true,
            avoid: true,
            recovery: true,
            pred: true,
            ego_pred: true,
            dets: true,
        }
    }
}

/// A car to draw this frame.
pub struct CarDraw<'a> {
    pub label: String,
    pub color: Color32,
    pub frame: &'a CarState,
    /// Trail `(x, y, speed)` (only the focused car gets a speed gradient).
    pub trail: Vec<[f32; 3]>,
    pub gradient: bool,
    pub focused: bool,
}

/// The pose request flow of the initial-pose tool.
#[derive(Default)]
pub struct PoseTool {
    pub active: bool,
    drag_from: Option<Pos2>,
    /// Released, waiting for confirmation `[x, y, yaw]`.
    pub pending: Option<[f32; 3]>,
    pub sent: Option<SentPose>,
}

pub struct SentPose {
    pub id: u32,
    pub pose: [f32; 3],
    pub at: Instant,
    pub before: Option<[f32; 3]>,
    pub ack: Option<(bool, String)>,
    pub ack_at: Option<Instant>,
    pub after: Option<[f32; 3]>,
}

pub struct MapOutput {
    /// The user confirmed a pose: send it.
    pub send_pose: Option<[f32; 3]>,
}

struct Cache {
    key: (usize, u64, i32),
    meshes: Vec<Mesh>,
    bounds: Rect,
    map_tex: Option<egui::TextureHandle>,
    map_rect: Rect,
    tex_key: u64,
}

pub struct MapView {
    pub center: Pos2,
    pub zoom: f32,
    pub follow: bool,
    pub layers: Layers,
    pub pose: PoseTool,
    fit_pending: bool,
    cache: Option<Cache>,
}

impl Default for MapView {
    fn default() -> Self {
        Self {
            center: Pos2::ZERO,
            zoom: 20.0,
            follow: false,
            layers: Layers::all(),
            pose: PoseTool::default(),
            fit_pending: true,
            cache: None,
        }
    }
}

/// World point `(x, y)` (y up) in the flipped mesh space.
fn w(p: [f32; 2]) -> Pos2 {
    pos2(p[0], -p[1])
}

fn strip(m: &mut Mesh, a: &[Pos2], b: &[Pos2], ca: Color32, cb: Color32) {
    let n = a.len().min(b.len());
    if n < 2 {
        return;
    }
    let base = m.vertices.len() as u32;
    for i in 0..n {
        m.colored_vertex(a[i], ca);
        m.colored_vertex(b[i], cb);
    }
    for i in 0..(n as u32 - 1) {
        let k = base + 2 * i;
        m.add_triangle(k, k + 1, k + 2);
        m.add_triangle(k + 1, k + 3, k + 2);
    }
}

fn segment(m: &mut Mesh, a: Pos2, b: Pos2, width: f32, c: Color32) {
    let d = b - a;
    let len = d.length();
    if len <= 0.0 {
        return;
    }
    let n = vec2(-d.y, d.x) / len * (width / 2.0);
    let base = m.vertices.len() as u32;
    for p in [a + n, a - n, b + n, b - n] {
        m.colored_vertex(p, c);
    }
    m.add_triangle(base, base + 1, base + 2);
    m.add_triangle(base + 1, base + 3, base + 2);
}

fn polyline(m: &mut Mesh, pts: &[Pos2], width: f32, c: Color32, dash: Option<(f32, f32)>) {
    let Some((on, off)) = dash else {
        for p in pts.windows(2) {
            segment(m, p[0], p[1], width, c);
        }
        return;
    };
    let period = on + off;
    let mut phase = 0.0f32;
    for p in pts.windows(2) {
        let (a, b) = (p[0], p[1]);
        let len = (b - a).length();
        let mut s = 0.0;
        while s < len {
            let in_on = phase < on;
            let step = if in_on { on - phase } else { period - phase }.min(len - s);
            if in_on {
                let t0 = s / len;
                let t1 = (s + step) / len;
                segment(m, a.lerp(b, t0), a.lerp(b, t1), width, c);
            }
            s += step;
            phase = (phase + step) % period;
        }
    }
}

/// Raceline index range of `s` in `[s0, s1]` (wrapping).
fn idx_range(track: &Track, s0: f32, s1: f32) -> Vec<usize> {
    let n = track.raceline.len();
    (0..n)
        .filter(|&i| {
            let s = track.raceline[i][2];
            if s0 <= s1 {
                s >= s0 && s <= s1
            } else {
                s >= s0 || s <= s1
            }
        })
        .collect()
}

/// Bound point `i` of the raceline-indexed side arrays (proportional if lengths differ).
fn side_at(side: &[[f32; 2]], i: usize, n: usize) -> [f32; 2] {
    if side.len() == n {
        side[i]
    } else {
        side[((i as f32 / n.max(1) as f32) * side.len() as f32) as usize % side.len().max(1)]
    }
}

fn build_static(track: &Track, zoom: f32) -> (Vec<Mesh>, Rect) {
    let px = 1.0 / zoom; // one screen pixel in metres
    let left: Vec<Pos2> = track.left.iter().map(|p| w(*p)).collect();
    let right: Vec<Pos2> = track.right.iter().map(|p| w(*p)).collect();
    let mut bounds = Rect::NOTHING;
    for p in left.iter().chain(right.iter()) {
        bounds.extend_with(*p);
    }
    let mut m = Mesh::default();
    // Soft outer glow, then surface, then a 1 px border.
    let feather = 8.0 * px;
    let outward = |side: &[Pos2], other: &[Pos2]| -> Vec<Pos2> {
        side.iter()
            .zip(other.iter())
            .map(|(a, b)| {
                let d = *a - *b;
                *a + d.normalized() * feather
            })
            .collect()
    };
    if left.len() == right.len() && left.len() > 2 {
        let glow = HAIRLINE.gamma_multiply(0.55);
        strip(
            &mut m,
            &left,
            &outward(&left, &right),
            glow,
            Color32::TRANSPARENT,
        );
        strip(
            &mut m,
            &right,
            &outward(&right, &left),
            glow,
            Color32::TRANSPARENT,
        );
        let mut l2 = left.clone();
        let mut r2 = right.clone();
        l2.push(left[0]);
        r2.push(right[0]);
        strip(&mut m, &l2, &r2, CARD_RAISED, CARD_RAISED);
    }
    let mut lines = Mesh::default();
    let close = |v: &[Pos2]| -> Vec<Pos2> {
        let mut c = v.to_vec();
        if let Some(f) = v.first() {
            c.push(*f);
        }
        c
    };
    polyline(&mut lines, &close(&left), 1.2 * px, HAIRLINE, None);
    polyline(&mut lines, &close(&right), 1.2 * px, HAIRLINE, None);

    let n = track.raceline.len();
    // OT sector bands (flagged = overtaking allowed) and kerb ticks at their ends.
    let mut bands = Mesh::default();
    let mut kerbs = Mesh::default();
    for sec in track.ot_sectors() {
        let idx = idx_range(track, sec.s0, sec.s1);
        if idx.len() < 2 || !sec.flag {
            continue;
        }
        let a: Vec<Pos2> = idx.iter().map(|&i| w(side_at(&track.left, i, n))).collect();
        let b: Vec<Pos2> = idx
            .iter()
            .map(|&i| w(side_at(&track.right, i, n)))
            .collect();
        strip(
            &mut bands,
            &a,
            &b,
            PURPLE.gamma_multiply(0.16),
            PURPLE.gamma_multiply(0.16),
        );
        for &i in [idx[0], idx[idx.len() - 1]].iter() {
            let (l, r) = (
                w(side_at(&track.left, i, n)),
                w(side_at(&track.right, i, n)),
            );
            let k = 8;
            for j in 0..k {
                let c = if j % 2 == 0 { BAD } else { TEXT };
                segment(
                    &mut kerbs,
                    l.lerp(r, j as f32 / k as f32),
                    l.lerp(r, (j + 1) as f32 / k as f32),
                    3.0 * px,
                    c,
                );
            }
        }
    }
    // Chequered start/finish line at s = 0.
    if n > 1 {
        let (l, r) = (
            w(side_at(&track.left, 0, n)),
            w(side_at(&track.right, 0, n)),
        );
        let along = (w([track.raceline[1][0], track.raceline[1][1]])
            - w([track.raceline[0][0], track.raceline[0][1]]))
        .normalized();
        let k = 8;
        let sq = (r - l).length() / k as f32;
        for j in 0..k {
            for row in 0..2 {
                let c = if (j + row) % 2 == 0 { TEXT } else { BG };
                let a = l.lerp(r, j as f32 / k as f32) + along * (sq * row as f32);
                let b = l.lerp(r, (j + 1) as f32 / k as f32) + along * (sq * row as f32);
                let base = kerbs.vertices.len() as u32;
                for p in [a, b, a + along * sq, b + along * sq] {
                    kerbs.colored_vertex(p, c);
                }
                kerbs.add_triangle(base, base + 1, base + 2);
                kerbs.add_triangle(base + 1, base + 3, base + 2);
            }
        }
    }
    // Raceline: 1 px dashed, faint.
    let mut race = Mesh::default();
    let rl: Vec<Pos2> = track.raceline.iter().map(|p| w([p[0], p[1]])).collect();
    polyline(
        &mut race,
        &close(&rl),
        1.2 * px,
        TEXT_FAINT,
        Some((6.0 * px, 5.0 * px)),
    );
    // Scenario boxes.
    let mut boxes = Mesh::default();
    for b in &track.boxes {
        let (s, c) = b[2].sin_cos();
        let (hl, hw) = (b[3] / 2.0, b[4] / 2.0);
        let corner = |u: f32, v: f32| w([b[0] + c * u - s * v, b[1] + s * u + c * v]);
        let q = [
            corner(hl, hw),
            corner(-hl, hw),
            corner(-hl, -hw),
            corner(hl, -hw),
        ];
        let base = boxes.vertices.len() as u32;
        for p in q {
            boxes.colored_vertex(p, TEXT_MUTED.gamma_multiply(0.85));
        }
        boxes.add_triangle(base, base + 1, base + 2);
        boxes.add_triangle(base, base + 2, base + 3);
    }
    (vec![m, bands, lines, race, kerbs, boxes], bounds)
}

fn map_texture(ui: &Ui, img: &MapImage) -> (egui::TextureHandle, Rect) {
    let (wd, ht) = (img.width as usize, img.height as usize);
    let cells = img.cells();
    let mut px = vec![Color32::TRANSPARENT; wd * ht];
    // Only wall edges (occupied cells next to free space): the map's solid outside would
    // otherwise cover the card.
    let free = |r: usize, c: usize| cells[r * wd + c] < 50;
    for row in 0..ht {
        for col in 0..wd {
            let v = cells[row * wd + col];
            if !(50..=100).contains(&v) {
                continue;
            }
            let edge = (row > 0 && free(row - 1, col))
                || (row + 1 < ht && free(row + 1, col))
                || (col > 0 && free(row, col - 1))
                || (col + 1 < wd && free(row, col + 1));
            if edge {
                px[(ht - 1 - row) * wd + col] = TEXT_FAINT.gamma_multiply(0.8);
            }
        }
    }
    let ci = egui::ColorImage::new([wd, ht], px);
    let tex = ui
        .ctx()
        .load_texture("occupancy", ci, egui::TextureOptions::LINEAR);
    let (ox, oy, res) = (img.origin[0], img.origin[1], img.resolution);
    let rect = Rect::from_min_max(w([ox, oy + ht as f32 * res]), w([ox + wd as f32 * res, oy]));
    (tex, rect)
}

impl MapView {
    pub fn fit(&mut self) {
        self.fit_pending = true;
        self.follow = false;
    }

    fn xf(&self, rect: Rect) -> TSTransform {
        // screen = mesh * zoom + t, with mesh = (x, −y).
        let t = rect.center().to_vec2() - vec2(self.center.x, -self.center.y) * self.zoom;
        TSTransform::new(t, self.zoom)
    }

    fn to_world(&self, rect: Rect, p: Pos2) -> [f32; 2] {
        let m = self.xf(rect).inverse() * p;
        [m.x, -m.y]
    }

    #[allow(clippy::too_many_arguments)]
    pub fn show(
        &mut self,
        ui: &mut Ui,
        rect: Rect,
        run_idx: usize,
        run: Option<&Run>,
        cars: &[CarDraw<'_>],
        stack: Option<&ur_telemetry::StackState>,
        obstacles: Option<&ur_telemetry::Obstacles>,
        live: bool,
        vmax: f32,
        filter_active: bool,
    ) -> MapOutput {
        let mut out = MapOutput { send_pose: None };
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, CornerRadius::same(R_CARD), CARD);
        let resp = ui.interact(rect, ui.scope_id().with("map"), Sense::click_and_drag());
        let track = run.and_then(|r| r.track.as_ref());

        // Static cache.
        let zq = (self.zoom.log2() * 2.0).round() as i32;
        let rev = run.map_or(0, |r| r.static_rev);
        if let Some(track) = track {
            let key = (run_idx, rev, zq);
            if self.cache.as_ref().is_none_or(|c| c.key != key) {
                let zoom_q = 2f32.powf(zq as f32 / 2.0);
                let (meshes, bounds) = build_static(track, zoom_q);
                let (map_tex, map_rect, tex_key) = match self.cache.take() {
                    Some(c) if c.tex_key == rev && c.key.0 == run_idx => {
                        (c.map_tex, c.map_rect, c.tex_key)
                    }
                    _ => match run.and_then(|r| r.map.as_ref()) {
                        Some(img) if img.width > 0 => {
                            let (t, r) = map_texture(ui, img);
                            (Some(t), r, rev)
                        }
                        _ => (None, Rect::NOTHING, rev),
                    },
                };
                self.cache = Some(Cache {
                    key,
                    meshes,
                    bounds,
                    map_tex,
                    map_rect,
                    tex_key,
                });
            }
        }
        if self.fit_pending {
            if let Some(c) = &self.cache {
                let b = c.bounds;
                if b.is_positive() {
                    self.zoom = ((rect.width() - 48.0) / b.width())
                        .min((rect.height() - 48.0) / b.height())
                        .max(1.0);
                    self.center = pos2(b.center().x, -b.center().y);
                    self.fit_pending = false;
                }
            }
        }
        let focus = cars.iter().find(|c| c.focused);
        if self.follow {
            if let Some(f) = focus {
                self.center = pos2(f.frame.x, f.frame.y);
            }
        }

        // Input: wheel zoom about the pointer, drag to pan (or to aim the pose tool).
        if resp.hovered() {
            let dy = ui.input(|i| i.smooth_scroll_delta.y);
            if dy != 0.0 {
                let before = resp.hover_pos().map(|p| self.to_world(rect, p));
                self.zoom = (self.zoom * (dy * 0.0025).exp()).clamp(1.0, 400.0);
                if let (Some(b), Some(p), false) = (before, resp.hover_pos(), self.follow) {
                    let after = self.to_world(rect, p);
                    self.center.x += b[0] - after[0];
                    self.center.y += b[1] - after[1];
                }
            }
        }
        if self.pose.active {
            if resp.drag_started() {
                self.pose.drag_from = resp.interact_pointer_pos();
            }
            if resp.drag_stopped() || resp.clicked() {
                let from = self.pose.drag_from.take().or(resp.interact_pointer_pos());
                let to = resp
                    .interact_pointer_pos()
                    .or(ui.input(|i| i.pointer.latest_pos()));
                if let (Some(a), Some(b)) = (from, to) {
                    let wa = self.to_world(rect, a);
                    let wb = self.to_world(rect, b);
                    let yaw = if (b - a).length() > 6.0 {
                        (wb[1] - wa[1]).atan2(wb[0] - wa[0])
                    } else {
                        0.0
                    };
                    self.pose.pending = Some([wa[0], wa[1], yaw]);
                    self.pose.active = false;
                }
            }
        } else if resp.dragged() {
            let d = resp.drag_delta();
            self.center.x -= d.x / self.zoom;
            self.center.y += d.y / self.zoom;
            self.follow = false;
        }

        // Static layers.
        let xf = self.xf(rect);
        if let Some(c) = &self.cache {
            if self.layers.map_image {
                if let Some(t) = &c.map_tex {
                    let r = Rect::from_min_max(xf * c.map_rect.min, xf * c.map_rect.max);
                    painter.image(
                        t.id(),
                        r,
                        Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
                        Color32::WHITE,
                    );
                }
            }
            for (k, m) in c.meshes.iter().enumerate() {
                if (k == 1 && !self.layers.sectors) || (k == 3 && !self.layers.raceline) {
                    continue;
                }
                let mut mm = m.clone();
                mm.transform(xf);
                painter.add(Shape::mesh(mm));
            }
        } else {
            theme::empty_state(
                &painter,
                rect,
                if live {
                    "waiting for the car's track…"
                } else {
                    "no track in this recording"
                },
            );
        }
        let sp = |p: [f32; 2]| xf * w(p);

        // Trails.
        if self.layers.trails {
            for c in cars {
                if c.trail.len() < 2 {
                    continue;
                }
                if c.gradient {
                    for s in c.trail.windows(2) {
                        let col = speed_color(s[1][2], vmax);
                        painter.line_segment(
                            [sp([s[0][0], s[0][1]]), sp([s[1][0], s[1][1]])],
                            Stroke::new(3.0, col),
                        );
                    }
                } else {
                    let pts: Vec<Pos2> = c.trail.iter().map(|p| sp([p[0], p[1]])).collect();
                    painter.add(PathShape::line(
                        pts,
                        PathStroke::new(2.0, c.color.gamma_multiply(0.55)),
                    ));
                }
            }
        }
        // Stack internals of the focused car.
        if let Some(st) = stack {
            let line = |pts: &[[f32; 2]], width: f32, col: Color32| {
                let v: Vec<Pos2> = pts.iter().map(|p| sp(*p)).collect();
                painter.add(PathShape::line(v, PathStroke::new(width, col)));
            };
            if self.layers.local && st.local.len() > 1 {
                let v: Vec<[f32; 2]> = st.local.iter().map(|p| [p[0], p[1]]).collect();
                line(&v, 1.5, ACCENT_BRIGHT.gamma_multiply(0.7));
            }
            if self.layers.ego_pred && st.ego_pred.len() > 1 {
                line(&st.ego_pred, 1.5, TEXT.gamma_multiply(0.8));
            }
            // Safety filter active (unicorn-next): the planned / recovery paths light up.
            if filter_active {
                for path in [&st.ego_pred, &st.recovery] {
                    if path.len() > 1 {
                        line(path, 7.0, FILTER.gamma_multiply(0.35));
                        line(path, 2.5, FILTER);
                    }
                }
            }
            if self.layers.recovery && st.recovery.len() > 1 {
                let v: Vec<Pos2> = st.recovery.iter().map(|p| sp(*p)).collect();
                for s in Shape::dashed_line(&v, Stroke::new(2.0, OPP), 7.0, 5.0) {
                    painter.add(s);
                }
            }
            if self.layers.avoid && st.avoid.len() > 1 {
                line(&st.avoid, 6.0, BG);
                line(&st.avoid, 3.0, PURPLE);
            }
            if self.layers.pred {
                for p in &st.pred {
                    painter.circle_filled(sp(*p), 2.5, OPP.gamma_multiply(0.8));
                }
            }
        }
        if self.layers.dets {
            if let Some(o) = obstacles {
                for d in &o.dets {
                    let r = (d[2] / 2.0 * self.zoom).max(5.0);
                    let col = if d[3] > 0.5 { TEXT_MUTED } else { OPP };
                    painter.circle_stroke(sp([d[0], d[1]]), r, Stroke::new(1.5, col));
                }
            }
        }

        // Cars and their label chips (placed to avoid each other).
        let mut placed: Vec<Rect> = Vec::new();
        let order: Vec<&CarDraw> = cars
            .iter()
            .filter(|c| !c.focused)
            .chain(cars.iter().filter(|c| c.focused))
            .collect();
        for c in &order {
            let f = c.frame;
            let p = sp([f.x, f.y]);
            chevron(
                &painter,
                p,
                -f.yaw,
                (CAR_L * 1.2 * self.zoom).max(16.0),
                c.color,
                c.focused,
            );
            placed.push(Rect::from_center_size(p, Vec2::splat(18.0)));
        }
        for c in order.iter().rev() {
            let f = c.frame;
            let p = sp([f.x, f.y]);
            let name = painter.layout_no_wrap(c.label.clone(), semi(11.0), c.color);
            let spd =
                painter.layout_no_wrap(format!("{:>4.1}", f.speed().min(99.9)), mono(11.0), TEXT);
            let size = vec2(name.size().x + spd.size().x + 22.0, 20.0);
            let cands = [
                vec2(16.0, -30.0),
                vec2(16.0, 10.0),
                vec2(-16.0 - size.x, -30.0),
                vec2(-16.0 - size.x, 10.0),
                vec2(-size.x / 2.0, -44.0),
                vec2(-size.x / 2.0, 24.0),
            ];
            let mut chosen = Rect::from_min_size(p + cands[0], size);
            for o in cands {
                let r = Rect::from_min_size(p + o, size);
                if rect.contains_rect(r) && !placed.iter().any(|q| q.intersects(r.expand(2.0))) {
                    chosen = r;
                    break;
                }
            }
            placed.push(chosen);
            let anchor = chosen.center();
            let edge = pos2(
                anchor.x.clamp(chosen.left(), chosen.right()),
                if p.y < chosen.top() {
                    chosen.top()
                } else {
                    chosen.bottom()
                },
            );
            painter.line_segment(
                [p, if chosen.contains(p) { anchor } else { edge }],
                Stroke::new(1.0, c.color.gamma_multiply(0.6)),
            );
            painter.rect(
                chosen,
                CornerRadius::same(6),
                CARD_RAISED,
                Stroke::new(1.0, c.color.gamma_multiply(0.5)),
                egui::StrokeKind::Inside,
            );
            painter.galley(
                pos2(chosen.left() + 8.0, chosen.center().y - name.size().y / 2.0),
                name.clone(),
                c.color,
            );
            painter.galley(
                pos2(
                    chosen.left() + 14.0 + name.size().x,
                    chosen.center().y - spd.size().y / 2.0,
                ),
                spd,
                TEXT,
            );
        }

        // Pose tool: aiming arrow, pending pose, before/after of the last request.
        if self.pose.active {
            if let (Some(a), Some(b)) = (self.pose.drag_from, ui.input(|i| i.pointer.latest_pos()))
            {
                arrow(&painter, a, b, TARGET);
            }
            painter.text(
                rect.center_top() + vec2(0.0, 16.0),
                Align2::CENTER_TOP,
                "INITIAL POSE · press at the position, drag towards the heading · Esc cancels",
                semi(12.0),
                TARGET,
            );
            if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                self.pose.active = false;
                self.pose.drag_from = None;
            }
        }
        if let Some(pp) = self.pose.pending {
            pose_arrow(&painter, sp([pp[0], pp[1]]), pp[2], 40.0, TARGET);
        }
        if let Some(s) = &self.pose.sent {
            if s.at.elapsed().as_secs_f32() < 30.0 {
                pose_arrow(
                    &painter,
                    sp([s.pose[0], s.pose[1]]),
                    s.pose[2],
                    36.0,
                    TARGET.gamma_multiply(0.7),
                );
                if let Some(b) = s.before {
                    chevron(&painter, sp([b[0], b[1]]), -b[2], 18.0, TEXT_FAINT, false);
                    if let Some(a) = s.after {
                        for sh in Shape::dashed_line(
                            &[sp([b[0], b[1]]), sp([a[0], a[1]])],
                            Stroke::new(1.5, TARGET),
                            5.0,
                            4.0,
                        ) {
                            painter.add(sh);
                        }
                    }
                }
            }
        }

        if filter_active {
            let r = Rect::from_min_size(rect.left_top() + vec2(14.0, 14.0), vec2(150.0, 24.0));
            painter.rect(
                r,
                CornerRadius::same(255),
                FILTER.gamma_multiply(0.22),
                Stroke::new(1.0, FILTER),
                egui::StrokeKind::Inside,
            );
            painter.circle_filled(pos2(r.left() + 12.0, r.center().y), 4.0, FILTER);
            painter.text(
                pos2(r.left() + 22.0, r.center().y),
                Align2::LEFT_CENTER,
                "SAFETY FILTER",
                semi(11.0),
                FILTER,
            );
        }
        // Speed colour bar (top right).
        let bar = Rect::from_min_size(
            pos2(rect.right() - 34.0, rect.top() + 40.0),
            vec2(8.0, 120.0),
        );
        let mut mesh = Mesh::default();
        let steps = 24;
        for k in 0..steps {
            let a = k as f32 / steps as f32;
            let b = (k + 1) as f32 / steps as f32;
            let r = Rect::from_min_max(
                pos2(bar.left(), bar.bottom() - b * bar.height()),
                pos2(bar.right(), bar.bottom() - a * bar.height()),
            );
            mesh.add_colored_rect(r, speed_color((a + b) / 2.0 * vmax, vmax));
        }
        painter.add(Shape::mesh(mesh));
        painter.text(
            bar.center_top() - vec2(0.0, 6.0),
            Align2::CENTER_BOTTOM,
            format!("{vmax:.0}"),
            mono(10.0),
            TEXT_FAINT,
        );
        painter.text(
            bar.center_bottom() + vec2(0.0, 4.0),
            Align2::CENTER_TOP,
            "0",
            mono(10.0),
            TEXT_FAINT,
        );
        painter.text(
            bar.center_top() - vec2(0.0, 20.0),
            Align2::CENTER_BOTTOM,
            "m/s",
            body(10.0),
            TEXT_FAINT,
        );

        // Toolbar (bottom left).
        let tb = Rect::from_min_size(
            pos2(rect.left() + 12.0, rect.bottom() - 40.0),
            vec2(rect.width() - 24.0, 28.0),
        );
        ui.scope_builder(egui::UiBuilder::new().max_rect(tb).layout(egui::Layout::left_to_right(egui::Align::Center)), |ui| {
            ui.spacing_mut().item_spacing.x = 6.0;
            ui.spacing_mut().button_padding = vec2(8.0, 3.0);
            if tool_button(ui, "FOLLOW", self.follow).clicked() {
                self.follow = !self.follow;
                if self.follow && self.zoom < 30.0 {
                    self.zoom = 45.0;
                }
            }
            if tool_button(ui, "FIT", false).clicked() {
                self.fit();
            }
            if tool_button(ui, "+", false).clicked() {
                self.zoom = (self.zoom * 1.4).min(400.0);
            }
            if tool_button(ui, "−", false).clicked() {
                self.zoom = (self.zoom / 1.4).max(1.0);
            }
            ui.menu_button(egui::RichText::new("LAYERS").font(semi(11.0)).color(TEXT_MUTED), |ui| {
                let l = &mut self.layers;
                ui.checkbox(&mut l.map_image, "occupancy map");
                ui.checkbox(&mut l.sectors, "OT sectors");
                ui.checkbox(&mut l.raceline, "raceline");
                ui.checkbox(&mut l.trails, "trails");
                ui.checkbox(&mut l.local, "local path");
                ui.checkbox(&mut l.avoid, "avoidance spline");
                ui.checkbox(&mut l.recovery, "recovery spline");
                ui.checkbox(&mut l.pred, "opponent prediction");
                ui.checkbox(&mut l.ego_pred, "controller prediction");
                ui.checkbox(&mut l.dets, "detections");
            });
            if live {
                ui.add_space(8.0);
                let b = tool_button(ui, "INITIAL POSE", self.pose.active).on_hover_text(
                    "RViz-style 2D Pose Estimate: press on the map at the car's position, drag towards its heading, then confirm. The car must allow it (allow_commands: initial_pose, token) and be stopped.",
                );
                if b.clicked() {
                    self.pose.active = !self.pose.active;
                    self.pose.pending = None;
                }
            }
        });
        // Map legend (bottom right): what the lines are.
        let legend = [
            (PURPLE, "avoidance"),
            (OPP, "recovery"),
            (ACCENT_BRIGHT, "local path"),
            (PURPLE.gamma_multiply(0.5), "OT sector"),
        ];
        let mut x = rect.right() - 16.0;
        for (c, l) in legend.iter().rev() {
            let g = painter.layout_no_wrap((*l).into(), body(11.0), TEXT_MUTED);
            x -= g.size().x;
            let y = rect.bottom() - 26.0;
            painter.galley(pos2(x, y - g.size().y / 2.0), g, TEXT_MUTED);
            x -= 22.0;
            painter.line_segment([pos2(x, y), pos2(x + 16.0, y)], Stroke::new(3.0, *c));
            x -= 14.0;
        }

        // Confirmation / result card for the pose tool.
        if let Some(pp) = self.pose.pending {
            let r =
                Rect::from_center_size(rect.center_bottom() - vec2(0.0, 90.0), vec2(460.0, 84.0));
            ui.scope_builder(egui::UiBuilder::new().max_rect(r), |ui| {
                egui::Frame::new()
                    .fill(CARD_RAISED)
                    .corner_radius(CornerRadius::same(R_CARD))
                    .stroke(Stroke::new(1.0, TARGET))
                    .inner_margin(12)
                    .show(ui, |ui| {
                        ui.label(caption_job("Send initial pose to the car?"));
                        ui.label(
                            egui::RichText::new(format!(
                                "x {:.2} m   y {:.2} m   yaw {:.0}°",
                                pp[0],
                                pp[1],
                                pp[2].to_degrees()
                            ))
                            .font(mono(13.0)),
                        );
                        ui.horizontal(|ui| {
                            if ui
                                .button(
                                    egui::RichText::new("SEND TO CAR")
                                        .font(semi(12.0))
                                        .color(TARGET),
                                )
                                .clicked()
                            {
                                out.send_pose = Some(pp);
                                self.pose.pending = None;
                            }
                            if ui.button("Cancel").clicked() {
                                self.pose.pending = None;
                            }
                        });
                    });
            });
        } else if let Some(s) = &self.pose.sent {
            if s.at.elapsed().as_secs_f32() < 30.0 {
                let r =
                    Rect::from_center_size(rect.center_top() + vec2(0.0, 52.0), vec2(560.0, 64.0));
                let (col, head, body_txt) = match &s.ack {
                    None => (
                        TEXT_MUTED,
                        "SENT · waiting for the car".to_string(),
                        String::new(),
                    ),
                    Some((true, m)) => (GOOD, "ACCEPTED".to_string(), m.clone()),
                    Some((false, m)) => (BAD, "REJECTED".to_string(), m.clone()),
                };
                let jump = match (s.before, s.after) {
                    (Some(b), Some(a)) => format!(
                        "localisation jump {:.2} m · {:+.0}°",
                        (a[0] - b[0]).hypot(a[1] - b[1]),
                        wrap_deg((a[2] - b[2]).to_degrees())
                    ),
                    _ if s.ack.as_ref().is_some_and(|a| a.0) => "measuring the jump…".into(),
                    _ => String::new(),
                };
                painter.rect(
                    r,
                    CornerRadius::same(R_CARD),
                    CARD_RAISED,
                    Stroke::new(1.0, col),
                    egui::StrokeKind::Inside,
                );
                painter.text(
                    r.left_top() + vec2(14.0, 12.0),
                    Align2::LEFT_TOP,
                    format!("INITIAL POSE · {head}"),
                    semi(12.0),
                    col,
                );
                painter.text(
                    r.left_top() + vec2(14.0, 34.0),
                    Align2::LEFT_TOP,
                    format!("{body_txt}   {jump}"),
                    body(12.0),
                    TEXT_MUTED,
                );
            }
        }
        out
    }
}

fn wrap_deg(d: f32) -> f32 {
    (d + 180.0).rem_euclid(360.0) - 180.0
}

fn tool_button(ui: &mut Ui, text: &str, on: bool) -> egui::Response {
    let (fill, col) = if on {
        (ACCENT, TEXT)
    } else {
        (CARD_RAISED, TEXT_MUTED)
    };
    ui.add(
        egui::Button::new(egui::RichText::new(text).font(semi(11.0)).color(col))
            .fill(fill)
            .stroke(Stroke::new(1.0, HAIRLINE))
            .corner_radius(CornerRadius::same(6)),
    )
}

/// Oriented chevron (screen angle `ang`, radians, y down), `len` px long.
pub fn chevron(p: &egui::Painter, c: Pos2, ang: f32, len: f32, col: Color32, focused: bool) {
    let (s, k) = ang.sin_cos();
    let rot = |x: f32, y: f32| c + vec2(k * x - s * y, s * x + k * y);
    let wid = len * (CAR_W / CAR_L) * 1.25;
    let tip = rot(len * 0.5, 0.0);
    let bl = rot(-len * 0.5, -wid / 2.0);
    let br = rot(-len * 0.5, wid / 2.0);
    let notch = rot(-len * 0.22, 0.0);
    if focused {
        p.circle_filled(c, len * 0.75, col.gamma_multiply(0.14));
    }
    let mut m = Mesh::default();
    for v in [tip, bl, notch, br] {
        m.colored_vertex(v, col);
    }
    m.add_triangle(0, 1, 2);
    m.add_triangle(0, 2, 3);
    p.add(Shape::mesh(m));
    p.add(PathShape::closed_line(
        vec![tip, bl, notch, br],
        PathStroke::new(1.2, BG),
    ));
}

fn arrow(p: &egui::Painter, a: Pos2, b: Pos2, col: Color32) {
    p.circle_filled(a, 4.0, col);
    if (b - a).length() > 4.0 {
        p.arrow(a, b - a, Stroke::new(2.5, col));
    }
}

fn pose_arrow(p: &egui::Painter, at: Pos2, yaw: f32, len: f32, col: Color32) {
    let d = vec2(yaw.cos(), -yaw.sin()) * len;
    p.circle_stroke(at, 7.0, Stroke::new(2.0, col));
    p.arrow(at, d, Stroke::new(2.5, col));
}
