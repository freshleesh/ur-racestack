//! Design tokens (Unicorn Racing navy), fonts and small drawing helpers shared by every
//! panel. Data colours are chosen to stay apart on navy and for colour-vision deficiency:
//! ego = brand blue family, opponent = warm orange, reference/target = dashed yellow, speed
//! = plasma ramp (monotonic lightness).

use egui::text::{LayoutJob, TextFormat};
use egui::{Align2, Color32, CornerRadius, FontFamily, FontId, Margin, Rect, Stroke, Ui, Vec2};

pub const BG: Color32 = Color32::from_rgb(0x00, 0x0F, 0x33);
pub const CARD: Color32 = Color32::from_rgb(0x00, 0x1A, 0x53);
pub const CARD_RAISED: Color32 = Color32::from_rgb(0x0A, 0x27, 0x66);
pub const HAIRLINE: Color32 = Color32::from_rgb(0x1E, 0x3A, 0x7A);
pub const TEXT: Color32 = Color32::WHITE;
pub const TEXT_MUTED: Color32 = Color32::from_rgb(0x9F, 0xB0, 0xD6);
pub const TEXT_FAINT: Color32 = Color32::from_rgb(0x5E, 0x73, 0xA8);
pub const ACCENT: Color32 = Color32::from_rgb(0x35, 0x4E, 0xA3);
pub const ACCENT_BRIGHT: Color32 = Color32::from_rgb(0x6E, 0x8B, 0xFF);
pub const EGO: Color32 = Color32::from_rgb(0x6E, 0x8B, 0xFF);
pub const OPP: Color32 = Color32::from_rgb(0xFF, 0x9F, 0x43);
pub const TARGET: Color32 = Color32::from_rgb(0xFF, 0xD1, 0x66);
pub const GOOD: Color32 = Color32::from_rgb(0x2E, 0xD4, 0x7A);
pub const BAD: Color32 = Color32::from_rgb(0xFF, 0x5C, 0x6C);
pub const PURPLE: Color32 = Color32::from_rgb(0xB2, 0x6B, 0xFF);
pub const TEAL: Color32 = Color32::from_rgb(0x4F, 0xD1, 0xC5);
/// Safety-filter interventions (unicorn-next): pink, distinct from crash red and opponent orange.
pub const FILTER: Color32 = Color32::from_rgb(0xFF, 0x7A, 0xC6);

/// Colours of further runs in a multi-driver replay (the focused one is always `EGO`).
pub const RUN_COLORS: [Color32; 6] = [
    EGO,
    TEAL,
    Color32::from_rgb(0xF7, 0x8F, 0xB3),
    Color32::from_rgb(0xC3, 0xE8, 0x8D),
    Color32::from_rgb(0xD0, 0xBC, 0xFF),
    Color32::from_rgb(0x8B, 0xD3, 0xFF),
];

pub const R_CARD: u8 = 10;
pub const SP_S: f32 = 8.0;
pub const SP_M: f32 = 12.0;
pub const SP_L: f32 = 16.0;

pub const TITLE: &str = "titillium";
pub const TITLE_BOLD: &str = "titillium-bold";
pub const SEMI: &str = "inter-semibold";

pub fn body(size: f32) -> FontId {
    FontId::new(size, FontFamily::Proportional)
}
pub fn semi(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name(SEMI.into()))
}
pub fn mono(size: f32) -> FontId {
    FontId::new(size, FontFamily::Monospace)
}
pub fn title(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name(TITLE.into()))
}
pub fn title_bold(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name(TITLE_BOLD.into()))
}

/// The mode part of a state string: `NEXT|FILTER dv=1.2 ds=0.05` → `NEXT|FILTER`, so changing
/// numbers in the string neither flicker in the pill nor split the state strip.
pub fn state_mode(s: &str) -> &str {
    s.split_whitespace().next().unwrap_or("")
}

/// State machine colours: pills and edge bars only, never big fills.
pub fn state_color(s: &str) -> Color32 {
    let s = state_mode(s);
    // unicorn-next: "<mode>|FILTER" (and the older "<label>|SF") while the safety filter acts.
    if s.contains("FILTER") || s.contains("|SF") {
        return FILTER;
    }
    match s {
        "NEXT" => ACCENT_BRIGHT,
        // unicorn-next modes on the same palette: racing, following, passing.
        "RACE" => GOOD,
        "FOLLOW" => TARGET,
        "PASS_L" | "PASS_R" | "L" | "R" => PURPLE,
        "GB_TRACK" | "TRACK" => GOOD,
        "TRAILING" => TARGET,
        "OVERTAKE" => PURPLE,
        "RECOVERY" => OPP,
        "ATTACK" => ACCENT_BRIGHT,
        "" => TEXT_FAINT,
        _ => TEXT_MUTED,
    }
}

/// Plasma 0.35–1.0 (perceptually ordered, CVD-safe, visible on navy): slow = magenta, fast = yellow.
pub fn speed_color(v: f32, vmax: f32) -> Color32 {
    const STOPS: [[u8; 3]; 7] = [
        [0x9C, 0x17, 0x9E],
        [0xBD, 0x37, 0x86],
        [0xD8, 0x57, 0x6B],
        [0xED, 0x79, 0x53],
        [0xFA, 0x9E, 0x3B],
        [0xFD, 0xC9, 0x26],
        [0xF0, 0xF9, 0x21],
    ];
    let x = (v / vmax.max(0.1)).clamp(0.0, 1.0) * (STOPS.len() - 1) as f32;
    let i = (x.floor() as usize).min(STOPS.len() - 2);
    let f = x - i as f32;
    let (a, b) = (STOPS[i], STOPS[i + 1]);
    let m = |k: usize| (f32::from(a[k]) + (f32::from(b[k]) - f32::from(a[k])) * f) as u8;
    Color32::from_rgb(m(0), m(1), m(2))
}

/// Fonts (bundled, OFL; licences in `assets/fonts/`) and the navy visuals.
pub fn install(ctx: &egui::Context) {
    use std::sync::Arc;
    let mut defs = egui::FontDefinitions::default();
    let data = |b: &'static [u8]| Arc::new(egui::FontData::from_static(b));
    let fonts: [(&str, &'static [u8]); 5] = [
        (
            "Inter",
            include_bytes!("../../../assets/fonts/Inter-Regular.ttf"),
        ),
        (
            "InterSemiBold",
            include_bytes!("../../../assets/fonts/Inter-SemiBold.ttf"),
        ),
        (
            "JetBrainsMono",
            include_bytes!("../../../assets/fonts/JetBrainsMono-SemiBold.ttf"),
        ),
        (
            "TitilliumSemiBold",
            include_bytes!("../../../assets/fonts/TitilliumWeb-SemiBold.ttf"),
        ),
        (
            "TitilliumBold",
            include_bytes!("../../../assets/fonts/TitilliumWeb-Bold.ttf"),
        ),
    ];
    for (name, bytes) in fonts {
        defs.font_data.insert(name.into(), data(bytes));
    }
    // Default faces stay behind ours as glyph fallbacks (symbols, emoji).
    let fallback = defs
        .families
        .get(&FontFamily::Proportional)
        .cloned()
        .unwrap_or_default();
    let fam = |first: &str| -> Vec<String> {
        std::iter::once(first.to_string())
            .chain(std::iter::once("Inter".to_string()))
            .chain(fallback.iter().cloned())
            .collect()
    };
    defs.families.insert(FontFamily::Proportional, fam("Inter"));
    defs.families
        .insert(FontFamily::Monospace, fam("JetBrainsMono"));
    defs.families
        .insert(FontFamily::Name(SEMI.into()), fam("InterSemiBold"));
    defs.families
        .insert(FontFamily::Name(TITLE.into()), fam("TitilliumSemiBold"));
    defs.families
        .insert(FontFamily::Name(TITLE_BOLD.into()), fam("TitilliumBold"));
    ctx.set_fonts(defs);

    let mut v = egui::Visuals::dark();
    v.panel_fill = BG;
    v.window_fill = CARD;
    v.extreme_bg_color = BG;
    v.faint_bg_color = CARD_RAISED;
    v.override_text_color = Some(TEXT);
    v.selection.bg_fill = ACCENT;
    v.selection.stroke = Stroke::new(1.0, TEXT);
    v.hyperlink_color = ACCENT_BRIGHT;
    v.window_stroke = Stroke::new(1.0, HAIRLINE);
    v.window_corner_radius = CornerRadius::same(R_CARD);
    for w in [
        &mut v.widgets.noninteractive,
        &mut v.widgets.inactive,
        &mut v.widgets.hovered,
        &mut v.widgets.active,
        &mut v.widgets.open,
    ] {
        w.corner_radius = CornerRadius::same(6);
    }
    v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, HAIRLINE);
    v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, TEXT_MUTED);
    v.widgets.inactive.weak_bg_fill = CARD_RAISED;
    v.widgets.inactive.bg_fill = CARD_RAISED;
    v.widgets.inactive.fg_stroke = Stroke::new(1.0, TEXT);
    v.widgets.hovered.weak_bg_fill = HAIRLINE;
    v.widgets.hovered.bg_fill = HAIRLINE;
    v.widgets.hovered.bg_stroke = Stroke::new(1.0, ACCENT_BRIGHT);
    v.widgets.active.weak_bg_fill = ACCENT;
    v.widgets.active.bg_fill = ACCENT;
    ctx.set_visuals(v);
    ctx.global_style_mut(|s| {
        s.spacing.item_spacing = Vec2::new(SP_S, SP_S);
        // Numbers and labels never wrap mid-value.
        s.wrap_mode = Some(egui::TextWrapMode::Extend);
        s.spacing.button_padding = Vec2::new(10.0, 4.0);
        s.text_styles.insert(egui::TextStyle::Body, body(13.0));
        s.text_styles.insert(egui::TextStyle::Button, body(13.0));
        s.text_styles.insert(egui::TextStyle::Small, body(11.0));
        s.text_styles.insert(egui::TextStyle::Monospace, mono(13.0));
        s.text_styles.insert(egui::TextStyle::Heading, title(18.0));
    });
}

/// Text with letter spacing (`tracking` in ems), laid out in one line.
pub fn tracked(text: &str, font: FontId, color: Color32, tracking: f32) -> LayoutJob {
    let mut job = LayoutJob::default();
    let spacing = font.size * tracking;
    job.append(
        text,
        0.0,
        TextFormat {
            font_id: font,
            color,
            extra_letter_spacing: spacing,
            ..Default::default()
        },
    );
    job
}

/// Card caption: 11 px, uppercase, +8 % tracking, muted.
pub fn caption_job(text: &str) -> LayoutJob {
    tracked(&text.to_uppercase(), semi(11.0), TEXT_MUTED, 0.08)
}

/// A rounded card. `title` and legend chips `(colour, label, dashed)` go in the caption row.
pub fn card<R>(
    ui: &mut Ui,
    title: &str,
    legend: &[(Color32, &str, bool)],
    add: impl FnOnce(&mut Ui) -> R,
) -> R {
    egui::Frame::new()
        .fill(CARD)
        .corner_radius(CornerRadius::same(R_CARD))
        .inner_margin(Margin::same(SP_M as i8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            if !title.is_empty() || !legend.is_empty() {
                caption_row(ui, title, legend);
            }
            add(ui)
        })
        .inner
}

pub fn caption_row(ui: &mut Ui, title: &str, legend: &[(Color32, &str, bool)]) {
    ui.horizontal(|ui| {
        ui.set_height(16.0);
        ui.label(caption_job(title));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.spacing_mut().item_spacing.x = 12.0;
            for (c, l, dashed) in legend.iter().rev() {
                legend_chip(ui, *c, l, *dashed);
            }
        });
    });
}

/// Legend chip: a short line swatch (dashed for references) and its label.
pub fn legend_chip(ui: &mut Ui, color: Color32, label: &str, dashed: bool) {
    let g = ui
        .painter()
        .layout_no_wrap(label.into(), body(11.0), TEXT_MUTED);
    let (r, _) = ui.allocate_exact_size(
        Vec2::new(16.0 + 6.0 + g.size().x, 14.0),
        egui::Sense::hover(),
    );
    let y = r.center().y;
    let x0 = r.left();
    if dashed {
        for k in 0..3 {
            let a = x0 + k as f32 * 6.0;
            ui.painter().line_segment(
                [egui::pos2(a, y), egui::pos2(a + 3.5, y)],
                Stroke::new(2.0, color),
            );
        }
    } else {
        ui.painter().line_segment(
            [egui::pos2(x0, y), egui::pos2(x0 + 16.0, y)],
            Stroke::new(2.0, color),
        );
    }
    ui.painter()
        .galley(egui::pos2(x0 + 22.0, y - g.size().y / 2.0), g, TEXT_MUTED);
}

/// A pill: rounded, tinted background, coloured dot and text.
pub fn pill(ui: &mut Ui, text: &str, color: Color32, font: FontId) -> egui::Response {
    let g = ui.painter().layout_no_wrap(text.into(), font, TEXT);
    let h = g.size().y + 8.0;
    let (r, resp) =
        ui.allocate_exact_size(Vec2::new(g.size().x + h + 10.0, h), egui::Sense::hover());
    paint_pill(ui.painter(), r, color);
    ui.painter().circle_filled(
        egui::pos2(r.left() + h / 2.0 + 1.0, r.center().y),
        4.0,
        color,
    );
    ui.painter().galley(
        egui::pos2(r.left() + h + 2.0, r.center().y - g.size().y / 2.0),
        g,
        TEXT,
    );
    resp
}

pub fn paint_pill(p: &egui::Painter, r: Rect, color: Color32) {
    p.rect(
        r,
        CornerRadius::same(255),
        color.gamma_multiply(0.18),
        Stroke::new(1.0, color.gamma_multiply(0.7)),
        egui::StrokeKind::Inside,
    );
}

/// A small status chip (header): dot + text.
pub fn status_chip(ui: &mut Ui, dot: Option<Color32>, text: &str) -> egui::Response {
    let g = ui
        .painter()
        .layout_no_wrap(text.into(), mono(12.0), TEXT_MUTED);
    let pad = if dot.is_some() { 22.0 } else { 12.0 };
    let (r, resp) = ui.allocate_exact_size(
        Vec2::new(g.size().x + pad + 10.0, 26.0),
        egui::Sense::hover(),
    );
    ui.painter().rect(
        r,
        CornerRadius::same(255),
        CARD,
        Stroke::new(1.0, HAIRLINE),
        egui::StrokeKind::Inside,
    );
    if let Some(c) = dot {
        ui.painter()
            .circle_filled(egui::pos2(r.left() + 13.0, r.center().y), 4.0, c);
    }
    ui.painter().galley(
        egui::pos2(r.left() + pad, r.center().y - g.size().y / 2.0),
        g,
        TEXT_MUTED,
    );
    resp
}

/// Link chip: status dot, host, and a fixed-width number slot (right-aligned, tabular).
pub fn link_chip(ui: &mut Ui, dot: Color32, host: &str, num: &str) -> egui::Response {
    let h = ui
        .painter()
        .layout_no_wrap(host.into(), mono(12.0), TEXT_MUTED);
    // The slot fits "9999 ms" whatever is shown, so the layout never moves.
    let slot = ui
        .painter()
        .layout_no_wrap("9999 ms".into(), mono(11.0), TEXT_FAINT)
        .size()
        .x;
    let n = ui
        .painter()
        .layout_no_wrap(num.into(), mono(11.0), TEXT_FAINT);
    let w = 22.0 + h.size().x + 10.0 + slot + 12.0;
    let (r, resp) = ui.allocate_exact_size(Vec2::new(w, 26.0), egui::Sense::hover());
    ui.painter().rect(
        r,
        CornerRadius::same(255),
        CARD,
        Stroke::new(1.0, HAIRLINE),
        egui::StrokeKind::Inside,
    );
    ui.painter()
        .circle_filled(egui::pos2(r.left() + 13.0, r.center().y), 4.5, dot);
    ui.painter().galley(
        egui::pos2(r.left() + 22.0, r.center().y - h.size().y / 2.0),
        h,
        TEXT_MUTED,
    );
    let right = r.right() - 12.0;
    ui.painter().galley(
        egui::pos2(right - n.size().x, r.center().y - n.size().y / 2.0),
        n,
        TEXT_FAINT,
    );
    resp
}

/// Text centred in a rect (empty states).
pub fn empty_state(p: &egui::Painter, r: Rect, text: &str) {
    p.text(
        r.center(),
        Align2::CENTER_CENTER,
        text,
        body(12.0),
        TEXT_FAINT,
    );
}

pub fn fmt_lap(t: f64) -> String {
    if !t.is_finite() {
        return "–:––.–––".into();
    }
    let m = (t / 60.0).floor();
    format!("{}:{:06.3}", m as i64, t - m * 60.0)
}

/// Session clock `mm:ss` (or `h:mm:ss`).
pub fn fmt_clock(t: f64) -> String {
    let s = t.max(0.0).floor() as i64;
    if s >= 3600 {
        format!("{}:{:02}:{:02}", s / 3600, (s / 60) % 60, s % 60)
    } else {
        format!("{:02}:{:02}", s / 60, s % 60)
    }
}
