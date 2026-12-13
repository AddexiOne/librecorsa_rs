//! The LibreCorsa visual language (`docs/DESIGN.md`): colour tokens, the three type families, radii and the shared
//! building blocks every screen uses (sheets, cards, wells, buttons, setting rows, badges, key caps, meters).

use gpui::prelude::*;
use gpui::*;
use std::borrow::Cow;

// ── Colour tokens (`globals.css` / `palette.css`) ──────────────────────────────────────────────────────────────────
pub const VOLT: u32 = 0xCCFF00;
pub const CRIMSON: u32 = 0xFF2A3C;
pub const CYAN: u32 = 0x00E5FF;
pub const PURPLE: u32 = 0xB845FF;
pub const GREEN: u32 = 0x00E676;
pub const AMBER: u32 = 0xFFB300;
pub const PINK: u32 = 0xFF6B8A;
pub const AZURE: u32 = 0x4DA6FF;

pub const WELL: u32 = 0x050608;
pub const VOID: u32 = 0x08090D;
pub const CARBON: u32 = 0x11131A;
pub const TITANIUM: u32 = 0x1B1F2B;
pub const LINE: u32 = 0x262B3D;
pub const KEYLINE: u32 = 0x3A4157;
pub const DIM: u32 = 0x5B6275;
pub const SLATE: u32 = 0x8E96AA;
pub const FOG: u32 = 0xC5CBD8;
pub const CHALK: u32 = 0xF5F7FA;

// Semantic tones
pub const GAIN: u32 = GREEN;
pub const LOSS: u32 = CRIMSON;
pub const BEST: u32 = PURPLE;
pub const CAUTION: u32 = AMBER;
pub const INFO: u32 = CYAN;

// ── Type families ──────────────────────────────────────────────────────────────────────────────────────────────────
pub const DISPLAY: &str = "Chakra Petch";
pub const UI: &str = "Geist";
pub const MONO: &str = "Geist Mono";

// ── Radii ──────────────────────────────────────────────────────────────────────────────────────────────────────────
pub const R_SHEET: f32 = 26.0;
pub const R_CARD: f32 = 20.0;
pub const R_TILE: f32 = 16.0;
pub const R_ROW: f32 = 12.0;
pub const R_NUB: f32 = 8.0;
pub const R_PILL: f32 = 999.0;

/// The bundled fonts (SIL OFL), registered with gpui's text system at start-up
pub fn load_fonts(cx: &mut App) {
    let fonts: Vec<Cow<'static, [u8]>> = vec![
        Cow::Borrowed(include_bytes!("../assets/fonts/ChakraPetch-700-italic.ttf").as_slice()),
        Cow::Borrowed(include_bytes!("../assets/fonts/ChakraPetch-700-normal.ttf").as_slice()),
        Cow::Borrowed(include_bytes!("../assets/fonts/ChakraPetch-600-italic.ttf").as_slice()),
        Cow::Borrowed(include_bytes!("../assets/fonts/ChakraPetch-600-normal.ttf").as_slice()),
        Cow::Borrowed(include_bytes!("../assets/fonts/Geist-400.ttf").as_slice()),
        Cow::Borrowed(include_bytes!("../assets/fonts/Geist-500.ttf").as_slice()),
        Cow::Borrowed(include_bytes!("../assets/fonts/Geist-600.ttf").as_slice()),
        Cow::Borrowed(include_bytes!("../assets/fonts/Geist-700.ttf").as_slice()),
        Cow::Borrowed(include_bytes!("../assets/fonts/GeistMono-500.ttf").as_slice()),
        Cow::Borrowed(include_bytes!("../assets/fonts/GeistMono-600.ttf").as_slice()),
        Cow::Borrowed(include_bytes!("../assets/fonts/GeistMono-700.ttf").as_slice()),
        Cow::Borrowed(include_bytes!("../assets/fonts/GeistMono-800.ttf").as_slice()),
    ];
    if let Err(e) = cx.text_system().add_fonts(fonts) {
        eprintln!("librecorsa: could not load the bundled fonts: {e:#}");
    }
}

// ── Colour helpers ─────────────────────────────────────────────────────────────────────────────────────────────────
pub fn hex(c: u32) -> Hsla {
    rgb(c).into()
}

pub fn hexa(c: u32, a: f32) -> Hsla {
    let mut h: Hsla = rgb(c).into();
    h.a = a;
    h
}

pub fn whitea(a: f32) -> Hsla {
    hexa(0xFFFFFF, a)
}

/// Linear blend of two colours (for heat maps: tyre and brake temperatures, shift lights)
pub fn mix(a: u32, b: u32, t: f32) -> Hsla {
    let t = t.clamp(0.0, 1.0);
    let ch = |c: u32, s: u32| ((c >> s) & 0xFF) as f32;
    let m = |s: u32| (ch(a, s) * (1.0 - t) + ch(b, s) * t).round() as u32;
    hex((m(16) << 16) | (m(8) << 8) | m(0))
}

/// Cold → window → hot ramp: azure below `lo`, green inside, amber then crimson above `hi`
pub fn heat(t: f64, lo: f64, hi: f64) -> Hsla {
    if t < lo {
        let f = ((t - (lo - 40.0)) / 40.0) as f32;
        mix(AZURE, GREEN, f)
    } else if t <= hi {
        hex(GREEN)
    } else {
        let f = ((t - hi) / 40.0) as f32;
        if f < 0.5 {
            mix(GREEN, AMBER, f * 2.0)
        } else {
            mix(AMBER, CRIMSON, (f - 0.5) * 2.0)
        }
    }
}

// ── Type roles ─────────────────────────────────────────────────────────────────────────────────────────────────────

/// Display roles apply capitals; copy is written in sentence case
pub fn caps(s: &str) -> String {
    s.to_uppercase()
}

/// Chakra Petch 700 italic capitals (h1 44, h2 34, h3 18)
pub fn display(size: f32, text: impl Into<String>) -> Div {
    div()
        .font_family(DISPLAY)
        .font_weight(FontWeight::BOLD)
        .italic()
        .text_size(px(size))
        .line_height(px(size * 1.05))
        .child(caps(&text.into()))
}

/// Geist copy (never italicised: Geist has no true italic)
pub fn ui(size: f32, weight: FontWeight) -> Div {
    div().font_family(UI).font_weight(weight).text_size(px(size))
}

/// Geist Mono, tabular figures for every number
pub fn mono(size: f32, weight: FontWeight) -> Div {
    div().font_family(MONO).font_weight(weight).text_size(px(size))
}

/// `lc-label`: Geist Mono 600, 11 px, caps, slate
pub fn label(text: impl Into<String>) -> Div {
    mono(11.0, FontWeight::SEMIBOLD).text_color(hex(SLATE)).child(caps(&text.into()))
}

/// `lc-hud-lbl`: Geist Mono 700, 9 px, caps, slate
pub fn hud_label(text: impl Into<String>) -> Div {
    mono(9.0, FontWeight::BOLD).text_color(hex(SLATE)).child(caps(&text.into()))
}

/// `lc-data`: tabular data value
pub fn data(size: f32, text: impl Into<String>) -> Div {
    mono(size, FontWeight::BOLD).text_color(hex(CHALK)).child(text.into())
}

// ── Surfaces ───────────────────────────────────────────────────────────────────────────────────────────────────────

/// Sheet: glass rgba(12,14,20,0.76), white/9 hairline
pub fn sheet() -> Div {
    div()
        .bg(Hsla::from(Rgba { r: 12.0 / 255.0, g: 14.0 / 255.0, b: 20.0 / 255.0, a: 0.76 }))
        .border_1()
        .border_color(whitea(0.09))
        .rounded(px(R_SHEET))
        .shadow_lg()
}

/// Card: carbon at 82 %, white/9 hairline, no shadow
pub fn card() -> Div {
    div().bg(hexa(CARBON, 0.82)).border_1().border_color(whitea(0.09)).rounded(px(R_CARD))
}

/// Well: inputs, stat tiles and readouts
pub fn well() -> Div {
    div().bg(hex(WELL)).border_1().border_color(hex(LINE)).rounded(px(R_ROW))
}

/// Hard HUD plate: void at ~90 %, no radius, no border
pub fn plate() -> Div {
    div().bg(hexa(VOID, 0.9))
}

// ── Components ─────────────────────────────────────────────────────────────────────────────────────────────────────

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum ButtonKind {
    Primary,
    Secondary,
    Ghost,
    Danger,
}

/// Button (52 / 44 / 36 px), optional key cap on the left
pub fn button(id: impl Into<ElementId>, text: &str, kind: ButtonKind, height: f32, key: Option<&str>) -> Stateful<Div> {
    let (bg, fg, border) = match kind {
        ButtonKind::Primary => (hex(VOLT), hex(VOID), hex(VOLT)),
        ButtonKind::Secondary => (hexa(TITANIUM, 0.9), hex(CHALK), hex(KEYLINE)),
        ButtonKind::Ghost => (hexa(0, 0.0), hex(FOG), whitea(0.09)),
        ButtonKind::Danger => (hexa(CRIMSON, 0.16), hex(CRIMSON), hexa(CRIMSON, 0.6)),
    };
    let hover_bg = match kind {
        ButtonKind::Primary => hex(0xD8FF33),
        ButtonKind::Danger => hexa(CRIMSON, 0.26),
        _ => hex(LINE),
    };
    let mut b = div()
        .id(id)
        .h(px(height))
        .px(px(if height >= 52.0 { 26.0 } else { 18.0 }))
        .flex()
        .items_center()
        .justify_center()
        .gap(px(10.0))
        .rounded(px(R_PILL))
        .bg(bg)
        .border_1()
        .border_color(border)
        .text_color(fg)
        .cursor_pointer()
        .hover(move |s| s.bg(hover_bg));
    if let Some(k) = key {
        b = b.child(keycap(k, kind == ButtonKind::Primary));
    }
    let size = if height >= 52.0 { 18.0 } else if height >= 44.0 { 16.0 } else { 14.0 };
    b.child(
        div()
            .font_family(DISPLAY)
            .font_weight(FontWeight::BOLD)
            .italic()
            .text_size(px(size))
            .child(caps(text)),
    )
}

/// Key cap (22 px)
pub fn keycap(k: &str, on_volt: bool) -> Div {
    let (bg, fg, border) = if on_volt { (hexa(VOID, 0.12), hex(VOID), hexa(VOID, 0.35)) } else { (hex(WELL), hex(FOG), hex(KEYLINE)) };
    mono(11.0, FontWeight::BOLD)
        .h(px(22.0))
        .min_w(px(22.0))
        .px(px(6.0))
        .flex()
        .items_center()
        .justify_center()
        .rounded(px(6.0))
        .bg(bg)
        .border_1()
        .border_color(border)
        .text_color(fg)
        .child(k.to_string())
}

/// Soft badge (28 / 24 / 20 px; 16 px in the HUD)
pub fn badge(text: impl Into<String>, color: u32, height: f32) -> Div {
    let size = if height <= 16.0 { 9.0 } else if height <= 20.0 { 10.0 } else { 11.0 };
    mono(size, FontWeight::BOLD)
        .h(px(height))
        .px(px(if height <= 16.0 { 5.0 } else { 8.0 }))
        .flex()
        .items_center()
        .rounded(px(R_PILL))
        .bg(hexa(color, 0.16))
        .border_1()
        .border_color(hexa(color, 0.45))
        .text_color(hex(color))
        .child(caps(&text.into()))
}

/// Meter (8 px track)
pub fn meter(frac: f32, color: u32, width: f32) -> Div {
    let f = frac.clamp(0.0, 1.0);
    div()
        .w(px(width))
        .h(px(8.0))
        .rounded(px(R_PILL))
        .bg(hex(LINE))
        .child(div().h_full().w(px(width * f)).rounded(px(R_PILL)).bg(hex(color)))
}

/// Compound colour: soft crimson, medium amber, hard chalk, inter green, wet cyan
pub fn compound_color(c: librecorsa_core::physics::Compound) -> u32 {
    use librecorsa_core::physics::Compound::*;
    match c {
        Soft => CRIMSON,
        Medium => AMBER,
        Hard => CHALK,
        Intermediate => GREEN,
        Wet => CYAN,
    }
}

/// Class colour: open-wheel pink, GT3 cyan, prototype purple, road amber (classics azure)
pub fn class_color(c: librecorsa_core::physics::CarClass) -> u32 {
    use librecorsa_core::physics::CarClass::*;
    match c {
        OpenWheel => PINK,
        Gt3 => CYAN,
        Prototype => PURPLE,
        Classic => AZURE,
        Road => AMBER,
    }
}

/// Compound tyre disc badge
pub fn compound_badge(c: librecorsa_core::physics::Compound, size: f32) -> Div {
    let col = compound_color(c);
    div()
        .size(px(size))
        .rounded(px(R_PILL))
        .border(px((size * 0.16).max(2.0)))
        .border_color(hex(col))
        .bg(hex(VOID))
        .flex()
        .items_center()
        .justify_center()
        .child(
            mono(size * 0.5, FontWeight::EXTRA_BOLD)
                .text_color(hex(col))
                .child(c.letter().to_string()),
        )
}
