//! Motorsport dark theme, colour palette, layout widgets, and engine browser categories.

use eframe::egui;

use crate::engine::EngineMode;

/// Number of samples used for the live FFT spectrum analyser (4096 @ 48 kHz => 11.7 Hz/bin).
pub(super) const FFT_SIZE: usize = 4096;
/// Number of samples displayed across the triggered oscilloscope window (~21.3 ms @ 48 kHz).
pub(super) const SCOPE_WINDOW: usize = 1024;
/// Total rolling audio history retained on the UI thread for triggering and FFT.
pub(super) const HISTORY_CAP: usize = 8192;
/// Live Waterfall Spectrogram resolution (log-frequency bins × rolling time slices).
pub(super) const WATERFALL_W: usize = 256;
pub(super) const WATERFALL_H: usize = 140;
/// Live Campbell Order-Tracking Waterfall resolution (RPM columns × linear-frequency rows).
pub(super) const CAMPBELL_W: usize = 240;
pub(super) const CAMPBELL_H: usize = 180;
pub(super) const CAMPBELL_MAX_HZ: f32 = 3600.0;

// --- Motorsport Instrument Palette ---
pub(super) const BG_PANEL: egui::Color32 = egui::Color32::from_rgb(14, 17, 23);
pub(super) const BG_HEADER: egui::Color32 = egui::Color32::from_rgb(17, 21, 29);
pub(super) const BG_CARD: egui::Color32 = egui::Color32::from_rgb(21, 26, 35);
pub(super) const BG_CARD_ALT: egui::Color32 = egui::Color32::from_rgb(18, 22, 30);
pub(super) const BORDER_SUBTLE: egui::Color32 = egui::Color32::from_rgb(38, 46, 60);
pub(super) const BORDER_STRONG: egui::Color32 = egui::Color32::from_rgb(56, 68, 88);
pub(super) const ACCENT_CYAN: egui::Color32 = egui::Color32::from_rgb(58, 208, 252);
pub(super) const ACCENT_AMBER: egui::Color32 = egui::Color32::from_rgb(255, 182, 54);
pub(super) const ACCENT_RED: egui::Color32 = egui::Color32::from_rgb(245, 78, 68);
pub(super) const ACCENT_GREEN: egui::Color32 = egui::Color32::from_rgb(52, 206, 130);
pub(super) const ACCENT_VIOLET: egui::Color32 = egui::Color32::from_rgb(168, 132, 255);
pub(super) const TEXT_PRIMARY: egui::Color32 = egui::Color32::from_rgb(232, 238, 248);
pub(super) const TEXT_MUTED: egui::Color32 = egui::Color32::from_rgb(138, 152, 174);
pub(super) const TEXT_DIM: egui::Color32 = egui::Color32::from_rgb(104, 118, 138);

pub(super) const ALL_ENGINES: &[EngineMode] = &[
    EngineMode::Gp250TwoStroke,
    EngineMode::DucatiLTwin,
    EngineMode::Mazda13bRotary,
    EngineMode::ToyotaGrYarisI3,
    EngineMode::Inline4S2000,
    EngineMode::VwTdiPdI4,
    EngineMode::SubaruEj257,
    EngineMode::AudiInline5,
    EngineMode::EvenFire60,
    EngineMode::OddFire90,
    EngineMode::NissanVq37Vhr,
    EngineMode::Inline6B58,
    EngineMode::BmwM57I6,
    EngineMode::Cummins6btI6,
    EngineMode::Boxer6,
    EngineMode::CrossPlaneV8,
    EngineMode::BmwS65V8,
    EngineMode::AmgM177V8,
    EngineMode::FlatPlaneV8,
    EngineMode::ScaniaDc16V8,
    EngineMode::Detroit8v71,
    EngineMode::LexusLfaV10,
    EngineMode::FerrariV12,
    EngineMode::Custom,
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum SpectrumViewMode {
    Spectrum,
    Waterfall,
    Campbell,
    Split,
    GasExchange,
    Indicator,
    Dyno,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum DynoUnits {
    /// Metric Torque (Nm, left axis) + Imperial Power (hp, right axis).
    NmHp,
    /// Unified lb-ft / hp scale — Torque & Power mathematically cross at exact 5,252 RPM!
    LbFtHp,
    /// Unified SI Nm / kW scale — Torque & Power mathematically cross at exact 9,549 RPM!
    NmKw,
}

/// Dynojet-style zero-phase symmetric smoothing filter for Chassis Dyno traces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum DynoSmoothing {
    /// Smoothing 0: raw unsmoothed live torque trace (shows every firing-cycle ripple).
    Raw,
    /// Smoothing 3: light zero-phase smoothing (~150 RPM Gaussian kernel).
    Sf3,
    /// Smoothing 5: SAE / Dynojet standard zero-phase smoothing (~300 RPM Gaussian kernel).
    Sf5,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum ControlTab {
    Engine,
    Exhaust,
    Custom,
    Studio,
}

impl ControlTab {
    pub(super) const fn label(self) -> &'static str {
        match self {
            ControlTab::Engine => "Engine",
            ControlTab::Exhaust => "Exhaust",
            ControlTab::Custom => "Custom",
            ControlTab::Studio => "Studio",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum EngineCategory {
    All,
    BikeRotary,
    Inline,
    V6Boxer,
    V8,
    V10V12,
}

impl EngineCategory {
    pub(super) const fn label(self) -> &'static str {
        match self {
            EngineCategory::All => "All",
            EngineCategory::BikeRotary => "Bike/Rotary",
            EngineCategory::Inline => "Inline",
            EngineCategory::V6Boxer => "V6/Boxer",
            EngineCategory::V8 => "V8",
            EngineCategory::V10V12 => "V10/V12",
        }
    }

    pub(super) const fn matches(self, mode: EngineMode) -> bool {
        match self {
            EngineCategory::All => true,
            EngineCategory::BikeRotary => matches!(
                mode,
                EngineMode::Gp250TwoStroke | EngineMode::DucatiLTwin | EngineMode::Mazda13bRotary
            ),
            EngineCategory::Inline => matches!(
                mode,
                EngineMode::ToyotaGrYarisI3
                    | EngineMode::Inline4S2000
                    | EngineMode::VwTdiPdI4
                    | EngineMode::AudiInline5
                    | EngineMode::Inline6B58
                    | EngineMode::BmwM57I6
                    | EngineMode::Cummins6btI6
            ),
            EngineCategory::V6Boxer => matches!(
                mode,
                EngineMode::SubaruEj257
                    | EngineMode::EvenFire60
                    | EngineMode::OddFire90
                    | EngineMode::NissanVq37Vhr
                    | EngineMode::Boxer6
            ),
            EngineCategory::V8 => matches!(
                mode,
                EngineMode::CrossPlaneV8
                    | EngineMode::BmwS65V8
                    | EngineMode::AmgM177V8
                    | EngineMode::FlatPlaneV8
                    | EngineMode::ScaniaDc16V8
                    | EngineMode::Detroit8v71
            ),
            EngineCategory::V10V12 => matches!(
                mode,
                EngineMode::LexusLfaV10 | EngineMode::FerrariV12 | EngineMode::Custom
            ),
        }
    }
}

pub(super) const ENGINE_GROUPS: &[(&str, &[EngineMode])] = &[
    (
        "BIKES & ROTARY",
        &[
            EngineMode::Gp250TwoStroke,
            EngineMode::DucatiLTwin,
            EngineMode::Mazda13bRotary,
        ],
    ),
    (
        "INLINE 3 – 6",
        &[
            EngineMode::ToyotaGrYarisI3,
            EngineMode::Inline4S2000,
            EngineMode::VwTdiPdI4,
            EngineMode::AudiInline5,
            EngineMode::Inline6B58,
            EngineMode::BmwM57I6,
            EngineMode::Cummins6btI6,
        ],
    ),
    (
        "V6 & FLAT BOXER",
        &[
            EngineMode::SubaruEj257,
            EngineMode::EvenFire60,
            EngineMode::OddFire90,
            EngineMode::NissanVq37Vhr,
            EngineMode::Boxer6,
        ],
    ),
    (
        "V8",
        &[
            EngineMode::CrossPlaneV8,
            EngineMode::BmwS65V8,
            EngineMode::AmgM177V8,
            EngineMode::FlatPlaneV8,
            EngineMode::ScaniaDc16V8,
            EngineMode::Detroit8v71,
        ],
    ),
    (
        "V10 / V12 & SANDBOX",
        &[
            EngineMode::LexusLfaV10,
            EngineMode::FerrariV12,
            EngineMode::Custom,
        ],
    ),
];

/// High-contrast motorsport Magma / Inferno colourmap mapping dB (`-76..=-4`) to RGB.
#[inline]
pub(super) fn db_to_magma_color(db: f32) -> egui::Color32 {
    let t = ((db + 76.0) / 72.0).clamp(0.0, 1.0);
    // 5-stop perceptual magma ramp: obsidian -> indigo -> crimson -> orange -> incandescent gold
    const STOPS: [(f32, [f32; 3]); 5] = [
        (0.00, [10.0, 13.0, 20.0]),
        (0.28, [44.0, 22.0, 102.0]),
        (0.56, [172.0, 36.0, 102.0]),
        (0.82, [246.0, 126.0, 32.0]),
        (1.00, [255.0, 245.0, 178.0]),
    ];
    for w in STOPS.windows(2) {
        let (t0, c0) = w[0];
        let (t1, c1) = w[1];
        if t <= t1 {
            let u = ((t - t0) / (t1 - t0).max(1e-5)).clamp(0.0, 1.0);
            let r = (c0[0] + (c1[0] - c0[0]) * u) as u8;
            let g = (c0[1] + (c1[1] - c0[1]) * u) as u8;
            let b = (c0[2] + (c1[2] - c0[2]) * u) as u8;
            return egui::Color32::from_rgb(r, g, b);
        }
    }
    egui::Color32::from_rgb(255, 245, 178)
}

pub(super) fn apply_motorsport_theme(ctx: &egui::Context) {
    let mut style = (*ctx.style()).clone();
    style.spacing.item_spacing = egui::vec2(6.0, 5.5);
    style.spacing.button_padding = egui::vec2(8.0, 4.0);
    style.spacing.slider_width = 160.0;
    style.spacing.interact_size.y = 22.0;

    let mut v = egui::Visuals::dark();
    v.panel_fill = BG_PANEL;
    v.window_fill = BG_CARD;
    v.faint_bg_color = BG_CARD_ALT;
    v.extreme_bg_color = egui::Color32::from_rgb(9, 12, 17);
    v.code_bg_color = egui::Color32::from_rgb(12, 16, 23);

    v.selection.bg_fill = egui::Color32::from_rgb(28, 92, 132);
    v.selection.stroke = egui::Stroke::new(1.0_f32, ACCENT_CYAN);

    let r = egui::Rounding::same(5.0);
    v.widgets.noninteractive.bg_fill = BG_CARD;
    v.widgets.noninteractive.weak_bg_fill = BG_CARD_ALT;
    v.widgets.noninteractive.bg_stroke = egui::Stroke::new(1.0_f32, BORDER_SUBTLE);
    v.widgets.noninteractive.fg_stroke = egui::Stroke::new(1.0_f32, TEXT_PRIMARY);
    v.widgets.noninteractive.rounding = r;

    v.widgets.inactive.bg_fill = egui::Color32::from_rgb(30, 37, 49);
    v.widgets.inactive.weak_bg_fill = egui::Color32::from_rgb(27, 33, 44);
    v.widgets.inactive.bg_stroke = egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(46, 56, 72));
    v.widgets.inactive.fg_stroke =
        egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(206, 216, 232));
    v.widgets.inactive.rounding = r;

    v.widgets.hovered.bg_fill = egui::Color32::from_rgb(40, 50, 66);
    v.widgets.hovered.weak_bg_fill = egui::Color32::from_rgb(36, 46, 62);
    v.widgets.hovered.bg_stroke = egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(84, 152, 198));
    v.widgets.hovered.fg_stroke = egui::Stroke::new(1.0_f32, egui::Color32::WHITE);
    v.widgets.hovered.rounding = r;

    v.widgets.active.bg_fill = egui::Color32::from_rgb(36, 108, 152);
    v.widgets.active.weak_bg_fill = egui::Color32::from_rgb(34, 98, 138);
    v.widgets.active.bg_stroke = egui::Stroke::new(1.0_f32, ACCENT_CYAN);
    v.widgets.active.fg_stroke = egui::Stroke::new(1.0_f32, egui::Color32::WHITE);
    v.widgets.active.rounding = r;

    v.widgets.open.bg_fill = egui::Color32::from_rgb(34, 42, 56);
    v.widgets.open.weak_bg_fill = egui::Color32::from_rgb(30, 38, 52);
    v.widgets.open.bg_stroke = egui::Stroke::new(1.0_f32, ACCENT_CYAN);
    v.widgets.open.fg_stroke = egui::Stroke::new(1.0_f32, egui::Color32::WHITE);
    v.widgets.open.rounding = r;

    v.popup_shadow = egui::epaint::Shadow {
        offset: egui::vec2(0.0, 4.0),
        blur: 14.0,
        spread: 0.0,
        color: egui::Color32::from_rgba_unmultiplied(0, 0, 0, 140),
    };

    style.visuals = v;
    ctx.set_style(style);
}

/// Renders an elevated card container with a subtle hairline border and a 3 px left accent bar.
pub(super) fn section_card<R>(
    ui: &mut egui::Ui,
    title: &str,
    accent: egui::Color32,
    header_right: impl FnOnce(&mut egui::Ui),
    add_contents: impl FnOnce(&mut egui::Ui) -> R,
) -> R {
    egui::Frame::none()
        .fill(BG_CARD)
        .stroke(egui::Stroke::new(1.0_f32, BORDER_SUBTLE))
        .rounding(egui::Rounding::same(6.0))
        .inner_margin(egui::Margin::symmetric(10.0, 8.0))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                let (bar_rect, _) =
                    ui.allocate_exact_size(egui::vec2(3.0, 13.0), egui::Sense::hover());
                ui.painter().rect_filled(bar_rect, 1.5, accent);
                ui.label(
                    egui::RichText::new(title)
                        .strong()
                        .size(11.0)
                        .color(egui::Color32::from_rgb(208, 218, 234)),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    header_right(ui);
                });
            });
            ui.add_space(4.0);
            add_contents(ui)
        })
        .inner
}

/// Compact pill badge used in the telemetry cockpit and headers.
pub(super) fn status_pill(ui: &mut egui::Ui, text: &str, fg: egui::Color32, bg: egui::Color32) {
    egui::Frame::none()
        .fill(bg)
        .stroke(egui::Stroke::new(1.0_f32, fg.linear_multiply(0.55)))
        .rounding(egui::Rounding::same(3.5))
        .inner_margin(egui::Margin::symmetric(5.0, 1.5))
        .show(ui, |ui| {
            ui.label(
                egui::RichText::new(text)
                    .monospace()
                    .strong()
                    .size(9.5)
                    .color(fg),
            );
        });
}

pub(super) fn sublabel(ui: &mut egui::Ui, text: &str) {
    ui.label(egui::RichText::new(text).size(11.0).color(TEXT_MUTED));
}
