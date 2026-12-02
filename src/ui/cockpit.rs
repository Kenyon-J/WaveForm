//! Top header bar, pinned live driving cockpit (engine switcher, LED tach, boost bar,
//! ignition/crank, throttle/paddles), global keyboard shortcuts, and 4-tab switcher.

use eframe::egui;

use crate::engine::{CylinderFault, EngineMode, FuelCycle, GearboxType, InductionType, LoadMode};
use crate::presets::default_recordings_dir;
use crate::waveguide::ExhaustWaveguide;

use super::theme::*;
use super::ExhaustApp;

impl ExhaustApp {
    /// Custom-painted 28-segment motorsport LED shift-light tachometer bar.
    pub(super) fn draw_led_tach_bar(
        &self,
        ui: &mut egui::Ui,
        actual_rpm: f32,
        target_rpm: f32,
        idle_rpm: f32,
        redline_rpm: f32,
    ) {
        let avail_w = ui.available_width().max(180.0);
        let (rect, _) = ui.allocate_exact_size(egui::vec2(avail_w, 13.0), egui::Sense::hover());
        let painter = ui.painter_at(rect);

        painter.rect_filled(rect, 3.0, egui::Color32::from_rgb(10, 13, 19));
        painter.rect_stroke(rect, 3.0, egui::Stroke::new(1.0_f32, BORDER_SUBTLE));

        let inner = rect.shrink2(egui::vec2(3.0, 2.5));
        const SEGMENTS: usize = 28;
        let gap = 2.0_f32;
        let seg_w = ((inner.width() - gap * (SEGMENTS as f32 - 1.0)) / SEGMENTS as f32).max(2.0);
        let rpm_frac = (actual_rpm / redline_rpm.max(1.0)).clamp(0.0, 1.0);
        let idle_frac = (idle_rpm / redline_rpm.max(1.0)).clamp(0.0, 0.5);
        let lit_count = (rpm_frac * SEGMENTS as f32).round() as usize;

        for i in 0..SEGMENTS {
            let x0 = inner.left() + i as f32 * (seg_w + gap);
            let seg_rect = egui::Rect::from_min_max(
                egui::pos2(x0, inner.top()),
                egui::pos2((x0 + seg_w).min(inner.right()), inner.bottom()),
            );
            let seg_pos = (i as f32 + 0.5) / SEGMENTS as f32;
            let rev_band = ((seg_pos - idle_frac) / (1.0 - idle_frac).max(0.1)).clamp(0.0, 1.0);
            let is_redline = rev_band > 0.85;
            let is_lit = i < lit_count && actual_rpm > 5.0 && !self.telemetry.engine_stopped;

            let col = if is_lit {
                if self.telemetry.is_cranking {
                    ACCENT_AMBER
                } else if is_redline {
                    ACCENT_RED
                } else if rev_band > 0.60 {
                    ACCENT_AMBER
                } else if rev_band > 0.30 {
                    ACCENT_GREEN
                } else {
                    ACCENT_CYAN
                }
            } else if is_redline {
                egui::Color32::from_rgb(54, 24, 28)
            } else {
                egui::Color32::from_rgb(24, 30, 40)
            };
            painter.rect_filled(seg_rect, 1.5, col);
        }

        // Subtle target-RPM tick marker
        let tgt_frac = (target_rpm / redline_rpm.max(1.0)).clamp(0.0, 1.0);
        let tx = inner.left() + tgt_frac * inner.width();
        painter.line_segment(
            [
                egui::pos2(tx, rect.top() + 1.0),
                egui::pos2(tx, rect.bottom() - 1.0),
            ],
            egui::Stroke::new(
                1.5_f32,
                egui::Color32::from_rgba_unmultiplied(235, 242, 255, 190),
            ),
        );
    }

    /// Custom-painted compact boost pressure bar (shown when Forced Induction is active).
    pub(super) fn draw_boost_bar(&self, ui: &mut egui::Ui) {
        let boost = self.telemetry.boost_bar.max(0.0);
        let psi = boost * 14.5038;
        let boost_col = if boost > 0.95 {
            ACCENT_RED
        } else if boost > 0.35 {
            ACCENT_AMBER
        } else {
            ACCENT_CYAN
        };

        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new(format!("BOOST · {}", self.params.induction.short_label()))
                    .monospace()
                    .size(9.5)
                    .color(TEXT_MUTED),
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if self.params.screamer_pipe_enabled && self.telemetry.wastegate_open > 0.12 {
                    status_pill(
                        ui,
                        "WG DUMP",
                        ACCENT_RED,
                        egui::Color32::from_rgb(56, 20, 22),
                    );
                }
                ui.label(
                    egui::RichText::new(format!("+{boost:.2} bar ({psi:4.1} PSI)"))
                        .monospace()
                        .strong()
                        .size(10.0)
                        .color(boost_col),
                );
            });
        });

        let avail_w = ui.available_width().max(160.0);
        let (rect, _) = ui.allocate_exact_size(egui::vec2(avail_w, 6.0), egui::Sense::hover());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 3.0, egui::Color32::from_rgb(10, 13, 19));
        let frac = (boost / 2.2).clamp(0.0, 1.0);
        if frac > 0.005 {
            let fill_rect = egui::Rect::from_min_max(
                rect.min,
                egui::pos2(rect.left() + rect.width() * frac, rect.bottom()),
            );
            painter.rect_filled(fill_rect, 3.0, boost_col);
        }
        for tick in [0.5_f32, 1.0, 1.5, 2.0] {
            let x = rect.left() + rect.width() * (tick / 2.2);
            painter.line_segment(
                [egui::pos2(x, rect.top()), egui::pos2(x, rect.bottom())],
                egui::Stroke::new(
                    1.0_f32,
                    egui::Color32::from_rgba_unmultiplied(12, 16, 24, 180),
                ),
            );
        }
        painter.rect_stroke(rect, 3.0, egui::Stroke::new(1.0_f32, BORDER_SUBTLE));
    }

    /// Processes all global keyboard shortcuts once per frame so hotkeys work on every tab.
    /// Returns `(space_held, i_pressed, i_held)` for momentary button combination in the cockpit.
    pub(super) fn handle_global_shortcuts(&mut self, ctx: &egui::Context) -> (bool, bool, bool) {
        if ctx.wants_keyboard_input() {
            return (false, false, false);
        }
        let spec = self.params.active_spec();

        let tab_pressed = ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Tab));
        let (
            r_pressed,
            k_pressed,
            l_pressed,
            j_pressed,
            f_pressed,
            p_pressed,
            d_pressed,
            u_pressed,
            up_pressed,
            down_pressed,
            esc_pressed,
            space_held,
            i_pressed,
            i_held,
            tab_key,
        ) = ctx.input(|i| {
            let no_mod = !i.modifiers.ctrl && !i.modifiers.alt && !i.modifiers.command;
            let tab = if no_mod && i.key_pressed(egui::Key::Num1) {
                Some(ControlTab::Engine)
            } else if no_mod && i.key_pressed(egui::Key::Num2) {
                Some(ControlTab::Exhaust)
            } else if no_mod && i.key_pressed(egui::Key::Num3) {
                Some(ControlTab::Custom)
            } else if no_mod && i.key_pressed(egui::Key::Num4) {
                Some(ControlTab::Studio)
            } else {
                None
            };
            (
                no_mod && i.key_pressed(egui::Key::R),
                no_mod && i.key_pressed(egui::Key::K),
                no_mod && i.key_pressed(egui::Key::L),
                no_mod && i.key_pressed(egui::Key::J),
                no_mod && i.key_pressed(egui::Key::F),
                no_mod && i.key_pressed(egui::Key::P),
                no_mod && i.key_pressed(egui::Key::D),
                no_mod && i.key_pressed(egui::Key::U),
                no_mod && i.key_pressed(egui::Key::ArrowUp),
                no_mod && i.key_pressed(egui::Key::ArrowDown),
                i.key_pressed(egui::Key::Escape),
                no_mod && i.key_down(egui::Key::Space),
                no_mod && i.key_pressed(egui::Key::I),
                no_mod && i.key_down(egui::Key::I),
                tab,
            )
        });

        if let Some(tab) = tab_key {
            self.active_tab = tab;
        }
        if r_pressed {
            self.toggle_wav_recording();
        }
        if p_pressed {
            self.trigger_dyno_pull_ui();
        }
        if tab_pressed {
            self.toggle_ab_slot();
        }
        if up_pressed {
            self.params.throttle_pedal = (self.params.throttle_pedal + 0.05).clamp(0.0, 1.0);
        }
        if down_pressed {
            self.params.throttle_pedal = (self.params.throttle_pedal - 0.05).clamp(0.0, 1.0);
        }
        if esc_pressed {
            self.params.throttle_pedal = 0.0;
        }
        if k_pressed {
            self.params.ignition_on = !self.params.ignition_on;
            if self.params.ignition_on {
                self.params.throttle_pedal = 0.0;
            }
        }
        if l_pressed {
            self.params.launch_control_enabled = !self.params.launch_control_enabled;
        }
        if j_pressed && spec.fuel_cycle.is_diesel() {
            self.params.jake_brake_enabled = !self.params.jake_brake_enabled;
        }
        if f_pressed {
            self.params.ignition_on = true;
            self.params.flyby_trigger_seq = self.params.flyby_trigger_seq.wrapping_add(1);
        }
        if self.params.load_mode == LoadMode::SixSpeedPull {
            if d_pressed {
                self.params.downshift_seq = self.params.downshift_seq.wrapping_add(1);
            }
            if u_pressed {
                self.params.upshift_seq = self.params.upshift_seq.wrapping_add(1);
            }
        }

        (space_held, i_pressed, i_held)
    }

    pub(super) fn active_engine_title(&self) -> String {
        if self.params.engine_mode == EngineMode::Custom {
            let c = self.params.custom_engine.sanitized();
            format!(
                "Custom {:.2}L {}-{}",
                c.displacement_cc() as f32 / 1000.0,
                c.num_cylinders,
                if c.fuel_cycle == FuelCycle::Rotary {
                    "Rotor"
                } else {
                    "Cyl"
                }
            )
        } else {
            self.params.engine_mode.short_label().to_string()
        }
    }

    pub(super) fn draw_header_bar(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::top("header_bar")
            .exact_height(48.0)
            .frame(
                egui::Frame::none()
                    .fill(BG_HEADER)
                    .stroke(egui::Stroke::new(1.0_f32, BORDER_SUBTLE))
                    .inner_margin(egui::Margin::symmetric(12.0, 0.0)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    // Motorsport brand badge
                    egui::Frame::none()
                        .fill(egui::Color32::from_rgb(18, 46, 66))
                        .stroke(egui::Stroke::new(1.0_f32, ACCENT_CYAN.linear_multiply(0.75)))
                        .rounding(egui::Rounding::same(4.5))
                        .inner_margin(egui::Margin::symmetric(7.0, 2.5))
                        .show(ui, |ui| {
                            ui.label(
                                egui::RichText::new("WAVEFORM")
                                    .monospace()
                                    .strong()
                                    .size(12.5)
                                    .color(ACCENT_CYAN),
                            );
                        });

                    ui.add_space(4.0);
                    let spec = self.params.active_spec();
                    ui.label(
                        egui::RichText::new(self.active_engine_title())
                            .strong()
                            .size(14.5)
                            .color(TEXT_PRIMARY),
                    );
                    ui.label(
                        egui::RichText::new(format!(
                            "·  {:.0} RPM redline  ·  {}",
                            spec.redline_rpm,
                            self.params.intake_type.short_label(),
                        ))
                        .monospace()
                        .size(11.0)
                        .color(TEXT_MUTED),
                    );

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let running = self.audio.is_running();
                        let (btn_text, btn_color) = if running {
                            ("■ Stop Audio", egui::Color32::from_rgb(186, 48, 48))
                        } else {
                            ("▶ Start Audio", egui::Color32::from_rgb(30, 146, 86))
                        };

                        if ui
                            .add(
                                egui::Button::new(
                                    egui::RichText::new(btn_text)
                                        .strong()
                                        .size(12.0)
                                        .color(egui::Color32::WHITE),
                                )
                                .fill(btn_color)
                                .min_size(egui::vec2(108.0, 29.0)),
                            )
                            .clicked()
                        {
                            if running {
                                if self.wav_recorder.is_some() {
                                    self.stop_wav_recording();
                                }
                                self.audio.stop();
                                self.last_sent_params = None;
                            } else {
                                let _ = self.audio.start(self.params);
                                self.last_sent_params = Some(self.params);
                            }
                        }

                        ui.add_space(6.0);
                        let (rec_label, rec_fill) = if let Some(rec) = &self.wav_recorder {
                            let secs = rec.elapsed_seconds();
                            let mins = (secs / 60.0).floor() as u32;
                            let rem = secs - (mins as f64) * 60.0;
                            (
                                format!("■ STOP {mins:02}:{rem:04.1}"),
                                egui::Color32::from_rgb(218, 44, 44),
                            )
                        } else {
                            (
                                "● REC WAV [R]".to_string(),
                                egui::Color32::from_rgb(76, 34, 42),
                            )
                        };
                        if ui
                            .add(
                                egui::Button::new(
                                    egui::RichText::new(rec_label)
                                        .strong()
                                        .monospace()
                                        .size(11.0)
                                        .color(egui::Color32::WHITE),
                                )
                                .fill(rec_fill)
                                .min_size(egui::vec2(114.0, 29.0)),
                            )
                            .on_hover_text(format!(
                                "One-click 16-bit stereo PCM .wav recorder saved to {} (key: R). Auto-starts audio if stopped.",
                                default_recordings_dir().display()
                            ))
                            .clicked()
                        {
                            self.toggle_wav_recording();
                        }

                        ui.add_space(10.0);
                        // Instant A/B Hardware Snapshot Compare strip (right-to-left order!)
                        let b_stored = self.ab_slot_b.is_some();
                        let a_stored = self.ab_slot_a.is_some();
                        if ui
                            .small_button(if b_stored { "Set B" } else { "+B" })
                            .on_hover_text("Store current exhaust/intake/induction rig into Snapshot B")
                            .clicked()
                        {
                            self.store_ab_slot(1);
                        }
                        if ui
                            .add_enabled(
                                b_stored,
                                egui::Button::new(
                                    egui::RichText::new("B")
                                        .monospace()
                                        .strong()
                                        .size(11.0)
                                        .color(if self.ab_active == Some(1) {
                                            egui::Color32::WHITE
                                        } else {
                                            ACCENT_AMBER
                                        }),
                                )
                                .fill(if self.ab_active == Some(1) {
                                    egui::Color32::from_rgb(176, 108, 22)
                                } else {
                                    BG_CARD
                                })
                                .min_size(egui::vec2(24.0, 24.0)),
                            )
                            .on_hover_text(
                                self.ab_slot_b
                                    .map(|s| format!("Recall B [Tab]: {}", s.summary()))
                                    .unwrap_or_else(|| "Store a rig in Snapshot B first".to_string()),
                            )
                            .clicked()
                        {
                            self.recall_ab_slot(1);
                        }
                        if ui
                            .small_button(if a_stored { "Set A" } else { "+A" })
                            .on_hover_text("Store current exhaust/intake/induction rig into Snapshot A")
                            .clicked()
                        {
                            self.store_ab_slot(0);
                        }
                        if ui
                            .add_enabled(
                                a_stored,
                                egui::Button::new(
                                    egui::RichText::new("A")
                                        .monospace()
                                        .strong()
                                        .size(11.0)
                                        .color(if self.ab_active == Some(0) {
                                            egui::Color32::WHITE
                                        } else {
                                            ACCENT_CYAN
                                        }),
                                )
                                .fill(if self.ab_active == Some(0) {
                                    egui::Color32::from_rgb(24, 114, 152)
                                } else {
                                    BG_CARD
                                })
                                .min_size(egui::vec2(24.0, 24.0)),
                            )
                            .on_hover_text(
                                self.ab_slot_a
                                    .map(|s| format!("Recall A [Tab]: {}", s.summary()))
                                    .unwrap_or_else(|| "Store a rig in Snapshot A first".to_string()),
                            )
                            .clicked()
                        {
                            self.recall_ab_slot(0);
                        }
                        ui.label(
                            egui::RichText::new("A/B")
                                .monospace()
                                .size(9.5)
                                .color(TEXT_DIM),
                        );

                        ui.add_space(10.0);
                        let (out_sr, phys_sr, os) = self.audio.sample_rates();
                        let status = if running {
                            format!(
                                "{:.1} kHz  |  {:.1} kHz 1D ({}x)",
                                out_sr as f32 / 1000.0,
                                phys_sr as f32 / 1000.0,
                                os
                            )
                        } else {
                            "Audio Standby".to_string()
                        };
                        ui.label(
                            egui::RichText::new(status)
                                .monospace()
                                .size(11.0)
                                .color(if running { TEXT_MUTED } else { TEXT_DIM }),
                        );
                        // Live audio status LED dot
                        let (dot_rect, _) =
                            ui.allocate_exact_size(egui::vec2(8.0, 8.0), egui::Sense::hover());
                        let dot_col = if running { ACCENT_GREEN } else { TEXT_DIM };
                        ui.painter().circle_filled(dot_rect.center(), 3.6, dot_col);
                    });
                });
            });
    }

    /// Always-visible live telemetry & driving controls pinned at the top of the left console.
    pub(super) fn draw_pinned_cockpit(
        &mut self,
        ui: &mut egui::Ui,
        space_held: bool,
        i_pressed: bool,
        i_held: bool,
    ) {
        if let Some(err) = self.audio.last_error() {
            egui::Frame::none()
                .fill(egui::Color32::from_rgb(58, 22, 24))
                .stroke(egui::Stroke::new(1.0_f32, ACCENT_RED))
                .rounding(egui::Rounding::same(5.0))
                .inner_margin(egui::Margin::symmetric(8.0, 5.0))
                .show(ui, |ui| {
                    ui.colored_label(
                        egui::Color32::from_rgb(255, 130, 125),
                        format!("Audio error: {err}"),
                    );
                });
            ui.add_space(5.0);
        }

        egui::Frame::none()
            .fill(BG_CARD)
            .stroke(egui::Stroke::new(1.0_f32, BORDER_STRONG))
            .rounding(egui::Rounding::same(7.0))
            .inner_margin(egui::Margin::symmetric(10.0, 8.0))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());

                // 1. Engine Quick-Switcher (◀ [Categorised ComboBox] ▶)
                ui.horizontal(|ui| {
                    if ui
                        .add(egui::Button::new("◀").min_size(egui::vec2(24.0, 24.0)))
                        .on_hover_text("Previous engine")
                        .clicked()
                    {
                        self.step_engine_mode(-1);
                    }

                    let combo_w = (ui.available_width() - 32.0).max(160.0);
                    let mut chosen = self.params.engine_mode;
                    egui::ComboBox::from_id_salt("quick_engine_switcher")
                        .width(combo_w)
                        .height(380.0)
                        .selected_text(
                            egui::RichText::new(self.active_engine_title())
                                .strong()
                                .color(TEXT_PRIMARY),
                        )
                        .show_ui(ui, |ui| {
                            for &(group_name, modes) in ENGINE_GROUPS {
                                ui.add_space(2.0);
                                ui.label(
                                    egui::RichText::new(group_name)
                                        .monospace()
                                        .strong()
                                        .size(9.5)
                                        .color(ACCENT_CYAN),
                                );
                                for &mode in modes {
                                    ui.selectable_value(&mut chosen, mode, mode.short_label());
                                }
                                ui.separator();
                            }
                        });
                    if chosen != self.params.engine_mode {
                        self.select_engine_mode(chosen);
                        if chosen == EngineMode::Custom {
                            self.active_tab = ControlTab::Custom;
                        }
                    }

                    if ui
                        .add(egui::Button::new("▶").min_size(egui::vec2(24.0, 24.0)))
                        .on_hover_text("Next engine")
                        .clicked()
                    {
                        self.step_engine_mode(1);
                    }
                });

                ui.add_space(6.0);

                // 2. Digital RPM Cluster + Gear + Live Status Pills
                let spec = self.params.active_spec();
                self.params.target_rpm = self
                    .params
                    .target_rpm
                    .clamp(spec.idle_rpm, spec.redline_rpm);
                let actual_rpm = if self.audio.is_running() {
                    self.telemetry.actual_rpm
                } else if self.params.ignition_on {
                    self.params.target_rpm
                } else {
                    0.0
                };
                let high_frac = ((actual_rpm - spec.idle_rpm)
                    / (spec.redline_rpm - spec.idle_rpm).max(1.0))
                .clamp(0.0, 1.0);
                let rpm_color = if self.telemetry.engine_stopped || actual_rpm < 5.0 {
                    TEXT_DIM
                } else if self.telemetry.is_cranking {
                    ACCENT_AMBER
                } else if high_frac > 0.85 {
                    ACCENT_RED
                } else if high_frac > 0.60 {
                    ACCENT_AMBER
                } else {
                    ACCENT_CYAN
                };

                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new(format!("{actual_rpm:5.0}"))
                            .monospace()
                            .strong()
                            .size(23.0)
                            .color(rpm_color),
                    );
                    ui.label(
                        egui::RichText::new("RPM")
                            .monospace()
                            .size(10.0)
                            .color(TEXT_DIM),
                    );

                    if self.params.load_mode == LoadMode::SixSpeedPull {
                        let max_g = self.params.gearbox.num_gears() as u8;
                        let g = self.telemetry.gear.clamp(1, max_g);
                        let gb_tag = match self.params.gearbox {
                            GearboxType::Manual => "6MT",
                            GearboxType::Dct => "DCT",
                            GearboxType::Auto => "AT",
                        };
                        ui.add_space(4.0);
                        status_pill(
                            ui,
                            &format!("G{g} {gb_tag}"),
                            ACCENT_AMBER,
                            egui::Color32::from_rgb(48, 36, 16),
                        );
                        ui.label(
                            egui::RichText::new(format!("{:3.0} km/h", self.telemetry.speed_kmh))
                                .monospace()
                                .size(10.5)
                                .color(TEXT_MUTED),
                        );
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if let Some(v_rpm) = spec.vtec_rpm {
                            if actual_rpm >= v_rpm {
                                status_pill(
                                    ui,
                                    "VTEC ON",
                                    ACCENT_RED,
                                    egui::Color32::from_rgb(58, 22, 20),
                                );
                            } else {
                                status_pill(
                                    ui,
                                    "LOW CAM",
                                    TEXT_MUTED,
                                    egui::Color32::from_rgb(28, 34, 44),
                                );
                            }
                        }

                        if self.telemetry.is_cranking {
                            status_pill(
                                ui,
                                if self.params.ignition_on {
                                    "CRANKING"
                                } else {
                                    "DRY CRANK"
                                },
                                ACCENT_AMBER,
                                egui::Color32::from_rgb(54, 40, 14),
                            );
                        } else if self.telemetry.engine_stopped {
                            status_pill(
                                ui,
                                "ENGINE OFF",
                                ACCENT_RED,
                                egui::Color32::from_rgb(52, 22, 24),
                            );
                        } else if self.telemetry.engine_stopping {
                            status_pill(
                                ui,
                                "STOPPING",
                                ACCENT_AMBER,
                                egui::Color32::from_rgb(54, 34, 18),
                            );
                        } else if self.telemetry.launch_active {
                            status_pill(
                                ui,
                                "2-STEP ALS",
                                ACCENT_AMBER,
                                egui::Color32::from_rgb(62, 32, 14),
                            );
                        } else if self.telemetry.jake_brake_active {
                            status_pill(
                                ui,
                                "JAKE BRAKE",
                                ACCENT_RED,
                                egui::Color32::from_rgb(58, 22, 20),
                            );
                        } else if spec.fuel_cycle == FuelCycle::TwoStrokeDiesel {
                            status_pill(
                                ui,
                                "2T DIESEL",
                                ACCENT_AMBER,
                                egui::Color32::from_rgb(56, 38, 14),
                            );
                        } else if spec.fuel_cycle == FuelCycle::Diesel {
                            status_pill(
                                ui,
                                "DIESEL CI",
                                ACCENT_AMBER,
                                egui::Color32::from_rgb(46, 38, 16),
                            );
                        } else if spec.fuel_cycle == FuelCycle::Rotary {
                            status_pill(
                                ui,
                                "ROTARY",
                                egui::Color32::from_rgb(245, 118, 212),
                                egui::Color32::from_rgb(50, 22, 46),
                            );
                        } else if spec.fuel_cycle == FuelCycle::TwoStroke {
                            status_pill(
                                ui,
                                "2-STROKE",
                                ACCENT_GREEN,
                                egui::Color32::from_rgb(18, 48, 32),
                            );
                        }
                    });
                });

                // 3. LED Shift-Light Tachometer Strip
                self.draw_led_tach_bar(
                    ui,
                    actual_rpm,
                    self.params.target_rpm,
                    spec.idle_rpm,
                    spec.redline_rpm,
                );

                // Micro-telemetry line
                ui.horizontal(|ui| {
                    let c_gas = ExhaustWaveguide::speed_of_sound_for_heat_and_cycle(
                        self.telemetry.exhaust_heat,
                        spec.fuel_cycle,
                    ) * self.params.material.thermal_c_scale();
                    let pedal_tag = if spec.fuel_cycle.is_diesel() {
                        "Fuel"
                    } else {
                        "Thr"
                    };
                    ui.label(
                        egui::RichText::new(format!(
                            "{pedal_tag} {:3.0}% · EGT {:.0}°C · {:.0} Nm / {:.0} hp · c={c_gas:.0}",
                            self.telemetry.throttle * 100.0,
                            self.telemetry.egt_c,
                            self.telemetry.torque_nm.max(0.0),
                            self.telemetry.power_hp.max(0.0),
                        ))
                        .monospace()
                        .size(9.2)
                        .color(TEXT_MUTED),
                    );
                });

                // 4. Optional Boost Gauge Bar
                if self.params.induction != InductionType::NaturallyAspirated {
                    ui.add_space(3.0);
                    self.draw_boost_bar(ui);
                }

                ui.add_space(5.0);

                // 5. Ignition [K] + Start/Crank [I] + Hold Rev (Space)
                ui.horizontal(|ui| {
                    let half_w = ((ui.available_width() - 6.0) * 0.5).max(110.0);
                    let (ign_label, ign_fill) = if self.params.ignition_on {
                        ("IGN: ON [K]", egui::Color32::from_rgb(28, 134, 78))
                    } else {
                        ("IGN: OFF [K]", egui::Color32::from_rgb(164, 46, 46))
                    };
                    if ui
                        .add(
                            egui::Button::new(
                                egui::RichText::new(ign_label)
                                    .strong()
                                    .size(11.5)
                                    .color(egui::Color32::WHITE),
                            )
                            .fill(ign_fill)
                            .min_size(egui::vec2(half_w, 28.0)),
                        )
                        .on_hover_text(
                            "Toggle Ignition ON / OFF (key: K). OFF cuts fuel/spark and spins down against compression to 0 RPM; ON cranks & starts.",
                        )
                        .clicked()
                    {
                        self.params.ignition_on = !self.params.ignition_on;
                        if self.params.ignition_on {
                            self.params.throttle_pedal = 0.0;
                        }
                    }

                    let (crank_label, crank_fill) = if self.telemetry.is_cranking {
                        (
                            if self.params.ignition_on {
                                "CRANKING..."
                            } else {
                                "DRY CRANK..."
                            },
                            egui::Color32::from_rgb(206, 136, 26),
                        )
                    } else if self.params.ignition_on {
                        ("START [I]", egui::Color32::from_rgb(38, 78, 118))
                    } else {
                        ("HOLD CRANK [I]", egui::Color32::from_rgb(68, 84, 108))
                    };
                    let crank_btn = ui
                        .add(
                            egui::Button::new(
                                egui::RichText::new(crank_label)
                                    .strong()
                                    .size(11.5)
                                    .color(egui::Color32::WHITE),
                            )
                            .fill(crank_fill)
                            .min_size(egui::vec2(half_w, 28.0))
                            .sense(egui::Sense::click_and_drag()),
                        )
                        .on_hover_text(
                            "Ignition ON: tap [I] to cold-start crank & fire. Ignition OFF: hold [I] to dry-crank against live 0D compression.",
                        );
                    if self.params.ignition_on {
                        self.params.hold_crank = false;
                        if crank_btn.clicked() || i_pressed {
                            self.params.throttle_pedal = 0.0;
                            self.params.ignition_start_seq =
                                self.params.ignition_start_seq.wrapping_add(1);
                        }
                    } else {
                        self.params.hold_crank = crank_btn.is_pointer_button_down_on() || i_held;
                    }
                });

                ui.add_space(3.0);
                let rev_active = self.params.hold_to_rev && self.params.ignition_on;
                let rev_fill = if rev_active {
                    egui::Color32::from_rgb(228, 86, 34)
                } else {
                    egui::Color32::from_rgb(44, 52, 66)
                };
                let rev_w = ui.available_width().max(160.0);
                let rev_btn = ui.add(
                    egui::Button::new(
                        egui::RichText::new("HOLD REV  (Space)")
                            .strong()
                            .size(12.0)
                            .color(egui::Color32::WHITE),
                    )
                    .fill(rev_fill)
                    .min_size(egui::vec2(rev_w, 30.0))
                    .sense(egui::Sense::click_and_drag()),
                );
                self.params.hold_to_rev = rev_btn.is_pointer_button_down_on() || space_held;

                ui.add_space(4.0);

                // 6. Compact Target RPM & Analogue Pedal Sliders
                egui::Grid::new("cockpit_sliders_grid")
                    .num_columns(2)
                    .spacing([6.0, 4.0])
                    .show(ui, |ui| {
                        sublabel(ui, "Target");
                        ui.add(
                            egui::Slider::new(
                                &mut self.params.target_rpm,
                                spec.idle_rpm..=spec.redline_rpm,
                            )
                            .step_by(10.0)
                            .suffix(" RPM"),
                        );
                        ui.end_row();

                        sublabel(ui, "Pedal");
                        ui.horizontal(|ui| {
                            let mut pedal_pct = self.params.throttle_pedal * 100.0;
                            if ui
                                .add(
                                    egui::Slider::new(&mut pedal_pct, 0.0..=100.0)
                                        .step_by(1.0)
                                        .suffix("%"),
                                )
                                .changed()
                            {
                                self.params.throttle_pedal = (pedal_pct / 100.0).clamp(0.0, 1.0);
                            }
                            if ui
                                .small_button("0%")
                                .on_hover_text("Release analogue throttle pedal (Esc / ↑↓ ±5%)")
                                .clicked()
                            {
                                self.params.throttle_pedal = 0.0;
                            }
                        });
                        ui.end_row();
                    });

                ui.add_space(4.0);

                // 7. Load Mode Selector + Inline Shift Paddles / Dyno Pull Trigger
                let prev_load = self.params.load_mode;
                ui.horizontal(|ui| {
                    let seg_w = ((ui.available_width() - 24.0) / 5.0).max(52.0);
                    for (mode, lbl) in [
                        (LoadMode::Neutral, "Neutral"),
                        (LoadMode::SixSpeedPull, "Gear"),
                        (LoadMode::DynoHold, "Dyno"),
                        (LoadMode::DynoPull, "Pull"),
                        (LoadMode::SimBridge, "Sim"),
                    ] {
                        let selected = self.params.load_mode == mode;
                        if ui
                            .add_sized(
                                [seg_w, 22.0],
                                egui::SelectableLabel::new(
                                    selected,
                                    egui::RichText::new(lbl).size(10.0),
                                ),
                            )
                            .clicked()
                        {
                            self.params.load_mode = mode;
                            if mode == LoadMode::SimBridge && self.sim_bridge.is_none() {
                                self.start_sim_bridge();
                            } else if mode != LoadMode::SimBridge && self.sim_bridge.is_some() {
                                self.stop_sim_bridge();
                            }
                        }
                    }
                });
                let dyno_min_check = spec.idle_rpm + 0.25 * (spec.redline_rpm - spec.idle_rpm);
                if prev_load != LoadMode::DynoHold
                    && self.params.load_mode == LoadMode::DynoHold
                    && self.params.target_rpm < dyno_min_check
                {
                    self.params.target_rpm =
                        (spec.idle_rpm + 0.55 * (spec.redline_rpm - spec.idle_rpm)).round();
                }

                if self.params.load_mode == LoadMode::DynoPull {
                    ui.add_space(3.0);
                    let pulling = self.telemetry.dyno_pull_active;
                    let pull_w = ui.available_width().max(160.0);
                    let (pull_lbl, pull_fill) = if pulling {
                        (
                            "● SWEEPING WOT DYNO PULL...",
                            egui::Color32::from_rgb(206, 96, 24),
                        )
                    } else {
                        (
                            "▶ RUN AUTOMATED DYNO PULL [P]",
                            egui::Color32::from_rgb(32, 128, 84),
                        )
                    };
                    if ui
                        .add(
                            egui::Button::new(
                                egui::RichText::new(pull_lbl)
                                    .strong()
                                    .size(11.0)
                                    .color(egui::Color32::WHITE),
                            )
                            .fill(pull_fill)
                            .min_size(egui::vec2(pull_w, 25.0)),
                        )
                        .on_hover_text(
                            "Automated 5.2 s WOT sweep from low RPM to redline — plots live Torque/HP in Dyno Chart and fills Campbell Order Waterfall! (key: P)",
                        )
                        .clicked()
                    {
                        self.trigger_dyno_pull_ui();
                        if !matches!(
                            self.spectrum_view,
                            SpectrumViewMode::Dyno | SpectrumViewMode::Campbell
                        ) {
                            self.spectrum_view = SpectrumViewMode::Dyno;
                        }
                    }
                }

                if self.params.load_mode == LoadMode::SixSpeedPull {
                    ui.add_space(3.0);
                    ui.horizontal(|ui| {
                        let half_w = ((ui.available_width() - 6.0) * 0.5).max(110.0);
                        if ui
                            .add(
                                egui::Button::new(
                                    egui::RichText::new("◀ Downshift [D]").strong().size(11.0),
                                )
                                .min_size(egui::vec2(half_w, 24.0)),
                            )
                            .clicked()
                        {
                            self.params.downshift_seq =
                                self.params.downshift_seq.wrapping_add(1);
                        }
                        if ui
                            .add(
                                egui::Button::new(
                                    egui::RichText::new("Upshift [U] ▶").strong().size(11.0),
                                )
                                .min_size(egui::vec2(half_w, 24.0)),
                            )
                            .clicked()
                        {
                            self.params.upshift_seq = self.params.upshift_seq.wrapping_add(1);
                        }
                    });
                }

                let load_hint = match self.params.load_mode {
                    LoadMode::Neutral => "Free-rev neutral blip",
                    LoadMode::SixSpeedPull => {
                        if self.params.manual_shift_only {
                            "LOCKED: Manual [U]/[D] shifts only (holds gear to limiter)"
                        } else {
                            match self.params.gearbox {
                                GearboxType::Dct => {
                                    "Space: 78 ms flat-shift 1→7 · [D]: M-DCT blip + crackle"
                                }
                                GearboxType::Manual => {
                                    "Space: clutch-lift 1→6 · [D]: heel-toe rev-match"
                                }
                                GearboxType::Auto => {
                                    "Space: converter 1→6 · [D]: hydraulic downshift"
                                }
                            }
                        }
                    }
                    LoadMode::DynoHold => "Dyno brake pins 100% WOT load at Target RPM",
                    LoadMode::DynoPull => {
                        "Automated 100% WOT sweep -> live Torque/HP & Campbell map [P]"
                    }
                    LoadMode::SimBridge => {
                        if self.sim_bridge_snapshot.connected {
                            "LIVE UDP Sim Telemetry (BeamNG OutGauge / JSON) driving engine"
                        } else {
                            "Waiting for UDP telemetry on port (configure in Studio tab)"
                        }
                    }
                };
                ui.label(
                    egui::RichText::new(load_hint)
                        .monospace()
                        .size(9.2)
                        .color(TEXT_DIM),
                );
            });
    }

    /// Clean 4-tab navigation strip with active cyan underline and live indicator dots.
    pub(super) fn draw_tab_bar(&mut self, ui: &mut egui::Ui) {
        let any_fault = self
            .params
            .cyl_faults
            .iter()
            .take(self.params.active_spec().num_cylinders.min(12))
            .any(|&f| f != CylinderFault::Healthy);
        let custom_active = self.params.engine_mode == EngineMode::Custom;
        let studio_active = self.wav_recorder.is_some() || self.telemetry.flyby_active;

        let tabs = [
            (
                ControlTab::Engine,
                if any_fault { Some(ACCENT_AMBER) } else { None },
            ),
            (ControlTab::Exhaust, None),
            (
                ControlTab::Custom,
                if custom_active {
                    Some(ACCENT_AMBER)
                } else {
                    None
                },
            ),
            (
                ControlTab::Studio,
                if studio_active {
                    Some(ACCENT_RED)
                } else {
                    None
                },
            ),
        ];

        ui.horizontal(|ui| {
            let tab_w = ((ui.available_width() - 18.0) / 4.0).max(66.0);
            for (tab, dot_col) in tabs {
                let selected = self.active_tab == tab;
                let (rect, resp) =
                    ui.allocate_exact_size(egui::vec2(tab_w, 28.0), egui::Sense::click());
                let fill = if selected {
                    egui::Color32::from_rgb(26, 40, 56)
                } else if resp.hovered() {
                    egui::Color32::from_rgb(24, 30, 40)
                } else {
                    BG_CARD_ALT
                };
                let stroke = if selected {
                    egui::Stroke::new(1.0_f32, ACCENT_CYAN.linear_multiply(0.7))
                } else {
                    egui::Stroke::new(1.0_f32, BORDER_SUBTLE)
                };
                let painter = ui.painter_at(rect);
                painter.rect_filled(rect, 5.0, fill);
                painter.rect_stroke(rect, 5.0, stroke);
                if selected {
                    painter.line_segment(
                        [
                            egui::pos2(rect.left() + 6.0, rect.bottom() - 1.5),
                            egui::pos2(rect.right() - 6.0, rect.bottom() - 1.5),
                        ],
                        egui::Stroke::new(2.0_f32, ACCENT_CYAN),
                    );
                }
                painter.text(
                    rect.center(),
                    egui::Align2::CENTER_CENTER,
                    tab.label(),
                    egui::FontId::proportional(11.5),
                    if selected {
                        egui::Color32::WHITE
                    } else {
                        TEXT_MUTED
                    },
                );
                if let Some(dc) = dot_col {
                    painter.circle_filled(
                        egui::pos2(rect.right() - 7.0, rect.top() + 7.0),
                        3.0,
                        dc,
                    );
                }
                if resp.clicked() {
                    self.active_tab = tab;
                }
            }
        });
    }
}
