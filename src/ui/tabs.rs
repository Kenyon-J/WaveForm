//! Left-console configuration tabs: `Engine`, `Exhaust`, `Custom`, and `Studio`.

use eframe::egui;

use crate::audio::EnvironmentPreset;
use crate::engine::{
    compute_acoustic_tuning_advice, CustomBlueprint, CustomCrankSchedule, CustomLayout,
    CylinderFault, EngineMode, FuelCycle, GearboxType, InductionType, IntakeType,
};
use crate::presets::{
    default_presets_dir, default_recordings_dir, delete_preset_file, load_preset_from_path,
    save_preset_to_dir,
};
use crate::waveguide::{CrossoverType, ExhaustMaterial, HeaderPreset, MicPosition, MufflerType};

use super::theme::*;
use super::ExhaustApp;

impl ExhaustApp {
    pub(super) fn draw_engine_tab(&mut self, ui: &mut egui::Ui) {
        let spec = self.params.active_spec();

        // 1. Categorised Engine Browser Card
        let show_clone = self.params.engine_mode != EngineMode::Custom;
        let mut clone_clicked = false;
        section_card(
            ui,
            "ENGINE CATALOGUE",
            ACCENT_CYAN,
            |ui| {
                if show_clone
                    && ui
                        .small_button("Clone → Custom")
                        .on_hover_text(
                            "Copies this factory engine's exact bore, stroke, crank & cams into the editable Custom Engine Builder",
                        )
                        .clicked()
                {
                    clone_clicked = true;
                }
            },
            |ui| {
                // Category filter chips
                ui.horizontal_wrapped(|ui| {
                    for cat in [
                        EngineCategory::All,
                        EngineCategory::BikeRotary,
                        EngineCategory::Inline,
                        EngineCategory::V6Boxer,
                        EngineCategory::V8,
                        EngineCategory::V10V12,
                    ] {
                        ui.selectable_value(&mut self.engine_category, cat, cat.label());
                    }
                });
                ui.add_space(4.0);

                // Clean 2-column engine grid
                let col_w = ((ui.available_width() - 8.0) * 0.5).max(120.0);
                let mut chosen = self.params.engine_mode;
                let filtered: Vec<EngineMode> = ALL_ENGINES
                    .iter()
                    .copied()
                    .filter(|&m| self.engine_category.matches(m))
                    .collect();

                egui::Grid::new("engine_catalogue_grid")
                    .num_columns(2)
                    .spacing([6.0, 4.0])
                    .show(ui, |ui| {
                        for chunk in filtered.chunks(2) {
                            for &mode in chunk {
                                let selected = chosen == mode;
                                if ui
                                    .add_sized(
                                        [col_w, 22.0],
                                        egui::SelectableLabel::new(
                                            selected,
                                            egui::RichText::new(mode.short_label()).size(11.0),
                                        ),
                                    )
                                    .clicked()
                                {
                                    chosen = mode;
                                }
                            }
                            ui.end_row();
                        }
                    });

                if chosen != self.params.engine_mode {
                    self.select_engine_mode(chosen);
                    if chosen == EngineMode::Custom {
                        self.active_tab = ControlTab::Custom;
                    }
                }

                // Spec summary strip
                ui.add_space(5.0);
                let active_spec = self.params.active_spec();
                let desc_str = if self.params.engine_mode == EngineMode::Custom {
                    self.params.custom_engine.description_line()
                } else {
                    self.params.engine_mode.description_line().to_string()
                };
                let mass_str = if active_spec.curb_mass_kg >= 5_000.0 {
                    format!("{:.1}t", active_spec.curb_mass_kg / 1000.0)
                } else {
                    format!("{:.0}kg", active_spec.curb_mass_kg)
                };
                egui::Frame::none()
                    .fill(BG_CARD_ALT)
                    .stroke(egui::Stroke::new(1.0_f32, BORDER_SUBTLE))
                    .rounding(egui::Rounding::same(4.0))
                    .inner_margin(egui::Margin::symmetric(7.0, 5.0))
                    .show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.label(
                            egui::RichText::new(desc_str)
                                .monospace()
                                .size(9.5)
                                .color(TEXT_MUTED),
                        );
                        ui.label(
                            egui::RichText::new(format!(
                                "Bore×Stroke {:.1}×{:.1}mm  ·  {mass_str} / {:.0} Nm  ·  Ø{:.0}/{:.0}mm",
                                active_spec.bore_mm,
                                active_spec.stroke_mm,
                                active_spec.peak_torque_nm,
                                active_spec.primary_dia_mm,
                                active_spec.main_pipe_dia_mm,
                            ))
                            .monospace()
                            .size(9.2)
                            .color(TEXT_DIM),
                        );
                    });
            },
        );
        if clone_clicked {
            self.params.clone_current_to_custom();
            self.active_tab = ControlTab::Custom;
        }

        ui.add_space(6.0);

        // 2. Forced Induction & Intake Swap Card
        section_card(
            ui,
            "INDUCTION & INTAKE SWAP",
            ACCENT_AMBER,
            |_| {},
            |ui| {
                sublabel(ui, "Forced Induction");
                ui.horizontal_wrapped(|ui| {
                    for ind in [
                        InductionType::NaturallyAspirated,
                        InductionType::SingleTurbo,
                        InductionType::TwinTurbo,
                        InductionType::Supercharger,
                    ] {
                        ui.selectable_value(&mut self.params.induction, ind, ind.short_label());
                    }
                });

                ui.add_space(5.0);
                sublabel(ui, "Intake & Throttle Architecture");
                ui.horizontal_wrapped(|ui| {
                    for intake in [
                        IntakeType::StockAirbox,
                        IntakeType::ConeFilter,
                        IntakeType::ColdAirIntake,
                        IntakeType::ItbCarbonPlenum,
                        IntakeType::OpenItbs,
                    ] {
                        ui.selectable_value(
                            &mut self.params.intake_type,
                            intake,
                            intake.short_label(),
                        );
                    }
                });
            },
        );

        ui.add_space(6.0);

        // 3. Drivetrain & Electronic Assists Card
        section_card(
            ui,
            "DRIVETRAIN & ASSISTS",
            ACCENT_GREEN,
            |_| {},
            |ui| {
                sublabel(ui, "Transmission (used in Gear Pull)");
                ui.horizontal(|ui| {
                    ui.selectable_value(
                        &mut self.params.gearbox,
                        GearboxType::Manual,
                        "Manual (6MT)",
                    );
                    ui.selectable_value(&mut self.params.gearbox, GearboxType::Dct, "DCT (7-Spd)");
                    ui.selectable_value(&mut self.params.gearbox, GearboxType::Auto, "Auto (AT)");
                });
                ui.add_space(3.0);
                ui.checkbox(
                    &mut self.params.manual_shift_only,
                    "Manual Shift Only (Lock Gearbox)",
                );
                ui.checkbox(
                    &mut self.params.straight_cut_gearbox,
                    "Straight-Cut Gearbox Whine & Dry-Clutch",
                )
                .on_hover_text(
                    "Adds gear-ratio-locked motorsport/truck spur-gear whine (drive & overrun) plus neutral flywheel chatter",
                );
                ui.checkbox(
                    &mut self.params.launch_control_enabled,
                    "2-Step Launch Control / Anti-Lag [L]",
                )
                .on_hover_text(
                    "Holds launch RPM with retarded-ignition spark-cut bangs & builds standstill boost on turbos (key: L)",
                );
                if spec.fuel_cycle.is_diesel() {
                    ui.checkbox(
                        &mut self.params.jake_brake_enabled,
                        "Jacobs Compression Brake — Jake Brake [J]",
                    )
                    .on_hover_text(
                        "Opens diesel exhaust valves near Compression TDC on overrun for thunderous braking",
                    );
                }

                ui.add_space(6.0);
                let eng_temp_c = 10.0 + 88.0 * self.telemetry.exhaust_heat.clamp(0.0, 1.0);
                let temp_col = if eng_temp_c < 35.0 {
                    ACCENT_CYAN
                } else if eng_temp_c < 75.0 {
                    ACCENT_AMBER
                } else {
                    egui::Color32::from_rgb(255, 118, 72)
                };
                ui.horizontal(|ui| {
                    sublabel(ui, "Engine Temp");
                    ui.label(
                        egui::RichText::new(format!("{eng_temp_c:.0}°C"))
                            .monospace()
                            .strong()
                            .size(10.5)
                            .color(temp_col),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui
                            .small_button("Hot (92°C)")
                            .on_hover_text(
                                "Heat-soak engine & exhaust: short Arrhenius delay, warm pipe speed of sound c(T), crisp overrun pops",
                            )
                            .clicked()
                        {
                            self.params.temp_override_target = 0.93;
                            self.params.temp_override_seq =
                                self.params.temp_override_seq.wrapping_add(1);
                        }
                        if ui
                            .small_button("Cold Soak (14°C)")
                            .on_hover_text(
                                "Cold-soak block & exhaust: long Arrhenius ignition delay, crisper cold diesel clatter & piston slap",
                            )
                            .clicked()
                        {
                            self.params.temp_override_target = 0.04;
                            self.params.temp_override_seq =
                                self.params.temp_override_seq.wrapping_add(1);
                        }
                    });
                });
            },
        );

        ui.add_space(6.0);

        // 4. Cylinder Fault Diagnostics Card
        let n_cyl = spec.num_cylinders.min(12);
        let fault_count = self.params.cyl_faults[..n_cyl]
            .iter()
            .filter(|&&f| f != CylinderFault::Healthy)
            .count();
        let mut fix_all_clicked = false;
        section_card(
            ui,
            "CYLINDER DIAGNOSTICS",
            if fault_count > 0 {
                ACCENT_RED
            } else {
                TEXT_MUTED
            },
            |ui| {
                if fault_count > 0 {
                    if ui.small_button("Fix All").clicked() {
                        fix_all_clicked = true;
                    }
                    status_pill(
                        ui,
                        &format!("{fault_count} FAULT"),
                        ACCENT_RED,
                        egui::Color32::from_rgb(56, 20, 22),
                    );
                }
            },
            |ui| {
                egui::CollapsingHeader::new("Individual Coil / Compression Faults")
                    .default_open(fault_count > 0)
                    .show(ui, |ui| {
                        ui.horizontal_wrapped(|ui| {
                            for (c_idx, fault_slot) in
                                self.params.cyl_faults.iter_mut().enumerate().take(n_cyl)
                            {
                                let fault = *fault_slot;
                                let (tag, bg) = match fault {
                                    CylinderFault::Healthy => (
                                        format!("C{}", c_idx + 1),
                                        egui::Color32::from_rgb(32, 92, 62),
                                    ),
                                    CylinderFault::NoSpark => (
                                        format!("C{}!", c_idx + 1),
                                        egui::Color32::from_rgb(186, 122, 26),
                                    ),
                                    CylinderFault::LowCompression => (
                                        format!("C{}X", c_idx + 1),
                                        egui::Color32::from_rgb(174, 42, 42),
                                    ),
                                };
                                if ui
                                    .add(
                                        egui::Button::new(
                                            egui::RichText::new(tag)
                                                .monospace()
                                                .strong()
                                                .size(10.5)
                                                .color(egui::Color32::WHITE),
                                        )
                                        .fill(bg)
                                        .min_size(egui::vec2(35.0, 22.0)),
                                    )
                                    .on_hover_text(
                                        "Click to cycle: Green = Healthy -> Amber (!) = Pull Coil/Injector -> Red (X) = Dead Compression (try HOLD CRANK [I])",
                                    )
                                    .clicked()
                                {
                                    *fault_slot = fault.cycle_next();
                                }
                            }
                        });
                    });
            },
        );
        if fix_all_clicked {
            self.params.cyl_faults = [CylinderFault::Healthy; crate::engine::MAX_CYLINDERS];
        }
    }

    pub(super) fn draw_exhaust_tab(&mut self, ui: &mut egui::Ui) {
        let spec = self.params.active_spec();

        // 1. Manifold, Crossover & Metallurgy Card
        section_card(
            ui,
            "MANIFOLD, CROSSOVER & METALLURGY",
            ACCENT_CYAN,
            |_| {},
            |ui| {
                sublabel(ui, "Header Collector Topology");
                ui.horizontal(|ui| {
                    ui.selectable_value(
                        &mut self.params.header_preset,
                        HeaderPreset::EqualLength,
                        "4-1 EL",
                    )
                    .on_hover_text(
                        "Equal-Length N-into-1 tubular header — peak high-RPM scavenging & clean harmonic scream",
                    );
                    ui.selectable_value(
                        &mut self.params.header_preset,
                        HeaderPreset::TriY,
                        "4-2-1 Tri-Y",
                    )
                    .on_hover_text(
                        "Paired Tri-Y collector — staggered outer/inner pairs broaden mid-range torque & twin-harmonic bark",
                    );
                    ui.selectable_value(
                        &mut self.params.header_preset,
                        HeaderPreset::UnequalLength,
                        "UEL",
                    )
                    .on_hover_text(
                        "Unequal-Length asymmetric crossover — deep off-beat boxer / V8 sub-harmonic rumble",
                    );
                });

                ui.add_space(6.0);
                if spec.single_midpipe {
                    let (title, detail) = match self.params.engine_mode {
                        EngineMode::Custom => (
                            "Crossover Section (Custom Single Collector)",
                            "Merged Header Collector → Single Main Midpipe → Dual Tips",
                        ),
                        EngineMode::Mazda13bRotary => (
                            "Crossover Section (2-Rotor Twin-Turbo)",
                            "Dual Peripheral Ports → Twin-Turbo → Single 3\" Downpipe",
                        ),
                        EngineMode::ToyotaGrYarisI3 => (
                            "Crossover Section (3-into-1 Inline-3)",
                            "3-into-1 Single Turbo Collector → Single Midpipe → Dual Tips",
                        ),
                        EngineMode::Inline4S2000 => (
                            "Crossover Section (Single-Pipe Inline-4)",
                            "4-2-1 Tri-Y Collector → Single Main Midpipe → Dual Tips",
                        ),
                        EngineMode::VwTdiPdI4 => (
                            "Crossover Section (1.9 TDI VNT Turbo)",
                            "4-into-1 Cast Log Manifold → VNT Turbo → Single Downpipe",
                        ),
                        EngineMode::SubaruEj257 => (
                            "Crossover Section (Boxer-4 Turbo Up-Pipe)",
                            "1-3 / 2-4 Crossover → Single Turbo Up-Pipe → 3\" Cannon",
                        ),
                        EngineMode::AudiInline5 => (
                            "Crossover Section (5-into-1 Inline-5)",
                            "5-into-1 Single Turbo Collector → Single 3\" Downpipe",
                        ),
                        EngineMode::NissanVq37Vhr => (
                            "Crossover Section (VQ37 Y-Pipe)",
                            "Dual 3-into-1 Headers → Y-Pipe → High-Velocity Midpipe",
                        ),
                        EngineMode::BmwM57I6 => (
                            "Crossover Section (Single-Downpipe I6 Diesel)",
                            "6-into-1 VGT Turbo → Single Downpipe/Midpipe → Dual Tips",
                        ),
                        EngineMode::Cummins6btI6 => (
                            "Crossover Section (6BT 4\" Single Downpipe)",
                            "Divided 3+3 Cast Manifold → Holset HX35 → 4\" Straight Pipe",
                        ),
                        EngineMode::ScaniaDc16V8 => (
                            "Crossover Section (Scania V8 Single-Turbo Stack)",
                            "UEL Cross-Bank 4+4 (1-5-4-2-6-3-7-8) → Single VGT → 5\" Pipe",
                        ),
                        _ => (
                            "Crossover Section (Single-Downpipe Inline-6)",
                            "Twin-Scroll 3+3 → Single Downpipe/Midpipe → Dual Tips",
                        ),
                    };
                    sublabel(ui, title);
                    ui.label(
                        egui::RichText::new(detail)
                            .monospace()
                            .size(9.5)
                            .color(egui::Color32::from_rgb(138, 178, 210)),
                    );
                } else {
                    sublabel(ui, "Crossover Section");
                    ui.horizontal(|ui| {
                        ui.selectable_value(
                            &mut self.params.crossover,
                            CrossoverType::HPipe,
                            "H-Pipe",
                        );
                        ui.selectable_value(
                            &mut self.params.crossover,
                            CrossoverType::XPipe,
                            "X-Pipe",
                        );
                        ui.selectable_value(
                            &mut self.params.crossover,
                            CrossoverType::TrueDual,
                            "True Dual",
                        );
                    });
                }

                ui.add_space(6.0);
                sublabel(ui, "Exhaust Material");
                ui.horizontal_wrapped(|ui| {
                    ui.selectable_value(
                        &mut self.params.material,
                        ExhaustMaterial::MildSteel,
                        "Mild Steel",
                    );
                    ui.selectable_value(
                        &mut self.params.material,
                        ExhaustMaterial::Stainless304,
                        "Stainless",
                    );
                    ui.selectable_value(
                        &mut self.params.material,
                        ExhaustMaterial::Titanium,
                        "Titanium",
                    );
                    ui.selectable_value(
                        &mut self.params.material,
                        ExhaustMaterial::Inconel,
                        "Inconel",
                    );
                });
            },
        );

        ui.add_space(6.0);

        // 2. Rear Silencer & Acoustic Hardware Card
        let valved_open =
            self.params.muffler == MufflerType::Valved && self.telemetry.exhaust_valve_open > 0.5;
        let show_valve = self.params.muffler == MufflerType::Valved;
        section_card(
            ui,
            "REAR SILENCER & ACOUSTIC HARDWARE",
            ACCENT_AMBER,
            |ui| {
                if show_valve {
                    if valved_open {
                        status_pill(
                            ui,
                            "VALVE OPEN",
                            ACCENT_AMBER,
                            egui::Color32::from_rgb(58, 34, 16),
                        );
                    } else {
                        status_pill(
                            ui,
                            "VALVE SHUT",
                            ACCENT_CYAN,
                            egui::Color32::from_rgb(18, 42, 58),
                        );
                    }
                }
            },
            |ui| {
                sublabel(ui, "Rear Silencer");
                ui.horizontal(|ui| {
                    ui.selectable_value(
                        &mut self.params.muffler,
                        MufflerType::StraightPipe,
                        "Straight",
                    );
                    ui.selectable_value(&mut self.params.muffler, MufflerType::Sport, "Sport");
                    ui.selectable_value(
                        &mut self.params.muffler,
                        MufflerType::Touring,
                        "Touring",
                    );
                    ui.selectable_value(&mut self.params.muffler, MufflerType::Valved, "Valved")
                        .on_hover_text(
                            "Active butterfly bypass: quiet Touring at cruise, opens to Straight-Through above ~38% RPM or >58% throttle",
                        );
                });

                ui.add_space(6.0);
                ui.checkbox(
                    &mut self.params.cat_enabled,
                    "Catalytic Converter (Honeycomb)",
                );
                let fj = self.telemetry.j_pipe_cancel_hz;
                let j_len = self.telemetry.j_stub_length_m;
                ui.checkbox(
                    &mut self.params.resonator_enabled,
                    format!("Quarter-Wave J-Pipe (~{fj:.0} Hz · {j_len:.2} m)"),
                )
                .on_hover_text(
                    "Closed-end λ/4 Helmholtz side-branch that cancels cabin drone at f = c/(4L). Tip: click any 55–380 Hz drone peak on the live FFT!",
                );
                if self.params.resonator_enabled {
                    ui.indent("j_pipe_tuner_indent", |ui| {
                        let mut hz_val = if self.params.j_pipe_target_hz > 10.0 {
                            self.params.j_pipe_target_hz
                        } else {
                            fj.clamp(55.0, 380.0)
                        };
                        if ui
                            .add(
                                egui::Slider::new(&mut hz_val, 55.0..=380.0)
                                    .fixed_decimals(0)
                                    .suffix(" Hz")
                                    .text("Notch"),
                            )
                            .changed()
                        {
                            self.params.j_pipe_target_hz = hz_val;
                        }
                        ui.horizontal(|ui| {
                            if ui
                                .small_button("🎯 Tune to Peak")
                                .on_hover_text(
                                    "Locks J-Pipe stub length to cancel the strongest live FFT peak in the 55–380 Hz drone band",
                                )
                                .clicked()
                            {
                                let sr = self.telemetry.output_sample_rate.max(8_000) as f32;
                                let bin_hz = sr / (FFT_SIZE as f32);
                                let mut best_db = -120.0f32;
                                let mut best_f = 0.0f32;
                                for (k, &db) in self
                                    .spectrum_db
                                    .iter()
                                    .enumerate()
                                    .take(FFT_SIZE / 2)
                                    .skip(1)
                                {
                                    let f = k as f32 * bin_hz;
                                    if (55.0..=380.0).contains(&f) && db > best_db {
                                        best_db = db;
                                        best_f = f;
                                    }
                                }
                                if best_f >= 55.0 {
                                    self.params.j_pipe_target_hz = best_f.clamp(55.0, 380.0);
                                }
                            }
                            if self.params.j_pipe_target_hz > 10.0
                                && ui
                                    .small_button("Reset 0.85 m")
                                    .on_hover_text("Return to factory default 0.85 m J-stub")
                                    .clicked()
                            {
                                self.params.j_pipe_target_hz = 0.0;
                            }
                        });
                    });
                }
                ui.checkbox(
                    &mut self.params.intake_plenum_enabled,
                    "Intake Plenum Bark (Helmholtz)",
                );
                if matches!(
                    self.params.induction,
                    InductionType::SingleTurbo | InductionType::TwinTurbo
                ) {
                    ui.checkbox(
                        &mut self.params.screamer_pipe_enabled,
                        "External Wastegate (Screamer Pipe)",
                    )
                    .on_hover_text(
                        "Vents pre-turbine collector pulses into an unsilenced open dump pipe once boost hits target",
                    );
                }
            },
        );

        ui.add_space(6.0);

        // 2b. Camshaft Timing & Overlap Card (poppet-valve engines)
        if spec.fuel_cycle.has_poppet_valves() {
            let cam_modified = self.params.cam_duration_offset_deg.abs() > 0.1
                || self.params.cam_lsa_offset_deg.abs() > 0.1;
            let hd = 0.5 * (self.params.cam_duration_offset_deg as f64);
            let lsa_off = self.params.cam_lsa_offset_deg as f64;
            let eff_evo = (spec.evo_deg - hd - lsa_off).clamp(70.0, 175.0);
            let eff_evc = (spec.evc_deg + hd - lsa_off).clamp(350.0, 445.0);
            let eff_ivo = (spec.ivo_deg - hd + lsa_off).clamp(275.0, 370.0);
            let eff_ivc = (spec.ivc_deg + hd + lsa_off).clamp(545.0, 665.0);
            let in_dur = (eff_ivc - eff_ivo).max(160.0);
            let ex_dur = (eff_evc - eff_evo).max(160.0);
            let overlap = (eff_evc - eff_ivo).max(0.0);
            let icl = 0.5 * (eff_ivo + eff_ivc) - 360.0;
            let ecl = 360.0 - 0.5 * (eff_evo + eff_evc);
            let lsa_deg = 0.5 * (icl + ecl);

            section_card(
                ui,
                "CAMSHAFT TIMING & OVERLAP",
                ACCENT_GREEN,
                |ui| {
                    if cam_modified {
                        status_pill(
                            ui,
                            &format!("{overlap:.0}° OVLP"),
                            ACCENT_AMBER,
                            egui::Color32::from_rgb(56, 36, 16),
                        );
                    }
                },
                |ui| {
                    ui.horizontal_wrapped(|ui| {
                        for (lbl, dur, lsa) in [
                            ("Stock", 0.0_f32, 0.0_f32),
                            ("Street", 10.0, -1.5),
                            ("Stage 2", 20.0, -3.5),
                            ("Race Chop", 32.0, -6.5),
                        ] {
                            let active = (self.params.cam_duration_offset_deg - dur).abs() < 0.6
                                && (self.params.cam_lsa_offset_deg - lsa).abs() < 0.4;
                            if ui.selectable_label(active, lbl).clicked() {
                                self.params.cam_duration_offset_deg = dur;
                                self.params.cam_lsa_offset_deg = lsa;
                            }
                        }
                    });
                    ui.add_space(4.0);
                    sublabel(ui, "Cam Duration Offset (CA°)");
                    ui.add(
                        egui::Slider::new(&mut self.params.cam_duration_offset_deg, -16.0..=36.0)
                            .fixed_decimals(0)
                            .suffix("°"),
                    )
                    .on_hover_text(
                        "Longer duration trades low-RPM torque for stronger high-RPM breathing and sharper exhaust blowdown",
                    );
                    sublabel(ui, "Lobe Separation Angle (LSA Offset)");
                    ui.add(
                        egui::Slider::new(&mut self.params.cam_lsa_offset_deg, -8.0..=8.0)
                            .fixed_decimals(1)
                            .suffix("°"),
                    )
                    .on_hover_text(
                        "Tighter (negative) LSA increases valve overlap -> choppy hot-cam idle lope & header scavenging; wider (positive) LSA smooths idle & suits turbos",
                    );
                    ui.add_space(2.0);
                    ui.label(
                        egui::RichText::new(format!(
                            "IN {in_dur:.0}° · EX {ex_dur:.0}° · OVLP {overlap:.0}° · LSA {lsa_deg:.1}°"
                        ))
                        .monospace()
                        .size(9.5)
                        .color(ACCENT_CYAN),
                    );
                },
            );
            ui.add_space(6.0);
        }

        // 3. 1D Waveguide Pipe Geometry Card
        let has_merge = self.params.engine_mode != EngineMode::AudiInline5
            && (spec.single_midpipe || self.params.crossover != CrossoverType::TrueDual);
        section_card(
            ui,
            "1D WAVEGUIDE PIPE GEOMETRY",
            ACCENT_VIOLET,
            |_| {},
            |ui| {
                sublabel(ui, "Intake Runner Length (1D Ram-Wave Pipe)");
                ui.add(
                    egui::Slider::new(&mut self.params.intake_runner_len_m, 0.10..=0.65)
                        .fixed_decimals(2)
                        .suffix(" m"),
                )
                .on_hover_text(
                    "Physical per-cylinder intake runner length driving 3rd-order reflective pressure waves (longer = stronger low/mid torque, shorter = higher-RPM ram charging)",
                );

                ui.add_space(5.0);
                sublabel(ui, "Exhaust Header Primary Length");
                ui.add(
                    egui::Slider::new(&mut self.params.primary_length_m, 0.28..=1.10)
                        .fixed_decimals(2)
                        .suffix(" m"),
                )
                .on_hover_text(
                    "Header primary length from exhaust port to collector; controls rarefaction wave arrival during valve overlap",
                );

                if has_merge {
                    ui.add_space(5.0);
                    let x_dist = crate::waveguide::ExhaustConfig::crossover_distance_m_for_spec(
                        self.params.engine_mode,
                        spec,
                        self.params.crossover_pos,
                    );
                    let zone = if self.params.crossover_pos < 0.33 {
                        "Forward"
                    } else if self.params.crossover_pos > 0.67 {
                        "Rear"
                    } else {
                        "Mid"
                    };
                    let lbl = if spec.single_midpipe {
                        format!("Y-Merge Position ({x_dist:.2} m aft · {zone})")
                    } else {
                        format!("Crossover Position ({x_dist:.2} m aft · {zone})")
                    };
                    sublabel(ui, &lbl);
                    let mut pos_pct = self.params.crossover_pos * 100.0;
                    if ui
                        .add(
                            egui::Slider::new(&mut pos_pct, 0.0..=100.0)
                                .step_by(1.0)
                                .suffix("%"),
                        )
                        .on_hover_text(
                            "Slides the X/H/Y crossover forward (tighter exotic rasp & high-RPM pull) or rearward (deeper dual-bank growl & midrange torque) while conserving total exhaust length",
                        )
                        .changed()
                    {
                        self.params.crossover_pos = (pos_pct / 100.0).clamp(0.0, 1.0);
                    }
                }

                ui.add_space(5.0);
                sublabel(ui, "Tailpipe Length");
                ui.add(
                    egui::Slider::new(&mut self.params.tailpipe_length_m, 0.40..=2.80)
                        .fixed_decimals(2)
                        .suffix(" m"),
                );
            },
        );

        ui.add_space(6.0);

        // 4. First-Principles Acoustic Tuning Advisor (Blair / Winterbone / Organ-Pipe)
        let rpm_min = spec.idle_rpm.max(600.0);
        let rpm_max = spec.redline_rpm.max(rpm_min + 200.0);
        self.tuning_target_rpm = self.tuning_target_rpm.clamp(rpm_min, rpm_max);
        let advice = compute_acoustic_tuning_advice(
            spec,
            self.telemetry.exhaust_heat,
            self.telemetry.bulk_flow_mps,
            self.telemetry.boost_bar,
            self.params.material.thermal_c_scale(),
            self.params.intake_runner_len_m,
            self.params.primary_length_m,
            self.params.crossover_pos,
            self.tuning_target_rpm,
        );
        let mut apply_ideal_clicked = false;
        section_card(
            ui,
            "ACOUSTIC TUNING ADVISOR",
            ACCENT_CYAN,
            |ui| {
                if ui
                    .small_button("⚡ Apply Ideal")
                    .on_hover_text(
                        "Applies the calculated ideal intake runner, header primary, and crossover position for the Target Tune RPM",
                    )
                    .clicked()
                {
                    apply_ideal_clicked = true;
                }
            },
            |ui| {
                ui.horizontal(|ui| {
                    sublabel(ui, "Target Tune RPM");
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let peak_hp_rpm = (rpm_max * 0.86).clamp(rpm_min, rpm_max).round();
                        let mid_rpm = (rpm_min + (rpm_max - rpm_min) * 0.56).round();
                        if ui
                            .small_button("Peak HP")
                            .on_hover_text("Target top-end powerband (~86% redline)")
                            .clicked()
                        {
                            self.tuning_target_rpm = peak_hp_rpm;
                        }
                        if ui
                            .small_button("Midrange")
                            .on_hover_text("Target broad street midrange torque")
                            .clicked()
                        {
                            self.tuning_target_rpm = mid_rpm;
                        }
                    });
                });
                ui.add(
                    egui::Slider::new(&mut self.tuning_target_rpm, rpm_min..=rpm_max)
                        .step_by(50.0)
                        .suffix(" RPM"),
                );

                ui.add_space(5.0);
                egui::Grid::new("acoustic_tuning_advisor_grid")
                    .num_columns(4)
                    .spacing([8.0, 4.0])
                    .striped(true)
                    .show(ui, |ui| {
                        ui.label(egui::RichText::new("Pipe").size(10.0).color(TEXT_MUTED));
                        ui.label(egui::RichText::new("Current").size(10.0).color(TEXT_MUTED));
                        ui.label(egui::RichText::new("Ideal").size(10.0).color(ACCENT_CYAN));
                        ui.label(egui::RichText::new("Cur Peak").size(10.0).color(TEXT_MUTED));
                        ui.end_row();

                        // Row 1: Intake Runner
                        let in_delta =
                            (self.params.intake_runner_len_m - advice.ideal_intake_runner_m).abs();
                        let in_col = if in_delta < 0.025 {
                            ACCENT_GREEN
                        } else {
                            ACCENT_AMBER
                        };
                        ui.label(egui::RichText::new("Intake").size(10.5).strong());
                        ui.label(
                            egui::RichText::new(format!(
                                "{:.2} m",
                                self.params.intake_runner_len_m
                            ))
                            .monospace()
                            .size(10.5),
                        );
                        ui.label(
                            egui::RichText::new(format!("{:.2} m", advice.ideal_intake_runner_m))
                                .monospace()
                                .strong()
                                .size(10.5)
                                .color(in_col),
                        );
                        ui.label(
                            egui::RichText::new(format!("{:.0}", advice.current_intake_peak_rpm))
                                .monospace()
                                .size(10.5)
                                .color(TEXT_MUTED),
                        );
                        ui.end_row();

                        // Row 2: Exhaust Header Primary
                        let pr_delta =
                            (self.params.primary_length_m - advice.ideal_primary_len_m).abs();
                        let pr_col = if pr_delta < 0.04 {
                            ACCENT_GREEN
                        } else {
                            ACCENT_AMBER
                        };
                        ui.label(egui::RichText::new("Primary").size(10.5).strong());
                        ui.label(
                            egui::RichText::new(format!("{:.2} m", self.params.primary_length_m))
                                .monospace()
                                .size(10.5),
                        );
                        ui.label(
                            egui::RichText::new(format!("{:.2} m", advice.ideal_primary_len_m))
                                .monospace()
                                .strong()
                                .size(10.5)
                                .color(pr_col),
                        );
                        ui.label(
                            egui::RichText::new(format!("{:.0}", advice.current_primary_peak_rpm))
                                .monospace()
                                .size(10.5)
                                .color(TEXT_MUTED),
                        );
                        ui.end_row();

                        // Row 3: X/H-Pipe or Y-Merge Crossover Location
                        if has_merge {
                            let x_delta =
                                (self.params.crossover_pos - advice.ideal_crossover_pos).abs();
                            let x_col = if x_delta < 0.08 {
                                ACCENT_GREEN
                            } else {
                                ACCENT_AMBER
                            };
                            let lbl = if spec.single_midpipe {
                                "Y-Merge"
                            } else {
                                "X / H"
                            };
                            ui.label(egui::RichText::new(lbl).size(10.5).strong());
                            ui.label(
                                egui::RichText::new(format!(
                                    "{:.0}%",
                                    self.params.crossover_pos * 100.0
                                ))
                                .monospace()
                                .size(10.5),
                            );
                            ui.label(
                                egui::RichText::new(format!(
                                    "{:.0}% ({:.2}m)",
                                    advice.ideal_crossover_pos * 100.0,
                                    advice.ideal_secondary_len_m
                                ))
                                .monospace()
                                .strong()
                                .size(10.5)
                                .color(x_col),
                            );
                            ui.label(
                                egui::RichText::new(format!(
                                    "{:.0}",
                                    advice.current_crossover_peak_rpm
                                ))
                                .monospace()
                                .size(10.5)
                                .color(TEXT_MUTED),
                            );
                            ui.end_row();
                        }
                    });

                ui.add_space(4.0);
                ui.label(
                    egui::RichText::new(format!(
                        "Wave speeds: c_in {:.0} · c_prim {:.0} · c_sec {:.0} m/s",
                        advice.c_in_mps, advice.c_prim_mps, advice.c_sec_mps
                    ))
                    .monospace()
                    .size(9.5)
                    .color(TEXT_MUTED),
                );
                ui.label(
                    egui::RichText::new(advice.crossover_tip)
                        .size(10.0)
                        .color(ACCENT_CYAN),
                );
            },
        );
        if apply_ideal_clicked {
            self.params.intake_runner_len_m = advice.ideal_intake_runner_m;
            self.params.primary_length_m = advice.ideal_primary_len_m;
            if has_merge {
                self.params.crossover_pos = advice.ideal_crossover_pos;
            }
            self.ab_active = None;
        }
    }

    pub(super) fn draw_custom_tab(&mut self, ui: &mut egui::Ui) {
        if self.params.engine_mode != EngineMode::Custom {
            egui::Frame::none()
                .fill(egui::Color32::from_rgb(38, 30, 16))
                .stroke(egui::Stroke::new(1.0_f32, ACCENT_AMBER.linear_multiply(0.75)))
                .rounding(egui::Rounding::same(6.0))
                .inner_margin(egui::Margin::symmetric(10.0, 8.0))
                .show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.label(
                        egui::RichText::new(format!(
                            "Currently running factory preset: {}",
                            self.params.engine_mode.short_label()
                        ))
                        .strong()
                        .size(11.5)
                        .color(ACCENT_AMBER),
                    );
                    ui.label(
                        egui::RichText::new(
                            "Activate the sandbox, clone the active engine, or pick a blueprint below to hear your custom spec live.",
                        )
                        .size(10.5)
                        .color(TEXT_MUTED),
                    );
                    ui.add_space(5.0);
                    ui.horizontal(|ui| {
                        if ui
                            .add(
                                egui::Button::new(
                                    egui::RichText::new("Activate Custom Sandbox")
                                        .strong()
                                        .color(egui::Color32::WHITE),
                                )
                                .fill(egui::Color32::from_rgb(176, 114, 24)),
                            )
                            .clicked()
                        {
                            self.select_engine_mode(EngineMode::Custom);
                        }
                        if ui.button("Clone Active → Custom").clicked() {
                            self.params.clone_current_to_custom();
                        }
                    });
                });
            ui.add_space(6.0);
        }

        // 1. Exotic Blueprints Card
        let mut chosen_bp = None;
        section_card(
            ui,
            "EXOTIC BLUEPRINTS",
            ACCENT_AMBER,
            |_| {},
            |ui| {
                ui.horizontal_wrapped(|ui| {
                    for bp in [
                        CustomBlueprint::Mazda787bFourRotor,
                        CustomBlueprint::F1V10,
                        CustomBlueprint::MotoGpCrossplaneI4,
                        CustomBlueprint::Gp500TwoStrokeV4,
                        CustomBlueprint::DieselV12,
                    ] {
                        if ui.button(bp.short_label()).clicked() {
                            chosen_bp = Some(bp);
                        }
                    }
                });
            },
        );
        if let Some(bp) = chosen_bp {
            self.params.apply_custom_blueprint(bp);
            self.sync_ui_after_engine_change(true);
        }

        ui.add_space(6.0);

        let mut c = self.params.custom_engine.sanitized();

        // 2. Architecture & Firing Order Card
        section_card(
            ui,
            "ARCHITECTURE & CRANKSHAFT",
            ACCENT_CYAN,
            |_| {},
            |ui| {
                let prev_layout = c.layout;
                sublabel(ui, "Block Layout");
                ui.horizontal_wrapped(|ui| {
                    for lay in [
                        CustomLayout::Inline,
                        CustomLayout::Vee,
                        CustomLayout::FlatBoxer,
                        CustomLayout::WankelRotary,
                    ] {
                        ui.selectable_value(&mut c.layout, lay, lay.short_label());
                    }
                });
                if c.layout != prev_layout {
                    c.single_midpipe =
                        matches!(c.layout, CustomLayout::Inline | CustomLayout::WankelRotary);
                    if c.layout == CustomLayout::WankelRotary {
                        c.fuel_cycle = FuelCycle::Rotary;
                    } else if c.fuel_cycle == FuelCycle::Rotary {
                        c.fuel_cycle = FuelCycle::Petrol;
                    }
                    c.num_cylinders = c.layout.snap_count(c.num_cylinders);
                }

                if c.layout != CustomLayout::WankelRotary {
                    ui.add_space(4.0);
                    sublabel(ui, "Combustion Cycle");
                    ui.horizontal_wrapped(|ui| {
                        for (fc, lbl) in [
                            (FuelCycle::Petrol, "4T Petrol"),
                            (FuelCycle::Diesel, "4T Diesel"),
                            (FuelCycle::TwoStroke, "2-Stroke"),
                            (FuelCycle::TwoStrokeDiesel, "2T Diesel"),
                        ] {
                            if ui.selectable_label(c.fuel_cycle == fc, lbl).clicked() {
                                c.fuel_cycle = fc;
                                if fc.is_diesel() {
                                    c.compression_ratio = c.compression_ratio.max(16.5);
                                    c.redline_rpm = c.redline_rpm.min(5200.0);
                                    c.idle_rpm = c.idle_rpm.min(900.0);
                                } else if fc == FuelCycle::TwoStroke {
                                    c.compression_ratio = c.compression_ratio.clamp(9.5, 13.0);
                                    c.redline_rpm = c.redline_rpm.max(10500.0);
                                }
                            }
                        }
                    });
                }

                ui.add_space(4.0);
                let cyl_lbl = if c.layout == CustomLayout::WankelRotary {
                    "Rotors"
                } else {
                    "Cylinders"
                };
                ui.horizontal(|ui| {
                    sublabel(ui, cyl_lbl);
                    for &cnt in c.layout.valid_counts() {
                        ui.selectable_value(&mut c.num_cylinders, cnt, format!("{cnt}"));
                    }
                });

                ui.add_space(4.0);
                sublabel(ui, "Crankshaft / Firing Cadence");
                ui.horizontal_wrapped(|ui| {
                    for cr in [
                        CustomCrankSchedule::EvenFire,
                        CustomCrankSchedule::CrossPlane,
                        CustomCrankSchedule::FlatPlane,
                        CustomCrankSchedule::OddFire,
                        CustomCrankSchedule::BigBang,
                    ] {
                        ui.selectable_value(&mut c.crank, cr, cr.short_label());
                    }
                });
                if c.crank == CustomCrankSchedule::OddFire {
                    ui.add(
                        egui::Slider::new(&mut c.odd_fire_offset_deg, 0.0..=90.0)
                            .step_by(1.0)
                            .text("Odd Split")
                            .suffix("°"),
                    );
                }

                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.checkbox(&mut c.single_midpipe, "Single Midpipe");
                    if c.fuel_cycle == FuelCycle::Petrol {
                        ui.checkbox(&mut c.vtec_enabled, "VTEC High Cam");
                    }
                });
                if c.vtec_enabled && c.fuel_cycle == FuelCycle::Petrol {
                    let v_lo = c.idle_rpm + 600.0;
                    let v_hi = (c.redline_rpm - 600.0).max(v_lo + 100.0);
                    ui.add(
                        egui::Slider::new(&mut c.vtec_rpm, v_lo..=v_hi)
                            .step_by(100.0)
                            .text("VTEC Engage")
                            .suffix(" RPM"),
                    );
                }
            },
        );

        ui.add_space(6.0);

        // 3. Geometry & Rotating Assembly Card
        section_card(
            ui,
            "GEOMETRY & ROTATING ASSEMBLY",
            ACCENT_GREEN,
            |_| {},
            |ui| {
                ui.add(
                    egui::Slider::new(&mut c.bore_mm, 48.0..=145.0)
                        .fixed_decimals(1)
                        .text("Bore")
                        .suffix(" mm"),
                );
                ui.add(
                    egui::Slider::new(&mut c.stroke_mm, 36.0..=160.0)
                        .fixed_decimals(1)
                        .text("Stroke")
                        .suffix(" mm"),
                );
                let cr_range = if c.fuel_cycle.is_diesel() {
                    14.5..=21.5
                } else {
                    7.5..=15.0
                };
                ui.add(
                    egui::Slider::new(&mut c.compression_ratio, cr_range)
                        .fixed_decimals(1)
                        .text("Compression")
                        .suffix(":1"),
                );
                ui.add(
                    egui::Slider::new(&mut c.idle_rpm, 480.0..=3200.0)
                        .step_by(20.0)
                        .text("Idle")
                        .suffix(" RPM"),
                );
                let min_red = (c.idle_rpm + 900.0).max(2000.0);
                ui.add(
                    egui::Slider::new(&mut c.redline_rpm, min_red..=19000.0)
                        .step_by(100.0)
                        .text("Redline")
                        .suffix(" RPM"),
                );
                let mut cam_pct = c.cam_profile * 100.0;
                if ui
                    .add(
                        egui::Slider::new(&mut cam_pct, 0.0..=100.0)
                            .step_by(1.0)
                            .text("Cam Profile")
                            .suffix("%"),
                    )
                    .on_hover_text(
                        "0% mild street/truck cam ↔ 100% high-overlap motorsport race cam",
                    )
                    .changed()
                {
                    c.cam_profile = (cam_pct / 100.0).clamp(0.0, 1.0);
                }
                ui.add(
                    egui::Slider::new(&mut c.flywheel_scale, 0.35..=2.50)
                        .fixed_decimals(2)
                        .text("Flywheel")
                        .suffix("x"),
                );
                ui.add(
                    egui::Slider::new(&mut c.curb_mass_kg, 150.0..=30000.0)
                        .logarithmic(true)
                        .fixed_decimals(0)
                        .text("Vehicle Mass")
                        .suffix(" kg"),
                );

                let prev_redline = self.params.custom_engine.redline_rpm;
                let clean = c.sanitized();
                self.params.custom_engine = clean;
                if (clean.redline_rpm - prev_redline).abs() > 1.0 {
                    self.clear_campbell_map();
                }
                let mps = clean.mean_piston_speed_mps();
                let mps_col = if mps > 26.5 { ACCENT_RED } else { ACCENT_GREEN };

                ui.add_space(4.0);
                egui::Frame::none()
                    .fill(BG_CARD_ALT)
                    .stroke(egui::Stroke::new(1.0_f32, BORDER_SUBTLE))
                    .rounding(egui::Rounding::same(4.0))
                    .inner_margin(egui::Margin::symmetric(8.0, 5.0))
                    .show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.label(
                            egui::RichText::new(format!(
                                "Displacement: {} cc ({:.2} L)  ·  MPS: {mps:.1} m/s",
                                clean.displacement_cc(),
                                clean.displacement_cc() as f32 / 1000.0,
                            ))
                            .monospace()
                            .strong()
                            .size(10.0)
                            .color(mps_col),
                        );
                    });
            },
        );
    }

    pub(super) fn draw_studio_tab(&mut self, ui: &mut egui::Ui) {
        // 1. Microphone & Acoustic Space Card
        section_card(
            ui,
            "MICROPHONE & ACOUSTIC SPACE",
            ACCENT_VIOLET,
            |_| {},
            |ui| {
                sublabel(ui, "Listening Mic Position");
                ui.horizontal(|ui| {
                    ui.selectable_value(
                        &mut self.params.mic_position,
                        MicPosition::Tailpipe,
                        "Tailpipe",
                    );
                    ui.selectable_value(
                        &mut self.params.mic_position,
                        MicPosition::CabinBlend,
                        "Cabin",
                    );
                    ui.selectable_value(
                        &mut self.params.mic_position,
                        MicPosition::EngineBayIntake,
                        "Engine Bay (Intake)",
                    );
                });

                ui.add_space(5.0);
                sublabel(ui, "Environment Reflections");
                ui.horizontal(|ui| {
                    ui.selectable_value(
                        &mut self.params.environment,
                        EnvironmentPreset::DryMic,
                        "Dry Mic",
                    );
                    ui.selectable_value(
                        &mut self.params.environment,
                        EnvironmentPreset::TarmacOutdoor,
                        "Tarmac",
                    );
                    ui.selectable_value(
                        &mut self.params.environment,
                        EnvironmentPreset::DynoBay,
                        "Dyno Bay",
                    );
                });

                ui.add_space(6.0);
                sublabel(ui, "Roadside Fly-By Doppler");
                ui.horizontal(|ui| {
                    let fb_fill = if self.telemetry.flyby_active {
                        egui::Color32::from_rgb(212, 108, 34)
                    } else {
                        egui::Color32::from_rgb(42, 78, 118)
                    };
                    if ui
                        .add(
                            egui::Button::new(
                                egui::RichText::new("Launch Fly-By [F]")
                                    .strong()
                                    .size(11.5)
                                    .color(egui::Color32::WHITE),
                            )
                            .fill(fb_fill)
                            .min_size(egui::vec2(142.0, 26.0)),
                        )
                        .on_hover_text(
                            "Triggers a rolling WOT trackside pass with true retarded-time Doppler shift (key: F)",
                        )
                        .clicked()
                    {
                        self.params.ignition_on = true;
                        self.params.flyby_trigger_seq =
                            self.params.flyby_trigger_seq.wrapping_add(1);
                    }
                    ui.checkbox(&mut self.params.flyby_enabled, "Loop Pass")
                        .on_hover_text(
                            "Continuously loops roadside passes using your live throttle & gears",
                        );
                });
            },
        );

        ui.add_space(6.0);

        // 2. Master Output Level Card
        let gain_db = if self.params.master_gain <= 1e-4 {
            "-∞ dB".to_string()
        } else {
            format!("{:+.1} dB", 20.0 * self.params.master_gain.log10())
        };
        section_card(
            ui,
            "MASTER OUTPUT",
            ACCENT_GREEN,
            |ui| {
                ui.label(
                    egui::RichText::new(gain_db)
                        .monospace()
                        .size(10.0)
                        .color(TEXT_MUTED),
                );
            },
            |ui| {
                ui.add(
                    egui::Slider::new(&mut self.params.master_gain, 0.0..=1.2)
                        .fixed_decimals(2)
                        .text("Output Gain"),
                );
            },
        );

        ui.add_space(6.0);

        // 3. Presets & WAV Captures Card
        section_card(
            ui,
            "PRESETS & WAV RECORDINGS",
            ACCENT_CYAN,
            |_| {},
            |ui| {
                ui.horizontal(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.preset_name_input)
                            .desired_width(210.0)
                            .hint_text("Preset name..."),
                    );
                    let presets_dir = default_presets_dir();
                    if ui
                        .button("Save")
                        .on_hover_text(format!(
                            "Saves full engine, custom builder, exhaust & mic setup to {}",
                            presets_dir.display()
                        ))
                        .clicked()
                    {
                        match save_preset_to_dir(
                            &presets_dir,
                            &self.preset_name_input,
                            &self.params,
                        ) {
                            Ok(path) => {
                                self.preset_status_msg = Some(format!(
                                    "Saved {}",
                                    path.file_name()
                                        .and_then(|s| s.to_str())
                                        .unwrap_or("preset")
                                ));
                                self.preset_status_is_err = false;
                                self.refresh_saved_presets();
                            }
                            Err(e) => {
                                self.preset_status_msg = Some(e);
                                self.preset_status_is_err = true;
                            }
                        }
                    }
                    if ui
                        .small_button("↻")
                        .on_hover_text(format!(
                            "Refresh saved presets list from {}",
                            presets_dir.display()
                        ))
                        .clicked()
                    {
                        self.refresh_saved_presets();
                    }
                });

                if !self.saved_presets.is_empty() {
                    ui.add_space(4.0);
                    let mut idx = self
                        .selected_preset_idx
                        .unwrap_or(0)
                        .min(self.saved_presets.len() - 1);
                    let current_label = self.saved_presets[idx].name.clone();
                    ui.horizontal(|ui| {
                        egui::ComboBox::from_id_salt("saved_presets_combo")
                            .width(195.0)
                            .selected_text(current_label)
                            .show_ui(ui, |ui| {
                                for (i, entry) in self.saved_presets.iter().enumerate() {
                                    ui.selectable_value(&mut idx, i, &entry.name);
                                }
                            });
                        self.selected_preset_idx = Some(idx);

                        if ui.button("Load").clicked() {
                            let path = self.saved_presets[idx].path.clone();
                            match load_preset_from_path(&path) {
                                Ok((loaded_name, mut loaded_params)) => {
                                    // Preserve monotonic action counters so loading a preset never
                                    // spuriously fires cold-start, fly-by, dyno pull, or shift pulses!
                                    loaded_params.ignition_start_seq =
                                        self.params.ignition_start_seq;
                                    loaded_params.temp_override_seq = self.params.temp_override_seq;
                                    loaded_params.temp_override_target =
                                        self.params.temp_override_target;
                                    loaded_params.flyby_trigger_seq = self.params.flyby_trigger_seq;
                                    loaded_params.dyno_pull_seq = self.params.dyno_pull_seq;
                                    loaded_params.downshift_seq = self.params.downshift_seq;
                                    loaded_params.upshift_seq = self.params.upshift_seq;
                                    self.params = loaded_params;
                                    self.sync_ui_after_engine_change(true);
                                    self.preset_name_input = loaded_name.clone();
                                    self.preset_status_msg =
                                        Some(format!("Loaded '{loaded_name}'"));
                                    self.preset_status_is_err = false;
                                }
                                Err(e) => {
                                    self.preset_status_msg = Some(e);
                                    self.preset_status_is_err = true;
                                }
                            }
                        }
                        if ui
                            .small_button("✕")
                            .on_hover_text("Delete selected preset file")
                            .clicked()
                        {
                            let path = self.saved_presets[idx].path.clone();
                            match delete_preset_file(&path) {
                                Ok(()) => {
                                    self.preset_status_msg = Some("Deleted preset".to_string());
                                    self.preset_status_is_err = false;
                                    self.refresh_saved_presets();
                                }
                                Err(e) => {
                                    self.preset_status_msg = Some(e);
                                    self.preset_status_is_err = true;
                                }
                            }
                        }
                    });
                } else {
                    ui.label(
                        egui::RichText::new(format!(
                            "No saved presets in {} yet",
                            default_presets_dir().display()
                        ))
                        .monospace()
                        .size(9.5)
                        .color(TEXT_DIM),
                    );
                }

                if let Some(msg) = &self.preset_status_msg {
                    ui.label(egui::RichText::new(msg).monospace().size(9.5).color(
                        if self.preset_status_is_err {
                            ACCENT_RED
                        } else {
                            ACCENT_GREEN
                        },
                    ));
                }
                if let Some(rec) = &self.wav_recorder {
                    let pk_db = 20.0 * (rec.peak_level().max(1e-4)).log10();
                    ui.label(
                        egui::RichText::new(format!(
                            "● REC {:.1}s  |  Peak {pk_db:+.1} dBFS → {}",
                            rec.elapsed_seconds(),
                            rec.path().display()
                        ))
                        .monospace()
                        .size(9.5)
                        .color(ACCENT_RED),
                    );
                } else if let Some(msg) = &self.rec_status_msg {
                    ui.label(
                        egui::RichText::new(msg)
                            .monospace()
                            .size(9.5)
                            .color(ACCENT_CYAN),
                    );
                }
            },
        );

        ui.add_space(6.0);

        // 4. Reference WAV Overlay ("A/B Match" NVH Calibration)
        let has_ref_wav = self.ref_wav.is_some();
        let mut clear_ref_wav = false;
        section_card(
            ui,
            "REFERENCE WAV OVERLAY (A/B MATCH)",
            egui::Color32::from_rgb(245, 92, 214),
            |ui| {
                if has_ref_wav && ui.small_button("Clear").clicked() {
                    clear_ref_wav = true;
                }
            },
            |ui| {
                sublabel(ui, "Overlay any real .wav clip onto the live FFT Spectrum");
                ui.horizontal(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.ref_wav_path_input)
                            .desired_width(185.0)
                            .hint_text("/path/to/engine.wav"),
                    );
                    if ui.button("Load").clicked() && !self.ref_wav_path_input.trim().is_empty() {
                        let p = std::path::PathBuf::from(self.ref_wav_path_input.trim());
                        self.load_reference_wav(&p);
                    }
                    let rec_dir = default_recordings_dir();
                    if ui
                        .small_button("↻")
                        .on_hover_text(format!("Refresh .wav files in {}", rec_dir.display()))
                        .clicked()
                    {
                        self.refresh_recordings();
                    }
                });
                ui.checkbox(
                    &mut self.ref_wav_level_match,
                    "Auto Level-Match (align RMS for spectral shape A/B)",
                );
                if !self.recordings_list.is_empty() {
                    ui.add_space(3.0);
                    sublabel(
                        ui,
                        &format!("Quick-load from {}", default_recordings_dir().display()),
                    );
                    let mut pick_path: Option<std::path::PathBuf> = None;
                    for path in self.recordings_list.iter().take(4) {
                        let name = path
                            .file_name()
                            .and_then(|s| s.to_str())
                            .unwrap_or("clip.wav");
                        if ui
                            .small_button(format!("↗ {name}"))
                            .on_hover_text(
                                "Overlay this .wav file's Welch FFT spectrum on the live FFT plot",
                            )
                            .clicked()
                        {
                            pick_path = Some(path.clone());
                        }
                    }
                    if let Some(p) = pick_path {
                        self.load_reference_wav(&p);
                    }
                }
                if let Some(msg) = &self.ref_wav_status {
                    ui.label(
                        egui::RichText::new(msg)
                            .monospace()
                            .size(9.3)
                            .color(egui::Color32::from_rgb(248, 128, 224)),
                    );
                }
            },
        );
        if clear_ref_wav {
            self.ref_wav = None;
            self.ref_wav_status = None;
        }

        ui.add_space(6.0);

        // 4b. Live Sim Telemetry Bridge (BeamNG.drive OutGauge & Generic UDP)
        let bridge_running = self.sim_bridge.is_some();
        let bridge_connected = bridge_running && self.sim_bridge_snapshot.connected;
        let bridge_port_hdr = self.sim_bridge_port;
        let bridge_car_tag = self.sim_bridge_snapshot.latest.car_tag_str();
        let mut toggle_bridge = false;
        let mut send_test_pkt = false;
        section_card(
            ui,
            "SIM TELEMETRY BRIDGE (BEAMNG / UDP)",
            ACCENT_GREEN,
            |ui| {
                if bridge_connected {
                    status_pill(
                        ui,
                        &format!("LIVE · {bridge_car_tag}"),
                        ACCENT_GREEN,
                        egui::Color32::from_rgb(16, 52, 36),
                    );
                } else if bridge_running {
                    status_pill(
                        ui,
                        &format!("UDP :{bridge_port_hdr}"),
                        ACCENT_AMBER,
                        egui::Color32::from_rgb(56, 38, 16),
                    );
                }
            },
            |ui| {
                sublabel(
                    ui,
                    "Drive WaveForm live from BeamNG.drive OutGauge or JSON/Text UDP",
                );
                ui.horizontal(|ui| {
                    let btn_lbl = if bridge_running {
                        "■ Stop Bridge"
                    } else {
                        "▶ Start UDP Listener"
                    };
                    if ui.button(btn_lbl).clicked() {
                        toggle_bridge = true;
                    }
                    ui.label(egui::RichText::new("Port").size(10.0).color(TEXT_MUTED));
                    ui.add_enabled(
                        !bridge_running,
                        egui::DragValue::new(&mut self.sim_bridge_port)
                            .range(1024..=65535)
                            .speed(1.0),
                    );
                    if bridge_running
                        && ui
                            .small_button("Test Pkt")
                            .on_hover_text(
                                "Send a loopback 92-byte BeamNG OutGauge packet to verify the bridge",
                            )
                            .clicked()
                    {
                        send_test_pkt = true;
                    }
                });

                ui.add_space(3.0);
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.sim_bridge_scale_rpm, "Scale RPM from sim redline");
                    if self.sim_bridge_scale_rpm {
                        ui.add(
                            egui::DragValue::new(&mut self.sim_bridge_source_redline)
                                .range(2500.0..=18000.0)
                                .speed(100.0)
                                .suffix(" RPM"),
                        );
                    }
                });

                if bridge_running {
                    let snap = self.sim_bridge_snapshot;
                    let pkt = snap.latest;
                    let summary = if snap.connected {
                        format!(
                            "{}  |  {:.0} RPM  |  THR {:3.0}%  |  G{}  |  {:.0} km/h  |  {} pkts",
                            pkt.protocol.label(),
                            pkt.rpm,
                            pkt.throttle * 100.0,
                            pkt.gear_char,
                            pkt.speed_kmh,
                            snap.packet_count
                        )
                    } else {
                        format!(
                            "Listening on 127.0.0.1:{} — waiting for packets ({} rx)",
                            self.sim_bridge_port, snap.packet_count
                        )
                    };
                    ui.label(egui::RichText::new(summary).monospace().size(9.3).color(
                        if snap.connected {
                            ACCENT_GREEN
                        } else {
                            TEXT_MUTED
                        },
                    ));
                } else if let Some(msg) = &self.sim_bridge_status {
                    ui.label(
                        egui::RichText::new(msg)
                            .monospace()
                            .size(9.3)
                            .color(TEXT_MUTED),
                    );
                }

                ui.label(
                    egui::RichText::new(
                        "BeamNG: Options → Other → OutGauge Support (IP 127.0.0.1, Port 4444)",
                    )
                    .monospace()
                    .size(8.8)
                    .color(TEXT_DIM),
                );
            },
        );
        if toggle_bridge {
            if bridge_running {
                self.stop_sim_bridge();
            } else {
                self.start_sim_bridge();
            }
        }
        if send_test_pkt {
            let spec_t = self.params.active_spec();
            let test_rpm =
                (spec_t.idle_rpm + 0.52 * (spec_t.redline_rpm - spec_t.idle_rpm)).round();
            match crate::sim_bridge::send_test_outgauge_packet(
                self.sim_bridge_port,
                test_rpm,
                0.78,
                3,
                118.0,
            ) {
                Ok(()) => {
                    self.sim_bridge_status =
                        Some(format!("Sent OutGauge test packet ({test_rpm:.0} RPM)"));
                }
                Err(e) => {
                    self.sim_bridge_status = Some(e);
                }
            }
        }

        ui.add_space(6.0);

        // 5. Compact Keyboard Shortcuts Card
        section_card(
            ui,
            "KEYBOARD SHORTCUTS",
            TEXT_MUTED,
            |_| {},
            |ui| {
                egui::Grid::new("shortcuts_grid")
                    .num_columns(2)
                    .spacing([12.0, 3.0])
                    .show(ui, |ui| {
                        for (key, desc) in [
                            ("Space", "Hold Rev / Full Throttle"),
                            ("↑ / ↓ / Esc", "Analogue Pedal ±5% / Release"),
                            ("K  /  I", "Ignition ON·OFF / Start·Crank"),
                            ("U  /  D", "Upshift / Downshift Blip"),
                            ("L  /  J", "2-Step Launch / Jake Brake"),
                            ("P  /  Tab", "Run Dyno Pull / A↔B Snapshot"),
                            ("F  /  R", "Roadside Fly-By / Record WAV"),
                            ("1 – 4", "Switch Console Tabs"),
                        ] {
                            ui.label(
                                egui::RichText::new(key)
                                    .monospace()
                                    .strong()
                                    .size(10.0)
                                    .color(ACCENT_CYAN),
                            );
                            ui.label(egui::RichText::new(desc).size(10.5).color(TEXT_MUTED));
                            ui.end_row();
                        }
                    });
            },
        );
    }
}
