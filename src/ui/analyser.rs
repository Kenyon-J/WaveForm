//! Live oscilloscope, logarithmic FFT spectrum, magma waterfall spectrogram,
//! roadside fly-by tracker, and 0D thermodynamic `P–θ` / `P–V` indicator diagram.

use eframe::egui;
use rustfft::num_complex::Complex;

use crate::audio::EnvironmentPreset;
use crate::engine::INDICATOR_BINS;
use crate::waveguide::MicPosition;

use super::theme::*;
use super::ExhaustApp;

impl ExhaustApp {
    pub(super) fn update_fft(&mut self) {
        if self.history.len() < FFT_SIZE {
            return;
        }
        let start = self.history.len() - FFT_SIZE;
        for i in 0..FFT_SIZE {
            let s = self.history[start + i];
            self.fft_buf[i] = Complex::new(s * self.hann_window[i], 0.0);
        }

        self.fft
            .process_with_scratch(&mut self.fft_buf, &mut self.fft_scratch);

        // Normalize Hann-windowed single-sided magnitude spectrum (sum of Hann ≈ N/2)
        let norm = 4.0 / (FFT_SIZE as f32);
        let sr = self.telemetry.output_sample_rate.max(8_000) as f32;
        let bin_hz = sr / (FFT_SIZE as f32);

        let mut max_db = -90.0f32;
        let mut max_bin = 1usize;

        for k in 1..(FFT_SIZE / 2) {
            let mag = self.fft_buf[k].norm() * norm;
            let db = (20.0 * (mag + 1e-6).log10()).clamp(-85.0, 6.0);
            // Fast attack, smooth decay for readable live spectrum
            let prev = self.spectrum_db[k];
            let alpha = if db > prev { 0.55 } else { 0.20 };
            let smoothed = prev + (db - prev) * alpha;
            self.spectrum_db[k] = smoothed;

            let freq = k as f32 * bin_hz;
            if (25.0..=5000.0).contains(&freq) && smoothed > max_db {
                max_db = smoothed;
                max_bin = k;
            }
        }

        self.peak_freq_hz = if max_db > -68.0 {
            max_bin as f32 * bin_hz
        } else {
            0.0
        };

        // Scroll Waterfall Spectrogram down by 1 row and paint newest log-frequency slice at row 0
        self.waterfall_pixels
            .copy_within(0..((WATERFALL_H - 1) * WATERFALL_W), WATERFALL_W);
        let f_min = 20.0f32;
        let f_max = 5000.0f32;
        let log_min = f_min.ln();
        let log_span = (f_max.ln() - log_min).max(1e-5);
        let max_k = (FFT_SIZE / 2 - 1) as f32;
        for col in 0..WATERFALL_W {
            let t = col as f32 / (WATERFALL_W - 1) as f32;
            let f = (log_min + t * log_span).exp();
            let fk = (f / bin_hz).clamp(1.0, max_k - 1.0);
            let k0 = fk.floor() as usize;
            let k1 = (k0 + 1).min(FFT_SIZE / 2 - 1);
            let frac = fk - k0 as f32;
            // Peak-preserving interpolation so thin engine-order lines stay razor-sharp!
            let db_lin =
                self.spectrum_db[k0] + frac * (self.spectrum_db[k1] - self.spectrum_db[k0]);
            let db = db_lin.max(self.spectrum_db[k0].max(self.spectrum_db[k1]) - 1.5);
            self.waterfall_pixels[col] = db_to_magma_color(db);
        }
        self.waterfall_dirty = true;

        // Paint live Campbell Order-Tracking Waterfall column (`X = RPM / redline`, `Y = linear 20..3600 Hz`)
        let redline = self.params.active_spec().redline_rpm.max(1_000.0);
        let cur_rpm = self.telemetry.actual_rpm;
        if cur_rpm > 120.0 && !self.telemetry.engine_stopped {
            let col_f = ((cur_rpm / redline).clamp(0.0, 1.0)) * (CAMPBELL_W - 1) as f32;
            let c0 = col_f.round() as usize;
            let c_start = c0.saturating_sub(1);
            let c_end = (c0 + 1).min(CAMPBELL_W - 1);
            for row in 0..CAMPBELL_H {
                // Row 0 = top (`CAMPBELL_MAX_HZ`), Row H-1 = bottom (`20 Hz`)
                let y_frac = 1.0 - (row as f32 / (CAMPBELL_H - 1) as f32);
                let f_hz = 20.0 + y_frac * (CAMPBELL_MAX_HZ - 20.0);
                let fk = (f_hz / bin_hz).clamp(1.0, max_k - 1.0);
                let k0 = fk.floor() as usize;
                let k1 = (k0 + 1).min(FFT_SIZE / 2 - 1);
                let frac = fk - k0 as f32;
                let db_lin =
                    self.spectrum_db[k0] + frac * (self.spectrum_db[k1] - self.spectrum_db[k0]);
                let db = db_lin.max(self.spectrum_db[k0].max(self.spectrum_db[k1]) - 1.5);
                let pix = db_to_magma_color(db);
                let row_off = row * CAMPBELL_W;
                for c in c_start..=c_end {
                    self.campbell_pixels[row_off + c] = pix;
                }
            }
            self.campbell_dirty = true;
        }
    }

    /// Finds a rising-edge zero-crossing trigger index with hysteresis in `self.history`
    /// so the oscilloscope locks stably onto the exhaust firing waveform without strobing.
    pub(super) fn find_trigger_start(&self) -> (usize, f32) {
        let len = self.history.len();
        if len < SCOPE_WINDOW + 16 {
            return (0, 0.0);
        }

        // Compute recent peak amplitude for adaptive hysteresis arming
        let search_end = len - SCOPE_WINDOW - 2;
        let search_start = search_end.saturating_sub(SCOPE_WINDOW * 2);

        let mut peak = 0.0f32;
        for &sample in self.history.iter().take(len).skip(search_start) {
            peak = peak.max(sample.abs());
        }

        // If essentially silent, just show latest window
        if peak < 0.004 {
            return (len - SCOPE_WINDOW, 0.0);
        }

        let arm_threshold = -(peak * 0.14).max(0.008);
        let mut armed = false;
        let mut best_trigger: Option<(usize, f32)> = None;

        for i in search_start..=search_end {
            let s0 = self.history[i];
            let s1 = self.history[i + 1];

            if s0 <= arm_threshold {
                armed = true;
            }
            if armed && s0 < 0.0 && s1 >= 0.0 {
                // Sub-sample linear interpolation fraction where waveform crosses 0.0
                let denom = (s1 - s0).max(1e-7);
                let frac = (-s0 / denom).clamp(0.0, 1.0);
                best_trigger = Some((i, frac));
                armed = false;
            }
        }

        best_trigger.unwrap_or((len - SCOPE_WINDOW, 0.0))
    }

    pub(super) fn draw_oscilloscope(&self, ui: &mut egui::Ui, height: f32) {
        let avail_w = ui.available_width().max(200.0);
        let (rect, _) = ui.allocate_exact_size(egui::vec2(avail_w, height), egui::Sense::hover());
        let painter = ui.painter_at(rect);

        // Panel background & border
        painter.rect_filled(rect, 6.0, egui::Color32::from_rgb(11, 14, 19));
        painter.rect_stroke(
            rect,
            6.0,
            egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(42, 49, 62)),
        );

        let grid_col = egui::Color32::from_rgb(28, 34, 44);
        let center_col = egui::Color32::from_rgb(52, 62, 78);

        // Horizontal grid lines (+0.5, 0, -0.5)
        for frac in [0.25, 0.5, 0.75] {
            let y = rect.top() + rect.height() * frac;
            let col = if (frac - 0.5).abs() < 0.01 {
                center_col
            } else {
                grid_col
            };
            painter.line_segment(
                [egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)],
                egui::Stroke::new(1.0_f32, col),
            );
        }

        // Vertical time divisions (8 divisions)
        for d in 1..8 {
            let x = rect.left() + rect.width() * (d as f32 / 8.0);
            painter.line_segment(
                [egui::pos2(x, rect.top()), egui::pos2(x, rect.bottom())],
                egui::Stroke::new(1.0_f32, grid_col),
            );
        }

        // Waveform trace using zero-crossing trigger
        let (trig_idx, trig_frac) = self.find_trigger_start();
        let mut points = Vec::with_capacity(SCOPE_WINDOW);
        let mid_y = rect.center().y;
        let half_h = rect.height() * 0.44;

        let max_valid = self.history.len().saturating_sub(2);
        for i in 0..SCOPE_WINDOW {
            let idx = (trig_idx + i).min(max_valid);
            let s0 = self.history[idx];
            let s1 = self.history[idx + 1];
            let sample = s0 + trig_frac * (s1 - s0);
            let x = rect.left() + (i as f32 / (SCOPE_WINDOW - 1) as f32) * rect.width();
            let y = (mid_y - sample * half_h).clamp(rect.top() + 2.0, rect.bottom() - 2.0);
            points.push(egui::pos2(x, y));
        }

        let trace_color = if self.audio.is_running() {
            egui::Color32::from_rgb(66, 214, 255)
        } else {
            egui::Color32::from_rgb(90, 105, 125)
        };
        painter.add(egui::Shape::line(
            points,
            egui::Stroke::new(1.75_f32, trace_color),
        ));

        // Title & timebase label
        let sr = self.telemetry.output_sample_rate.max(8_000) as f32;
        let window_ms = (SCOPE_WINDOW as f32 / sr) * 1000.0;
        painter.text(
            rect.left_top() + egui::vec2(10.0, 8.0),
            egui::Align2::LEFT_TOP,
            format!("OSCILLOSCOPE  |  Zero-Crossing Trigger  |  {window_ms:.1} ms span"),
            egui::FontId::monospace(11.5),
            egui::Color32::from_rgb(165, 178, 196),
        );
    }

    pub(super) fn draw_fft_spectrum(&mut self, ui: &mut egui::Ui, height: f32) {
        let avail_w = ui.available_width().max(200.0);
        let (rect, response) =
            ui.allocate_exact_size(egui::vec2(avail_w, height), egui::Sense::click());
        let painter = ui.painter_at(rect);

        painter.rect_filled(rect, 6.0, egui::Color32::from_rgb(11, 14, 19));
        painter.rect_stroke(
            rect,
            6.0,
            egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(42, 49, 62)),
        );

        let f_min = 20.0f32;
        let f_max = 5000.0f32;
        let log_min = f_min.ln();
        let log_max = f_max.ln();
        let db_min = -80.0f32;
        let db_max = 0.0f32;

        let pad_top = 24.0;
        let pad_bottom = 20.0;
        let plot_top = rect.top() + pad_top;
        let plot_bottom = rect.bottom() - pad_bottom;
        let plot_h = (plot_bottom - plot_top).max(20.0);

        let freq_to_x = |f: f32| -> f32 {
            let t = ((f.clamp(f_min, f_max).ln() - log_min) / (log_max - log_min)).clamp(0.0, 1.0);
            rect.left() + t * rect.width()
        };
        let db_to_y = |db: f32| -> f32 {
            let t = ((db - db_min) / (db_max - db_min)).clamp(0.0, 1.0);
            plot_bottom - t * plot_h
        };

        let grid_col = egui::Color32::from_rgb(28, 34, 44);
        let label_col = egui::Color32::from_rgb(125, 138, 158);

        // Horizontal dB grid lines
        for db in [-60.0, -40.0, -20.0] {
            let y = db_to_y(db);
            painter.line_segment(
                [egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)],
                egui::Stroke::new(1.0_f32, grid_col),
            );
            painter.text(
                egui::pos2(rect.right() - 6.0, y - 2.0),
                egui::Align2::RIGHT_BOTTOM,
                format!("{db:.0} dB"),
                egui::FontId::monospace(10.0),
                label_col,
            );
        }

        // Logarithmic frequency grid lines
        for &(freq, label) in &[
            (50.0, "50"),
            (100.0, "100"),
            (200.0, "200"),
            (500.0, "500"),
            (1000.0, "1k"),
            (2000.0, "2k"),
            (4000.0, "4k"),
        ] {
            let x = freq_to_x(freq);
            painter.line_segment(
                [egui::pos2(x, plot_top), egui::pos2(x, plot_bottom)],
                egui::Stroke::new(1.0_f32, grid_col),
            );
            painter.text(
                egui::pos2(x, rect.bottom() - 4.0),
                egui::Align2::CENTER_BOTTOM,
                label,
                egui::FontId::monospace(10.0),
                label_col,
            );
        }

        // Overlay engine-order harmonic markers tailored to I4 (1x/2x/4x/6x), 6-cyl (1.5x/3x/6x/9x) & V8 (1x/2x/4x/8x)
        let rpm = if self.audio.is_running() {
            self.telemetry.actual_rpm
        } else {
            self.params.target_rpm
        };
        let f_rev = rpm / 60.0;
        let markers_4: &[(f32, &str, egui::Color32)] = &[
            (
                1.0,
                "1x",
                egui::Color32::from_rgba_unmultiplied(150, 210, 255, 110),
            ),
            (
                2.0,
                "2x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 165),
            ),
            (
                4.0,
                "4x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 115),
            ),
            (
                6.0,
                "6x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 80),
            ),
        ];
        let markers_5: &[(f32, &str, egui::Color32)] = &[
            (
                1.25,
                "1.25x",
                egui::Color32::from_rgba_unmultiplied(180, 140, 255, 115),
            ),
            (
                2.5,
                "2.5x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 165),
            ),
            (
                5.0,
                "5x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 115),
            ),
            (
                7.5,
                "7.5x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 80),
            ),
        ];
        let markers_6: &[(f32, &str, egui::Color32)] = &[
            (
                1.5,
                "1.5x",
                egui::Color32::from_rgba_unmultiplied(180, 140, 255, 115),
            ),
            (
                3.0,
                "3x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 165),
            ),
            (
                6.0,
                "6x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 110),
            ),
            (
                9.0,
                "9x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 80),
            ),
        ];
        let markers_8: &[(f32, &str, egui::Color32)] = &[
            (
                1.0,
                "1x",
                egui::Color32::from_rgba_unmultiplied(150, 210, 255, 110),
            ),
            (
                2.0,
                "2x",
                egui::Color32::from_rgba_unmultiplied(180, 140, 255, 125),
            ),
            (
                4.0,
                "4x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 165),
            ),
            (
                8.0,
                "8x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 105),
            ),
        ];
        let markers_10: &[(f32, &str, egui::Color32)] = &[
            (
                2.5,
                "2.5x",
                egui::Color32::from_rgba_unmultiplied(180, 140, 255, 120),
            ),
            (
                5.0,
                "5x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 165),
            ),
            (
                10.0,
                "10x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 105),
            ),
        ];
        let markers_12: &[(f32, &str, egui::Color32)] = &[
            (
                3.0,
                "3x",
                egui::Color32::from_rgba_unmultiplied(180, 140, 255, 120),
            ),
            (
                6.0,
                "6x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 165),
            ),
            (
                12.0,
                "12x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 105),
            ),
        ];
        let markers_2: &[(f32, &str, egui::Color32)] = &[
            (
                1.0,
                "1x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 165),
            ),
            (
                2.0,
                "2x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 120),
            ),
            (
                3.0,
                "3x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 95),
            ),
            (
                4.0,
                "4x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 75),
            ),
        ];
        let markers_3: &[(f32, &str, egui::Color32)] = &[
            (
                1.5,
                "1.5x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 165),
            ),
            (
                3.0,
                "3x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 120),
            ),
            (
                4.5,
                "4.5x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 95),
            ),
            (
                6.0,
                "6x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 75),
            ),
        ];
        let markers_16: &[(f32, &str, egui::Color32)] = &[
            (
                4.0,
                "4x",
                egui::Color32::from_rgba_unmultiplied(165, 130, 255, 85),
            ),
            (
                8.0,
                "8x",
                egui::Color32::from_rgba_unmultiplied(70, 225, 175, 125),
            ),
            (
                16.0,
                "16x",
                egui::Color32::from_rgba_unmultiplied(255, 185, 70, 80),
            ),
        ];
        let spec_fft = self.params.active_spec();
        let harmonic_markers = if spec_fft.fuel_cycle.is_360_cycle() {
            match spec_fft.num_cylinders {
                3 => markers_6,
                4 => markers_8,
                8 => markers_16,
                _ => markers_4,
            }
        } else {
            match spec_fft.num_cylinders {
                2 => markers_2,
                3 => markers_3,
                4 => markers_4,
                5 => markers_5,
                8 => markers_8,
                10 => markers_10,
                12 => markers_12,
                _ => markers_6,
            }
        };
        for &(order, tag, col) in harmonic_markers {
            let fh = f_rev * order;
            if fh >= f_min && fh <= f_max {
                let x = freq_to_x(fh);
                painter.line_segment(
                    [egui::pos2(x, plot_top), egui::pos2(x, plot_bottom)],
                    egui::Stroke::new(1.0_f32, col),
                );
                painter.text(
                    egui::pos2(x + 3.0, plot_top + 2.0),
                    egui::Align2::LEFT_TOP,
                    tag,
                    egui::FontId::monospace(9.5),
                    col,
                );
            }
        }

        // Overlay J-Pipe quarter-wave notch marker when resonator is active
        if self.params.resonator_enabled {
            let fj = self.telemetry.j_pipe_cancel_hz;
            if fj >= f_min && fj <= f_max {
                let x = freq_to_x(fj);
                let col = egui::Color32::from_rgba_unmultiplied(255, 95, 95, 180);
                painter.line_segment(
                    [egui::pos2(x, plot_top), egui::pos2(x, plot_bottom)],
                    egui::Stroke::new(1.4_f32, col),
                );
                painter.text(
                    egui::pos2(x + 3.0, plot_bottom - 14.0),
                    egui::Align2::LEFT_TOP,
                    format!("J-Notch {fj:.0}Hz"),
                    egui::FontId::monospace(9.5),
                    col,
                );
            }
        }

        // Draw FFT curve
        let sr = self.telemetry.output_sample_rate.max(8_000) as f32;
        let bin_hz = sr / (FFT_SIZE as f32);
        let mut points = Vec::with_capacity(512);

        for (k, &db) in self
            .spectrum_db
            .iter()
            .enumerate()
            .take(FFT_SIZE / 2)
            .skip(1)
        {
            let f = k as f32 * bin_hz;
            if f < f_min {
                continue;
            }
            if f > f_max {
                break;
            }
            let x = freq_to_x(f);
            let y = db_to_y(db);
            points.push(egui::pos2(x, y));
        }

        if points.len() >= 2 {
            // Subtle filled area under spectrum curve
            let fill_col = egui::Color32::from_rgba_unmultiplied(255, 138, 45, 35);
            for w in points.windows(2) {
                let p0 = w[0];
                let p1 = w[1];
                let quad = vec![
                    p0,
                    p1,
                    egui::pos2(p1.x, plot_bottom),
                    egui::pos2(p0.x, plot_bottom),
                ];
                painter.add(egui::Shape::convex_polygon(
                    quad,
                    fill_col,
                    egui::Stroke::NONE,
                ));
            }

            let line_col = if self.audio.is_running() {
                egui::Color32::from_rgb(255, 152, 56)
            } else {
                egui::Color32::from_rgb(110, 100, 90)
            };
            painter.add(egui::Shape::line(
                points,
                egui::Stroke::new(1.75_f32, line_col),
            ));
        }

        // Optional Reference WAV Spectral Overlay ("A/B Match") in glowing magenta + delta HUD
        if let Some(ref_wav) = &self.ref_wav {
            let db_offset = if self.ref_wav_level_match {
                let mut live_acc = 0.0f32;
                let mut live_cnt = 0usize;
                for (k, &db) in self
                    .spectrum_db
                    .iter()
                    .enumerate()
                    .take(FFT_SIZE / 2)
                    .skip(1)
                {
                    let f = k as f32 * bin_hz;
                    if (30.0..=4000.0).contains(&f) {
                        live_acc += db;
                        live_cnt += 1;
                    }
                }
                let live_mean = live_acc / live_cnt.max(1) as f32;
                (live_mean - ref_wav.mean_db).clamp(-36.0, 36.0)
            } else {
                0.0
            };
            let n_bins = ref_wav.spectrum_db.len();
            if n_bins >= 2 {
                let mut ref_pts = Vec::with_capacity(n_bins);
                for (i, &db_val) in ref_wav.spectrum_db.iter().enumerate() {
                    let t = i as f32 / (n_bins - 1) as f32;
                    let x = rect.left() + t * rect.width();
                    let y = db_to_y(db_val + db_offset);
                    ref_pts.push(egui::pos2(x, y));
                }
                painter.add(egui::Shape::line(
                    ref_pts,
                    egui::Stroke::new(1.6_f32, egui::Color32::from_rgb(245, 92, 214)),
                ));
            }
            // Compute live band shares & crest factor for instant REF vs LIVE delta comparison
            let mut l_tot = 1e-18f64;
            let mut l_low = 0.0f64;
            let mut l_hi = 0.0f64;
            for (k, &db) in self
                .spectrum_db
                .iter()
                .enumerate()
                .take(FFT_SIZE / 2)
                .skip(1)
            {
                let f = k as f32 * bin_hz;
                if (25.0..=5000.0).contains(&f) {
                    let pwr = 10.0_f64.powf(db as f64 / 10.0);
                    l_tot += pwr;
                    if f < 500.0 {
                        l_low += pwr;
                    } else if (1000.0..=4000.0).contains(&f) {
                        l_hi += pwr;
                    }
                }
            }
            let live_low_pct = (100.0 * l_low / l_tot) as f32;
            let live_hi_pct = (100.0 * l_hi / l_tot) as f32;
            let hud_txt = format!(
                "REF {} ({:+.0}dB) | <500Hz {:.0}% vs {:.0}% | 1–4k {:.1}% vs {:.1}% | CF {:.2}",
                ref_wav.label,
                db_offset,
                ref_wav.low500_pct,
                live_low_pct,
                ref_wav.hi_1_4k_pct,
                live_hi_pct,
                ref_wav.crest_factor,
            );
            painter.text(
                egui::pos2(rect.right() - 10.0, rect.top() + 21.0),
                egui::Align2::RIGHT_TOP,
                hud_txt,
                egui::FontId::monospace(9.5),
                egui::Color32::from_rgb(248, 128, 224),
            );
        }

        // Quarter-Wave J-Pipe cancellation notch marker + Click-to-Tune drone interaction (55–380 Hz)
        if self.params.resonator_enabled {
            let fj = self.telemetry.j_pipe_cancel_hz.clamp(f_min, f_max);
            let xj = freq_to_x(fj);
            let j_col = egui::Color32::from_rgba_unmultiplied(58, 208, 252, 180);
            painter.line_segment(
                [egui::pos2(xj, plot_top), egui::pos2(xj, plot_bottom)],
                egui::Stroke::new(1.4_f32, j_col),
            );
            painter.text(
                egui::pos2(xj + 3.0, plot_bottom - 3.0),
                egui::Align2::LEFT_BOTTOM,
                format!("J-NOTCH {fj:.0}Hz"),
                egui::FontId::monospace(8.8),
                ACCENT_CYAN,
            );
            let fj3 = fj * 3.0;
            if fj3 <= f_max {
                let xj3 = freq_to_x(fj3);
                painter.line_segment(
                    [egui::pos2(xj3, plot_top), egui::pos2(xj3, plot_bottom)],
                    egui::Stroke::new(
                        1.0_f32,
                        egui::Color32::from_rgba_unmultiplied(58, 208, 252, 70),
                    ),
                );
            }
        }
        if let Some(pos) = response.hover_pos() {
            if rect.contains(pos) && pos.y >= plot_top && pos.y <= plot_bottom {
                let t = ((pos.x - rect.left()) / rect.width().max(1.0)).clamp(0.0, 1.0);
                let hover_f = (log_min + t * (log_max - log_min)).exp();
                if (55.0..=380.0).contains(&hover_f) {
                    painter.line_segment(
                        [egui::pos2(pos.x, plot_top), egui::pos2(pos.x, plot_bottom)],
                        egui::Stroke::new(
                            1.0_f32,
                            egui::Color32::from_rgba_unmultiplied(58, 208, 252, 110),
                        ),
                    );
                    painter.text(
                        egui::pos2(pos.x + 4.0, plot_top + 4.0),
                        egui::Align2::LEFT_TOP,
                        format!("Click: J-Pipe @ {hover_f:.0} Hz"),
                        egui::FontId::monospace(8.8),
                        ACCENT_CYAN,
                    );
                    if response.clicked() {
                        self.params.resonator_enabled = true;
                        self.params.j_pipe_target_hz = hover_f.clamp(55.0, 380.0);
                    }
                }
            }
        }

        // Header label with live fundamental firing freq (supports Custom engines & fractional 1.5x/2.5x!)
        let fire_order = if self.params.engine_mode == crate::engine::EngineMode::Custom {
            if spec_fft.fuel_cycle.is_360_cycle() {
                spec_fft.num_cylinders as f32
            } else {
                spec_fft.num_cylinders as f32 * 0.5
            }
        } else {
            self.params.engine_mode.firing_order_mult()
        };
        let f_fire = rpm * fire_order / 60.0;
        let ord_str = if fire_order.fract().abs() < 0.01 {
            format!("{fire_order:.0}x")
        } else {
            format!("{fire_order:.1}x")
        };
        let peak_str = if self.peak_freq_hz > 0.0 {
            format!("Peak: {:.0} Hz", self.peak_freq_hz)
        } else {
            "Peak: --".to_string()
        };
        painter.text(
            rect.left_top() + egui::vec2(10.0, 6.0),
            egui::Align2::LEFT_TOP,
            format!(
                "FFT SPECTRUM (20 Hz–5 kHz)  |  {ord_str} Firing: {f_fire:.1} Hz  |  {peak_str}"
            ),
            egui::FontId::monospace(11.0),
            egui::Color32::from_rgb(165, 178, 196),
        );
    }

    pub(super) fn draw_waterfall_spectrogram(
        &mut self,
        ctx: &egui::Context,
        ui: &mut egui::Ui,
        height: f32,
    ) {
        if self.waterfall_dirty || self.waterfall_tex.is_none() {
            let img = egui::ColorImage {
                size: [WATERFALL_W, WATERFALL_H],
                pixels: self.waterfall_pixels.clone(),
            };
            match &mut self.waterfall_tex {
                Some(tex) => tex.set(img, egui::TextureOptions::LINEAR),
                None => {
                    self.waterfall_tex =
                        Some(ctx.load_texture("waterfall_spec", img, egui::TextureOptions::LINEAR));
                }
            }
            self.waterfall_dirty = false;
        }

        let avail_w = ui.available_width().max(200.0);
        let (rect, _) = ui.allocate_exact_size(egui::vec2(avail_w, height), egui::Sense::hover());
        let painter = ui.painter_at(rect);

        painter.rect_filled(rect, 6.0, egui::Color32::from_rgb(10, 13, 20));
        painter.rect_stroke(
            rect,
            6.0,
            egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(42, 49, 62)),
        );

        let pad_top = 22.0;
        let pad_bottom = 18.0;
        let plot_rect = egui::Rect::from_min_max(
            egui::pos2(rect.left() + 1.0, rect.top() + pad_top),
            egui::pos2(
                rect.right() - 1.0,
                (rect.bottom() - pad_bottom).max(rect.top() + pad_top + 10.0),
            ),
        );

        if let Some(tex) = &self.waterfall_tex {
            painter.image(
                tex.id(),
                plot_rect,
                egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                egui::Color32::WHITE,
            );
        }

        // Overlay identical logarithmic frequency grid lines (`20 Hz–5 kHz`)
        let f_min = 20.0f32;
        let f_max = 5000.0f32;
        let log_min = f_min.ln();
        let log_max = f_max.ln();
        let freq_to_x = |f: f32| -> f32 {
            let t = ((f.clamp(f_min, f_max).ln() - log_min) / (log_max - log_min)).clamp(0.0, 1.0);
            plot_rect.left() + t * plot_rect.width()
        };
        let grid_col = egui::Color32::from_rgba_unmultiplied(180, 200, 230, 38);
        let label_col = egui::Color32::from_rgb(135, 148, 168);
        for &(freq, label) in &[
            (50.0, "50"),
            (100.0, "100"),
            (200.0, "200"),
            (500.0, "500"),
            (1000.0, "1k"),
            (2000.0, "2k"),
            (4000.0, "4k"),
        ] {
            let x = freq_to_x(freq);
            painter.line_segment(
                [
                    egui::pos2(x, plot_rect.top()),
                    egui::pos2(x, plot_rect.bottom()),
                ],
                egui::Stroke::new(1.0_f32, grid_col),
            );
            painter.text(
                egui::pos2(x, rect.bottom() - 3.0),
                egui::Align2::CENTER_BOTTOM,
                label,
                egui::FontId::monospace(10.0),
                label_col,
            );
        }

        if self.params.resonator_enabled {
            let fj = self.telemetry.j_pipe_cancel_hz;
            if fj >= f_min && fj <= f_max {
                let x = freq_to_x(fj);
                painter.line_segment(
                    [
                        egui::pos2(x, plot_rect.top()),
                        egui::pos2(x, plot_rect.bottom()),
                    ],
                    egui::Stroke::new(
                        1.3_f32,
                        egui::Color32::from_rgba_unmultiplied(255, 95, 95, 185),
                    ),
                );
            }
        }

        painter.text(
            rect.left_top() + egui::vec2(10.0, 5.0),
            egui::Align2::LEFT_TOP,
            "LIVE WATERFALL SPECTROGRAM (20 Hz–5 kHz  |  Newest Top  |  Magma -76..-4 dB)",
            egui::FontId::monospace(11.0),
            egui::Color32::from_rgb(165, 178, 196),
        );
    }

    pub(super) fn draw_flyby_tracker(&self, ui: &mut egui::Ui) {
        let avail_w = ui.available_width().max(200.0);
        let (rect, _) = ui.allocate_exact_size(egui::vec2(avail_w, 30.0), egui::Sense::hover());
        let painter = ui.painter_at(rect);

        painter.rect_filled(rect, 5.0, egui::Color32::from_rgb(14, 18, 26));
        painter.rect_stroke(
            rect,
            5.0,
            egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(55, 95, 138)),
        );

        let track_left = rect.left() + 12.0;
        let track_right = rect.right() - 215.0;
        let track_y = rect.center().y;
        if track_right > track_left + 40.0 {
            // Road centerline
            painter.line_segment(
                [
                    egui::pos2(track_left, track_y),
                    egui::pos2(track_right, track_y),
                ],
                egui::Stroke::new(2.0_f32, egui::Color32::from_rgb(48, 58, 76)),
            );
            // Roadside microphone apex marker (`x = 0`)
            let mid_x = 0.5 * (track_left + track_right);
            painter.line_segment(
                [
                    egui::pos2(mid_x, rect.top() + 5.0),
                    egui::pos2(mid_x, rect.bottom() - 5.0),
                ],
                egui::Stroke::new(1.5_f32, egui::Color32::from_rgb(90, 220, 145)),
            );
            painter.text(
                egui::pos2(mid_x + 4.0, rect.top() + 3.0),
                egui::Align2::LEFT_TOP,
                "MIC",
                egui::FontId::monospace(9.0),
                egui::Color32::from_rgb(90, 220, 145),
            );
            // Glowing car marker sweeping Left (-1) -> Right (+1)
            let norm = (0.5 * (self.telemetry.flyby_pos_norm + 1.0)).clamp(0.0, 1.0);
            let car_x = track_left + norm * (track_right - track_left);
            painter.circle_filled(
                egui::pos2(car_x, track_y),
                6.0,
                egui::Color32::from_rgba_unmultiplied(255, 130, 45, 70),
            );
            painter.circle_filled(
                egui::pos2(car_x, track_y),
                3.8,
                egui::Color32::from_rgb(255, 165, 55),
            );
        }

        let ratio = self.telemetry.flyby_doppler_ratio;
        let semitones = 12.0 * ratio.max(0.1).log2();
        let doppler_col = if semitones > 0.25 {
            egui::Color32::from_rgb(95, 215, 255)
        } else if semitones < -0.25 {
            egui::Color32::from_rgb(255, 135, 75)
        } else {
            egui::Color32::from_rgb(240, 240, 240)
        };
        painter.text(
            egui::pos2(rect.right() - 10.0, track_y),
            egui::Align2::RIGHT_CENTER,
            format!("DOPPLER {ratio:.2}x ({semitones:+.1} st)"),
            egui::FontId::monospace(11.0),
            doppler_col,
        );
    }

    pub(super) fn draw_analyser_panel(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default()
            .frame(
                egui::Frame::none()
                    .fill(BG_PANEL)
                    .inner_margin(egui::Margin::symmetric(10.0, 8.0)),
            )
            .show(ctx, |ui| {
                let spacing = 8.0;
                if self.telemetry.flyby_active {
                    self.draw_flyby_tracker(ui);
                    ui.add_space(6.0);
                }

                // Compact Analyser View toolbar (British spelling!)
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new("ANALYSER VIEW")
                            .monospace()
                            .strong()
                            .size(10.5)
                            .color(TEXT_MUTED),
                    );
                    ui.add_space(4.0);
                    ui.selectable_value(&mut self.spectrum_view, SpectrumViewMode::Split, "Split");
                    ui.selectable_value(&mut self.spectrum_view, SpectrumViewMode::Spectrum, "FFT");
                    ui.selectable_value(
                        &mut self.spectrum_view,
                        SpectrumViewMode::Waterfall,
                        "Waterfall",
                    );
                    ui.selectable_value(
                        &mut self.spectrum_view,
                        SpectrumViewMode::Campbell,
                        "Campbell",
                    );
                    ui.selectable_value(
                        &mut self.spectrum_view,
                        SpectrumViewMode::GasExchange,
                        "Gas Exch",
                    )
                    .on_hover_text(
                        "GT-Power–style 0°–720° Gas-Exchange & Port-Wave Analyser: Intake/Exhaust port waves, valve lift, overlap scavenging vs reversion & intake ram-charging",
                    );
                    ui.selectable_value(
                        &mut self.spectrum_view,
                        SpectrumViewMode::Indicator,
                        "P–θ / P–V",
                    );
                    ui.selectable_value(&mut self.spectrum_view, SpectrumViewMode::Dyno, "Dyno");

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let eng_temp_c = 10.0 + 88.0 * self.telemetry.exhaust_heat.clamp(0.0, 1.0);
                        let temp_col = if eng_temp_c < 35.0 {
                            ACCENT_CYAN
                        } else if eng_temp_c < 75.0 {
                            ACCENT_AMBER
                        } else {
                            egui::Color32::from_rgb(255, 118, 72)
                        };
                        status_pill(
                            ui,
                            &format!("{eng_temp_c:.0}°C"),
                            temp_col,
                            egui::Color32::from_rgb(24, 30, 42),
                        );
                        let mic_lbl = match self.params.mic_position {
                            MicPosition::Tailpipe => "Tailpipe",
                            MicPosition::CabinBlend => "Cabin",
                            MicPosition::EngineBayIntake => "Engine Bay",
                        };
                        let env_lbl = match self.params.environment {
                            EnvironmentPreset::DryMic => "Dry Mic",
                            EnvironmentPreset::TarmacOutdoor => "Tarmac",
                            EnvironmentPreset::DynoBay => "Dyno Bay",
                        };
                        status_pill(ui, &format!("{mic_lbl} · {env_lbl}"), TEXT_MUTED, BG_CARD);
                        if self.peak_freq_hz > 0.0 {
                            status_pill(
                                ui,
                                &format!("PEAK {:.0} Hz", self.peak_freq_hz),
                                ACCENT_AMBER,
                                egui::Color32::from_rgb(44, 34, 16),
                            );
                        }
                    });
                });
                ui.add_space(5.0);

                let total_h = ui.available_height().max(300.0);
                match self.spectrum_view {
                    SpectrumViewMode::Spectrum => {
                        let scope_h = ((total_h - spacing) * 0.44).max(120.0);
                        let fft_h = (total_h - spacing - scope_h).max(140.0);
                        self.draw_oscilloscope(ui, scope_h);
                        ui.add_space(spacing);
                        self.draw_fft_spectrum(ui, fft_h);
                    }
                    SpectrumViewMode::Waterfall => {
                        let scope_h = ((total_h - spacing) * 0.36).max(110.0);
                        let wf_h = (total_h - spacing - scope_h).max(160.0);
                        self.draw_oscilloscope(ui, scope_h);
                        ui.add_space(spacing);
                        self.draw_waterfall_spectrogram(ctx, ui, wf_h);
                    }
                    SpectrumViewMode::Split => {
                        let scope_h = ((total_h - spacing * 2.0) * 0.28).max(95.0);
                        let rem = (total_h - spacing * 2.0 - scope_h).max(200.0);
                        let fft_h = (rem * 0.48).max(100.0);
                        let wf_h = (rem - fft_h).max(100.0);
                        self.draw_oscilloscope(ui, scope_h);
                        ui.add_space(spacing);
                        self.draw_fft_spectrum(ui, fft_h);
                        ui.add_space(spacing);
                        self.draw_waterfall_spectrogram(ctx, ui, wf_h);
                    }
                    SpectrumViewMode::Campbell => {
                        let scope_h = ((total_h - spacing) * 0.24).max(90.0);
                        let camp_h = (total_h - spacing - scope_h).max(200.0);
                        self.draw_oscilloscope(ui, scope_h);
                        ui.add_space(spacing);
                        self.draw_campbell_waterfall(ctx, ui, camp_h);
                    }
                    SpectrumViewMode::GasExchange => {
                        let scope_h = ((total_h - spacing) * 0.22).max(88.0);
                        let ge_h = (total_h - spacing - scope_h).max(230.0);
                        self.draw_oscilloscope(ui, scope_h);
                        ui.add_space(spacing);
                        self.draw_gas_exchange_plot(ui, ge_h);
                    }
                    SpectrumViewMode::Indicator => {
                        let scope_h = ((total_h - spacing) * 0.30).max(100.0);
                        let ind_h = (total_h - spacing - scope_h).max(200.0);
                        self.draw_oscilloscope(ui, scope_h);
                        ui.add_space(spacing);
                        self.draw_indicator_diagram(ui, ind_h);
                    }
                    SpectrumViewMode::Dyno => {
                        let scope_h = ((total_h - spacing) * 0.24).max(90.0);
                        let dyno_h = (total_h - spacing - scope_h).max(210.0);
                        self.draw_oscilloscope(ui, scope_h);
                        ui.add_space(spacing);
                        self.draw_dyno_chart(ui, dyno_h);
                    }
                }
            });
    }

    /// Live real-time 0D Thermodynamic Indicator Diagram for Cylinder 1:
    /// - Left: `P–θ` combustion trace centred on TDC Firing (`-360° .. +360° ATDC`) with EVO/IVC markers.
    /// - Right: Closed `P–V` thermodynamic work loop (`V/V_max` vs pressure in bar).
    pub(super) fn draw_indicator_diagram(&self, ui: &mut egui::Ui, height: f32) {
        let ind = self.indicator;
        let avail_w = ui.available_width().max(320.0);
        let (outer, _) = ui.allocate_exact_size(egui::vec2(avail_w, height), egui::Sense::hover());
        let painter = ui.painter_at(outer);

        painter.rect_filled(outer, 5.0, egui::Color32::from_rgb(10, 13, 19));
        painter.rect_stroke(outer, 5.0, egui::Stroke::new(1.0_f32, BORDER_SUBTLE));

        let inner = outer.shrink2(egui::vec2(10.0, 8.0));
        let gap = 12.0_f32;
        let pt_w = ((inner.width() - gap) * 0.60).max(140.0);

        let pt_box = egui::Rect::from_min_max(
            egui::pos2(inner.left(), inner.top() + 20.0),
            egui::pos2(inner.left() + pt_w, inner.bottom() - 16.0),
        );
        let pv_box = egui::Rect::from_min_max(
            egui::pos2(pt_box.right() + gap, inner.top() + 20.0),
            egui::pos2(inner.right(), inner.bottom() - 16.0),
        );

        let p_scale = (ind.peak_p_bar * 1.18).clamp(25.0, 130.0);
        let grid_stroke = egui::Stroke::new(0.8_f32, egui::Color32::from_rgb(28, 36, 48));

        // Header readouts (compact so P–θ and P–V headers never collide at 940 px min width)
        let cycle_lbl = if ind.is_360_cycle { "360°" } else { "720°" };
        painter.text(
            egui::pos2(inner.left() + 2.0, inner.top() + 2.0),
            egui::Align2::LEFT_TOP,
            format!(
                "CYL 1 P–θ ({cycle_lbl})  Pmax {:4.1} bar  dP/dt {:3.1}/ms",
                ind.peak_p_bar, ind.peak_dp_per_ms
            ),
            egui::FontId::monospace(10.0),
            ACCENT_CYAN,
        );
        painter.text(
            egui::pos2(pv_box.left() + 2.0, inner.top() + 2.0),
            egui::Align2::LEFT_TOP,
            "P–V LOOP (bar vs V)",
            egui::FontId::monospace(10.0),
            ACCENT_AMBER,
        );

        // Plot frames
        for r in [pt_box, pv_box] {
            painter.rect_filled(r, 3.0, egui::Color32::from_rgb(7, 10, 15));
            painter.rect_stroke(r, 3.0, egui::Stroke::new(1.0_f32, BORDER_SUBTLE));
        }

        // Horizontal pressure grid lines (0..p_scale)
        for step in 1..=4 {
            let frac = step as f32 / 4.0;
            let y = pt_box.bottom() - frac * pt_box.height();
            let p_val = frac * p_scale;
            painter.line_segment(
                [egui::pos2(pt_box.left(), y), egui::pos2(pt_box.right(), y)],
                grid_stroke,
            );
            painter.line_segment(
                [egui::pos2(pv_box.left(), y), egui::pos2(pv_box.right(), y)],
                grid_stroke,
            );
            painter.text(
                egui::pos2(pt_box.left() + 4.0, y - 2.0),
                egui::Align2::LEFT_BOTTOM,
                format!("{p_val:.0} bar"),
                egui::FontId::monospace(8.5),
                TEXT_DIM,
            );
        }

        // Left: P-theta trace centred on TDC Firing (`-360° .. +360° ATDC`)
        let tdc_x = pt_box.center().x;
        painter.line_segment(
            [
                egui::pos2(tdc_x, pt_box.top()),
                egui::pos2(tdc_x, pt_box.bottom()),
            ],
            egui::Stroke::new(
                1.0_f32,
                egui::Color32::from_rgba_unmultiplied(255, 180, 60, 110),
            ),
        );
        painter.text(
            egui::pos2(tdc_x + 3.0, pt_box.top() + 3.0),
            egui::Align2::LEFT_TOP,
            "TDC FIRE",
            egui::FontId::monospace(8.5),
            ACCENT_AMBER,
        );

        // EVO & IVC vertical markers
        let deg_to_pt_x = |deg_0_720: f32| -> f32 {
            // Map 360..720 -> left half (-360..0 ATDC), 0..360 -> right half (0..+360 ATDC)
            let shifted = (deg_0_720 + 360.0).rem_euclid(720.0);
            pt_box.left() + (shifted / 720.0) * pt_box.width()
        };
        let evo_x = deg_to_pt_x(ind.evo_deg);
        let ivc_x = deg_to_pt_x(ind.ivc_deg);
        painter.line_segment(
            [
                egui::pos2(evo_x, pt_box.top()),
                egui::pos2(evo_x, pt_box.bottom()),
            ],
            egui::Stroke::new(
                0.9_f32,
                egui::Color32::from_rgba_unmultiplied(235, 92, 92, 95),
            ),
        );
        painter.text(
            egui::pos2(evo_x + 2.0, pt_box.bottom() - 2.0),
            egui::Align2::LEFT_BOTTOM,
            "EVO",
            egui::FontId::monospace(8.0),
            ACCENT_RED,
        );
        painter.line_segment(
            [
                egui::pos2(ivc_x, pt_box.top()),
                egui::pos2(ivc_x, pt_box.bottom()),
            ],
            egui::Stroke::new(
                0.9_f32,
                egui::Color32::from_rgba_unmultiplied(80, 210, 160, 95),
            ),
        );
        painter.text(
            egui::pos2(ivc_x + 2.0, pt_box.bottom() - 2.0),
            egui::Align2::LEFT_BOTTOM,
            "IVC",
            egui::FontId::monospace(8.0),
            ACCENT_GREEN,
        );

        // Draw P-theta polyline shifted so TDC firing (bin 0) sits dead centre
        let mut pt_pts = Vec::with_capacity(INDICATOR_BINS);
        let half = INDICATOR_BINS / 2;
        for s in 0..INDICATOR_BINS {
            let bin = (s + half) % INDICATOR_BINS;
            let x = pt_box.left() + (s as f32 / (INDICATOR_BINS - 1) as f32) * pt_box.width();
            let y = pt_box.bottom() - (ind.p_bar[bin] / p_scale).clamp(0.0, 1.0) * pt_box.height();
            pt_pts.push(egui::pos2(x, y));
        }
        painter.add(egui::Shape::line(
            pt_pts,
            egui::Stroke::new(1.8_f32, ACCENT_CYAN),
        ));

        // Live crank angle dot on P-theta
        let cur_bin =
            (((ind.crank_deg / 720.0) * INDICATOR_BINS as f32) as usize).min(INDICATOR_BINS - 1);
        let cur_x = deg_to_pt_x(ind.crank_deg);
        let cur_y =
            pt_box.bottom() - (ind.p_bar[cur_bin] / p_scale).clamp(0.0, 1.0) * pt_box.height();
        painter.circle_filled(egui::pos2(cur_x, cur_y), 3.6, egui::Color32::WHITE);

        // X-axis labels for P-theta (360° cycle for Rotary / 2-Stroke, 720° for 4-Stroke)
        let x_labels: [(&str, f32); 5] = if ind.is_360_cycle {
            [
                ("-180°", 0.0_f32),
                ("-90°", 0.25),
                ("0° TDC", 0.50),
                ("+90°", 0.75),
                ("+180°", 1.0),
            ]
        } else {
            [
                ("-360°", 0.0_f32),
                ("-180°", 0.25),
                ("0° TDC", 0.50),
                ("+180°", 0.75),
                ("+360°", 1.0),
            ]
        };
        for (lbl, frac) in x_labels {
            painter.text(
                egui::pos2(pt_box.left() + frac * pt_box.width(), pt_box.bottom() + 3.0),
                egui::Align2::CENTER_TOP,
                lbl,
                egui::FontId::monospace(8.5),
                TEXT_DIM,
            );
        }

        // Right: Closed P-V indicator work loop
        let mut pv_pts = Vec::with_capacity(INDICATOR_BINS + 1);
        for bin in 0..=INDICATOR_BINS {
            let idx = bin % INDICATOR_BINS;
            let x = pv_box.left() + ind.v_norm[idx].clamp(0.0, 1.0) * pv_box.width();
            let y = pv_box.bottom() - (ind.p_bar[idx] / p_scale).clamp(0.0, 1.0) * pv_box.height();
            pv_pts.push(egui::pos2(x, y));
        }
        painter.add(egui::Shape::line(
            pv_pts,
            egui::Stroke::new(1.8_f32, ACCENT_AMBER),
        ));
        let pv_cx = pv_box.left() + ind.v_norm[cur_bin].clamp(0.0, 1.0) * pv_box.width();
        painter.circle_filled(egui::pos2(pv_cx, cur_y), 3.6, egui::Color32::WHITE);

        painter.text(
            egui::pos2(pv_box.left() + 4.0, pv_box.bottom() + 3.0),
            egui::Align2::LEFT_TOP,
            "TDC (Vc)",
            egui::FontId::monospace(8.5),
            TEXT_DIM,
        );
        painter.text(
            egui::pos2(pv_box.right() - 4.0, pv_box.bottom() + 3.0),
            egui::Align2::RIGHT_TOP,
            "BDC (Vmax)",
            egui::FontId::monospace(8.5),
            TEXT_DIM,
        );
    }

    /// Live NVH Campbell Order-Tracking Waterfall (`Frequency 20..3600 Hz` vs `RPM 0..redline`).
    /// Constant engine orders trace straight diagonal rays from the origin, while fixed exhaust
    /// pipe and engine-block structural resonances trace crisp horizontal bands!
    pub(super) fn draw_campbell_waterfall(
        &mut self,
        ctx: &egui::Context,
        ui: &mut egui::Ui,
        height: f32,
    ) {
        if self.campbell_dirty || self.campbell_tex.is_none() {
            let img = egui::ColorImage {
                size: [CAMPBELL_W, CAMPBELL_H],
                pixels: self.campbell_pixels.clone(),
            };
            match &mut self.campbell_tex {
                Some(tex) => tex.set(img, egui::TextureOptions::LINEAR),
                None => {
                    self.campbell_tex = Some(ctx.load_texture(
                        "campbell_order_map",
                        img,
                        egui::TextureOptions::LINEAR,
                    ));
                }
            }
            self.campbell_dirty = false;
        }

        // Compact control strip above Campbell plot
        let mut trigger_sweep = false;
        let mut clear_map = false;
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new("CAMPBELL ORDER WATERFALL (Freq vs RPM)")
                    .monospace()
                    .strong()
                    .size(10.5)
                    .color(ACCENT_CYAN),
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button("Clear Map").clicked() {
                    clear_map = true;
                }
                if ui
                    .small_button("▶ Run Dyno Sweep [P]")
                    .on_hover_text("Runs an automated 5.2 s WOT sweep to paint the full RPM range")
                    .clicked()
                {
                    trigger_sweep = true;
                }
            });
        });
        if clear_map {
            self.clear_campbell_map();
        }
        if trigger_sweep {
            self.trigger_dyno_pull_ui();
        }

        let plot_outer_h = (height - 24.0).max(150.0);
        let avail_w = ui.available_width().max(240.0);
        let (rect, _) =
            ui.allocate_exact_size(egui::vec2(avail_w, plot_outer_h), egui::Sense::hover());
        let painter = ui.painter_at(rect);

        painter.rect_filled(rect, 6.0, egui::Color32::from_rgb(10, 13, 20));
        painter.rect_stroke(rect, 6.0, egui::Stroke::new(1.0_f32, BORDER_SUBTLE));

        let plot = egui::Rect::from_min_max(
            egui::pos2(rect.left() + 44.0, rect.top() + 14.0),
            egui::pos2(rect.right() - 12.0, rect.bottom() - 22.0),
        );

        if let Some(tex) = &self.campbell_tex {
            painter.image(
                tex.id(),
                plot,
                egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                egui::Color32::WHITE,
            );
        }
        painter.rect_stroke(plot, 2.0, egui::Stroke::new(1.0_f32, BORDER_SUBTLE));

        let spec = self.params.active_spec();
        let redline = spec.redline_rpm.max(1_000.0);
        let rpm_to_x =
            |r: f32| -> f32 { plot.left() + (r / redline).clamp(0.0, 1.0) * plot.width() };
        let hz_to_y = |hz: f32| -> f32 {
            let t = ((hz - 20.0) / (CAMPBELL_MAX_HZ - 20.0)).clamp(0.0, 1.0);
            plot.bottom() - t * plot.height()
        };

        // Horizontal frequency grid lines (fixed structural/pipe modes appear as horizontal bands!)
        let grid_col = egui::Color32::from_rgba_unmultiplied(180, 200, 225, 34);
        for hz in [500.0_f32, 1000.0, 1500.0, 2000.0, 2500.0, 3000.0] {
            let y = hz_to_y(hz);
            painter.line_segment(
                [egui::pos2(plot.left(), y), egui::pos2(plot.right(), y)],
                egui::Stroke::new(0.8_f32, grid_col),
            );
            painter.text(
                egui::pos2(plot.left() - 5.0, y),
                egui::Align2::RIGHT_CENTER,
                format!("{hz:.0}"),
                egui::FontId::monospace(8.5),
                TEXT_DIM,
            );
        }

        // Vertical RPM grid ticks (avoid colliding with the bottom-right "RPM" axis unit label)
        let rpm_step = if redline <= 3500.0 {
            500.0
        } else if redline <= 7500.0 {
            1000.0
        } else if redline <= 13_000.0 {
            2000.0
        } else {
            3000.0
        };
        let mut r_tick = rpm_step;
        while r_tick <= redline + 1.0 {
            let x = rpm_to_x(r_tick);
            painter.line_segment(
                [egui::pos2(x, plot.top()), egui::pos2(x, plot.bottom())],
                egui::Stroke::new(0.8_f32, grid_col),
            );
            if x < plot.right() - 28.0 {
                painter.text(
                    egui::pos2(x, plot.bottom() + 4.0),
                    egui::Align2::CENTER_TOP,
                    format!("{r_tick:.0}"),
                    egui::FontId::monospace(8.5),
                    TEXT_DIM,
                );
            }
            r_tick += rpm_step;
        }

        // Diagonal constant engine-order rays (`f = order * RPM / 60`, including 5x/10x for V10 & I5!)
        let fire_ord = if self.params.engine_mode == crate::engine::EngineMode::Custom {
            if spec.fuel_cycle.is_360_cycle() {
                spec.num_cylinders as f32
            } else {
                spec.num_cylinders as f32 * 0.5
            }
        } else {
            self.params.engine_mode.firing_order_mult()
        };
        let order_rays: &[f32] = &[0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0];
        let mut last_lbl_y = f32::INFINITY;
        for &ord in order_rays {
            let f_at_red = ord * redline / 60.0;
            if f_at_red < 60.0 {
                continue;
            }
            let start_rpm = (20.0 * 60.0 / ord).min(redline);
            let (end_rpm, end_hz) = if f_at_red <= CAMPBELL_MAX_HZ {
                (redline, f_at_red)
            } else {
                ((CAMPBELL_MAX_HZ * 60.0 / ord).min(redline), CAMPBELL_MAX_HZ)
            };
            let is_fire = (ord - fire_ord).abs() < 0.05;
            let is_harm = (ord - fire_ord * 2.0).abs() < 0.05;
            let is_half = (ord - fire_ord * 0.5).abs() < 0.05;
            let col = if is_fire {
                egui::Color32::from_rgba_unmultiplied(66, 232, 165, 175)
            } else if is_harm {
                egui::Color32::from_rgba_unmultiplied(255, 192, 72, 130)
            } else if is_half {
                egui::Color32::from_rgba_unmultiplied(178, 136, 255, 125)
            } else {
                egui::Color32::from_rgba_unmultiplied(185, 205, 230, 52)
            };
            let width = if is_fire { 1.4_f32 } else { 0.85_f32 };
            let p0 = egui::pos2(rpm_to_x(start_rpm), hz_to_y(20.0));
            let p1 = egui::pos2(rpm_to_x(end_rpm), hz_to_y(end_hz));
            painter.line_segment([p0, p1], egui::Stroke::new(width, col));
            let lbl_y = (p1.y + 2.0).clamp(plot.top() + 2.0, plot.bottom() - 12.0);
            // Skip cramped non-primary labels at low RPM (e.g. Scania 2,300 RPM) so text stays crisp
            if is_fire
                || is_harm
                || (last_lbl_y - lbl_y).abs() >= 11.0
                || end_hz >= CAMPBELL_MAX_HZ - 1.0
            {
                let lbl = if (ord.fract()).abs() < 0.01 {
                    format!("{ord:.0}x")
                } else {
                    format!("{ord:.1}x")
                };
                painter.text(
                    egui::pos2(p1.x - 3.0, lbl_y),
                    egui::Align2::RIGHT_TOP,
                    lbl,
                    egui::FontId::monospace(if is_fire { 9.5 } else { 8.0 }),
                    col,
                );
                if end_hz < CAMPBELL_MAX_HZ - 1.0 {
                    last_lbl_y = lbl_y;
                }
            }
        }

        // Live vertical RPM cursor line
        if self.telemetry.actual_rpm > 50.0 {
            let cx = rpm_to_x(self.telemetry.actual_rpm);
            painter.line_segment(
                [egui::pos2(cx, plot.top()), egui::pos2(cx, plot.bottom())],
                egui::Stroke::new(
                    1.3_f32,
                    egui::Color32::from_rgba_unmultiplied(255, 255, 255, 185),
                ),
            );
        }

        painter.text(
            egui::pos2(rect.left() + 6.0, rect.top() + 3.0),
            egui::Align2::LEFT_TOP,
            "Hz",
            egui::FontId::monospace(8.5),
            TEXT_DIM,
        );
        painter.text(
            egui::pos2(plot.right(), rect.bottom() - 4.0),
            egui::Align2::RIGHT_BOTTOM,
            "RPM",
            egui::FontId::monospace(8.5),
            TEXT_DIM,
        );
    }

    /// Live Chassis Dyno Pull Chart plotting 0D-IMEP-derived Flywheel Torque (Nm), Power (hp),
    /// and Boost (bar) vs RPM, with optional Ghost Run overlay for instant hardware A/B deltas!
    pub(super) fn draw_dyno_chart(&mut self, ui: &mut egui::Ui, height: f32) {
        let mut run_pull = false;
        let mut pin_ghost = false;
        let mut clear_runs = false;
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new("CHASSIS DYNO PULL")
                    .monospace()
                    .strong()
                    .size(10.5)
                    .color(ACCENT_AMBER),
            );
            ui.add_space(4.0);
            ui.selectable_value(&mut self.dyno_units, DynoUnits::NmHp, "Nm/hp");
            ui.selectable_value(&mut self.dyno_units, DynoUnits::LbFtHp, "lb-ft/hp");
            ui.selectable_value(&mut self.dyno_units, DynoUnits::NmKw, "Nm/kW");
            ui.add_space(6.0);
            ui.selectable_value(&mut self.dyno_smoothing, DynoSmoothing::Raw, "SF 0")
                .on_hover_text("Smoothing 0: raw unsmoothed live torque samples");
            ui.selectable_value(&mut self.dyno_smoothing, DynoSmoothing::Sf3, "SF 3")
                .on_hover_text("Smoothing 3: light zero-phase Gaussian filter");
            ui.selectable_value(&mut self.dyno_smoothing, DynoSmoothing::Sf5, "SF 5")
                .on_hover_text("Smoothing 5: SAE / Dynojet standard zero-phase filter");
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button("Clear").clicked() {
                    clear_runs = true;
                }
                if ui
                    .add_enabled(
                        !self.dyno_run_current.is_empty(),
                        egui::Button::new(egui::RichText::new("Pin Ghost").size(10.5)),
                    )
                    .on_hover_text(
                        "Pins the current dyno curve as a translucent Ghost Run so you can swap hardware & compare!",
                    )
                    .clicked()
                {
                    pin_ghost = true;
                }
                if ui
                    .small_button(if self.telemetry.dyno_pull_active {
                        "● Sweeping..."
                    } else {
                        "▶ Run Pull [P]"
                    })
                    .clicked()
                {
                    run_pull = true;
                }
            });
        });
        if clear_runs {
            self.dyno_run_current.clear();
            self.dyno_run_ghost.clear();
            self.dyno_run_current_label.clear();
            self.dyno_run_ghost_label.clear();
        }
        if pin_ghost && !self.dyno_run_current.is_empty() {
            self.dyno_run_ghost = self.dyno_run_current.clone();
            self.dyno_run_ghost_label = self.dyno_run_current_label.clone();
        }
        if run_pull {
            self.trigger_dyno_pull_ui();
        }

        let plot_outer_h = (height - 24.0).max(160.0);
        let avail_w = ui.available_width().max(260.0);
        let (rect, _) =
            ui.allocate_exact_size(egui::vec2(avail_w, plot_outer_h), egui::Sense::hover());
        let painter = ui.painter_at(rect);

        painter.rect_filled(rect, 6.0, egui::Color32::from_rgb(10, 13, 20));
        painter.rect_stroke(rect, 6.0, egui::Stroke::new(1.0_f32, BORDER_SUBTLE));

        let plot = egui::Rect::from_min_max(
            egui::pos2(rect.left() + 52.0, rect.top() + 38.0),
            egui::pos2(rect.right() - 52.0, rect.bottom() - 24.0),
        );
        painter.rect_filled(plot, 3.0, egui::Color32::from_rgb(7, 10, 15));
        painter.rect_stroke(plot, 3.0, egui::Stroke::new(1.0_f32, BORDER_SUBTLE));

        let spec = self.params.active_spec();
        let min_rpm = spec.idle_rpm;
        let max_rpm = spec.redline_rpm.max(min_rpm + 500.0);
        let rpm_span = (max_rpm - min_rpm).max(500.0);

        let (tq_scale, pwr_scale, tq_unit, pwr_unit, unified_cross_rpm) = match self.dyno_units {
            DynoUnits::NmHp => (1.0_f32, 1.0_f32, "Nm", "hp", None),
            DynoUnits::LbFtHp => (0.737_562_f32, 1.0_f32, "lb-ft", "hp", Some(5_252.0_f32)),
            DynoUnits::NmKw => (1.0_f32, 0.745_7_f32, "Nm", "kW", Some(9_549.0_f32)),
        };

        // Zero-phase RPM-domain Gaussian smoothing (equivalent to Dynojet SF 0 / SF 3 / SF 5):
        // preserves exact peak RPM without phase lag and recomputes `power_hp` from smoothed
        // torque so Torque & Power stay mathematically locked at 5,252 / 9,549 RPM.
        let smooth_trace = |raw: &[super::DynoPoint]| -> Vec<super::DynoPoint> {
            let sigma_rpm = match self.dyno_smoothing {
                DynoSmoothing::Raw => return raw.to_vec(),
                DynoSmoothing::Sf3 => (rpm_span * 0.018).clamp(30.0, 180.0),
                DynoSmoothing::Sf5 => (rpm_span * 0.036).clamp(60.0, 340.0),
            };
            if raw.len() < 3 {
                return raw.to_vec();
            }
            let inv_2sig2 = 0.5 / (sigma_rpm * sigma_rpm);
            let cutoff = sigma_rpm * 2.8;
            raw.iter()
                .map(|p| {
                    let mut w_sum = 0.0f32;
                    let mut tq_sum = 0.0f32;
                    let mut boost_sum = 0.0f32;
                    for q in raw {
                        let dr = q.rpm - p.rpm;
                        if dr.abs() > cutoff {
                            continue;
                        }
                        let w = (-dr * dr * inv_2sig2).exp();
                        w_sum += w;
                        tq_sum += w * q.torque_nm;
                        boost_sum += w * q.boost_bar;
                    }
                    let tq = if w_sum > 1e-6 {
                        tq_sum / w_sum
                    } else {
                        p.torque_nm
                    };
                    let boost = if w_sum > 1e-6 {
                        boost_sum / w_sum
                    } else {
                        p.boost_bar
                    };
                    super::DynoPoint {
                        rpm: p.rpm,
                        torque_nm: tq,
                        power_hp: (tq.max(0.0) * p.rpm) / 7127.0,
                        boost_bar: boost,
                    }
                })
                .collect()
        };

        let cur_trace = smooth_trace(&self.dyno_run_current);
        let ghost_trace = smooth_trace(&self.dyno_run_ghost);

        let peak_stats = |pts: &[super::DynoPoint]| -> (f32, f32, f32, f32) {
            let mut max_tq = 0.0f32;
            let mut tq_rpm = 0.0f32;
            let mut max_pwr = 0.0f32;
            let mut pwr_rpm = 0.0f32;
            for p in pts {
                let tq = p.torque_nm * tq_scale;
                let pwr = p.power_hp * pwr_scale;
                if tq > max_tq {
                    max_tq = tq;
                    tq_rpm = p.rpm;
                }
                if pwr > max_pwr {
                    max_pwr = pwr;
                    pwr_rpm = p.rpm;
                }
            }
            (max_tq, tq_rpm, max_pwr, pwr_rpm)
        };

        let (cur_tq, cur_tq_rpm, cur_hp, cur_hp_rpm) = peak_stats(&cur_trace);
        let (gh_tq, _, gh_hp, _) = peak_stats(&ghost_trace);

        let est_tq = spec.peak_torque_nm as f32 * tq_scale;
        let est_pwr = ((spec.peak_torque_nm as f32 * max_rpm * 0.85) / 7127.0) * pwr_scale;
        let raw_max_tq = (est_tq * 1.25)
            .max(cur_tq * 1.15)
            .max(gh_tq * 1.15)
            .max(60.0);
        let raw_max_pwr = (est_pwr * 1.25)
            .max(cur_hp * 1.15)
            .max(gh_hp * 1.15)
            .max(60.0);
        let (y_max_tq, y_max_hp) = if unified_cross_rpm.is_some() {
            let shared = raw_max_tq.max(raw_max_pwr);
            (shared, shared)
        } else {
            (raw_max_tq, raw_max_pwr)
        };

        let rpm_to_x = |r: f32| -> f32 {
            let t = ((r - min_rpm) / (max_rpm - min_rpm)).clamp(0.0, 1.0);
            plot.left() + t * plot.width()
        };
        let tq_to_y = |tq_nm: f32| -> f32 {
            let t = ((tq_nm * tq_scale) / y_max_tq).clamp(0.0, 1.0);
            plot.bottom() - t * plot.height()
        };
        let hp_to_y = |hp: f32| -> f32 {
            let t = ((hp * pwr_scale) / y_max_hp).clamp(0.0, 1.0);
            plot.bottom() - t * plot.height()
        };

        // Horizontal grid & Y axes (Left: Torque amber, Right: Power cyan)
        let grid_stroke = egui::Stroke::new(0.8_f32, egui::Color32::from_rgb(28, 36, 48));
        for step in 1..=4 {
            let f = step as f32 / 4.0;
            let y = plot.bottom() - f * plot.height();
            painter.line_segment(
                [egui::pos2(plot.left(), y), egui::pos2(plot.right(), y)],
                grid_stroke,
            );
            painter.text(
                egui::pos2(plot.left() - 6.0, y),
                egui::Align2::RIGHT_CENTER,
                format!("{:.0}", f * y_max_tq),
                egui::FontId::monospace(8.5),
                ACCENT_AMBER,
            );
            painter.text(
                egui::pos2(plot.right() + 6.0, y),
                egui::Align2::LEFT_CENTER,
                format!("{:.0}", f * y_max_hp),
                egui::FontId::monospace(8.5),
                ACCENT_CYAN,
            );
        }
        painter.text(
            egui::pos2(plot.left() - 6.0, plot.top() - 4.0),
            egui::Align2::RIGHT_BOTTOM,
            tq_unit,
            egui::FontId::monospace(8.5),
            ACCENT_AMBER,
        );
        painter.text(
            egui::pos2(plot.right() + 6.0, plot.top() - 4.0),
            egui::Align2::LEFT_BOTTOM,
            pwr_unit,
            egui::FontId::monospace(8.5),
            ACCENT_CYAN,
        );

        // Optional mathematical crossing reference line (5,252 RPM for lb-ft/hp, 9,549 RPM for Nm/kW)
        if let Some(cross_rpm) = unified_cross_rpm {
            if cross_rpm > min_rpm && cross_rpm < max_rpm {
                let cx = rpm_to_x(cross_rpm);
                let c_col = egui::Color32::from_rgba_unmultiplied(168, 132, 255, 110);
                painter.line_segment(
                    [egui::pos2(cx, plot.top()), egui::pos2(cx, plot.bottom())],
                    egui::Stroke::new(1.0_f32, c_col),
                );
                painter.text(
                    egui::pos2(cx + 3.0, plot.top() + 3.0),
                    egui::Align2::LEFT_TOP,
                    format!("{cross_rpm:.0}×"),
                    egui::FontId::monospace(8.0),
                    c_col,
                );
            }
        }

        // Vertical RPM grid ticks
        let rpm_step = if max_rpm <= 3500.0 {
            500.0
        } else if max_rpm <= 7500.0 {
            1000.0
        } else if max_rpm <= 13_000.0 {
            1500.0
        } else {
            2500.0
        };
        let mut r = ((min_rpm / rpm_step).ceil()) * rpm_step;
        while r <= max_rpm {
            let x = rpm_to_x(r);
            painter.line_segment(
                [egui::pos2(x, plot.top()), egui::pos2(x, plot.bottom())],
                grid_stroke,
            );
            painter.text(
                egui::pos2(x, plot.bottom() + 4.0),
                egui::Align2::CENTER_TOP,
                format!("{r:.0}"),
                egui::FontId::monospace(8.5),
                TEXT_DIM,
            );
            r += rpm_step;
        }

        // Ghost run traces (translucent)
        if ghost_trace.len() >= 2 {
            let g_tq_pts: Vec<egui::Pos2> = ghost_trace
                .iter()
                .map(|p| egui::pos2(rpm_to_x(p.rpm), tq_to_y(p.torque_nm)))
                .collect();
            let g_hp_pts: Vec<egui::Pos2> = ghost_trace
                .iter()
                .map(|p| egui::pos2(rpm_to_x(p.rpm), hp_to_y(p.power_hp)))
                .collect();
            painter.add(egui::Shape::line(
                g_tq_pts,
                egui::Stroke::new(
                    1.4_f32,
                    egui::Color32::from_rgba_unmultiplied(255, 182, 54, 82),
                ),
            ));
            painter.add(egui::Shape::line(
                g_hp_pts,
                egui::Stroke::new(
                    1.4_f32,
                    egui::Color32::from_rgba_unmultiplied(58, 208, 252, 82),
                ),
            ));
        }

        // Current run traces (Torque Nm = Amber, Power hp = Cyan, Boost bar = Violet)
        if cur_trace.len() >= 2 {
            let tq_pts: Vec<egui::Pos2> = cur_trace
                .iter()
                .map(|p| egui::pos2(rpm_to_x(p.rpm), tq_to_y(p.torque_nm)))
                .collect();
            let hp_pts: Vec<egui::Pos2> = cur_trace
                .iter()
                .map(|p| egui::pos2(rpm_to_x(p.rpm), hp_to_y(p.power_hp)))
                .collect();
            let any_boost = cur_trace.iter().any(|p| p.boost_bar > 0.05);
            if any_boost {
                let b_pts: Vec<egui::Pos2> = cur_trace
                    .iter()
                    .map(|p| {
                        let bt = (p.boost_bar / 2.2).clamp(0.0, 1.0);
                        egui::pos2(rpm_to_x(p.rpm), plot.bottom() - bt * plot.height())
                    })
                    .collect();
                painter.add(egui::Shape::line(
                    b_pts,
                    egui::Stroke::new(
                        1.1_f32,
                        egui::Color32::from_rgba_unmultiplied(168, 132, 255, 145),
                    ),
                ));
            }
            painter.add(egui::Shape::line(
                tq_pts,
                egui::Stroke::new(2.1_f32, ACCENT_AMBER),
            ));
            painter.add(egui::Shape::line(
                hp_pts,
                egui::Stroke::new(2.1_f32, ACCENT_CYAN),
            ));
        } else {
            painter.text(
                plot.center(),
                egui::Align2::CENTER_CENTER,
                "Press  ▶ Run Pull [P]  to sweep 100% WOT from idle to redline",
                egui::FontId::monospace(11.5),
                TEXT_MUTED,
            );
        }

        // Live operating point marker
        if self.telemetry.actual_rpm >= min_rpm && self.telemetry.torque_nm > 1.0 {
            let lx = rpm_to_x(self.telemetry.actual_rpm);
            painter.circle_filled(
                egui::pos2(lx, tq_to_y(self.telemetry.torque_nm)),
                3.6,
                ACCENT_AMBER,
            );
            painter.circle_filled(
                egui::pos2(lx, hp_to_y(self.telemetry.power_hp)),
                3.6,
                ACCENT_CYAN,
            );
        }

        // Peak callout header inside card
        let peak_line = if cur_hp > 1.0 {
            if gh_hp > 1.0 {
                format!(
                    "PEAK: {cur_hp:.0} {pwr_unit} ({:+.0}) @ {cur_hp_rpm:.0} RPM   |   {cur_tq:.0} {tq_unit} ({:+.0}) @ {cur_tq_rpm:.0} RPM",
                    cur_hp - gh_hp,
                    cur_tq - gh_tq,
                )
            } else {
                format!(
                    "PEAK: {cur_hp:.0} {pwr_unit} @ {cur_hp_rpm:.0} RPM   |   {cur_tq:.0} {tq_unit} @ {cur_tq_rpm:.0} RPM"
                )
            }
        } else {
            format!(
                "LIVE: {:.0} {pwr_unit}  /  {:.0} {tq_unit} @ {:.0} RPM",
                self.telemetry.power_hp.max(0.0) * pwr_scale,
                self.telemetry.torque_nm.max(0.0) * tq_scale,
                self.telemetry.actual_rpm
            )
        };
        painter.text(
            egui::pos2(plot.left(), rect.top() + 7.0),
            egui::Align2::LEFT_TOP,
            peak_line,
            egui::FontId::monospace(10.5),
            TEXT_PRIMARY,
        );
        if !self.dyno_run_ghost_label.is_empty() {
            painter.text(
                egui::pos2(plot.right() - 6.0, plot.top() + 5.0),
                egui::Align2::RIGHT_TOP,
                format!("GHOST: {}", self.dyno_run_ghost_label),
                egui::FontId::monospace(9.0),
                TEXT_DIM,
            );
        }
    }

    /// GT-Power–style 0°–720° Gas-Exchange & Port-Wave Analyser for Cylinder 1:
    /// - Top pane: Zoomed Intake Port Pressure `P_in(θ)`, Exhaust Port Pressure `P_ex(θ)`,
    ///   and Cylinder Pressure `P_cyl(θ)` (`bar`) with Overlap Scavenging (cyan) vs
    ///   Exhaust Reversion (red) and Late-Intake Ram-Charging (green) vs Blowback (amber) fills.
    /// - Bottom pane: Shared-axis Intake & Exhaust Valve Lift (`EVO–EVC`, `IVO–IVC`) and overlap band.
    pub(super) fn draw_gas_exchange_plot(&self, ui: &mut egui::Ui, height: f32) {
        let avail_w = ui.available_width().max(260.0);
        let (rect, _) = ui.allocate_exact_size(egui::vec2(avail_w, height), egui::Sense::hover());
        let painter = ui.painter_at(rect);

        painter.rect_filled(rect, 6.0, egui::Color32::from_rgb(10, 13, 20));
        painter.rect_stroke(rect, 6.0, egui::Stroke::new(1.0_f32, BORDER_SUBTLE));

        let ind = &self.indicator;
        let deg_scale = if ind.is_360_cycle { 0.5_f32 } else { 1.0_f32 };
        let max_deg_lbl = if ind.is_360_cycle {
            360.0_f32
        } else {
            720.0_f32
        };

        // Compute quantitative gas-exchange metrics directly from live 180-bin port traces
        let mut ovlp_dp_sum = 0.0_f32;
        let mut ovlp_cnt = 0usize;
        let mut ram_dp_peak = -99.0_f32;
        let mut ram_dp_mean_sum = 0.0_f32;
        let mut ram_cnt = 0usize;
        let mut max_port_p = 1.6_f32;

        for (bin, (((&p_in, &p_ex), &p_cyl), (&l_in, &l_ex))) in ind
            .p_in_port_bar
            .iter()
            .zip(ind.p_ex_port_bar.iter())
            .zip(ind.p_bar.iter())
            .zip(ind.in_lift.iter().zip(ind.ex_lift.iter()))
            .enumerate()
        {
            max_port_p = max_port_p.max(p_in).max(p_ex);
            let deg = (bin as f32) * (720.0 / INDICATOR_BINS as f32);
            if l_in > 0.025 && l_ex > 0.025 {
                ovlp_dp_sum += p_in - p_ex;
                ovlp_cnt += 1;
            }
            if l_in > 0.025 && l_ex <= 0.025 && deg >= 480.0 && deg <= ind.ivc_deg {
                let dp_ram = p_in - p_cyl;
                ram_dp_peak = ram_dp_peak.max(dp_ram);
                ram_dp_mean_sum += dp_ram;
                ram_cnt += 1;
            }
        }
        let mean_ovlp_dp = if ovlp_cnt > 0 {
            ovlp_dp_sum / (ovlp_cnt as f32)
        } else {
            0.0
        };
        let mean_ram_dp = if ram_cnt > 0 {
            ram_dp_mean_sum / (ram_cnt as f32)
        } else {
            0.0
        };
        let ovlp_deg = (ind.evc_deg - ind.ivo_deg).max(0.0) * deg_scale;
        let bp_kpa = ind.backpressure_bar * 100.0;

        // Top quantitative engineering HUD
        let (ovlp_tag, ovlp_col) = if ovlp_cnt == 0 {
            ("OVLP --".to_string(), TEXT_DIM)
        } else if mean_ovlp_dp >= 0.01 {
            (format!("OVLP ΔP {mean_ovlp_dp:+.2} bar SCAV"), ACCENT_CYAN)
        } else if mean_ovlp_dp <= -0.01 {
            (format!("OVLP ΔP {mean_ovlp_dp:+.2} bar REV"), ACCENT_RED)
        } else {
            (format!("OVLP ΔP {mean_ovlp_dp:+.2} bar NEUT"), TEXT_MUTED)
        };
        let (ram_tag, ram_col) = if ram_cnt == 0 {
            ("RAM --".to_string(), TEXT_DIM)
        } else if mean_ram_dp >= 0.01 {
            (format!("IVC RAM {ram_dp_peak:+.2} bar"), ACCENT_GREEN)
        } else {
            (format!("IVC BLOWBACK {mean_ram_dp:+.2} bar"), ACCENT_AMBER)
        };

        painter.text(
            rect.left_top() + egui::vec2(10.0, 6.0),
            egui::Align2::LEFT_TOP,
            format!(
                "GAS EXCHANGE (0°–{max_deg_lbl:.0}°)  |  BP {bp_kpa:.1} kPa  |  VE {:.0}%  |  OVLP {ovlp_deg:.0}°",
                ind.trapped_ve_pct
            ),
            egui::FontId::monospace(10.2),
            TEXT_PRIMARY,
        );
        painter.text(
            egui::pos2(rect.right() - 10.0, rect.top() + 6.0),
            egui::Align2::RIGHT_TOP,
            format!("{ovlp_tag}   ·   {ram_tag}"),
            egui::FontId::monospace(10.0),
            if ovlp_cnt > 0 && mean_ovlp_dp < -0.01 {
                ovlp_col
            } else if ram_cnt > 0 && mean_ram_dp >= 0.01 {
                ram_col
            } else {
                ovlp_col
            },
        );

        let pad_l = 42.0;
        let pad_r = 12.0;
        let pad_t = 24.0;
        let pad_b = 26.0;
        let pane_gap = 10.0;
        let inner_h = (rect.height() - pad_t - pad_b - pane_gap).max(100.0);
        let p_pane_h = (inner_h * 0.67).max(70.0);
        let l_pane_h = (inner_h - p_pane_h).max(36.0);

        let p_box = egui::Rect::from_min_max(
            egui::pos2(rect.left() + pad_l, rect.top() + pad_t),
            egui::pos2(rect.right() - pad_r, rect.top() + pad_t + p_pane_h),
        );
        let l_box = egui::Rect::from_min_max(
            egui::pos2(p_box.left(), p_box.bottom() + pane_gap),
            egui::pos2(p_box.right(), p_box.bottom() + pane_gap + l_pane_h),
        );

        for box_r in [p_box, l_box] {
            painter.rect_filled(box_r, 3.0, egui::Color32::from_rgb(13, 17, 25));
            painter.rect_stroke(box_r, 3.0, egui::Stroke::new(1.0_f32, BORDER_SUBTLE));
        }

        let deg_to_x =
            |deg: f32| -> f32 { p_box.left() + (deg / 720.0).clamp(0.0, 1.0) * p_box.width() };
        let y_max_p = ((max_port_p * 1.18 * 2.0).ceil() * 0.5).clamp(2.5, 4.5);
        let p_to_y =
            |p: f32| -> f32 { p_box.bottom() - (p / y_max_p).clamp(0.0, 1.0) * p_box.height() };
        let lift_to_y =
            |l: f32| -> f32 { l_box.bottom() - (l / 1.25).clamp(0.0, 1.0) * l_box.height() };

        // Vertical valve-overlap highlight band across both panes
        if ind.evc_deg > ind.ivo_deg {
            let x_ivo = deg_to_x(ind.ivo_deg);
            let x_evc = deg_to_x(ind.evc_deg);
            let band_col = if mean_ovlp_dp >= 0.0 {
                egui::Color32::from_rgba_unmultiplied(58, 208, 252, 18)
            } else {
                egui::Color32::from_rgba_unmultiplied(245, 78, 68, 22)
            };
            painter.rect_filled(
                egui::Rect::from_min_max(
                    egui::pos2(x_ivo, p_box.top()),
                    egui::pos2(x_evc, p_box.bottom()),
                ),
                0.0,
                band_col,
            );
            painter.rect_filled(
                egui::Rect::from_min_max(
                    egui::pos2(x_ivo, l_box.top()),
                    egui::pos2(x_evc, l_box.bottom()),
                ),
                0.0,
                band_col,
            );
        }

        // Shared vertical crank-angle grid lines (180° BDC, 360° TDC Overlap, 540° BDC)
        let grid_col = egui::Color32::from_rgb(24, 30, 42);
        for &(deg, lbl_720, lbl_360, highlight) in &[
            (180.0_f32, "180° BDC", "90°", false),
            (360.0_f32, "360° TDC OVLP", "180°", true),
            (540.0_f32, "540° BDC", "270°", false),
        ] {
            let x = deg_to_x(deg);
            let stroke = if highlight {
                egui::Stroke::new(
                    1.0_f32,
                    egui::Color32::from_rgba_unmultiplied(168, 132, 255, 85),
                )
            } else {
                egui::Stroke::new(1.0_f32, grid_col)
            };
            painter.line_segment(
                [egui::pos2(x, p_box.top()), egui::pos2(x, p_box.bottom())],
                stroke,
            );
            painter.line_segment(
                [egui::pos2(x, l_box.top()), egui::pos2(x, l_box.bottom())],
                stroke,
            );
            painter.text(
                egui::pos2(x, l_box.bottom() + 2.0),
                egui::Align2::CENTER_TOP,
                if ind.is_360_cycle { lbl_360 } else { lbl_720 },
                egui::FontId::monospace(8.3),
                if highlight { ACCENT_VIOLET } else { TEXT_DIM },
            );
        }

        // Horizontal pressure grid lines & 1.0 bar ATM reference
        let p_step = if y_max_p > 3.5 { 1.0_f32 } else { 0.5_f32 };
        let mut p_tick = p_step;
        while p_tick < y_max_p - 0.01 {
            let y = p_to_y(p_tick);
            let is_atm = (p_tick - 1.0).abs() < 0.01;
            painter.line_segment(
                [egui::pos2(p_box.left(), y), egui::pos2(p_box.right(), y)],
                egui::Stroke::new(
                    1.0_f32,
                    if is_atm {
                        egui::Color32::from_rgba_unmultiplied(138, 152, 174, 95)
                    } else {
                        grid_col
                    },
                ),
            );
            painter.text(
                egui::pos2(p_box.left() - 4.0, y),
                egui::Align2::RIGHT_CENTER,
                if is_atm {
                    "1.0".to_string()
                } else {
                    format!("{p_tick:.1}")
                },
                egui::FontId::monospace(8.3),
                if is_atm { TEXT_MUTED } else { TEXT_DIM },
            );
            p_tick += p_step;
        }
        painter.text(
            egui::pos2(p_box.left() - 4.0, p_box.top() + 2.0),
            egui::Align2::RIGHT_TOP,
            format!("{y_max_p:.1}b"),
            egui::FontId::monospace(8.3),
            TEXT_DIM,
        );
        painter.text(
            egui::pos2(l_box.left() - 4.0, l_box.center().y),
            egui::Align2::RIGHT_CENTER,
            "LIFT",
            egui::FontId::monospace(8.0),
            TEXT_DIM,
        );

        // Shaded delta zones (Overlap Scavenging vs Reversion & Late-Intake Ram-Charging vs Blowback)
        let bin_w_deg = 720.0 / (INDICATOR_BINS as f32);
        for bin in 0..(INDICATOR_BINS - 1) {
            let d0 = (bin as f32) * bin_w_deg;
            let d1 = ((bin + 1) as f32) * bin_w_deg;
            let x0 = deg_to_x(d0);
            let x1 = deg_to_x(d1);

            let l_in0 = ind.in_lift[bin];
            let l_ex0 = ind.ex_lift[bin];
            let p_in0 = ind.p_in_port_bar[bin];
            let p_in1 = ind.p_in_port_bar[bin + 1];
            let p_ex0 = ind.p_ex_port_bar[bin];
            let p_ex1 = ind.p_ex_port_bar[bin + 1];

            // 1. Overlap zone (both valves open): P_in vs P_ex
            if l_in0 > 0.025 && l_ex0 > 0.025 {
                let col = if (p_in0 + p_in1) >= (p_ex0 + p_ex1) {
                    egui::Color32::from_rgba_unmultiplied(58, 208, 252, 72)
                } else {
                    egui::Color32::from_rgba_unmultiplied(245, 78, 68, 78)
                };
                painter.add(egui::Shape::convex_polygon(
                    vec![
                        egui::pos2(x0, p_to_y(p_in0)),
                        egui::pos2(x1, p_to_y(p_in1)),
                        egui::pos2(x1, p_to_y(p_ex1)),
                        egui::pos2(x0, p_to_y(p_ex0)),
                    ],
                    col,
                    egui::Stroke::NONE,
                ));
            } else if l_in0 > 0.025 && d0 >= 480.0 && d0 <= ind.ivc_deg {
                // 2. Late-intake ram-charging vs blowback: P_in vs P_cyl
                let pc0 = ind.p_bar[bin].min(y_max_p);
                let pc1 = ind.p_bar[bin + 1].min(y_max_p);
                let col = if (p_in0 + p_in1) >= (pc0 + pc1) {
                    egui::Color32::from_rgba_unmultiplied(52, 206, 130, 62)
                } else {
                    egui::Color32::from_rgba_unmultiplied(255, 182, 54, 58)
                };
                painter.add(egui::Shape::convex_polygon(
                    vec![
                        egui::pos2(x0, p_to_y(p_in0)),
                        egui::pos2(x1, p_to_y(p_in1)),
                        egui::pos2(x1, p_to_y(pc1)),
                        egui::pos2(x0, p_to_y(pc0)),
                    ],
                    col,
                    egui::Stroke::NONE,
                ));
            }
        }

        // Plot P_cyl (zoomed), P_ex_port, and P_in_port
        let mut pts_cyl = Vec::with_capacity(INDICATOR_BINS);
        let mut pts_ex = Vec::with_capacity(INDICATOR_BINS);
        let mut pts_in = Vec::with_capacity(INDICATOR_BINS);
        let mut pts_lex = Vec::with_capacity(INDICATOR_BINS);
        let mut pts_lin = Vec::with_capacity(INDICATOR_BINS);

        for (bin, (((&pc, &pe), &pi), (&li, &le))) in ind
            .p_bar
            .iter()
            .zip(ind.p_ex_port_bar.iter())
            .zip(ind.p_in_port_bar.iter())
            .zip(ind.in_lift.iter().zip(ind.ex_lift.iter()))
            .enumerate()
        {
            let x = deg_to_x((bin as f32) * bin_w_deg);
            pts_cyl.push(egui::pos2(x, p_to_y(pc.min(y_max_p))));
            pts_ex.push(egui::pos2(x, p_to_y(pe)));
            pts_in.push(egui::pos2(x, p_to_y(pi)));
            pts_lex.push(egui::pos2(x, lift_to_y(le)));
            pts_lin.push(egui::pos2(x, lift_to_y(li)));
        }

        painter.add(egui::Shape::line(
            pts_cyl,
            egui::Stroke::new(
                1.3_f32,
                egui::Color32::from_rgba_unmultiplied(195, 182, 245, 165),
            ),
        ));
        painter.add(egui::Shape::line(
            pts_ex,
            egui::Stroke::new(2.0_f32, ACCENT_AMBER),
        ));
        painter.add(egui::Shape::line(
            pts_in,
            egui::Stroke::new(2.0_f32, ACCENT_CYAN),
        ));

        // Valve lift curves in lower pane + event labels
        painter.add(egui::Shape::line(
            pts_lex,
            egui::Stroke::new(1.8_f32, ACCENT_AMBER),
        ));
        painter.add(egui::Shape::line(
            pts_lin,
            egui::Stroke::new(1.8_f32, ACCENT_CYAN),
        ));

        for &(deg, tag, col, align_top) in &[
            (ind.evo_deg, "EVO", ACCENT_AMBER, true),
            (ind.evc_deg, "EVC", ACCENT_AMBER, false),
            (ind.ivo_deg, "IVO", ACCENT_CYAN, true),
            (ind.ivc_deg, "IVC", ACCENT_CYAN, false),
        ] {
            let x = deg_to_x(deg);
            painter.line_segment(
                [egui::pos2(x, l_box.top()), egui::pos2(x, l_box.bottom())],
                egui::Stroke::new(
                    1.0_f32,
                    egui::Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 110),
                ),
            );
            let y_lbl = if align_top {
                l_box.top() + 2.0
            } else {
                l_box.bottom() - 2.0
            };
            painter.text(
                egui::pos2(x + 2.0, y_lbl),
                if align_top {
                    egui::Align2::LEFT_TOP
                } else {
                    egui::Align2::LEFT_BOTTOM
                },
                format!("{tag} {:.0}°", deg * deg_scale),
                egui::FontId::monospace(8.0),
                col,
            );
        }

        // Live crank cursor across both panes
        let cx = deg_to_x(ind.crank_deg);
        let cur_stroke = egui::Stroke::new(
            1.0_f32,
            egui::Color32::from_rgba_unmultiplied(255, 255, 255, 70),
        );
        painter.line_segment(
            [egui::pos2(cx, p_box.top()), egui::pos2(cx, p_box.bottom())],
            cur_stroke,
        );
        painter.line_segment(
            [egui::pos2(cx, l_box.top()), egui::pos2(cx, l_box.bottom())],
            cur_stroke,
        );

        // Compact colour legend inside top-left of pressure pane (DPI-safe fixed columns)
        let ly = p_box.top() + 8.0;
        for &(dx, col, txt) in &[
            (10.0_f32, ACCENT_CYAN, "Intake Port (1D)"),
            (126.0_f32, ACCENT_AMBER, "Exhaust Port (1D)"),
            (
                248.0_f32,
                egui::Color32::from_rgb(195, 182, 245),
                "Cylinder (zoom)",
            ),
        ] {
            let x = p_box.left() + dx;
            painter.circle_filled(egui::pos2(x, ly), 3.0, col);
            painter.text(
                egui::pos2(x + 6.0, ly),
                egui::Align2::LEFT_CENTER,
                txt,
                egui::FontId::monospace(8.5),
                TEXT_MUTED,
            );
        }
    }
}
