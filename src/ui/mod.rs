//! Motorsport telemetry `eframe` / `egui` user interface for the WaveForm 1D Acoustic Waveguide Simulator.
//!
//! Submodules:
//! - [`theme`]: Colour palette, motorsport dark theme, layout cards, and engine catalogue groups.
//! - [`cockpit`]: Top bar, pinned live cockpit, LED tach, boost bar, and global hotkeys.
//! - [`tabs`]: `Engine`, `Exhaust`, `Custom`, and `Studio` configuration tabs.
//! - [`analyser`]: Oscilloscope, logarithmic FFT, waterfall spectrogram, and `P–θ`/`P–V` indicator.

mod analyser;
mod cockpit;
mod tabs;
mod theme;

use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

use eframe::egui;
use rustfft::num_complex::Complex;
use rustfft::{Fft, FftPlanner};

use crate::audio::{AudioEngine, AudioTelemetry, ControlParams, EnvironmentPreset};
use crate::engine::{
    CylinderFault, EngineMode, IndicatorFrame, InductionType, IntakeType, MAX_CYLINDERS,
};
use crate::presets::{
    analyze_reference_wav, default_presets_dir, default_recordings_dir, list_presets,
    list_recordings, ReferenceWavAnalysis, SavedPresetEntry, WavRecorder,
};
use crate::sim_bridge::{SimBridgeReceiver, SimBridgeSnapshot, DEFAULT_SIM_BRIDGE_PORT};
use crate::waveguide::{CrossoverType, ExhaustMaterial, HeaderPreset, MicPosition, MufflerType};

use theme::*;

/// Instant A/B Hardware Snapshot storing exhaust, intake, induction, acoustic space, and faults
/// while preserving live RPM, throttle, ignition, and load state for seamless mid-rev A/B swaps!
#[derive(Debug, Clone, Copy)]
pub(super) struct HardwareSnapshot {
    pub(super) induction: InductionType,
    pub(super) intake_type: IntakeType,
    pub(super) header_preset: HeaderPreset,
    pub(super) crossover: CrossoverType,
    pub(super) muffler: MufflerType,
    pub(super) material: ExhaustMaterial,
    pub(super) mic_position: MicPosition,
    pub(super) cat_enabled: bool,
    pub(super) resonator_enabled: bool,
    pub(super) intake_plenum_enabled: bool,
    pub(super) screamer_pipe_enabled: bool,
    pub(super) straight_cut_gearbox: bool,
    pub(super) environment: EnvironmentPreset,
    pub(super) intake_runner_len_m: f32,
    pub(super) primary_length_m: f32,
    pub(super) crossover_pos: f32,
    pub(super) tailpipe_length_m: f32,
    pub(super) j_pipe_target_hz: f32,
    pub(super) cam_duration_offset_deg: f32,
    pub(super) cam_lsa_offset_deg: f32,
    pub(super) cyl_faults: [CylinderFault; MAX_CYLINDERS],
}

impl HardwareSnapshot {
    pub(super) fn capture(p: &ControlParams) -> Self {
        Self {
            induction: p.induction,
            intake_type: p.intake_type,
            header_preset: p.header_preset,
            crossover: p.crossover,
            muffler: p.muffler,
            material: p.material,
            mic_position: p.mic_position,
            cat_enabled: p.cat_enabled,
            resonator_enabled: p.resonator_enabled,
            intake_plenum_enabled: p.intake_plenum_enabled,
            screamer_pipe_enabled: p.screamer_pipe_enabled,
            straight_cut_gearbox: p.straight_cut_gearbox,
            environment: p.environment,
            intake_runner_len_m: p.intake_runner_len_m,
            primary_length_m: p.primary_length_m,
            crossover_pos: p.crossover_pos,
            tailpipe_length_m: p.tailpipe_length_m,
            j_pipe_target_hz: p.j_pipe_target_hz,
            cam_duration_offset_deg: p.cam_duration_offset_deg,
            cam_lsa_offset_deg: p.cam_lsa_offset_deg,
            cyl_faults: p.cyl_faults,
        }
    }

    pub(super) fn apply_to(&self, p: &mut ControlParams) {
        p.induction = self.induction;
        p.intake_type = self.intake_type;
        p.header_preset = self.header_preset;
        p.crossover = self.crossover;
        p.muffler = self.muffler;
        p.material = self.material;
        p.mic_position = self.mic_position;
        p.cat_enabled = self.cat_enabled;
        p.resonator_enabled = self.resonator_enabled;
        p.intake_plenum_enabled = self.intake_plenum_enabled;
        p.screamer_pipe_enabled = self.screamer_pipe_enabled;
        p.straight_cut_gearbox = self.straight_cut_gearbox;
        p.environment = self.environment;
        p.intake_runner_len_m = self.intake_runner_len_m;
        p.primary_length_m = self.primary_length_m;
        p.crossover_pos = self.crossover_pos;
        p.tailpipe_length_m = self.tailpipe_length_m;
        p.j_pipe_target_hz = self.j_pipe_target_hz;
        p.cam_duration_offset_deg = self.cam_duration_offset_deg;
        p.cam_lsa_offset_deg = self.cam_lsa_offset_deg;
        p.cyl_faults = self.cyl_faults;
    }

    pub(super) fn summary(&self) -> String {
        let muf = match self.muffler {
            MufflerType::StraightPipe => "Straight",
            MufflerType::Sport => "Sport",
            MufflerType::Touring => "Touring",
            MufflerType::Valved => "Valved",
        };
        let hdr = match self.header_preset {
            HeaderPreset::EqualLength => "4-1 EL",
            HeaderPreset::TriY => "Tri-Y",
            HeaderPreset::UnequalLength => "UEL",
        };
        let cat = if self.cat_enabled { "Cat" } else { "Decat" };
        format!(
            "{} · {} · {hdr} · {muf} · {cat}",
            self.induction.short_label(),
            self.intake_type.short_label()
        )
    }
}

/// Single RPM-indexed data point captured during a live WOT Dyno Pull sweep.
#[derive(Debug, Clone, Copy)]
pub(super) struct DynoPoint {
    pub(super) rpm: f32,
    pub(super) torque_nm: f32,
    pub(super) power_hp: f32,
    pub(super) boost_bar: f32,
}

pub struct ExhaustApp {
    audio: AudioEngine,
    params: ControlParams,
    last_sent_params: Option<ControlParams>,
    telemetry: AudioTelemetry,
    indicator: IndicatorFrame,

    /// Active left-console tab & engine browser category filter.
    active_tab: ControlTab,
    engine_category: EngineCategory,

    /// Rolling mono waveform buffer received from the audio thread via `rtrb`.
    history: VecDeque<f32>,
    /// Reusable drain scratch buffer.
    drain_buf: Vec<f32>,

    /// Pre-planned FFT engine and reusable buffers (no per-frame allocations).
    fft: Arc<dyn Fft<f32>>,
    hann_window: Vec<f32>,
    fft_buf: Vec<Complex<f32>>,
    fft_scratch: Vec<Complex<f32>>,
    spectrum_db: Vec<f32>,
    peak_freq_hz: f32,

    /// Live Waterfall Spectrogram backing buffer & GPU texture handle.
    spectrum_view: SpectrumViewMode,
    waterfall_pixels: Vec<egui::Color32>,
    waterfall_tex: Option<egui::TextureHandle>,
    waterfall_dirty: bool,

    /// Live Campbell Order-Tracking Waterfall (Frequency vs RPM) backing buffer & texture handle.
    campbell_pixels: Vec<egui::Color32>,
    campbell_tex: Option<egui::TextureHandle>,
    campbell_dirty: bool,

    /// Instant A/B Hardware Snapshot Compare slots (toggled seamlessly mid-rev with `Tab`).
    ab_slot_a: Option<HardwareSnapshot>,
    ab_slot_b: Option<HardwareSnapshot>,
    ab_active: Option<u8>,

    /// Live Chassis Dyno Pull chart traces (current pull + optional pinned Ghost comparison run).
    dyno_run_current: Vec<DynoPoint>,
    dyno_run_current_label: String,
    dyno_run_ghost: Vec<DynoPoint>,
    dyno_run_ghost_label: String,
    dyno_was_active: bool,
    dyno_retrigger_pending: bool,
    dyno_units: DynoUnits,
    dyno_smoothing: DynoSmoothing,

    /// Phase 4: One-click streaming `.wav` recorder (drained off the lock-free audio tap).
    wav_recorder: Option<WavRecorder>,
    rec_drain_buf: Vec<(f32, f32)>,
    rec_status_msg: Option<String>,

    /// Phase 4: Human-readable `.wfpreset` Save / Load manager.
    preset_name_input: String,
    saved_presets: Vec<SavedPresetEntry>,
    selected_preset_idx: Option<usize>,
    preset_status_msg: Option<String>,
    preset_status_is_err: bool,

    /// NVH Calibration Suite: Reference `.wav` spectral overlay ("A/B Match").
    ref_wav: Option<ReferenceWavAnalysis>,
    ref_wav_path_input: String,
    ref_wav_status: Option<String>,
    ref_wav_level_match: bool,
    recordings_list: Vec<PathBuf>,

    /// Acoustic Tuning Advisor target RPM (for computing ideal intake runner, primary & crossover lengths).
    tuning_target_rpm: f32,

    /// External UDP Sim Telemetry Bridge (BeamNG.drive OutGauge / generic UDP).
    sim_bridge: Option<SimBridgeReceiver>,
    sim_bridge_port: u16,
    sim_bridge_snapshot: SimBridgeSnapshot,
    sim_bridge_status: Option<String>,
    sim_bridge_scale_rpm: bool,
    sim_bridge_source_redline: f32,
}

impl ExhaustApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        apply_motorsport_theme(&cc.egui_ctx);

        let mut planner = FftPlanner::<f32>::new();
        let fft = planner.plan_fft_forward(FFT_SIZE);
        let scratch_len = fft.get_inplace_scratch_len();

        let hann_window: Vec<f32> = (0..FFT_SIZE)
            .map(|i| {
                let phase = 2.0 * std::f32::consts::PI * (i as f32) / ((FFT_SIZE - 1) as f32);
                0.5 * (1.0 - phase.cos())
            })
            .collect();

        let mut history = VecDeque::with_capacity(HISTORY_CAP);
        history.resize(HISTORY_CAP, 0.0);

        let saved_presets = list_presets(&default_presets_dir());
        let recordings_list = list_recordings(&default_recordings_dir());
        let selected_preset_idx = if saved_presets.is_empty() {
            None
        } else {
            Some(0)
        };

        Self {
            audio: AudioEngine::new(),
            params: ControlParams::default(),
            last_sent_params: None,
            telemetry: AudioTelemetry::default(),
            indicator: IndicatorFrame::default(),
            active_tab: ControlTab::Engine,
            engine_category: EngineCategory::All,
            history,
            drain_buf: Vec::with_capacity(2048),
            fft,
            hann_window,
            fft_buf: vec![Complex::new(0.0, 0.0); FFT_SIZE],
            fft_scratch: vec![Complex::new(0.0, 0.0); scratch_len],
            spectrum_db: vec![-85.0; FFT_SIZE / 2],
            peak_freq_hz: 0.0,
            spectrum_view: SpectrumViewMode::Split,
            waterfall_pixels: vec![egui::Color32::from_rgb(10, 13, 20); WATERFALL_W * WATERFALL_H],
            waterfall_tex: None,
            waterfall_dirty: true,
            campbell_pixels: vec![egui::Color32::from_rgb(10, 13, 20); CAMPBELL_W * CAMPBELL_H],
            campbell_tex: None,
            campbell_dirty: true,
            ab_slot_a: None,
            ab_slot_b: None,
            ab_active: None,
            dyno_run_current: Vec::with_capacity(256),
            dyno_run_current_label: String::new(),
            dyno_run_ghost: Vec::with_capacity(256),
            dyno_run_ghost_label: String::new(),
            dyno_was_active: false,
            dyno_retrigger_pending: false,
            dyno_units: DynoUnits::NmHp,
            dyno_smoothing: DynoSmoothing::Sf5,
            wav_recorder: None,
            rec_drain_buf: Vec::with_capacity(4096),
            rec_status_msg: None,
            preset_name_input: "My Custom Build".to_string(),
            saved_presets,
            selected_preset_idx,
            preset_status_msg: None,
            preset_status_is_err: false,
            ref_wav: None,
            ref_wav_path_input: String::new(),
            ref_wav_status: None,
            ref_wav_level_match: true,
            recordings_list,
            tuning_target_rpm: (EngineMode::EvenFire60.spec().redline_rpm * 0.72).round(),
            sim_bridge: None,
            sim_bridge_port: DEFAULT_SIM_BRIDGE_PORT,
            sim_bridge_snapshot: SimBridgeSnapshot::default(),
            sim_bridge_status: None,
            sim_bridge_scale_rpm: false,
            sim_bridge_source_redline: 7000.0,
        }
    }

    pub(super) fn start_sim_bridge(&mut self) {
        if let Some(mut existing) = self.sim_bridge.take() {
            existing.stop();
        }
        match SimBridgeReceiver::start(self.sim_bridge_port) {
            Ok(rx) => {
                self.sim_bridge = Some(rx);
                self.sim_bridge_snapshot = SimBridgeSnapshot::default();
                self.sim_bridge_status = Some(format!(
                    "Listening on UDP :{} (BeamNG OutGauge / JSON)",
                    self.sim_bridge_port
                ));
                self.params.load_mode = crate::engine::LoadMode::SimBridge;
                self.params.ignition_on = true;
                if !self.audio.is_running() {
                    if let Err(e) = self.audio.start(self.params) {
                        self.sim_bridge_status = Some(format!(
                            "UDP :{} active (audio start failed: {e})",
                            self.sim_bridge_port
                        ));
                    } else {
                        self.last_sent_params = Some(self.params);
                    }
                }
            }
            Err(e) => {
                self.sim_bridge_status = Some(e);
            }
        }
    }

    pub(super) fn stop_sim_bridge(&mut self) {
        if let Some(mut rx) = self.sim_bridge.take() {
            rx.stop();
        }
        self.sim_bridge_snapshot = SimBridgeSnapshot::default();
        self.sim_bridge_status = Some("Sim bridge stopped".to_string());
        if self.params.load_mode == crate::engine::LoadMode::SimBridge {
            self.params.load_mode = crate::engine::LoadMode::Neutral;
            self.params.throttle_pedal = 0.0;
        }
    }

    /// Resets transient visual traces & tuning target whenever the active engine architecture changes.
    pub(super) fn sync_ui_after_engine_change(&mut self, clear_ghost: bool) {
        let spec = self.params.active_spec();
        self.tuning_target_rpm = (spec.redline_rpm * 0.72)
            .clamp(spec.idle_rpm.max(600.0), spec.redline_rpm)
            .round();
        self.ab_active = None;
        self.clear_campbell_map();
        self.dyno_run_current.clear();
        self.dyno_run_current_label.clear();
        self.dyno_retrigger_pending = false;
        if clear_ghost {
            self.dyno_run_ghost.clear();
            self.dyno_run_ghost_label.clear();
        }
    }

    pub(super) fn select_engine_mode(&mut self, mode: EngineMode) {
        if self.params.engine_mode != mode {
            self.params.engine_mode = mode;
            self.params.apply_engine_preset(mode);
            self.sync_ui_after_engine_change(true);
        }
    }

    pub(super) fn clear_campbell_map(&mut self) {
        self.campbell_pixels
            .fill(egui::Color32::from_rgb(10, 13, 20));
        self.campbell_dirty = true;
    }

    pub(super) fn trigger_dyno_pull_ui(&mut self) {
        if !self.audio.is_running() {
            let _ = self.audio.start(self.params);
            self.last_sent_params = Some(self.params);
        }
        self.params.ignition_on = true;
        self.params.load_mode = crate::engine::LoadMode::DynoPull;
        self.params.dyno_pull_seq = self.params.dyno_pull_seq.wrapping_add(1);
        self.dyno_run_current.clear();
        // If re-triggered mid-sweep, ignore stale high-RPM telemetry frames from the previous pull
        // until the engine settles back down into the new sweep's start window!
        self.dyno_retrigger_pending = self.dyno_was_active;
        let snap = HardwareSnapshot::capture(&self.params);
        self.dyno_run_current_label =
            format!("{} ({})", self.active_engine_title(), snap.summary());
    }

    pub(super) fn store_ab_slot(&mut self, slot: u8) {
        let snap = HardwareSnapshot::capture(&self.params);
        if slot == 0 {
            self.ab_slot_a = Some(snap);
        } else {
            self.ab_slot_b = Some(snap);
        }
        self.ab_active = Some(slot);
    }

    pub(super) fn recall_ab_slot(&mut self, slot: u8) {
        let snap = if slot == 0 {
            self.ab_slot_a
        } else {
            self.ab_slot_b
        };
        if let Some(s) = snap {
            s.apply_to(&mut self.params);
            self.ab_active = Some(slot);
        }
    }

    pub(super) fn toggle_ab_slot(&mut self) {
        match (self.ab_slot_a, self.ab_slot_b, self.ab_active) {
            (Some(_), Some(_), Some(0)) => self.recall_ab_slot(1),
            (Some(_), Some(_), _) => self.recall_ab_slot(0),
            (Some(_), None, _) => self.recall_ab_slot(0),
            (None, Some(_), _) => self.recall_ab_slot(1),
            (None, None, _) => {}
        }
    }

    pub(super) fn step_engine_mode(&mut self, delta: isize) {
        let len = ALL_ENGINES.len() as isize;
        let cur = ALL_ENGINES
            .iter()
            .position(|&m| m == self.params.engine_mode)
            .unwrap_or(0) as isize;
        let next = ((cur + delta).rem_euclid(len)) as usize;
        self.select_engine_mode(ALL_ENGINES[next]);
    }

    pub(super) fn toggle_wav_recording(&mut self) {
        if self.wav_recorder.is_some() {
            self.stop_wav_recording();
            return;
        }
        if !self.audio.is_running() {
            if let Err(e) = self.audio.start(self.params) {
                self.rec_status_msg = Some(format!("Audio start failed: {e}"));
                return;
            }
            self.last_sent_params = Some(self.params);
        }
        let (out_sr, _, _) = self.audio.sample_rates();
        let tag = if self.params.engine_mode == EngineMode::Custom {
            let c = self.params.custom_engine.sanitized();
            format!("custom_{}c_{}cc", c.num_cylinders, c.displacement_cc())
        } else {
            self.params.engine_mode.short_label().to_string()
        };
        match WavRecorder::start(&default_recordings_dir(), &tag, out_sr) {
            Ok(rec) => {
                self.audio.set_recording_tap(true);
                self.rec_status_msg = Some(format!("Recording → {}", rec.path().display()));
                self.wav_recorder = Some(rec);
            }
            Err(e) => {
                self.rec_status_msg = Some(format!("WAV record error: {e}"));
            }
        }
    }

    pub(super) fn stop_wav_recording(&mut self) {
        self.audio.set_recording_tap(false);
        self.rec_drain_buf.clear();
        self.audio.drain_recorded_frames(&mut self.rec_drain_buf);
        if let Some(mut rec) = self.wav_recorder.take() {
            if !self.rec_drain_buf.is_empty() {
                let _ = rec.write_frames(&self.rec_drain_buf);
            }
            match rec.finish() {
                Ok(summary) => {
                    self.rec_status_msg = Some(format!(
                        "Saved {} ({:.1}s @ {:.1} kHz)",
                        summary.path.display(),
                        summary.duration_sec,
                        summary.sample_rate as f32 / 1000.0
                    ));
                    self.refresh_recordings();
                }
                Err(e) => {
                    self.rec_status_msg = Some(format!("WAV finalise error: {e}"));
                }
            }
        }
    }

    pub(super) fn refresh_saved_presets(&mut self) {
        self.saved_presets = list_presets(&default_presets_dir());
        if self.saved_presets.is_empty() {
            self.selected_preset_idx = None;
        } else {
            let idx = self.selected_preset_idx.unwrap_or(0);
            self.selected_preset_idx = Some(idx.min(self.saved_presets.len() - 1));
        }
    }

    pub(super) fn refresh_recordings(&mut self) {
        self.recordings_list = list_recordings(&default_recordings_dir());
    }

    pub(super) fn load_reference_wav(&mut self, path: &Path) {
        match analyze_reference_wav(path) {
            Ok(analysis) => {
                self.ref_wav_path_input = path.display().to_string();
                self.ref_wav_status = Some(format!(
                    "Loaded {} ({:.1}s @ {:.1} kHz · Peak {:.0} Hz · CF {:.2})",
                    analysis.label,
                    analysis.duration_sec,
                    analysis.sample_rate as f32 / 1000.0,
                    analysis.dominant_hz,
                    analysis.crest_factor,
                ));
                self.ref_wav = Some(analysis);
            }
            Err(e) => {
                self.ref_wav_status = Some(format!("WAV load error: {e}"));
            }
        }
    }

    pub(super) fn pull_audio_data(&mut self) {
        if let Some(tel) = self.audio.poll_telemetry() {
            self.telemetry = tel;
            // Record live Dyno Pull torque & power curve whenever an automated sweep is active
            if tel.dyno_pull_active && tel.throttle > 0.72 {
                if self.dyno_retrigger_pending {
                    let spec = self.params.active_spec();
                    let settle_ceil = spec.idle_rpm + 0.35 * (spec.redline_rpm - spec.idle_rpm);
                    if tel.actual_rpm <= settle_ceil {
                        self.dyno_retrigger_pending = false;
                        self.dyno_run_current.clear();
                    }
                }
                if !self.dyno_retrigger_pending {
                    if !self.dyno_was_active {
                        self.dyno_run_current.clear();
                        let snap = HardwareSnapshot::capture(&self.params);
                        self.dyno_run_current_label =
                            format!("{} ({})", self.active_engine_title(), snap.summary());
                    }
                    let last_rpm = self.dyno_run_current.last().map(|p| p.rpm).unwrap_or(0.0);
                    if tel.actual_rpm >= last_rpm + 22.0 && tel.torque_nm > 1.0 {
                        self.dyno_run_current.push(DynoPoint {
                            rpm: tel.actual_rpm,
                            torque_nm: tel.torque_nm,
                            power_hp: tel.power_hp,
                            boost_bar: tel.boost_bar.max(0.0),
                        });
                    }
                }
                self.dyno_was_active = true;
            } else if !tel.dyno_pull_active {
                self.dyno_was_active = false;
                self.dyno_retrigger_pending = false;
            }
        }
        // Poll optional external UDP Sim Telemetry Bridge (BeamNG OutGauge / JSON) on UI thread
        if let Some(bridge) = &self.sim_bridge {
            let snap = bridge.snapshot();
            self.sim_bridge_snapshot = snap;
            if snap.connected && self.params.load_mode == crate::engine::LoadMode::SimBridge {
                let spec = self.params.active_spec();
                let mapped_rpm = if self.sim_bridge_scale_rpm {
                    let src_rl = self.sim_bridge_source_redline.max(2500.0);
                    (snap.latest.rpm * (spec.redline_rpm / src_rl))
                        .clamp(0.0, spec.redline_rpm + 250.0)
                } else {
                    snap.latest.rpm.clamp(0.0, spec.redline_rpm + 250.0)
                };
                self.params.sim_rpm = mapped_rpm;
                self.params.throttle_pedal = snap.latest.throttle;
                self.params.sim_gear = snap.latest.gear;
                self.params.sim_speed_kmh = snap.latest.speed_kmh;
                self.params.ignition_on = true;
            }
        }

        if let Some(ind) = self.audio.poll_indicator() {
            self.indicator = ind;
        }

        // Drain lock-free stereo recording tap directly into streaming WAV writer on UI thread
        if self.wav_recorder.is_some() {
            self.rec_drain_buf.clear();
            self.audio.drain_recorded_frames(&mut self.rec_drain_buf);
            if !self.rec_drain_buf.is_empty() {
                if let Some(rec) = self.wav_recorder.as_mut() {
                    if let Err(e) = rec.write_frames(&self.rec_drain_buf) {
                        self.rec_status_msg = Some(e);
                        self.stop_wav_recording();
                    }
                }
            }
        }

        self.drain_buf.clear();
        self.audio.drain_scope_samples(&mut self.drain_buf);

        if !self.drain_buf.is_empty() {
            for &s in &self.drain_buf {
                if self.history.len() >= HISTORY_CAP {
                    self.history.pop_front();
                }
                self.history.push_back(s);
            }
            self.update_fft();
        } else if !self.audio.is_running() {
            // Gently decay spectrum & clear stale transient live-audio badges when stopped
            self.telemetry.dyno_pull_active = false;
            self.telemetry.flyby_active = false;
            self.telemetry.engine_stopped = !self.params.ignition_on;
            self.telemetry.engine_stopping = false;
            for bin in &mut self.spectrum_db {
                *bin += (-85.0 - *bin) * 0.12;
            }
        }
    }

    pub(super) fn send_params_if_changed(&mut self) {
        if !self.audio.is_running() {
            return;
        }
        let changed = match self.last_sent_params {
            None => true,
            Some(prev) => {
                (prev.target_rpm - self.params.target_rpm).abs() > 0.01
                    || prev.hold_to_rev != self.params.hold_to_rev
                    || (prev.throttle_pedal - self.params.throttle_pedal).abs() > 1e-3
                    || prev.jake_brake_enabled != self.params.jake_brake_enabled
                    || prev.launch_control_enabled != self.params.launch_control_enabled
                    || prev.cyl_faults != self.params.cyl_faults
                    || prev.ignition_on != self.params.ignition_on
                    || prev.hold_crank != self.params.hold_crank
                    || prev.ignition_start_seq != self.params.ignition_start_seq
                    || prev.temp_override_seq != self.params.temp_override_seq
                    || prev.flyby_enabled != self.params.flyby_enabled
                    || prev.flyby_trigger_seq != self.params.flyby_trigger_seq
                    || prev.dyno_pull_seq != self.params.dyno_pull_seq
                    || prev.engine_mode != self.params.engine_mode
                    || prev.custom_engine != self.params.custom_engine
                    || prev.load_mode != self.params.load_mode
                    || prev.gearbox != self.params.gearbox
                    || prev.manual_shift_only != self.params.manual_shift_only
                    || prev.induction != self.params.induction
                    || prev.intake_type != self.params.intake_type
                    || prev.downshift_seq != self.params.downshift_seq
                    || prev.upshift_seq != self.params.upshift_seq
                    || prev.header_preset != self.params.header_preset
                    || prev.crossover != self.params.crossover
                    || prev.muffler != self.params.muffler
                    || prev.material != self.params.material
                    || prev.mic_position != self.params.mic_position
                    || prev.cat_enabled != self.params.cat_enabled
                    || prev.resonator_enabled != self.params.resonator_enabled
                    || prev.intake_plenum_enabled != self.params.intake_plenum_enabled
                    || prev.screamer_pipe_enabled != self.params.screamer_pipe_enabled
                    || prev.straight_cut_gearbox != self.params.straight_cut_gearbox
                    || prev.environment != self.params.environment
                    || (prev.intake_runner_len_m - self.params.intake_runner_len_m).abs() > 1e-4
                    || (prev.primary_length_m - self.params.primary_length_m).abs() > 1e-4
                    || (prev.crossover_pos - self.params.crossover_pos).abs() > 1e-4
                    || (prev.tailpipe_length_m - self.params.tailpipe_length_m).abs() > 1e-4
                    || (prev.j_pipe_target_hz - self.params.j_pipe_target_hz).abs() > 0.05
                    || (prev.cam_duration_offset_deg - self.params.cam_duration_offset_deg).abs()
                        > 0.05
                    || (prev.cam_lsa_offset_deg - self.params.cam_lsa_offset_deg).abs() > 0.05
                    || (prev.sim_rpm - self.params.sim_rpm).abs() > 0.25
                    || prev.sim_gear != self.params.sim_gear
                    || (prev.sim_speed_kmh - self.params.sim_speed_kmh).abs() > 0.1
                    || (prev.master_gain - self.params.master_gain).abs() > 1e-4
            }
        };

        if changed {
            self.audio.send_params(self.params);
            self.last_sent_params = Some(self.params);
        }
    }
}

impl eframe::App for ExhaustApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.pull_audio_data();
        let (space_held, i_pressed, i_held) = self.handle_global_shortcuts(ctx);

        self.draw_header_bar(ctx);

        // Left console: Pinned Live Cockpit + 4-Tab Bar + Clean Scrollable Tab Body
        egui::SidePanel::left("controls_panel")
            .resizable(false)
            .exact_width(368.0)
            .frame(
                egui::Frame::none()
                    .fill(BG_PANEL)
                    .stroke(egui::Stroke::new(1.0_f32, BORDER_SUBTLE))
                    .inner_margin(egui::Margin::symmetric(10.0, 8.0)),
            )
            .show(ctx, |ui| {
                self.draw_pinned_cockpit(ui, space_held, i_pressed, i_held);
                ui.add_space(7.0);
                self.draw_tab_bar(ui);
                ui.add_space(6.0);

                egui::ScrollArea::vertical()
                    .id_salt("tab_body_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        match self.active_tab {
                            ControlTab::Engine => self.draw_engine_tab(ui),
                            ControlTab::Exhaust => self.draw_exhaust_tab(ui),
                            ControlTab::Custom => self.draw_custom_tab(ui),
                            ControlTab::Studio => self.draw_studio_tab(ui),
                        }
                        ui.add_space(6.0);
                    });
            });

        self.draw_analyser_panel(ctx);

        self.send_params_if_changed();

        if self.audio.is_running() || self.sim_bridge.is_some() {
            ctx.request_repaint_after(Duration::from_millis(16));
        }
    }
}

/// Launches the `eframe` native desktop GUI window.
pub fn run_gui() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("WaveForm — 1D Acoustic Waveguide Engine & Exhaust Simulator")
            .with_inner_size([1240.0, 780.0])
            .with_min_inner_size([940.0, 600.0]),
        ..Default::default()
    };

    eframe::run_native(
        "WaveForm 1D Waveguide Simulator",
        options,
        Box::new(|cc| Ok(Box::new(ExhaustApp::new(cc)))),
    )
}
