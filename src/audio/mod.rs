//! Real-time audio I/O (`cpal`), lock-free SPSC communication (`rtrb`),
//! and 96 kHz+ oversampled physics DSP pipeline.
//!
//! Submodules:
//! - [`params`]: `ControlParams`, `EnvironmentPreset`, and `AudioTelemetry`.
//! - [`dsp`]: FIR decimation, DC blocking, acoustic environments, mic punch, limiter & fly-by.

mod dsp;
mod params;

pub use dsp::{compute_oversample_factor, soft_clip_limiter, DcBlocker, DecimationFir};
pub use params::{AudioTelemetry, ControlParams, EnvironmentPreset};

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{SampleFormat, Stream, StreamConfig};
use rtrb::{Consumer, Producer, RingBuffer};

use crate::engine::{ExhaustFlowState, IndicatorFrame, V6Engine};
use crate::waveguide::{ExhaustConfig, ExhaustWaveguide, HeaderPreset, MufflerType};

use dsp::{AcousticEnvironment, AcousticMicPunch, FlybyProcessor};

/// Self-contained real-time DSP engine owned exclusively by the audio callback thread.
/// Performs zero heap allocations and zero locks during `next_stereo_sample()`.
pub struct ExhaustDspProcessor {
    output_sample_rate: u32,
    physics_sample_rate: u32,
    os_factor: usize,
    engine: V6Engine,
    waveguide: ExhaustWaveguide,
    fir_left: DecimationFir,
    fir_right: DecimationFir,
    env: AcousticEnvironment,
    flyby: FlybyProcessor,
    mic_punch: AcousticMicPunch,
    dc_left: DcBlocker,
    dc_right: DcBlocker,
    params: ControlParams,
    last_wg_cfg: ExhaustConfig,
    smoothed_gain: f32,
    gain_smooth_coeff: f32,
    peak_env: f32,
}

impl ExhaustDspProcessor {
    pub fn new(output_sample_rate: u32, initial_params: ControlParams) -> Self {
        let os_factor = compute_oversample_factor(output_sample_rate);
        let physics_sample_rate = output_sample_rate * (os_factor as u32);

        let mut engine = V6Engine::new(physics_sample_rate as f64);
        engine.set_custom_config(initial_params.custom_engine);
        engine.set_mode(initial_params.engine_mode);
        engine.set_load_mode(initial_params.load_mode);
        engine.set_gearbox(initial_params.gearbox);
        engine.set_manual_shift_only(initial_params.manual_shift_only);
        engine.set_induction(initial_params.induction);
        engine.set_intake_type(initial_params.intake_type);
        engine.set_intake_runner_length(initial_params.intake_runner_len_m);
        engine.set_cam_tuning(
            initial_params.cam_duration_offset_deg,
            initial_params.cam_lsa_offset_deg,
        );
        engine.set_sim_bridge_state(
            initial_params.sim_rpm as f64,
            initial_params.sim_gear,
            initial_params.sim_speed_kmh,
        );
        engine.set_exhaust_flow_state(Self::exhaust_flow_state(initial_params, 0.0));
        engine.set_analog_throttle(initial_params.throttle_pedal);
        engine.set_jake_brake(initial_params.jake_brake_enabled);
        engine.set_launch_control(initial_params.launch_control_enabled);
        engine.set_cylinder_faults(initial_params.cyl_faults);
        if initial_params.temp_override_seq > 0 {
            engine.set_exhaust_heat(initial_params.temp_override_target);
        }
        if initial_params.ignition_on {
            engine.set_rpm_immediate(initial_params.target_rpm as f64);
            engine.set_ignition_on(true);
        } else {
            engine.stop_immediate();
        }
        if initial_params.dyno_pull_seq > 0 {
            engine.trigger_dyno_pull();
        }
        engine.set_hold_crank(initial_params.hold_crank);

        let mut waveguide = ExhaustWaveguide::new(physics_sample_rate as f32);
        let cfg = ExhaustConfig {
            engine_mode: initial_params.engine_mode,
            custom_engine: initial_params.custom_engine,
            header_preset: initial_params.header_preset,
            crossover: initial_params.crossover,
            muffler: initial_params.muffler,
            material: initial_params.material,
            mic_position: initial_params.mic_position,
            cat_enabled: initial_params.cat_enabled,
            resonator_enabled: initial_params.resonator_enabled,
            intake_plenum_enabled: initial_params.intake_plenum_enabled,
            intake_type: initial_params.intake_type,
            screamer_pipe_enabled: initial_params.screamer_pipe_enabled,
            straight_cut_gearbox: initial_params.straight_cut_gearbox,
            intake_runner_len_m: initial_params.intake_runner_len_m,
            primary_length_m: initial_params.primary_length_m,
            crossover_pos: initial_params.crossover_pos,
            tailpipe_length_m: initial_params.tailpipe_length_m,
            j_pipe_target_hz: initial_params.j_pipe_target_hz,
        };
        waveguide.apply_config(
            cfg,
            ExhaustWaveguide::speed_of_sound_for_heat_and_cycle(
                engine.exhaust_heat(),
                initial_params.active_spec().fuel_cycle,
            ),
            engine.bulk_flow_mps(),
        );

        let gain_smooth_coeff =
            (1.0 - (-1.0 / (0.020 * output_sample_rate as f32)).exp()).clamp(1e-4, 0.5);

        let init_gain = Self::effective_gain(initial_params);

        Self {
            output_sample_rate,
            physics_sample_rate,
            os_factor,
            engine,
            waveguide,
            fir_left: DecimationFir::new(os_factor),
            fir_right: DecimationFir::new(os_factor),
            env: AcousticEnvironment::new(output_sample_rate as f32, initial_params.environment),
            flyby: FlybyProcessor::new(output_sample_rate as f32),
            mic_punch: AcousticMicPunch::new(output_sample_rate as f32),
            dc_left: DcBlocker::new(output_sample_rate as f32, 14.0),
            dc_right: DcBlocker::new(output_sample_rate as f32, 14.0),
            params: initial_params,
            last_wg_cfg: cfg,
            smoothed_gain: init_gain,
            gain_smooth_coeff,
            peak_env: 0.0,
        }
    }

    /// Calibrates mic makeup gain across muffler/cat setups so Touring stays clearly
    /// audible while Straight Pipe still feels punchier and more aggressive.
    #[inline]
    fn effective_gain(p: ControlParams) -> f32 {
        let muffler_makeup = match p.muffler {
            MufflerType::StraightPipe => 1.85,
            MufflerType::Sport => 2.25,
            MufflerType::Touring => 2.95,
            MufflerType::Valved => 2.30,
        };
        let cat_makeup = if p.cat_enabled { 1.12 } else { 1.0 };
        p.master_gain.clamp(0.0, 1.5) * muffler_makeup * cat_makeup
    }

    /// Resolves steady-state DC exhaust flow restriction & header primary length from hardware.
    #[inline]
    fn exhaust_flow_state(p: ControlParams, valve_open: f32) -> ExhaustFlowState {
        let muf_r = match p.muffler {
            MufflerType::StraightPipe => 0.03,
            MufflerType::Sport => 0.11,
            MufflerType::Touring => 0.24,
            MufflerType::Valved => 0.24 - 0.20 * valve_open.clamp(0.0, 1.0),
        };
        let cat_r = if p.cat_enabled { 0.14 } else { 0.0 };
        let hdr_r = match p.header_preset {
            HeaderPreset::EqualLength => 0.0,
            HeaderPreset::TriY => 0.015,
            HeaderPreset::UnequalLength => 0.04,
        };
        ExhaustFlowState {
            restriction_coeff: muf_r + cat_r + hdr_r,
            primary_length_m: p.primary_length_m.clamp(0.28, 1.10),
            is_tri_y: p.header_preset == HeaderPreset::TriY,
        }
    }

    #[inline]
    pub fn update_params(&mut self, new_params: ControlParams) {
        let engine_switched = new_params.engine_mode != self.params.engine_mode
            || (new_params.engine_mode == crate::engine::EngineMode::Custom
                && new_params.custom_engine != self.params.custom_engine);
        if engine_switched && self.flyby.is_auto_passing() {
            self.flyby.cancel_auto_pass();
        }
        self.engine.set_custom_config(new_params.custom_engine);
        self.engine.set_mode(new_params.engine_mode);
        // Preserve rolling `SixSpeedPull` during an active auto-pass Fly-By unless the user
        // explicitly changed `load_mode` or switched engines!
        if !self.flyby.is_auto_passing()
            || new_params.load_mode != self.params.load_mode
            || engine_switched
        {
            self.engine.set_load_mode(new_params.load_mode);
        }
        self.engine.set_gearbox(new_params.gearbox);
        self.engine
            .set_manual_shift_only(new_params.manual_shift_only);
        self.engine.set_induction(new_params.induction);
        self.engine.set_intake_type(new_params.intake_type);
        self.engine
            .set_intake_runner_length(new_params.intake_runner_len_m);
        self.engine.set_cam_tuning(
            new_params.cam_duration_offset_deg,
            new_params.cam_lsa_offset_deg,
        );
        self.engine.set_sim_bridge_state(
            new_params.sim_rpm as f64,
            new_params.sim_gear,
            new_params.sim_speed_kmh,
        );
        self.engine.set_exhaust_flow_state(Self::exhaust_flow_state(
            new_params,
            self.waveguide.exhaust_valve_open(),
        ));
        self.engine.set_analog_throttle(new_params.throttle_pedal);
        self.engine.set_jake_brake(new_params.jake_brake_enabled);
        self.engine
            .set_launch_control(new_params.launch_control_enabled);
        self.engine.set_cylinder_faults(new_params.cyl_faults);
        self.engine.set_ignition_on(new_params.ignition_on);
        self.engine.set_hold_crank(new_params.hold_crank);
        if new_params.ignition_start_seq != self.params.ignition_start_seq {
            self.engine.trigger_cold_start();
        }
        if new_params.temp_override_seq != self.params.temp_override_seq {
            self.engine
                .set_exhaust_heat(new_params.temp_override_target);
        }
        if new_params.flyby_trigger_seq != self.params.flyby_trigger_seq {
            let v_top = new_params.active_spec().v_top_mps as f32;
            self.engine.start_rolling_flyby();
            self.flyby.trigger_auto_pass(v_top);
        }
        if new_params.dyno_pull_seq != self.params.dyno_pull_seq {
            self.engine.trigger_dyno_pull();
        }
        if new_params.downshift_seq != self.params.downshift_seq {
            self.engine.trigger_downshift();
        }
        if new_params.upshift_seq != self.params.upshift_seq {
            self.engine.trigger_upshift();
        }
        let cfg = ExhaustConfig {
            engine_mode: new_params.engine_mode,
            custom_engine: new_params.custom_engine,
            header_preset: new_params.header_preset,
            crossover: new_params.crossover,
            muffler: new_params.muffler,
            material: new_params.material,
            mic_position: new_params.mic_position,
            cat_enabled: new_params.cat_enabled,
            resonator_enabled: new_params.resonator_enabled,
            intake_plenum_enabled: new_params.intake_plenum_enabled,
            intake_type: new_params.intake_type,
            screamer_pipe_enabled: new_params.screamer_pipe_enabled,
            straight_cut_gearbox: new_params.straight_cut_gearbox,
            intake_runner_len_m: new_params.intake_runner_len_m,
            primary_length_m: new_params.primary_length_m,
            crossover_pos: new_params.crossover_pos,
            tailpipe_length_m: new_params.tailpipe_length_m,
            j_pipe_target_hz: new_params.j_pipe_target_hz,
        };
        if cfg != self.last_wg_cfg {
            let c = ExhaustWaveguide::speed_of_sound_for_heat_and_cycle(
                self.engine.exhaust_heat(),
                new_params.active_spec().fuel_cycle,
            );
            self.waveguide
                .apply_config(cfg, c, self.engine.bulk_flow_mps());
            self.last_wg_cfg = cfg;
        }
        self.env.set_preset(new_params.environment);
        self.params = new_params;
    }

    /// Runs `os_factor` two-way coupled thermodynamic + waveguide physics steps, decimates
    /// via anti-aliasing FIR, applies DC blocking, acoustic space, and safety limiting.
    #[inline]
    pub fn next_stereo_sample(&mut self) -> (f32, f32) {
        let auto_wot = self.flyby.auto_pass_wot();
        if self.params.muffler == MufflerType::Valved {
            self.engine.set_exhaust_flow_state(Self::exhaust_flow_state(
                self.params,
                self.waveguide.exhaust_valve_open(),
            ));
        }
        for _ in 0..self.os_factor {
            let bwd_waves = self.waveguide.read_primary_bwd_waves();
            let eng_out = self.engine.step_coupled(
                self.params.target_rpm,
                self.params.hold_to_rev || auto_wot,
                &bwd_waves,
            );
            let (wl, wr) = self.waveguide.step(&eng_out);
            self.fir_left.push(wl);
            self.fir_right.push(wr);
        }

        let dec_l = self.fir_left.evaluate();
        let dec_r = self.fir_right.evaluate();

        if !dec_l.is_finite() || !dec_r.is_finite() {
            self.waveguide.reset();
            self.fir_left.clear();
            self.fir_right.clear();
            self.env.clear();
            self.flyby.clear();
            self.mic_punch.clear();
            self.dc_left.clear();
            self.dc_right.clear();
            return (0.0, 0.0);
        }

        // DC blocker removes sub-sonic offset from asymmetric exhaust blowdown pulses
        let dc_l = self.dc_left.process(dec_l);
        let dc_r = self.dc_right.process(dec_r);

        // Physical ground-plane / diffuser / dyno bay acoustic reflection space
        let (env_l, env_r) = self.env.process(dc_l, dc_r);

        // Physical roadside Fly-By / Pass-By Doppler propagation (retarded-time cubic delay!)
        let spec = self.engine.active_spec();
        let (fly_l, fly_r, auto_finished) = self.flyby.process(
            env_l,
            env_r,
            self.params.flyby_enabled,
            self.engine.speed_kmh() / 3.6,
            self.engine.rpm(),
            spec.redline_rpm,
            spec.v_top_mps as f32,
        );
        if auto_finished {
            // Restore user's selected load mode smoothly after one-shot rolling Fly-By pass finishes
            self.engine.set_load_mode(self.params.load_mode);
        }

        let target_g = Self::effective_gain(self.params);
        self.smoothed_gain += (target_g - self.smoothed_gain) * self.gain_smooth_coeff;

        // Subtle acoustic microphone / eardrum compliance punch + soft-clipping safety limiter
        let (punch_l, punch_r) = self
            .mic_punch
            .process(fly_l * self.smoothed_gain, fly_r * self.smoothed_gain);
        let out_l = soft_clip_limiter(punch_l);
        let out_r = soft_clip_limiter(punch_r);

        let peak = out_l.abs().max(out_r.abs());
        self.peak_env = peak.max(self.peak_env * 0.9992);

        (out_l, out_r)
    }

    #[inline]
    pub fn telemetry(&self) -> AudioTelemetry {
        let heat = self.engine.exhaust_heat();
        AudioTelemetry {
            actual_rpm: self.engine.rpm(),
            gear: self.engine.current_gear(),
            speed_kmh: self.engine.speed_kmh(),
            throttle: self.engine.throttle(),
            boost_bar: self.engine.boost_bar(),
            is_cranking: self.engine.is_cranking(),
            engine_stopped: self.engine.is_stopped(),
            engine_stopping: self.engine.is_stopping(),
            jake_brake_active: self.engine.jake_brake_active(),
            launch_active: self.engine.launch_active(),
            wastegate_open: self.engine.wastegate_open(),
            exhaust_valve_open: self.waveguide.exhaust_valve_open(),
            flyby_active: self.flyby.is_active(self.params.flyby_enabled),
            flyby_pos_norm: self.flyby.pos_norm(),
            flyby_doppler_ratio: self.flyby.doppler_ratio(),
            exhaust_heat: heat,
            egt_c: self.engine.port_egt_c(),
            torque_nm: self.engine.brake_torque_nm(),
            power_hp: self.engine.brake_power_hp(),
            dyno_pull_active: self.engine.dyno_pull_active(),
            bulk_flow_mps: self.engine.bulk_flow_mps(),
            peak_level: self.peak_env,
            j_pipe_cancel_hz: self.waveguide.j_pipe_cancel_hz(heat),
            j_stub_length_m: self.waveguide.j_stub_length_m(),
            output_sample_rate: self.output_sample_rate,
            physics_sample_rate: self.physics_sample_rate,
            oversample_factor: self.os_factor,
        }
    }

    #[inline]
    pub fn indicator_frame(&self) -> IndicatorFrame {
        self.engine.indicator_frame()
    }
}

/// Manages the live `cpal` output stream and lock-free `rtrb` channels to/from the UI.
pub struct AudioEngine {
    stream: Option<Stream>,
    ctrl_tx: Option<Producer<ControlParams>>,
    scope_rx: Option<Consumer<f32>>,
    rec_rx: Option<Consumer<(f32, f32)>>,
    rec_active: Arc<AtomicBool>,
    telemetry_rx: Option<Consumer<AudioTelemetry>>,
    indicator_rx: Option<Consumer<IndicatorFrame>>,
    output_sample_rate: u32,
    physics_sample_rate: u32,
    oversample_factor: usize,
    last_error: Option<String>,
}

impl AudioEngine {
    pub fn new() -> Self {
        Self {
            stream: None,
            ctrl_tx: None,
            scope_rx: None,
            rec_rx: None,
            rec_active: Arc::new(AtomicBool::new(false)),
            telemetry_rx: None,
            indicator_rx: None,
            output_sample_rate: 48_000,
            physics_sample_rate: 96_000,
            oversample_factor: 2,
            last_error: None,
        }
    }

    pub fn is_running(&self) -> bool {
        self.stream.is_some()
    }

    pub fn last_error(&self) -> Option<&str> {
        self.last_error.as_deref()
    }

    pub fn sample_rates(&self) -> (u32, u32, usize) {
        (
            self.output_sample_rate,
            self.physics_sample_rate,
            self.oversample_factor,
        )
    }

    pub fn start(&mut self, initial_params: ControlParams) -> Result<(), String> {
        self.stop();
        self.last_error = None;

        let host = cpal::default_host();
        let device = host
            .default_output_device()
            .ok_or_else(|| "No default audio output device found".to_string())?;

        let supported = device
            .default_output_config()
            .map_err(|e| format!("Failed to query default output config: {e}"))?;

        let sample_format = supported.sample_format();
        let config: StreamConfig = supported.into();
        let output_sr = config.sample_rate.0;
        let channels = config.channels as usize;
        let os_factor = compute_oversample_factor(output_sr);
        let physics_sr = output_sr * (os_factor as u32);

        let (ctrl_tx, ctrl_rx) = RingBuffer::<ControlParams>::new(64);
        let (scope_tx, scope_rx) = RingBuffer::<f32>::new(16_384);
        // Dedicated 2.7-second lock-free stereo tap for click-free one-click .wav recording
        let (rec_tx, rec_rx) = RingBuffer::<(f32, f32)>::new(131_072);
        let (tel_tx, tel_rx) = RingBuffer::<AudioTelemetry>::new(64);
        let (ind_tx, ind_rx) = RingBuffer::<IndicatorFrame>::new(8);
        self.rec_active.store(false, Ordering::Relaxed);
        let rec_flag = Arc::clone(&self.rec_active);

        let processor = ExhaustDspProcessor::new(output_sr, initial_params);

        let err_fn = |err| {
            eprintln!("cpal audio stream error: {err}");
        };

        let stream = match sample_format {
            SampleFormat::F32 => build_stream::<f32>(
                &device, &config, channels, processor, ctrl_rx, scope_tx, rec_tx, rec_flag, tel_tx,
                ind_tx, err_fn,
            ),
            SampleFormat::I16 => build_stream::<i16>(
                &device, &config, channels, processor, ctrl_rx, scope_tx, rec_tx, rec_flag, tel_tx,
                ind_tx, err_fn,
            ),
            SampleFormat::U16 => build_stream::<u16>(
                &device, &config, channels, processor, ctrl_rx, scope_tx, rec_tx, rec_flag, tel_tx,
                ind_tx, err_fn,
            ),
            other => Err(format!("Unsupported cpal sample format: {other:?}")),
        };

        match stream {
            Ok(s) => {
                if let Err(e) = s.play() {
                    let msg = format!("Failed to start audio playback: {e}");
                    self.last_error = Some(msg.clone());
                    return Err(msg);
                }
                self.stream = Some(s);
                self.ctrl_tx = Some(ctrl_tx);
                self.scope_rx = Some(scope_rx);
                self.rec_rx = Some(rec_rx);
                self.telemetry_rx = Some(tel_rx);
                self.indicator_rx = Some(ind_rx);
                self.output_sample_rate = output_sr;
                self.physics_sample_rate = physics_sr;
                self.oversample_factor = os_factor;
                Ok(())
            }
            Err(e) => {
                self.last_error = Some(e.clone());
                Err(e)
            }
        }
    }

    pub fn stop(&mut self) {
        self.rec_active.store(false, Ordering::Relaxed);
        self.stream = None;
        self.ctrl_tx = None;
        self.scope_rx = None;
        self.rec_rx = None;
        self.telemetry_rx = None;
        self.indicator_rx = None;
    }

    /// Enables or disables the zero-allocation audio-callback stereo tap for `.wav` recording.
    pub fn set_recording_tap(&mut self, active: bool) {
        if active {
            // Clear any stale frames before starting a fresh take
            if let Some(rx) = &mut self.rec_rx {
                while rx.pop().is_ok() {}
            }
        }
        self.rec_active.store(active, Ordering::Release);
    }

    /// Drains recorded stereo frames from the lock-free tap ring buffer on the UI thread.
    pub fn drain_recorded_frames(&mut self, dst: &mut Vec<(f32, f32)>) {
        if let Some(rx) = &mut self.rec_rx {
            while let Ok(frame) = rx.pop() {
                dst.push(frame);
            }
        }
    }

    pub fn send_params(&mut self, params: ControlParams) {
        if let Some(tx) = &mut self.ctrl_tx {
            let _ = tx.push(params);
        }
    }

    pub fn drain_scope_samples(&mut self, dst: &mut Vec<f32>) {
        if let Some(rx) = &mut self.scope_rx {
            while let Ok(s) = rx.pop() {
                dst.push(s);
            }
        }
    }

    pub fn poll_telemetry(&mut self) -> Option<AudioTelemetry> {
        let mut latest = None;
        if let Some(rx) = &mut self.telemetry_rx {
            while let Ok(t) = rx.pop() {
                latest = Some(t);
            }
        }
        latest
    }

    pub fn poll_indicator(&mut self) -> Option<IndicatorFrame> {
        let mut latest = None;
        if let Some(rx) = &mut self.indicator_rx {
            while let Ok(f) = rx.pop() {
                latest = Some(f);
            }
        }
        latest
    }
}

impl Default for AudioEngine {
    fn default() -> Self {
        Self::new()
    }
}

#[allow(clippy::too_many_arguments)]
fn build_stream<T>(
    device: &cpal::Device,
    config: &StreamConfig,
    channels: usize,
    mut processor: ExhaustDspProcessor,
    mut ctrl_rx: Consumer<ControlParams>,
    mut scope_tx: Producer<f32>,
    mut rec_tx: Producer<(f32, f32)>,
    rec_active: Arc<AtomicBool>,
    mut tel_tx: Producer<AudioTelemetry>,
    mut ind_tx: Producer<IndicatorFrame>,
    err_fn: impl FnMut(cpal::StreamError) + Send + 'static,
) -> Result<Stream, String>
where
    T: cpal::SizedSample + cpal::FromSample<f32>,
{
    device
        .build_output_stream(
            config,
            move |data: &mut [T], _: &cpal::OutputCallbackInfo| {
                let mut latest_params = None;
                while let Ok(p) = ctrl_rx.pop() {
                    latest_params = Some(p);
                }
                if let Some(p) = latest_params {
                    processor.update_params(p);
                }

                if channels == 0 {
                    return;
                }
                let recording = rec_active.load(Ordering::Acquire);
                for frame in data.chunks_exact_mut(channels) {
                    let (l, r) = processor.next_stereo_sample();
                    let mono = 0.5 * (l + r);
                    let _ = scope_tx.push(mono);
                    if recording {
                        let _ = rec_tx.push((l, r));
                    }

                    if channels == 1 {
                        frame[0] = T::from_sample(mono);
                    } else {
                        frame[0] = T::from_sample(l);
                        frame[1] = T::from_sample(r);
                        for ch in frame.iter_mut().skip(2) {
                            *ch = T::EQUILIBRIUM;
                        }
                    }
                }

                let _ = tel_tx.push(processor.telemetry());
                let _ = ind_tx.push(processor.indicator_frame());
            },
            err_fn,
            None,
        )
        .map_err(|e| format!("Failed to build output stream: {e}"))
}

#[cfg(test)]
mod tests;
