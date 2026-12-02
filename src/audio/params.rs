//! Lock-free UI-to-audio `ControlParams`, `EnvironmentPreset`, and `AudioTelemetry` definitions.

use crate::engine::{
    default_intake_runner_len_m, CustomBlueprint, CustomEngineConfig, CylinderFault, EngineMode,
    EngineSpec, GearboxType, InductionType, IntakeType, LoadMode, MAX_CYLINDERS,
};
use crate::waveguide::{
    CrossoverType, ExhaustConfig, ExhaustMaterial, HeaderPreset, MicPosition, MufflerType,
};

/// Listening environment / microphone placement model.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnvironmentPreset {
    /// Raw close-mic directly at tailpipe tips (uncolored for FFT inspection).
    DryMic,
    /// Standing ~2 m behind the car on asphalt (tarmac ground-plane & underbody bounce).
    TarmacOutdoor,
    /// Concrete dyno cell / garage (ground-plane bounce + orthogonal 4-line Hadamard FDN).
    DynoBay,
}

/// Control parameters sent lock-free from the UI thread to the audio thread.
#[derive(Debug, Clone, Copy)]
pub struct ControlParams {
    pub target_rpm: f32,
    pub hold_to_rev: bool,
    /// Analog accelerator pedal position (`0.0..=1.0`, active when > 0.01; Spacebar overrides to 1.0).
    pub throttle_pedal: f32,
    /// Diesel Jacobs compression-release engine brake ("Jake Brake") toggle.
    pub jake_brake_enabled: bool,
    /// 2-Step Launch Control / Anti-Lag (standstill boost building + collector bangs `[L]`).
    pub launch_control_enabled: bool,
    /// Per-cylinder diagnostic faults (`Healthy` / `NoSpark` / `LowCompression`), indexed by `cyl_num - 1`.
    pub cyl_faults: [CylinderFault; MAX_CYLINDERS],
    /// Master engine ignition ON/OFF key (`true` = ON/running, `false` = OFF/spin down to 0 RPM).
    pub ignition_on: bool,
    /// Continuous starter-crank hold (dry-cranks against compression when `ignition_on == false`).
    pub hold_crank: bool,
    /// Monotonic counter incremented when the user triggers Cold-Start Starter Cranking `[I]`.
    pub ignition_start_seq: u32,
    /// Monotonic counter + target thermal level (`0.04` Cold Soak ↔ `0.92` Heat-Soaked) for instant thermal A/B.
    pub temp_override_seq: u32,
    pub temp_override_target: f32,
    /// Continuous roadside Fly-By / Pass-By Doppler mode toggle.
    pub flyby_enabled: bool,
    /// Monotonic counter incremented when the user clicks "Launch Fly-By Pass [F]".
    pub flyby_trigger_seq: u32,
    /// Monotonic counter incremented when the user triggers an automated WOT Dyno Pull sweep `[P]`.
    pub dyno_pull_seq: u32,
    pub engine_mode: EngineMode,
    /// Phase 4 Custom Engine Builder spec (active when `engine_mode == EngineMode::Custom`).
    pub custom_engine: CustomEngineConfig,
    pub load_mode: LoadMode,
    pub gearbox: GearboxType,
    /// When true in `Gear Pull`, disables automatic upshifts & downshifts (paddles only).
    pub manual_shift_only: bool,
    /// Forced induction hardware (defaults to factory per engine; freely swappable on any engine).
    pub induction: InductionType,
    /// Swappable physical intake & throttle architecture (Stock Airbox / Cone / Cold Air / ITB+Carbon / Open ITBs).
    pub intake_type: IntakeType,
    /// Monotonic paddle counters incremented by UI clicks or `D`/`U` keys.
    pub downshift_seq: u32,
    pub upshift_seq: u32,
    pub header_preset: HeaderPreset,
    pub crossover: CrossoverType,
    pub muffler: MufflerType,
    pub material: ExhaustMaterial,
    pub mic_position: MicPosition,
    pub cat_enabled: bool,
    pub resonator_enabled: bool,
    pub intake_plenum_enabled: bool,
    /// Open external turbo wastegate dump ("Screamer Pipe") when boost hits target.
    pub screamer_pipe_enabled: bool,
    /// Straight-cut motorsport / heavy-truck gearbox whine & dry-clutch / SMF idle chatter.
    pub straight_cut_gearbox: bool,
    pub environment: EnvironmentPreset,
    /// Per-cylinder 1D acoustic intake runner length (`0.10..=0.65 m`).
    pub intake_runner_len_m: f32,
    pub primary_length_m: f32,
    /// Physical crossover/Y-merge position along underbody (`0.0` Forward ↔ `1.0` Rear).
    pub crossover_pos: f32,
    pub tailpipe_length_m: f32,
    /// Explicit quarter-wave J-pipe drone cancellation target (`0.0` = auto `0.85 m`, or `55..=380 Hz`).
    pub j_pipe_target_hz: f32,
    /// User camshaft duration offset (`-16..=+36°` CA; `0.0` = factory).
    pub cam_duration_offset_deg: f32,
    /// User camshaft Lobe Separation Angle offset (`-8..=+8°` CA; negative = tighter LSA / choppy lope).
    pub cam_lsa_offset_deg: f32,
    /// Live external telemetry inputs when `load_mode == LoadMode::SimBridge`.
    pub sim_rpm: f32,
    pub sim_gear: u8,
    pub sim_speed_kmh: f32,
    pub master_gain: f32,
}

impl ControlParams {
    /// Returns the resolved live `EngineSpec` (accounting for `EngineMode::Custom`).
    #[inline]
    pub fn active_spec(&self) -> EngineSpec {
        if self.engine_mode == EngineMode::Custom {
            self.custom_engine.build_spec()
        } else {
            self.engine_mode.spec()
        }
    }

    /// Applies the famous real-world exhaust hardware, forced induction & gearbox preset for `mode`
    /// while preserving user load mode, gearbox lock, mic position, environment, and master gain.
    pub fn apply_engine_preset(&mut self, mode: EngineMode) {
        let cfg = ExhaustConfig::preset_for_engine(mode);
        self.engine_mode = mode;
        let spec = self.active_spec();
        if mode != EngineMode::Custom {
            self.gearbox = mode.default_gearbox();
            self.induction = mode.default_induction();
            self.intake_type = mode.default_intake();
            self.header_preset = cfg.header_preset;
            self.crossover = cfg.crossover;
            self.muffler = cfg.muffler;
            self.material = cfg.material;
            self.cat_enabled = cfg.cat_enabled;
            self.resonator_enabled = cfg.resonator_enabled;
            self.intake_plenum_enabled = cfg.intake_plenum_enabled;
            self.intake_runner_len_m = default_intake_runner_len_m(spec);
            self.primary_length_m = cfg.primary_length_m;
            self.crossover_pos = cfg.crossover_pos;
            self.tailpipe_length_m = cfg.tailpipe_length_m;
            self.j_pipe_target_hz = 0.0;
            self.cam_duration_offset_deg = 0.0;
            self.cam_lsa_offset_deg = 0.0;
        }
        self.cyl_faults = [CylinderFault::Healthy; MAX_CYLINDERS];
        // Outside Dyno Hold, always settle Target RPM cleanly to the new engine's factory idle
        // (prevents high-idle race engines like 787B 1850 RPM / F1 V10 2400 RPM from leaving
        // low-idle diesels like Scania 550 RPM or M57 680 RPM stuck revving at ~1850+ RPM!).
        if self.load_mode != LoadMode::DynoHold {
            self.target_rpm = spec.idle_rpm;
        } else {
            self.target_rpm = self.target_rpm.clamp(spec.idle_rpm, spec.redline_rpm);
        }
    }

    /// Loads one of the 5 exotic Phase 4 Custom Blueprints with matching hardware defaults.
    pub fn apply_custom_blueprint(&mut self, bp: CustomBlueprint) {
        self.engine_mode = EngineMode::Custom;
        self.custom_engine = CustomEngineConfig::from_blueprint(bp).sanitized();
        let spec = self.active_spec();
        // Reset common exhaust & accessory hardware so previous-engine settings (e.g. UEL headers,
        // Jake brake, screamer pipe, launch control) never bleed into the new blueprint!
        self.header_preset = HeaderPreset::EqualLength;
        self.crossover = CrossoverType::XPipe;
        self.crossover_pos = 0.35;
        self.resonator_enabled = false;
        self.intake_plenum_enabled = true;
        self.screamer_pipe_enabled = false;
        self.straight_cut_gearbox = false;
        self.jake_brake_enabled = false;
        self.launch_control_enabled = false;
        match bp {
            CustomBlueprint::Mazda787bFourRotor => {
                self.induction = InductionType::NaturallyAspirated;
                self.intake_type = IntakeType::OpenItbs;
                self.muffler = MufflerType::StraightPipe;
                self.material = ExhaustMaterial::Inconel;
                self.cat_enabled = false;
                self.gearbox = GearboxType::Manual;
                self.primary_length_m = 0.62;
                self.tailpipe_length_m = 0.58;
            }
            CustomBlueprint::F1V10 => {
                self.induction = InductionType::NaturallyAspirated;
                self.intake_type = IntakeType::OpenItbs;
                self.crossover = CrossoverType::XPipe;
                self.muffler = MufflerType::StraightPipe;
                self.material = ExhaustMaterial::Inconel;
                self.cat_enabled = false;
                self.gearbox = GearboxType::Dct;
                self.primary_length_m = 0.32;
                self.crossover_pos = 0.18;
                self.tailpipe_length_m = 0.62;
            }
            CustomBlueprint::MotoGpCrossplaneI4 => {
                self.induction = InductionType::NaturallyAspirated;
                self.intake_type = IntakeType::OpenItbs;
                self.muffler = MufflerType::Sport;
                self.material = ExhaustMaterial::Titanium;
                self.cat_enabled = false;
                self.gearbox = GearboxType::Dct;
                self.primary_length_m = 0.38;
                self.tailpipe_length_m = 0.56;
            }
            CustomBlueprint::Gp500TwoStrokeV4 => {
                self.induction = InductionType::NaturallyAspirated;
                self.intake_type = IntakeType::ConeFilter;
                self.crossover = CrossoverType::TrueDual;
                self.muffler = MufflerType::StraightPipe;
                self.material = ExhaustMaterial::Titanium;
                self.cat_enabled = false;
                self.gearbox = GearboxType::Manual;
                self.primary_length_m = 0.35;
                self.tailpipe_length_m = 0.48;
            }
            CustomBlueprint::DieselV12 => {
                self.induction = InductionType::TwinTurbo;
                self.intake_type = IntakeType::StockAirbox;
                self.crossover = CrossoverType::HPipe;
                self.muffler = MufflerType::Sport;
                self.material = ExhaustMaterial::Stainless304;
                self.cat_enabled = false;
                self.gearbox = GearboxType::Auto;
                self.primary_length_m = 0.62;
                self.crossover_pos = 0.52;
                self.tailpipe_length_m = 1.65;
            }
        }
        self.intake_runner_len_m = default_intake_runner_len_m(spec);
        self.j_pipe_target_hz = 0.0;
        self.cam_duration_offset_deg = 0.0;
        self.cam_lsa_offset_deg = 0.0;
        self.cyl_faults = [CylinderFault::Healthy; MAX_CYLINDERS];
        if self.load_mode != LoadMode::DynoHold {
            self.target_rpm = spec.idle_rpm;
        } else {
            self.target_rpm = self.target_rpm.clamp(spec.idle_rpm, spec.redline_rpm);
        }
    }

    /// Clones the currently active factory engine's geometry into the editable Custom Builder.
    pub fn clone_current_to_custom(&mut self) {
        if self.engine_mode != EngineMode::Custom {
            self.custom_engine = CustomEngineConfig::from_factory_mode(self.engine_mode);
            self.engine_mode = EngineMode::Custom;
            let spec = self.active_spec();
            self.target_rpm = self.target_rpm.clamp(spec.idle_rpm, spec.redline_rpm);
        }
    }
}

impl Default for ControlParams {
    fn default() -> Self {
        let cfg = ExhaustConfig::preset_for_engine(EngineMode::EvenFire60);
        Self {
            target_rpm: EngineMode::EvenFire60.spec().idle_rpm,
            hold_to_rev: false,
            throttle_pedal: 0.0,
            jake_brake_enabled: false,
            launch_control_enabled: false,
            cyl_faults: [CylinderFault::Healthy; MAX_CYLINDERS],
            ignition_on: true,
            hold_crank: false,
            ignition_start_seq: 0,
            temp_override_seq: 0,
            temp_override_target: 0.25,
            flyby_enabled: false,
            flyby_trigger_seq: 0,
            dyno_pull_seq: 0,
            engine_mode: cfg.engine_mode,
            custom_engine: CustomEngineConfig::default(),
            load_mode: LoadMode::Neutral,
            gearbox: cfg.engine_mode.default_gearbox(),
            manual_shift_only: false,
            induction: cfg.engine_mode.default_induction(),
            intake_type: cfg.engine_mode.default_intake(),
            downshift_seq: 0,
            upshift_seq: 0,
            header_preset: cfg.header_preset,
            crossover: cfg.crossover,
            muffler: cfg.muffler,
            material: cfg.material,
            mic_position: cfg.mic_position,
            cat_enabled: cfg.cat_enabled,
            resonator_enabled: cfg.resonator_enabled,
            intake_plenum_enabled: cfg.intake_plenum_enabled,
            screamer_pipe_enabled: cfg.screamer_pipe_enabled,
            straight_cut_gearbox: cfg.straight_cut_gearbox,
            environment: EnvironmentPreset::TarmacOutdoor,
            intake_runner_len_m: default_intake_runner_len_m(EngineMode::EvenFire60.spec()),
            primary_length_m: cfg.primary_length_m,
            crossover_pos: cfg.crossover_pos,
            tailpipe_length_m: cfg.tailpipe_length_m,
            j_pipe_target_hz: 0.0,
            cam_duration_offset_deg: 0.0,
            cam_lsa_offset_deg: 0.0,
            sim_rpm: 0.0,
            sim_gear: 0,
            sim_speed_kmh: 0.0,
            master_gain: 0.78,
        }
    }
}

/// Real-time telemetry sent lock-free from the audio thread back to the UI thread.
#[derive(Debug, Clone, Copy)]
pub struct AudioTelemetry {
    pub actual_rpm: f32,
    pub gear: u8,
    pub speed_kmh: f32,
    pub throttle: f32,
    pub boost_bar: f32,
    pub is_cranking: bool,
    pub engine_stopped: bool,
    pub engine_stopping: bool,
    pub jake_brake_active: bool,
    pub launch_active: bool,
    pub wastegate_open: f32,
    pub exhaust_valve_open: f32,
    /// True while Roadside Fly-By Doppler processing is active (continuous or one-shot pass).
    pub flyby_active: bool,
    /// Signed longitudinal car position relative to roadside mic (`-1.0` = far left, `0.0` = apex, `+1.0` = far right).
    pub flyby_pos_norm: f32,
    /// Instantaneous physical acoustic Doppler pitch ratio (`c / (c + v_r)`).
    pub flyby_doppler_ratio: f32,
    pub exhaust_heat: f32,
    /// Live Exhaust Gas Temperature at the exhaust port (°C).
    pub egt_c: f32,
    /// Live calibrated flywheel brake torque (Nm) and power (hp) derived from 0D IMEP.
    pub torque_nm: f32,
    pub power_hp: f32,
    /// True while an automated WOT Dyno Pull sweep is actively running.
    pub dyno_pull_active: bool,
    pub bulk_flow_mps: f32,
    pub peak_level: f32,
    pub j_pipe_cancel_hz: f32,
    pub j_stub_length_m: f32,
    pub output_sample_rate: u32,
    pub physics_sample_rate: u32,
    pub oversample_factor: usize,
}

impl Default for AudioTelemetry {
    fn default() -> Self {
        Self {
            actual_rpm: 1100.0,
            gear: 0,
            speed_kmh: 0.0,
            throttle: 0.1,
            boost_bar: 0.0,
            is_cranking: false,
            engine_stopped: false,
            engine_stopping: false,
            jake_brake_active: false,
            launch_active: false,
            wastegate_open: 0.0,
            exhaust_valve_open: 0.0,
            flyby_active: false,
            flyby_pos_norm: 0.0,
            flyby_doppler_ratio: 1.0,
            exhaust_heat: 0.25,
            egt_c: 420.0,
            torque_nm: 0.0,
            power_hp: 0.0,
            dyno_pull_active: false,
            bulk_flow_mps: 18.0,
            peak_level: 0.0,
            j_pipe_cancel_hz: 154.0,
            j_stub_length_m: 0.85,
            output_sample_rate: 48_000,
            physics_sample_rate: 96_000,
            oversample_factor: 2,
        }
    }
}
