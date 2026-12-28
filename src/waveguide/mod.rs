//! 1D Digital Waveguide Acoustic Exhaust Network coupled TWO-WAY to the 0D
//! Thermodynamic Engine Model.
//!
//! Submodules:
//! - [`pipe`]: 1D convective `WaveguidePipe`, Kelly-Lochbaum junctions, metallurgy & jet noise.
//! - [`intake`]: Dual-stage 1D intake runner, Helmholtz plenum & telescoping ITB trumpets.
//! - [`block`]: Structural `d²P/dt²` block bank, piston slap, Draper cavity & valvetrain bed.
//! - [`forced_induction`]: Exhaust turbine damping/whistle/VGT owl, compressor & supercharger.
//! - [`accessories`]: Starter motor, straight-cut gearbox, screamer pipe & cabin acoustics.

mod accessories;
mod block;
mod forced_induction;
mod intake;
mod pipe;

pub use pipe::{
    pipe_area_mm, scatter_n, CrossoverType, ExhaustMaterial, HeaderPreset, MicPosition,
    MufflerType, WaveguidePipe, BASE_SPEED_OF_SOUND,
};

use crate::engine::{
    default_intake_runner_len_m, CustomEngineConfig, EngineMode, EngineSpec, EngineStepOutput,
    FastRng, FuelCycle, InductionType, IntakeType, BANK_SLOTS, MAX_CYLINDERS,
};

use accessories::{CabinAcoustics, MechanicalAccessoryUnit, ScreamerPipeUnit};
use block::EngineBlockBody;
use forced_induction::ForcedInductionAcoustics;
use intake::IntakeWaveguide;
use pipe::{
    merge_volute_halves, passive_soft_ceiling, scatter_divided_volute, AllPassDispersion,
    JunctionTurbulence, ShellResonatorBank, TailpipeJetNoise,
};

/// Runtime adjustable parameters for the 1D waveguide exhaust system.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ExhaustConfig {
    pub engine_mode: EngineMode,
    /// Phase 4 Custom Engine Builder spec (active when `engine_mode == EngineMode::Custom`).
    pub custom_engine: CustomEngineConfig,
    pub header_preset: HeaderPreset,
    pub crossover: CrossoverType,
    pub muffler: MufflerType,
    pub material: ExhaustMaterial,
    pub mic_position: MicPosition,
    pub cat_enabled: bool,
    pub resonator_enabled: bool,
    pub intake_plenum_enabled: bool,
    /// Swappable physical intake & throttle architecture (Stock Airbox / Cone / Cold Air / ITB+Carbon / Open ITBs).
    pub intake_type: IntakeType,
    /// Open external turbo wastegate dump ("Screamer Pipe") when boost hits spring target.
    pub screamer_pipe_enabled: bool,
    /// Motorsport / heavy-truck straight-cut spur-gear whine & single-mass flywheel idle chatter.
    pub straight_cut_gearbox: bool,
    /// Per-cylinder 1D acoustic intake runner length (`0.10..=0.65 m`).
    pub intake_runner_len_m: f32,
    pub primary_length_m: f32,
    /// Physical crossover/merge position along the underbody tunnel (`0.0` = Forward near
    /// headers -> crisp exotic rasp, `1.0` = Rear near muffler -> deeper dual-bank rumble).
    pub crossover_pos: f32,
    pub tailpipe_length_m: f32,
    /// Explicit quarter-wave J-pipe Helmholtz drone cancellation frequency (`Hz`).
    /// `0.0` = factory default stub (`0.85 m`); `55.0..=380.0 Hz` physically retunes stub length `L = c / (4f)`.
    pub j_pipe_target_hz: f32,
}

impl ExhaustConfig {
    /// Active `EngineSpec` accounting for `EngineMode::Custom`.
    #[inline]
    pub fn active_spec(&self) -> EngineSpec {
        if self.engine_mode == EngineMode::Custom {
            self.custom_engine.build_spec()
        } else {
            self.engine_mode.spec()
        }
    }

    /// Active bank cylinder/rotor firing slots accounting for `EngineMode::Custom`.
    #[inline]
    pub fn active_slots(&self) -> [Option<(usize, f64)>; MAX_CYLINDERS] {
        if self.engine_mode == EngineMode::Custom {
            self.custom_engine.bank_cylinder_slots()
        } else {
            self.engine_mode.bank_cylinder_slots()
        }
    }

    /// Physical crossover distance (m) for any resolved `EngineSpec` (supports Custom Builder).
    #[inline]
    pub fn crossover_distance_m_for_spec(
        mode: EngineMode,
        spec: EngineSpec,
        crossover_pos: f32,
    ) -> f32 {
        let pkg = spec.rear_engine_pipe_scale;
        let span = if spec.single_midpipe {
            match mode {
                EngineMode::SubaruEj257 => 1.12 * pkg,
                EngineMode::NissanVq37Vhr => 0.88 * pkg,
                EngineMode::ScaniaDc16V8 => 1.16 * pkg,
                _ => 0.94 * pkg,
            }
        } else {
            1.14 * pkg
        };
        let frac = 0.18 + 0.64 * crossover_pos.clamp(0.0, 1.0);
        span * frac
    }
    /// Returns the iconic real-world factory / famous exhaust hardware setup for each engine.
    pub fn preset_for_engine(mode: EngineMode) -> Self {
        let mut cfg = Self {
            engine_mode: mode,
            custom_engine: CustomEngineConfig::default(),
            header_preset: HeaderPreset::EqualLength,
            crossover: CrossoverType::XPipe,
            muffler: MufflerType::Sport,
            material: ExhaustMaterial::Stainless304,
            mic_position: MicPosition::Tailpipe,
            cat_enabled: true,
            resonator_enabled: false,
            intake_plenum_enabled: true,
            intake_type: mode.default_intake(),
            screamer_pipe_enabled: false,
            straight_cut_gearbox: false,
            intake_runner_len_m: default_intake_runner_len_m(mode.spec()),
            primary_length_m: 0.54,
            crossover_pos: 0.38,
            tailpipe_length_m: 1.12,
            j_pipe_target_hz: 0.0,
        };
        match mode {
            EngineMode::Gp250TwoStroke => {
                // Aprilia RS250 / GP 250cc 2-Stroke: True Dual hydroformed thin-steel expansion chambers!
                cfg.crossover = CrossoverType::TrueDual;
                cfg.muffler = MufflerType::StraightPipe;
                cfg.material = ExhaustMaterial::Titanium;
                cfg.cat_enabled = false;
                cfg.primary_length_m = 0.34;
                cfg.crossover_pos = 0.36;
                cfg.tailpipe_length_m = 0.44;
            }
            EngineMode::DucatiLTwin => {
                // Ducati 1199 Superquadro 90° L-Twin: Termignoni Titanium True Dual short under-belly!
                cfg.crossover = CrossoverType::TrueDual;
                cfg.muffler = MufflerType::Sport;
                cfg.material = ExhaustMaterial::Titanium;
                cfg.cat_enabled = false;
                cfg.primary_length_m = 0.44;
                cfg.crossover_pos = 0.34;
                cfg.tailpipe_length_m = 0.52;
            }
            EngineMode::Mazda13bRotary => {
                // Mazda RX-7 FD 13B-REW: Sequential Twin-Turbo -> 3" Titanium Sport single-exit
                cfg.material = ExhaustMaterial::Titanium;
                cfg.cat_enabled = false;
                cfg.primary_length_m = 0.42;
                cfg.crossover_pos = 0.35;
                cfg.tailpipe_length_m = 1.15;
            }
            EngineMode::ToyotaGrYarisI3 => {
                // Toyota GR Yaris G16E-GTS 1.6T: 3-into-1 single turbo -> Stainless Sport dual-tip!
                cfg.primary_length_m = 0.36;
                cfg.crossover_pos = 0.36;
                cfg.tailpipe_length_m = 0.96;
            }
            EngineMode::Inline4S2000 => {
                cfg.primary_length_m = 0.54;
                cfg.crossover_pos = 0.40;
                cfg.tailpipe_length_m = 1.12;
            }
            EngineMode::VwTdiPdI4 => {
                // VW ARL 1.9 TDI PD: Short cast log manifold -> VNT turbo -> Stainless Sport single-pipe
                cfg.material = ExhaustMaterial::Stainless304;
                cfg.muffler = MufflerType::Sport;
                cfg.primary_length_m = 0.38;
                cfg.crossover_pos = 0.40;
                cfg.tailpipe_length_m = 1.18;
            }
            EngineMode::SubaruEj257 => {
                // Subaru WRX STI EJ257: Classic Unequal-Length (UEL) Boxer headers -> 3" Stainless Sport cannon!
                cfg.header_preset = HeaderPreset::UnequalLength;
                cfg.primary_length_m = 0.36;
                cfg.crossover_pos = 0.34;
                cfg.tailpipe_length_m = 1.52;
            }
            EngineMode::AudiInline5 => {
                // Audi RS3 / TT RS 2.5 TFSI: 5-into-1 single turbo downpipe -> Stainless Sport exhaust!
                cfg.primary_length_m = 0.39;
                cfg.crossover_pos = 0.38;
                cfg.tailpipe_length_m = 0.96;
            }
            EngineMode::EvenFire60 => {
                cfg.crossover = CrossoverType::HPipe;
                cfg.primary_length_m = 0.62;
                cfg.crossover_pos = 0.36;
                cfg.tailpipe_length_m = 1.24;
            }
            EngineMode::OddFire90 => {
                cfg.header_preset = HeaderPreset::UnequalLength;
                cfg.crossover = CrossoverType::HPipe;
                cfg.muffler = MufflerType::Touring;
                cfg.material = ExhaustMaterial::MildSteel;
                cfg.cat_enabled = false;
                cfg.primary_length_m = 0.68;
                cfg.crossover_pos = 0.50;
                cfg.tailpipe_length_m = 1.35;
            }
            EngineMode::NissanVq37Vhr => {
                // Nissan 370Z Nismo VQ37VHR: Short equal-length headers -> high-flow Titanium Y-Pipe trombone!
                cfg.material = ExhaustMaterial::Titanium;
                cfg.cat_enabled = false;
                cfg.primary_length_m = 0.36;
                cfg.crossover_pos = 0.36;
                cfg.tailpipe_length_m = 0.62;
            }
            EngineMode::Inline6B58 => {
                cfg.primary_length_m = 0.44;
                cfg.crossover_pos = 0.38;
                cfg.tailpipe_length_m = 1.28;
            }
            EngineMode::BmwM57I6 => {
                cfg.primary_length_m = 0.42;
                cfg.crossover_pos = 0.38;
                cfg.tailpipe_length_m = 1.38;
            }
            EngineMode::Cummins6btI6 => {
                // Cummins 6BT 5.9L 12-Valve: Heavy cast divided manifold -> Holset HX35 -> 4" Mild Steel pipe!
                cfg.material = ExhaustMaterial::MildSteel;
                cfg.muffler = MufflerType::StraightPipe;
                cfg.cat_enabled = false;
                cfg.primary_length_m = 0.48;
                cfg.crossover_pos = 0.36;
                cfg.tailpipe_length_m = 1.65;
            }
            EngineMode::Boxer6 => {
                cfg.material = ExhaustMaterial::Titanium;
                cfg.primary_length_m = 0.54;
                cfg.crossover_pos = 0.28;
                cfg.tailpipe_length_m = 0.85;
            }
            EngineMode::CrossPlaneV8 => {
                cfg.crossover = CrossoverType::HPipe;
                cfg.primary_length_m = 0.74;
                cfg.crossover_pos = 0.46;
                cfg.tailpipe_length_m = 1.36;
            }
            EngineMode::BmwS65V8 => {
                // BMW E92 M3 S65B40: High-flow Titanium X-Pipe + Sport rear box -> iconic ripping V8 bark!
                cfg.material = ExhaustMaterial::Titanium;
                cfg.cat_enabled = false;
                cfg.primary_length_m = 0.48;
                cfg.crossover_pos = 0.28;
                cfg.tailpipe_length_m = 1.18;
            }
            EngineMode::AmgM177V8 => {
                cfg.crossover = CrossoverType::HPipe;
                cfg.primary_length_m = 0.48;
                cfg.crossover_pos = 0.44;
                cfg.tailpipe_length_m = 1.32;
            }
            EngineMode::FlatPlaneV8 => {
                cfg.material = ExhaustMaterial::Inconel;
                cfg.primary_length_m = 0.56;
                cfg.crossover_pos = 0.26;
                cfg.tailpipe_length_m = 0.92;
            }
            EngineMode::ScaniaDc16V8 => {
                // Authentic Scania DC16 V8 Open Pipe:
                // Unequal-length cross-bank 4+4 manifold -> single rear VGT turbo -> 5" Mild Steel straight stack!
                cfg.header_preset = HeaderPreset::UnequalLength;
                cfg.muffler = MufflerType::StraightPipe;
                cfg.material = ExhaustMaterial::MildSteel;
                cfg.cat_enabled = false;
                cfg.primary_length_m = 0.56;
                cfg.crossover_pos = 0.36;
                cfg.tailpipe_length_m = 2.25;
            }
            EngineMode::Detroit8v71 => {
                // Classic Detroit Diesel 8V71N "Screaming Jimmy":
                // Dual 4" Mild Steel straight vertical chrome stacks (True Dual)!
                cfg.crossover = CrossoverType::TrueDual;
                cfg.muffler = MufflerType::StraightPipe;
                cfg.material = ExhaustMaterial::MildSteel;
                cfg.cat_enabled = false;
                cfg.primary_length_m = 0.52;
                cfg.crossover_pos = 0.42;
                cfg.tailpipe_length_m = 2.15;
            }
            EngineMode::LexusLfaV10 => {
                cfg.material = ExhaustMaterial::Titanium;
                cfg.primary_length_m = 0.52;
                cfg.crossover_pos = 0.28;
                cfg.tailpipe_length_m = 1.08;
            }
            EngineMode::FerrariV12 => {
                cfg.material = ExhaustMaterial::Inconel;
                cfg.primary_length_m = 0.56;
                cfg.crossover_pos = 0.26;
                cfg.tailpipe_length_m = 1.16;
            }
            EngineMode::Custom => {
                cfg.material = ExhaustMaterial::Inconel;
                cfg.muffler = MufflerType::Sport;
                cfg.cat_enabled = false;
                cfg.primary_length_m = 0.46;
                cfg.crossover_pos = 0.32;
                cfg.tailpipe_length_m = 0.96;
            }
        }
        cfg
    }
}

impl Default for ExhaustConfig {
    fn default() -> Self {
        Self::preset_for_engine(EngineMode::EvenFire60)
    }
}

/// Complete 1D acoustic waveguide exhaust system supporting 6-cylinder (3-into-1)
/// and 8-cylinder (4-into-1) engines coupled two-way to 0D thermodynamic cylinders.
pub struct ExhaustWaveguide {
    sample_rate: f32,
    smooth_coeff: f32,
    config: ExhaustConfig,
    active_spec: EngineSpec,
    active_slots: [Option<(usize, f64)>; MAX_CYLINDERS],

    primaries: [WaveguidePipe; MAX_CYLINDERS],
    secondaries: [WaveguidePipe; 2],
    h_bridge: WaveguidePipe,
    midpipes: [WaveguidePipe; 2],
    j_stubs: [WaveguidePipe; 2],
    /// Dual unequal-length baffled expansion muffler chambers (Front A -> Baffle -> Rear B).
    muffler_a: [WaveguidePipe; 2],
    muffler_b: [WaveguidePipe; 2],
    tailpipes: [WaveguidePipe; 2],

    /// Internal flow-separation turbulence sources inside collectors, crossover & muffler baffles.
    coll_turb: [JunctionTurbulence; 2],
    xover_turb: [JunctionTurbulence; 2],
    baffle_turb: [JunctionTurbulence; 2],

    /// Smoothly morphs each primary collector port (`0..12`, 6 per bank) so switching
    /// between 2-rotor, I4/B4, I5 (5-into-1), V6/I6/F6, V8, V10 (5-into-1/bank), and V12 (6-into-1/bank)
    /// is completely click-free and energy-conserving!
    slot_mix: [f32; MAX_CYLINDERS],

    shell_banks: [ShellResonatorBank; 2],
    bend_dispersion: [AllPassDispersion; 2],
    intake_plenum: IntakeWaveguide,
    engine_block: EngineBlockBody,
    forced_induction: ForcedInductionAcoustics,
    mech_accessory: MechanicalAccessoryUnit,
    screamer_pipe: ScreamerPipeUnit,
    cabin: CabinAcoustics,
    jet_noise: [TailpipeJetNoise; 2],
    rng: FastRng,

    resonator_mix: f32,
    /// Dynamic valved-exhaust butterfly bypass state (`0.0` = Touring closed, `1.0` = Straight open).
    exhaust_valve_open: f32,
    exhaust_valve_target: f32,
    res_hf_state: [f32; 2],
    res_hf_alpha: f32,

    open_refl_lp: [f32; 2],
    open_refl_prev: [f32; 2],
    open_refl_alpha: f32,
    open_refl_gain: f32,

    rad_hp_prev_in: [f32; 2],
    rad_hp_prev_out: [f32; 2],
    rad_hp_coeff: f32,
    /// Monopole `dU/dt` radiation leaky-differentiator state (`x - LP(f_ka_knee, x)`).
    rad_diff_lp: [f32; 2],
    rad_diff_alpha: f32,
    rad_lp1: [f32; 2],
    rad_lp_alpha: f32,

    j_stub_length_m: f32,

    /// Physical ~0.26 ms (~9 cm) cross-tip acoustic arrival delay for true 3D stereo rear-bumper depth.
    tip_delay_l: [f32; 64],
    tip_delay_r: [f32; 64],
    tip_idx: usize,
    tip_cross_samples: usize,
}

impl ExhaustWaveguide {
    pub fn new(sample_rate: f32) -> Self {
        let config = ExhaustConfig::default();
        let spec = config.active_spec();
        let c = BASE_SPEED_OF_SOUND;
        let eddy_unit = (sample_rate / 96_000.0).max(0.5);

        let primaries = std::array::from_fn(|_| {
            WaveguidePipe::new(
                config.primary_length_m,
                spec.primary_dia_mm,
                sample_rate,
                c * 1.14,
                0.980,
                16_500.0,
                0.36,
                0.30 * eddy_unit,
            )
        });
        let secondaries = std::array::from_fn(|_| {
            WaveguidePipe::new(
                0.47,
                spec.main_pipe_dia_mm,
                sample_rate,
                c * 1.03,
                0.980,
                15_000.0,
                0.32,
                0.40 * eddy_unit,
            )
        });
        let h_bridge = WaveguidePipe::new(
            0.23,
            46.0,
            sample_rate,
            c * 1.02,
            0.982,
            15_000.0,
            0.12,
            0.18 * eddy_unit,
        );
        let midpipes = std::array::from_fn(|_| {
            WaveguidePipe::new(
                0.36,
                spec.main_pipe_dia_mm,
                sample_rate,
                c,
                0.980,
                14_000.0,
                0.24,
                0.35 * eddy_unit,
            )
        });
        let j_stub_length_m = 0.85;
        let j_stubs = std::array::from_fn(|_| {
            WaveguidePipe::new(
                j_stub_length_m,
                46.0,
                sample_rate,
                c,
                0.992,
                14_000.0,
                0.0,
                0.0,
            )
        });
        let muffler_a = std::array::from_fn(|_| {
            WaveguidePipe::new(
                0.23,
                84.0,
                sample_rate,
                c * 0.91,
                0.978,
                9_800.0,
                0.08,
                0.22 * eddy_unit,
            )
        });
        let muffler_b = std::array::from_fn(|_| {
            WaveguidePipe::new(
                0.16,
                74.0,
                sample_rate,
                c * 0.89,
                0.978,
                9_200.0,
                0.08,
                0.22 * eddy_unit,
            )
        });
        let tailpipes = std::array::from_fn(|_| {
            WaveguidePipe::new(
                config.tailpipe_length_m,
                spec.tip_dia_mm,
                sample_rate,
                c * 0.88,
                0.976,
                14_000.0,
                0.22,
                0.30 * eddy_unit,
            )
        });

        let coll_turb = [
            JunctionTurbulence::new(sample_rate, 180.0, 2_750.0),
            JunctionTurbulence::new(sample_rate, 180.0, 2_750.0),
        ];
        let xover_turb = [
            JunctionTurbulence::new(sample_rate, 200.0, 2_950.0),
            JunctionTurbulence::new(sample_rate, 200.0, 2_950.0),
        ];
        let baffle_turb = [
            JunctionTurbulence::new(sample_rate, 160.0, 2_100.0),
            JunctionTurbulence::new(sample_rate, 160.0, 2_100.0),
        ];

        let shell_banks = [
            ShellResonatorBank::new(sample_rate, config.material),
            ShellResonatorBank::new(sample_rate, config.material),
        ];
        // Slight Left/Right all-pass bend dispersion asymmetry models real exhaust routing bends
        let bend_dispersion = [
            AllPassDispersion::new(0.42, -0.27),
            AllPassDispersion::new(0.38, -0.31),
        ];
        let intake_plenum = IntakeWaveguide::new(
            sample_rate,
            spec.intake_snorkel_len_m,
            config.intake_runner_len_m,
            spec.intake_plenum_hz,
            config.intake_type,
        );
        let engine_block = EngineBlockBody::new(sample_rate);
        let forced_induction = ForcedInductionAcoustics::new(sample_rate);
        let mech_accessory = MechanicalAccessoryUnit::new(sample_rate);
        let screamer_pipe = ScreamerPipeUnit::new(sample_rate);
        let cabin = CabinAcoustics::new(sample_rate);
        let jet_noise = [
            TailpipeJetNoise::new(sample_rate),
            TailpipeJetNoise::new(sample_rate),
        ];

        let smooth_coeff = (1.0 - (-1.0 / (0.025 * sample_rate)).exp()).clamp(1e-5, 0.25);
        let open_refl_alpha = WaveguidePipe::cutoff_to_alpha(3_200.0, sample_rate);
        let res_hf_alpha = WaveguidePipe::cutoff_to_alpha(1_900.0, sample_rate);
        // 22 Hz high-pass preserves sub-40 Hz heavy-duty V8 diesel bass (Scania DC16 550 RPM idle = 36.7 Hz!)
        let rad_hp_coeff = (-2.0 * std::f32::consts::PI * 22.0 / sample_rate).exp();
        // Physical open-tailpipe monopole radiation differentiator knee (~780 Hz):
        // calibrated against real Ferrari 458, Porsche GT3 RS & Corvette V8 spectra.
        let rad_diff_alpha = WaveguidePipe::cutoff_to_alpha(780.0, sample_rate);
        let rad_lp_alpha =
            WaveguidePipe::cutoff_to_alpha(config.material.radiation_lp_hz(), sample_rate);

        let init_slots = config.active_slots();
        let slot_mix = std::array::from_fn(|i| if init_slots[i].is_some() { 1.0 } else { 0.0 });

        let mut wg = Self {
            sample_rate,
            smooth_coeff,
            config,
            active_spec: spec,
            active_slots: init_slots,
            primaries,
            secondaries,
            h_bridge,
            midpipes,
            j_stubs,
            muffler_a,
            muffler_b,
            tailpipes,
            coll_turb,
            xover_turb,
            baffle_turb,
            slot_mix,
            shell_banks,
            bend_dispersion,
            intake_plenum,
            engine_block,
            forced_induction,
            mech_accessory,
            screamer_pipe,
            cabin,
            jet_noise,
            rng: FastRng::new(0x5EED_B0B6_1234_5678),
            resonator_mix: 0.0,
            exhaust_valve_open: 0.0,
            exhaust_valve_target: 0.0,
            res_hf_state: [0.0; 2],
            res_hf_alpha,
            open_refl_lp: [0.0; 2],
            open_refl_prev: [0.0; 2],
            open_refl_alpha,
            open_refl_gain: 0.72,
            rad_hp_prev_in: [0.0; 2],
            rad_hp_prev_out: [0.0; 2],
            rad_hp_coeff,
            rad_diff_lp: [0.0; 2],
            rad_diff_alpha,
            rad_lp1: [0.0; 2],
            rad_lp_alpha,
            j_stub_length_m,
            tip_delay_l: [0.0; 64],
            tip_delay_r: [0.0; 64],
            tip_idx: 0,
            tip_cross_samples: (0.00026 * sample_rate).round().clamp(1.0, 60.0) as usize,
        };
        wg.apply_config(config, BASE_SPEED_OF_SOUND, 20.0);
        wg
    }

    /// Reads the backward-traveling exhaust pressure waves arriving at all 8 cylinder
    /// exhaust ports so the 0D thermodynamic engine can solve exact two-way valve orifices.
    #[inline]
    pub fn read_primary_bwd_waves(&self) -> [f32; MAX_CYLINDERS] {
        let mut out = [0.0f32; MAX_CYLINDERS];
        for (dst, pipe) in out.iter_mut().zip(self.primaries.iter()) {
            *dst = pipe.read_bwd();
        }
        out
    }

    #[inline]
    pub fn exhaust_valve_open(&self) -> f32 {
        self.exhaust_valve_open
    }

    #[inline]
    pub fn j_pipe_cancel_hz(&self, exhaust_heat: f32) -> f32 {
        let cycle = self.active_spec.fuel_cycle;
        let c = Self::speed_of_sound_for_heat_and_cycle(exhaust_heat, cycle)
            * self.config.material.thermal_c_scale();
        c / (4.0 * self.j_stub_length_m)
    }

    #[inline]
    pub fn j_stub_length_m(&self) -> f32 {
        self.j_stub_length_m
    }

    #[inline]
    pub fn speed_of_sound_for_heat(exhaust_heat: f32) -> f32 {
        Self::speed_of_sound_for_heat_and_cycle(exhaust_heat, FuelCycle::Petrol)
    }

    /// Physical exhaust gas speed of sound `c = sqrt(gamma * R * T)`:
    /// - Petrol (~750–950 K): ~500–548 m/s
    /// - Wankel Rotary (very hot peripheral exhaust ~850–1050 K): ~530–590 m/s
    /// - Lean Diesel (~480–680 K, cooler high-expansion exhaust): ~395–463 m/s -> deeper pipe resonances!
    #[inline]
    pub fn speed_of_sound_for_heat_and_cycle(exhaust_heat: f32, fuel_cycle: FuelCycle) -> f32 {
        let h = exhaust_heat.clamp(0.0, 1.0);
        match fuel_cycle {
            FuelCycle::Petrol => 500.0 + 48.0 * h,
            FuelCycle::Rotary => 530.0 + 60.0 * h,
            FuelCycle::TwoStroke => 525.0 + 70.0 * h,
            FuelCycle::Diesel | FuelCycle::TwoStrokeDiesel => 395.0 + 68.0 * h,
        }
    }

    pub fn apply_config(
        &mut self,
        config: ExhaustConfig,
        mid_speed_of_sound: f32,
        bulk_flow_mps: f32,
    ) {
        let prev_crossover = self.config.crossover;
        let prev_material = self.config.material;
        let prev_mode = self.config.engine_mode;
        let prev_intake = self.config.intake_type;
        let prev_runner = self.config.intake_runner_len_m;
        let prev_custom = self.config.custom_engine;
        self.config = config;

        let spec = config.active_spec();
        self.active_spec = spec;
        self.active_slots = config.active_slots();

        if prev_material != config.material {
            self.shell_banks[0].configure(config.material);
            self.shell_banks[1].configure(config.material);
        }
        if prev_mode != config.engine_mode
            || prev_intake != config.intake_type
            || (prev_runner - config.intake_runner_len_m).abs() > 1e-4
            || (config.engine_mode == EngineMode::Custom && prev_custom != config.custom_engine)
        {
            self.intake_plenum.configure(
                spec.intake_snorkel_len_m,
                config.intake_runner_len_m,
                spec.intake_plenum_hz,
                config.intake_type,
            );
        }

        let mat_gain = config.material.wall_loss_gain_scale();
        let mat_lp = config.material.wall_lp_scale();

        let (cat_gain, cat_lp) = if config.cat_enabled {
            (0.955, 0.72)
        } else {
            (1.0, 1.0)
        };

        // Scale-invariant expansion muffler chambers proportional to `spec.main_pipe_dia_mm`!
        // Ensures both 2.0L I4 (54mm pipe) AND 16.4L Scania DC16 V8 (114mm truck pipe) expand
        // physically instead of a hardcoded 84mm canister constricting a 114mm truck stack!
        let is_compact_na_i4 = config.engine_mode == EngineMode::Inline4S2000;
        let is_two_stroke = spec.fuel_cycle == FuelCycle::TwoStroke;
        let d_main = spec.main_pipe_dia_mm;
        let (muf_a_dia, muf_b_dia, muf_gain, muf_lp, rad_muf_scale) = if is_two_stroke {
            // True 1D divergent-convergent 2-stroke expansion chamber geometry:
            // Header (36mm) -> Divergent Diffuser (76mm) -> Wide Belly (112mm) -> Convergent Baffle Cone (94->58mm) -> Stinger (24mm)!
            (94.0, 58.0, 0.994, 1.15, 1.26)
        } else {
            match config.muffler {
                MufflerType::StraightPipe => (d_main, d_main, 1.0, 1.0, 1.15),
                MufflerType::Sport => {
                    if is_compact_na_i4 {
                        (d_main * 1.30, d_main * 1.18, 0.975, 0.86, 1.04)
                    } else {
                        (d_main * 1.48, d_main * 1.32, 0.97, 0.80, 0.98)
                    }
                }
                MufflerType::Touring | MufflerType::Valved => {
                    if is_compact_na_i4 {
                        (d_main * 1.78, d_main * 1.52, 0.935, 0.62, 0.80)
                    } else {
                        (d_main * 2.05, d_main * 1.74, 0.93, 0.58, 0.76)
                    }
                }
            }
        };

        let rad_lp_hz = config.material.radiation_lp_hz() * rad_muf_scale;
        self.rad_lp_alpha = WaveguidePipe::cutoff_to_alpha(rad_lp_hz, self.sample_rate);

        let is_uel = config.header_preset == HeaderPreset::UnequalLength;
        for (idx, p) in self.primaries.iter_mut().enumerate() {
            p.set_target_diameter_mm(spec.primary_dia_mm);
            // Real UEL headers (e.g. Subaru EJ257): Bank 1 travels ~2.7x farther under the oil pan
            // through two 90° bends -> physically stronger viscothermal wall loss & HF damping!
            if is_uel && idx >= BANK_SLOTS {
                p.set_wall_damping(self.sample_rate, mat_gain * 0.945, mat_lp * 0.55);
            } else {
                p.set_wall_damping(self.sample_rate, mat_gain, mat_lp);
            }
        }
        let sec_dia = if is_two_stroke {
            (d_main * 1.45).clamp(62.0, 88.0) // Divergent diffuser cone
        } else {
            d_main
        };
        let mid_dia = if is_two_stroke {
            112.0 // Wide tuned 2-stroke expansion belly
        } else {
            d_main
        };
        for (bank, s) in self.secondaries.iter_mut().enumerate() {
            s.set_target_diameter_mm(sec_dia);
            if is_uel && bank == 1 {
                s.set_wall_damping(
                    self.sample_rate,
                    mat_gain * cat_gain * 0.940,
                    mat_lp * cat_lp * 0.60,
                );
            } else {
                s.set_wall_damping(self.sample_rate, mat_gain * cat_gain, mat_lp * cat_lp);
            }
        }
        self.h_bridge.set_target_diameter_mm(d_main * 0.82);
        self.h_bridge
            .set_wall_damping(self.sample_rate, mat_gain, mat_lp);
        // Physical Hirschberg brass-bore Burgers shock steepening scales with Mach number (disp / pipe_area):
        // - High-displacement narrow single Y-pipe (Nissan VQ37VHR 3.7L -> single 58mm pipe) generates
        //   rich nonlinear 6x/9x/12x brass trombone harmonics strictly from 1D wave steepening!
        // - Wankel Rotary peripheral exhaust ports vent high-pressure (~7–10 bar) super-hot gas directly
        //   into unobstructed headers -> strongest Burgers shockwave steepening of any IC engine,
        //   driving the signature blazing 2f/3f/4f/5f (8x/12x/16x/20x on 787B R26B) harmonic scream!
        let is_rotary = spec.fuel_cycle == FuelCycle::Rotary;
        let high_mach_single = if spec.single_midpipe && spec.fuel_cycle == FuelCycle::Petrol {
            let disp_ratio = (spec.displacement_cc as f32) / 3000.0;
            let area_ratio = (66.0 / d_main.max(45.0)).powi(2);
            (disp_ratio * area_ratio).clamp(0.8, 3.2)
        } else {
            1.0
        };
        let is_heavy_open_v8 = matches!(
            config.engine_mode,
            EngineMode::ScaniaDc16V8 | EngineMode::Detroit8v71
        ) && config.muffler == MufflerType::StraightPipe;
        let (mid_steepen, tail_steepen) = if is_rotary {
            if config.muffler == MufflerType::StraightPipe && !config.cat_enabled {
                (1.15, 1.05)
            } else {
                (0.68, 0.58)
            }
        } else if is_two_stroke {
            // Spun thin-wall 2-stroke expansion chamber -> crisp metallic nonlinear wave steepening!
            (0.64, 0.56)
        } else if is_heavy_open_v8 {
            // Massive blowdown slugs into unsilenced 4–5" straight stacks develop
            // finite-amplitude Burgers steepening -> unmistakable clapping open-pipe bark!
            (0.58, 0.48)
        } else if high_mach_single > 1.35 {
            (
                (0.24 * high_mach_single * 1.45).clamp(0.24, 1.15),
                (0.22 * high_mach_single * 1.30).clamp(0.22, 0.95),
            )
        } else {
            (0.24, 0.22)
        };
        if is_rotary {
            let prim_steepen = if config.muffler == MufflerType::StraightPipe {
                0.78
            } else {
                0.52
            };
            for p in &mut self.primaries {
                p.set_steepen_gain(prim_steepen);
            }
            for s in &mut self.secondaries {
                s.set_steepen_gain(mid_steepen * 0.85);
            }
        } else {
            for p in &mut self.primaries {
                p.set_steepen_gain(if is_two_stroke { 0.55 } else { 0.36 });
            }
            for s in &mut self.secondaries {
                s.set_steepen_gain(if is_two_stroke { 0.58 } else { 0.32 });
            }
        }
        for m in &mut self.midpipes {
            m.set_target_diameter_mm(mid_dia);
            m.set_wall_damping(self.sample_rate, mat_gain, mat_lp);
            m.set_steepen_gain(mid_steepen);
        }
        for j in &mut self.j_stubs {
            j.set_target_diameter_mm(d_main * 0.82);
            j.set_wall_damping(self.sample_rate, mat_gain, mat_lp);
        }
        for ma in &mut self.muffler_a {
            ma.set_target_diameter_mm(muf_a_dia);
            ma.set_wall_damping(self.sample_rate, mat_gain * muf_gain, mat_lp * muf_lp);
        }
        for mb in &mut self.muffler_b {
            mb.set_target_diameter_mm(muf_b_dia);
            mb.set_wall_damping(self.sample_rate, mat_gain * muf_gain, mat_lp * muf_lp);
        }
        for t in &mut self.tailpipes {
            t.set_target_diameter_mm(spec.tip_dia_mm);
            t.set_wall_damping(self.sample_rate, mat_gain, mat_lp);
            t.set_steepen_gain(tail_steepen);
        }

        self.update_convective_delays(mid_speed_of_sound, bulk_flow_mps);

        if prev_crossover == CrossoverType::HPipe && config.crossover != CrossoverType::HPipe {
            self.h_bridge.clear();
        }
    }

    #[inline]
    fn update_convective_delays(&mut self, mid_c_base: f32, bulk_flow_mps: f32) {
        let spec = self.active_spec;
        let pkg = spec.rear_engine_pipe_scale;

        // Physical Axial Exhaust Thermal Gradient (port -> collector -> midpipe -> muffler -> tailpipe):
        // At low flow (idle), pipe walls cool downstream gas sharply (`c_tail` drops toward ~385 m/s);
        // under hard WOT mass flow, hot gas sweeps downstream and shifts pipe organ resonances upward!
        let mat_c = self.config.material.thermal_c_scale();
        let u_mid = bulk_flow_mps.clamp(0.0, 122.0);
        let flow_sweep = (u_mid / 88.0).clamp(0.05, 1.35);
        let t_mid_k = (mid_c_base / 20.05).powi(2).clamp(320.0, 1180.0);
        let t_amb_k = 293.0_f32;
        let dt_mid = (t_mid_k - t_amb_k).max(20.0);
        // Wall-cooling rate along axial distance is inversely proportional to mass-flow sweep
        let cool_k = 0.24 / (0.38 + 0.62 * flow_sweep);
        let t_prim_k = (t_amb_k + dt_mid * (1.0 + 0.42 * cool_k.min(0.65))).clamp(340.0, 1240.0);
        let t_sec_k = (t_amb_k + dt_mid * (1.0 + 0.14 * cool_k.min(0.65))).clamp(325.0, 1180.0);
        let t_muf_k = (t_amb_k + dt_mid * (-0.52 * cool_k).exp()).clamp(310.0, 1080.0);
        let t_tail_k = (t_amb_k + dt_mid * (-0.82 * cool_k).exp()).clamp(305.0, 1040.0);

        let c_mid = (20.05 * t_mid_k.sqrt() * mat_c).clamp(345.0, 660.0);
        let c_prim = (20.05 * t_prim_k.sqrt() * mat_c).clamp(360.0, 695.0);
        let c_sec = (20.05 * t_sec_k.sqrt() * mat_c).clamp(350.0, 675.0);
        let c_muf = (20.05 * t_muf_k.sqrt() * mat_c).clamp(335.0, 640.0);
        let c_tail = (20.05 * t_tail_k.sqrt() * mat_c).clamp(330.0, 625.0);

        let a_ref = pipe_area_mm(spec.main_pipe_dia_mm);
        let u_prim = u_mid * (a_ref / ((spec.per_bank as f32) * pipe_area_mm(spec.primary_dia_mm)));
        let u_sec = u_mid;
        let u_tail = u_mid * (a_ref / pipe_area_mm(spec.tip_dia_mm));

        let base_p = self.config.primary_length_m.clamp(0.28, 1.10);
        // Real-world packaging runner offsets (`0..6` Bank 0, `6..12` Bank 1):
        // - EqualLength: subtle packaging spread (or 4-2-1 Tri-Y outer/inner spread on F20C, 5-in-a-row on I5)
        // - UnequalLength (UEL): Bank 1 travels ~0.52 m longer under-pan crossover (classic Subaru EJ257 Subie Rumble!)
        let offsets: [f32; MAX_CYLINDERS] = match self.config.header_preset {
            HeaderPreset::EqualLength => {
                if spec.fuel_cycle == FuelCycle::Rotary {
                    // Tight equal-length inline rotor-housing header bundle (~1.0 cm spacing
                    // along the eccentric shaft) so 4x/8x/12x/16x add 100% constructively in
                    // the 4-into-1 / 3-into-1 collector while preserving a subtle 1x inline cue!
                    [
                        0.0, 0.010, 0.020, 0.030, 0.0, 0.0, 0.008, 0.018, 0.0, 0.0, 0.0, 0.0,
                    ]
                } else {
                    match self.config.engine_mode {
                        EngineMode::Inline4S2000 => [
                            0.055, 0.042, 0.0, 0.0, 0.0, 0.0, -0.024, -0.012, 0.0, 0.0, 0.0, 0.0,
                        ],
                        EngineMode::VwTdiPdI4 => [
                            // 79.5 mm bore / 88 mm pitch compact 4-into-1 cast log manifold -> central VNT turbo
                            0.14, 0.02, 0.0, 0.0, 0.0, 0.0, 0.04, 0.10, 0.0, 0.0, 0.0, 0.0,
                        ],
                        EngineMode::AudiInline5 => [
                            0.062, 0.022, -0.020, 0.012, 0.054, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                        ],
                        EngineMode::BmwM57I6 => [
                            // 84 mm bore / 91 mm pitch 6-into-1 twin-log cast manifold (1,3,2 | 5,6,4)
                            0.18, 0.00, 0.09, 0.0, 0.0, 0.0, 0.09, 0.18, 0.00, 0.0, 0.0, 0.0,
                        ],
                        EngineMode::Cummins6btI6 => [
                            // 102 mm bore / 120 mm pitch long cast divided 3+3 log manifold -> Holset HX35
                            0.24, 0.00, 0.12, 0.0, 0.0, 0.0, 0.12, 0.24, 0.00, 0.0, 0.0, 0.0,
                        ],
                        EngineMode::CrossPlaneV8 => [
                            // LS3 101.6 mm bore / 112 mm pitch cast manifolds (8,2,6,4 | 1,7,5,3)
                            0.00, 0.28, 0.10, 0.19, 0.0, 0.0, 0.28, 0.00, 0.10, 0.19, 0.0, 0.0,
                        ],
                        EngineMode::AmgM177V8 => [
                            // Hot-V 83 mm bore compact twin-scroll manifolds (1,4,2,3 | 5,6,7,8)
                            0.20, 0.00, 0.13, 0.06, 0.0, 0.0, 0.20, 0.13, 0.06, 0.00, 0.0, 0.0,
                        ],
                        _ => [
                            0.0, 0.032, -0.028, 0.022, -0.018, 0.028, 0.036, -0.022, 0.044, -0.015,
                            0.026, -0.020,
                        ],
                    }
                }
            }
            HeaderPreset::TriY => {
                // 4-2-1 / Paired Tri-Y collector: alternating outer/inner runner pairs converge
                // into intermediate Y-pipes (~12 cm staggered pair phase) for broad mid-band
                // scavenging and crisp twin-harmonic brassy character across any cylinder count.
                [
                    0.068, 0.056, -0.022, -0.012, 0.042, 0.030, -0.032, -0.020, 0.048, 0.036,
                    -0.016, -0.008,
                ]
            }
            HeaderPreset::UnequalLength => {
                if self.config.engine_mode == EngineMode::ScaniaDc16V8 {
                    // Authentic 16.4L Scania DC16 cast log manifold geometry (160 mm bore pitch!):
                    // Bank 0 slots: Cyl 1 (front, +0.48m), Cyl 4 (rear at turbo, 0.0m), Cyl 2 (+0.32m), Cyl 3 (+0.16m)
                    // Bank 1 slots (far bank +0.88m rear crossover): Cyl 5 (+1.36m), Cyl 6 (+1.20m), Cyl 7 (+1.04m), Cyl 8 (+0.88m)
                    [
                        0.48, 0.00, 0.32, 0.16, 0.0, 0.0, 1.36, 1.20, 1.04, 0.88, 0.0, 0.0,
                    ]
                } else {
                    // Bank 0: short direct right-bank manifold | Bank 1: long under-oil-pan crossover (+0.85 m!)
                    [
                        0.0, 0.025, 0.055, 0.085, 0.115, 0.145, 0.85, 0.89, 0.92, 0.96, 0.99, 1.03,
                    ]
                }
            }
        };

        let is_uel = self.config.header_preset == HeaderPreset::UnequalLength;
        for (i, (pipe, &offset)) in self.primaries.iter_mut().zip(offsets.iter()).enumerate() {
            // Long exposed under-pan UEL Bank 1 crossover runs cooler (~0.82x local c -> ~3.2 ms pulse lag!)
            let c_p = if is_uel && i >= BANK_SLOTS {
                c_prim * 0.82
            } else {
                c_prim
            };
            pipe.set_target_convective_length(base_p + offset, self.sample_rate, c_p, u_prim);
        }
        let x_pos = self.config.crossover_pos.clamp(0.0, 1.0);
        let sec_frac = 0.18 + 0.64 * x_pos;
        if spec.single_midpipe {
            let span = match self.config.engine_mode {
                EngineMode::SubaruEj257 => 1.12 * pkg,
                EngineMode::ScaniaDc16V8 => 1.16 * pkg,
                EngineMode::NissanVq37Vhr => 0.88 * pkg,
                _ => 0.94 * pkg,
            };
            let sec_base = (span * sec_frac).max(0.16 * pkg);
            let mid_len = (span - sec_base).max(0.18 * pkg);
            if is_uel {
                // Real UEL crossover asymmetry (Subaru EJ257 under-pan / Scania DC16 far-bank crossover
                // into single rear VGT turbo -> ~2.8–3.2 ms Bank-1 lag preserving 2x/3x/6x V8 chop!)
                let s0 = (sec_base * 0.60).max(0.16 * pkg);
                let extra_lag = if self.config.engine_mode == EngineMode::ScaniaDc16V8 {
                    0.56 * pkg
                } else {
                    0.48 * pkg
                };
                let s1 = s0 + extra_lag;
                self.secondaries[0].set_target_convective_length(
                    s0,
                    self.sample_rate,
                    c_sec,
                    u_sec,
                );
                self.secondaries[1].set_target_convective_length(
                    s1,
                    self.sample_rate,
                    c_sec * 0.84,
                    u_sec,
                );
            } else if self.config.header_preset == HeaderPreset::TriY
                || self.config.engine_mode == EngineMode::Inline4S2000
            {
                // 4-2-1 Tri-Y paired tubular header: outer pair ~11–13 cm longer than inner pair
                let spread = if self.config.header_preset == HeaderPreset::TriY {
                    0.068 * pkg
                } else {
                    0.055 * pkg
                };
                self.secondaries[0].set_target_convective_length(
                    sec_base + spread,
                    self.sample_rate,
                    c_sec,
                    u_sec,
                );
                self.secondaries[1].set_target_convective_length(
                    (sec_base - spread).max(0.14 * pkg),
                    self.sample_rate,
                    c_sec,
                    u_sec,
                );
            } else if self.config.engine_mode == EngineMode::NissanVq37Vhr {
                // Nissan 370Z VQ37VHR high-velocity Y-pipe -> sliding Y-merge tunes brassy trombone formant!
                self.secondaries[0].set_target_convective_length(
                    sec_base,
                    self.sample_rate,
                    c_sec,
                    u_sec,
                );
                self.secondaries[1].set_target_convective_length(
                    sec_base + 0.010 * pkg,
                    self.sample_rate,
                    c_sec,
                    u_sec,
                );
            } else {
                // Matched single-midpipe / twin-scroll / EL Boxer / 5-into-1 downpipe
                self.secondaries[0].set_target_convective_length(
                    sec_base,
                    self.sample_rate,
                    c_sec,
                    u_sec,
                );
                self.secondaries[1].set_target_convective_length(
                    sec_base + 0.010 * pkg,
                    self.sample_rate,
                    c_sec,
                    u_sec,
                );
            }
            self.h_bridge
                .set_target_convective_length(0.23, self.sample_rate, c_sec, 0.0);
            self.midpipes[0].set_target_convective_length(mid_len, self.sample_rate, c_mid, u_mid);
            self.midpipes[1].set_target_convective_length(mid_len, self.sample_rate, c_mid, u_mid);
        } else {
            // Dual-bank V6/Flat-6/V8/V10/V12:
            // Physically slides the X-Pipe / H-Pipe crossover junction along the underbody tunnel
            // while conserving total exhaust length (`L_sec + L_mid = 1.14 * pkg`)!
            // - Forward (`0.0`): short secondaries -> crisp, tight high-order European F1 howl!
            // - Rearward (`1.0`): long independent secondaries -> deeper, throatier dual-bank rumble!
            let span = 1.14 * pkg;
            let sec_base = (span * sec_frac).max(0.16 * pkg);
            let mid_base = (span - sec_base).max(0.16 * pkg);
            let (s0, s1) = if self.config.header_preset == HeaderPreset::TriY {
                // Dual-bank Tri-Y (8-4-2-1 / 6-3-2-1): intermediate Y-pairs stagger secondary phase
                let spread = (0.062 + 0.038 * x_pos) * pkg;
                (
                    sec_base + spread * 0.5,
                    (sec_base - spread * 0.5).max(0.14 * pkg),
                )
            } else if self.config.crossover == CrossoverType::XPipe
                && self.config.header_preset == HeaderPreset::EqualLength
            {
                // Forward X-pipe converges tightly right behind headers; rearward X-pipe accumulates
                // realistic routing/thermal phase spread between banks before merging!
                let asym = (0.004 + 0.042 * x_pos * x_pos) * pkg;
                (sec_base, sec_base + asym)
            } else {
                let asym = (0.032 + 0.058 * x_pos) * pkg;
                (sec_base, sec_base + asym)
            };
            self.secondaries[0].set_target_convective_length(s0, self.sample_rate, c_sec, u_sec);
            self.secondaries[1].set_target_convective_length(s1, self.sample_rate, c_sec, u_sec);
            self.h_bridge
                .set_target_convective_length(0.23, self.sample_rate, c_sec, 0.0);
            self.midpipes[0].set_target_convective_length(
                mid_base * 0.94,
                self.sample_rate,
                c_mid,
                u_mid,
            );
            self.midpipes[1].set_target_convective_length(
                mid_base * 1.06,
                self.sample_rate,
                c_mid,
                u_mid,
            );
        }
        // Physical quarter-wave J-pipe stub tuning: L = c / (4 * f_target)
        self.j_stub_length_m = if self.config.j_pipe_target_hz > 10.0 {
            let f_t = self.config.j_pipe_target_hz.clamp(55.0, 380.0);
            (c_mid / (4.0 * f_t)).clamp(0.24, 2.20)
        } else {
            0.85
        };
        for j in &mut self.j_stubs {
            j.set_target_convective_length(self.j_stub_length_m, self.sample_rate, c_mid, 0.0);
        }
        for ma in &mut self.muffler_a {
            let u_muf = u_mid * (a_ref / ma.area().max(1e-5));
            ma.set_target_convective_length(
                (0.23 * pkg.sqrt()).clamp(0.13, 0.25),
                self.sample_rate,
                c_muf,
                u_muf,
            );
        }
        for mb in &mut self.muffler_b {
            let u_muf = u_mid * (a_ref / mb.area().max(1e-5));
            mb.set_target_convective_length(
                (0.16 * pkg.sqrt()).clamp(0.10, 0.20),
                self.sample_rate,
                c_muf * 0.98,
                u_muf,
            );
        }
        let tail_len = (self.config.tailpipe_length_m * (0.45 + 0.55 * pkg)).clamp(0.25, 3.20);
        if spec.single_midpipe {
            // Symmetric rear Y-split dual tips (no harmonic comb cancellation!)
            self.tailpipes[0].set_target_convective_length(
                tail_len * 0.99,
                self.sample_rate,
                c_tail,
                u_tail,
            );
            self.tailpipes[1].set_target_convective_length(
                tail_len * 1.01,
                self.sample_rate,
                c_tail,
                u_tail,
            );
        } else {
            self.tailpipes[0].set_target_convective_length(
                tail_len * 0.96,
                self.sample_rate,
                c_tail,
                u_tail,
            );
            self.tailpipes[1].set_target_convective_length(
                tail_len * 1.05,
                self.sample_rate,
                c_tail,
                u_tail,
            );
        }
    }

    pub fn reset(&mut self) {
        for p in &mut self.primaries {
            p.clear();
        }
        for s in &mut self.secondaries {
            s.clear();
        }
        self.h_bridge.clear();
        for m in &mut self.midpipes {
            m.clear();
        }
        for j in &mut self.j_stubs {
            j.clear();
        }
        for ma in &mut self.muffler_a {
            ma.clear();
        }
        for mb in &mut self.muffler_b {
            mb.clear();
        }
        for t in &mut self.tailpipes {
            t.clear();
        }
        for t in &mut self.coll_turb {
            t.reset();
        }
        for t in &mut self.xover_turb {
            t.reset();
        }
        for t in &mut self.baffle_turb {
            t.reset();
        }
        self.shell_banks[0].reset();
        self.shell_banks[1].reset();
        self.bend_dispersion[0].reset();
        self.bend_dispersion[1].reset();
        self.intake_plenum.reset();
        self.engine_block.reset();
        self.forced_induction.reset();
        self.mech_accessory.reset();
        self.screamer_pipe.reset();
        self.cabin.reset();
        self.jet_noise[0].reset();
        self.jet_noise[1].reset();
        self.res_hf_state = [0.0; 2];
        self.open_refl_lp = [0.0; 2];
        self.open_refl_prev = [0.0; 2];
        self.rad_hp_prev_in = [0.0; 2];
        self.rad_hp_prev_out = [0.0; 2];
        self.rad_diff_lp = [0.0; 2];
        self.rad_lp1 = [0.0; 2];
        self.tip_delay_l = [0.0; 64];
        self.tip_delay_r = [0.0; 64];
        self.tip_idx = 0;
    }

    #[inline]
    pub fn step(&mut self, input: &EngineStepOutput) -> (f32, f32) {
        let spec = self.active_spec;
        let mid_c = Self::speed_of_sound_for_heat_and_cycle(input.exhaust_heat, input.fuel_cycle);
        self.update_convective_delays(mid_c, input.bulk_flow_mps);

        let res_target = if self.config.resonator_enabled {
            1.0
        } else {
            0.0
        };
        self.resonator_mix += (res_target - self.resonator_mix) * self.smooth_coeff;

        let slots = self.active_slots;
        let mut bank1_active = false;
        for (i, (mix, slot)) in self.slot_mix.iter_mut().zip(slots.iter()).enumerate() {
            let tgt = if slot.is_some() { 1.0 } else { 0.0 };
            *mix += (tgt - *mix) * self.smooth_coeff;
            if i >= BANK_SLOTS && *mix > 1e-3 {
                bank1_active = true;
            }
        }

        let flow_norm = (input.bulk_flow_mps / 100.0).clamp(0.0, 1.3);

        // =====================================================================
        // PHASE 1: READ ALL EXITING TRAVELING WAVES FROM DELAY LINES
        // =====================================================================
        let mut prim_fwd = [0.0f32; MAX_CYLINDERS];
        for (dst, pipe) in prim_fwd.iter_mut().zip(self.primaries.iter()) {
            *dst = pipe.read_fwd();
        }

        let sec_fwd = [
            self.secondaries[0].read_fwd(),
            self.secondaries[1].read_fwd(),
        ];
        let sec_bwd = [
            self.secondaries[0].read_bwd(),
            self.secondaries[1].read_bwd(),
        ];

        let h_to_left = self.h_bridge.read_fwd();
        let h_to_right = self.h_bridge.read_bwd();

        let mid_fwd = [self.midpipes[0].read_fwd(), self.midpipes[1].read_fwd()];
        let mid_bwd = [self.midpipes[0].read_bwd(), self.midpipes[1].read_bwd()];

        let j_fwd = [self.j_stubs[0].read_fwd(), self.j_stubs[1].read_fwd()];
        let j_bwd = [self.j_stubs[0].read_bwd(), self.j_stubs[1].read_bwd()];

        let mufa_fwd = [self.muffler_a[0].read_fwd(), self.muffler_a[1].read_fwd()];
        let mufa_bwd = [self.muffler_a[0].read_bwd(), self.muffler_a[1].read_bwd()];

        let mufb_fwd = [self.muffler_b[0].read_fwd(), self.muffler_b[1].read_fwd()];
        let mufb_bwd = [self.muffler_b[0].read_bwd(), self.muffler_b[1].read_bwd()];

        let tail_fwd = [self.tailpipes[0].read_fwd(), self.tailpipes[1].read_fwd()];
        let tail_bwd = [self.tailpipes[0].read_bwd(), self.tailpipes[1].read_bwd()];

        // =====================================================================
        // PHASE 2: BOUNDARY CONDITIONS & KELLY-LOCHBAUM SCATTERING JUNCTIONS
        // =====================================================================

        // 2a. Upstream primary waves computed by the exact two-way 0D cylinder exhaust valves
        let mut prim_in_fwd = [0.0f32; MAX_CYLINDERS];
        for ((dst, &wave), &mix) in prim_in_fwd
            .iter_mut()
            .zip(input.primary_fwd_waves.iter())
            .zip(self.slot_mix.iter())
        {
            *dst = wave * mix;
        }

        // 2b. Unified Exact 7-Port Kelly-Lochbaum Collectors (supports 1/2/3/4/5/6 primaries per bank!)
        let mut prim_in_bwd = [0.0f32; MAX_CYLINDERS];
        let mut sec_in_fwd = [0.0f32; 2];
        let mut collector_pressure = [0.0f32; 2];

        // Exhaust-side turbine blade-pass jet whistle & VGT vane-snap ("turbo owl") injected into downpipe(s)
        let ex_turbo_whistle = self.forced_induction.step_exhaust_turbine_whistle(
            input.induction,
            input.fuel_cycle,
            spec.displacement_cc,
            input.rpm,
            input.throttle,
            input.turbo_speed_norm,
            input.turbo_pulse_env,
            input.vgt_vane_pos,
            input.bulk_flow_mps,
            self.config.muffler,
            self.exhaust_valve_open,
            self.config.cat_enabled,
            &mut self.rng,
        );

        // Divided Twin-Scroll Turbo Volute detection (e.g. BMW B58 1-2-3 / 4-5-6, M57, Cummins 6BT,
        // Subaru EJ257, 13B Twin-Scroll): keeps both scroll paths acoustically isolated all the way
        // into the turbine volute tongue before damping & merging into the single downpipe!
        let is_divided_twin_scroll = spec.single_midpipe
            && bank1_active
            && input.induction == InductionType::SingleTurbo
            && !matches!(
                self.config.engine_mode,
                EngineMode::ScaniaDc16V8 | EngineMode::VwTdiPdI4
            );

        for bank in 0..2 {
            let base = bank * BANK_SLOTS;
            let areas = [
                self.primaries[base].area() * self.slot_mix[base],
                self.primaries[base + 1].area() * self.slot_mix[base + 1],
                self.primaries[base + 2].area() * self.slot_mix[base + 2],
                self.primaries[base + 3].area() * self.slot_mix[base + 3],
                self.primaries[base + 4].area() * self.slot_mix[base + 4],
                self.primaries[base + 5].area() * self.slot_mix[base + 5],
                self.secondaries[bank].area(),
            ];
            let p_in = [
                prim_fwd[base],
                prim_fwd[base + 1],
                prim_fwd[base + 2],
                prim_fwd[base + 3],
                prim_fwd[base + 4],
                prim_fwd[base + 5],
                sec_bwd[bank],
            ];
            let p_out = scatter_n(areas, p_in);
            // Hot collector afterfire pop radiates BOTH downstream to tips AND upstream into primaries!
            let coll_pop = input.collector_pops[bank];
            for r in 0..BANK_SLOTS {
                prim_in_bwd[base + r] = (p_out[r] + 0.25 * coll_pop) * self.slot_mix[base + r];
            }

            // Internal collector merge-spike vortex shedding + exhaust-side turbine wheel damping
            let u_coll = p_out[6] - sec_bwd[bank];
            let turb_coll = self.coll_turb[bank].step(u_coll, flow_norm, 0.085, &mut self.rng);
            let raw_sec = passive_soft_ceiling(p_out[6] + turb_coll + 0.75 * coll_pop, 0.13);
            if is_divided_twin_scroll {
                // Keep twin-scroll runner pulses crisp & undamped right up to the turbine volute!
                sec_in_fwd[bank] = raw_sec;
            } else {
                let bank_whistle = if bank == 0 || !spec.single_midpipe {
                    ex_turbo_whistle
                } else {
                    0.0
                };
                sec_in_fwd[bank] =
                    self.forced_induction
                        .filter_exhaust_turbine(bank, input.induction, raw_sec)
                        + bank_whistle;
            }
            collector_pressure[bank] = p_in[6] + p_out[6] + coll_pop;
        }

        // 2c. Crossover Section:
        // - Single-Midpipe engines (I4, Boxer-4, I5 5-into-1, VQ37 Y-Pipe, I6 Twin-Scroll, 13B Rotary):
        //   single-bank (I5) passes straight through a 2-way junction; divided twin-scroll turbos
        //   isolate each scroll up to the turbine volute tongue; standard merges use 3-way 2-into-1!
        // - Dual-Bank V6 / Flat-6 / V8 / V10 / V12: H-Pipe, X-Pipe, or True Dual crossover.
        let mut sec_in_bwd = [0.0f32; 2];
        let mut mid_in_fwd = [0.0f32; 2];
        let mut h_in_fwd = 0.0f32;
        let mut h_in_bwd = 0.0f32;
        let is_single_pipe_i4 = spec.single_midpipe;

        if is_single_pipe_i4 {
            if !bank1_active {
                // Single-collector engine (e.g. Audi 2.5 TFSI Inline-5 5-into-1) -> straight into midpipes[0]!
                let p_out = scatter_n(
                    [self.secondaries[0].area(), self.midpipes[0].area()],
                    [sec_fwd[0], mid_bwd[0]],
                );
                sec_in_bwd[0] = p_out[0];
                sec_in_bwd[1] = 0.0;
                let u_merge = p_out[1] - mid_bwd[0];
                let t_merge = self.xover_turb[0].step(u_merge, flow_norm, 0.075, &mut self.rng);
                mid_in_fwd[0] = p_out[1] + t_merge;
                mid_in_fwd[1] = 0.0;
            } else if is_divided_twin_scroll {
                // Divided Twin-Scroll Turbine Volute:
                // Each scroll scatters against its own isolated half-volute (`0.5 * A_mid`) so
                // Scroll 0's blowdown pulse reflects back into Scroll 0 (1-2-3) with minimal 8%
                // tongue bleed into Scroll 1 (4-5-6), preserving crisp 240° pulse separation!
                let (reflected, halves) = scatter_divided_volute(
                    [self.secondaries[0].area(), self.secondaries[1].area()],
                    self.midpipes[0].area(),
                    sec_fwd,
                    mid_bwd[0],
                );
                sec_in_bwd = reflected;
                let d0 =
                    self.forced_induction
                        .filter_exhaust_turbine(0, input.induction, halves[0]);
                let d1 =
                    self.forced_induction
                        .filter_exhaust_turbine(1, input.induction, halves[1]);
                let volute_sum = merge_volute_halves([d0, d1]);
                let u_merge = volute_sum - mid_bwd[0];
                let t_merge = self.xover_turb[0].step(u_merge, flow_norm, 0.068, &mut self.rng);
                mid_in_fwd[0] = volute_sum + t_merge + ex_turbo_whistle;
                mid_in_fwd[1] = 0.0;
            } else {
                // Exact lossless 3-way 2-into-1 collector -> single main midpipe[0]
                let p_out = scatter_n(
                    [
                        self.secondaries[0].area(),
                        self.secondaries[1].area(),
                        self.midpipes[0].area(),
                    ],
                    [sec_fwd[0], sec_fwd[1], mid_bwd[0]],
                );
                sec_in_bwd[0] = p_out[0];
                sec_in_bwd[1] = p_out[1];
                let u_merge = p_out[2] - mid_bwd[0];
                let t_merge = self.xover_turb[0].step(u_merge, flow_norm, 0.075, &mut self.rng);
                mid_in_fwd[0] = p_out[2] + t_merge;
                mid_in_fwd[1] = 0.0;
            }
        } else if input.fuel_cycle == FuelCycle::TwoStroke {
            // Dedicated independent 2-stroke expansion chambers (zero cross-bank H/X mixing!)
            for bank in 0..2 {
                let out = scatter_n(
                    [self.secondaries[bank].area(), self.midpipes[bank].area()],
                    [sec_fwd[bank], mid_bwd[bank]],
                );
                sec_in_bwd[bank] = out[0];
                mid_in_fwd[bank] = out[1];
            }
        } else {
            match self.config.crossover {
                CrossoverType::TrueDual => {
                    for bank in 0..2 {
                        let out = scatter_n(
                            [self.secondaries[bank].area(), self.midpipes[bank].area()],
                            [sec_fwd[bank], mid_bwd[bank]],
                        );
                        sec_in_bwd[bank] = out[0];
                        mid_in_fwd[bank] = out[1];
                    }
                }
                CrossoverType::XPipe => {
                    // Symmetric 4-way Kelly-Lochbaum X-Pipe merge:
                    // Cleanly cancels out-of-phase bank-alternating half-orders (e.g. 1.5x / 4.5x on 60° V6)
                    // and constructively doubles 3x / 6x / 9x into a smooth, exotic higher-pitched howl!
                    let areas = [
                        self.secondaries[0].area(),
                        self.secondaries[1].area(),
                        self.midpipes[0].area(),
                        self.midpipes[1].area(),
                    ];
                    let p_in = [sec_fwd[0], sec_fwd[1], mid_bwd[0], mid_bwd[1]];
                    let p_out = scatter_n(areas, p_in);
                    sec_in_bwd[0] = p_out[0];
                    sec_in_bwd[1] = p_out[1];
                    for bank in 0..2 {
                        let u_x = p_out[2 + bank] - mid_bwd[bank];
                        let t_x = self.xover_turb[bank].step(u_x, flow_norm, 0.055, &mut self.rng);
                        mid_in_fwd[bank] = p_out[2 + bank] + t_x;
                    }
                }
                CrossoverType::HPipe => {
                    let out_r = scatter_n(
                        [
                            self.secondaries[0].area(),
                            self.midpipes[0].area(),
                            self.h_bridge.area(),
                        ],
                        [sec_fwd[0], mid_bwd[0], h_to_right],
                    );
                    sec_in_bwd[0] = out_r[0];
                    let t_r = self.xover_turb[0].step(
                        out_r[1] - mid_bwd[0],
                        flow_norm,
                        0.060,
                        &mut self.rng,
                    );
                    mid_in_fwd[0] = out_r[1] + t_r;
                    h_in_fwd = out_r[2];

                    let out_l = scatter_n(
                        [
                            self.secondaries[1].area(),
                            self.midpipes[1].area(),
                            self.h_bridge.area(),
                        ],
                        [sec_fwd[1], mid_bwd[1], h_to_left],
                    );
                    sec_in_bwd[1] = out_l[0];
                    let t_l = self.xover_turb[1].step(
                        out_l[1] - mid_bwd[1],
                        flow_norm,
                        0.060,
                        &mut self.rng,
                    );
                    mid_in_fwd[1] = out_l[1] + t_l;
                    h_in_bwd = out_l[2];
                }
            }
        }

        // 2d. Resonator / Quarter-Wave J-Pipe Junction feeding Front Muffler Chamber A
        let mut mid_in_bwd = [0.0f32; 2];
        let mut mufa_in_fwd = [0.0f32; 2];
        let mut j_in_fwd = [0.0f32; 2];
        let mut j_in_bwd = [0.0f32; 2];

        // Butterfly bypass: power-complementary split (`canister² + bypass² = 1`) of every wave
        // between the muffler canister and the direct midpipe -> tailpipe path.
        let valved_bypass = if self.config.muffler == MufflerType::Valved
            && input.fuel_cycle != FuelCycle::TwoStroke
        {
            self.exhaust_valve_open
        } else {
            0.0
        };
        let (bypass_w, canister_w) = if valved_bypass > 1e-4 {
            (valved_bypass * std::f32::consts::FRAC_PI_2).sin_cos()
        } else {
            (0.0, 1.0)
        };

        for bank in 0..2 {
            let j_area_eff = self.j_stubs[bank].area() * self.resonator_mix;
            let p_out = scatter_n(
                [
                    self.midpipes[bank].area(),
                    self.muffler_a[bank].area(),
                    j_area_eff,
                ],
                [
                    canister_w * mid_fwd[bank],
                    mufa_bwd[bank],
                    canister_w * j_bwd[bank],
                ],
            );
            mid_in_bwd[bank] = canister_w * p_out[0];

            let raw_muf = passive_soft_ceiling(p_out[1], 0.12);
            self.res_hf_state[bank] += self.res_hf_alpha * (raw_muf - self.res_hf_state[bank]);
            mufa_in_fwd[bank] =
                raw_muf + (self.res_hf_state[bank] - raw_muf) * (0.45 * self.resonator_mix);

            j_in_fwd[bank] = canister_w * p_out[2] * self.resonator_mix;
            j_in_bwd[bank] = 0.95 * j_fwd[bank];
        }

        // 2e. Dynamic Valved Muffler Actuation + Perforated Muffler Baffle (Chamber A -> Chamber B)
        let rpm_norm_wg = ((input.rpm - spec.idle_rpm)
            / (spec.redline_rpm - spec.idle_rpm).max(1.0))
        .clamp(0.0, 1.0);
        if self.config.muffler == MufflerType::Valved {
            if rpm_norm_wg > 0.38 || input.throttle > 0.58 || input.launch_active {
                self.exhaust_valve_target = 1.0;
            } else if rpm_norm_wg < 0.30 && input.throttle < 0.44 && !input.launch_active {
                self.exhaust_valve_target = 0.0;
            }
            let valve_alpha = (1.0 - (-1.0 / (0.068 * self.sample_rate)).exp()).clamp(1e-5, 0.25);
            self.exhaust_valve_open +=
                (self.exhaust_valve_target - self.exhaust_valve_open) * valve_alpha;
        } else {
            self.exhaust_valve_target = 0.0;
            self.exhaust_valve_open = 0.0;
        }

        let mut mufa_in_bwd = [0.0f32; 2];
        let mut mufb_in_fwd = [0.0f32; 2];
        let is_two_stroke = input.fuel_cycle == FuelCycle::TwoStroke;
        let baffle_loss = if is_two_stroke {
            // 2-Stroke Expansion Chamber: lossless belly -> convergent baffle cone reflection!
            0.992
        } else {
            match self.config.muffler {
                MufflerType::StraightPipe => 1.0,
                MufflerType::Sport => 0.955,
                MufflerType::Touring => 0.895,
                MufflerType::Valved => 0.895 + 0.105 * self.exhaust_valve_open,
            }
        };
        let baffle_turb_gain = if is_two_stroke {
            0.015
        } else {
            match self.config.muffler {
                MufflerType::StraightPipe => 0.0,
                MufflerType::Sport => 0.048,
                MufflerType::Touring => 0.025,
                MufflerType::Valved => 0.025 * (1.0 - self.exhaust_valve_open),
            }
        };
        for bank in 0..2 {
            let out = scatter_n(
                [self.muffler_a[bank].area(), self.muffler_b[bank].area()],
                [mufa_fwd[bank], mufb_bwd[bank]],
            );
            let t_b = self.baffle_turb[bank].step(
                out[1] - mufb_bwd[bank],
                flow_norm,
                baffle_turb_gain,
                &mut self.rng,
            );
            mufa_in_bwd[bank] = out[0] * baffle_loss;
            mufb_in_fwd[bank] = (out[1] + t_b) * baffle_loss;
        }

        // 2f. Rear Muffler Chamber B -> Tailpipe(s) Scattering Junction
        // When `MufflerType::Valved` opens (`exhaust_valve_open -> 1.0`), the parallel butterfly
        // bypass scatters the midpipe directly against the rear tips instead!
        let mut mufb_in_bwd = [0.0f32; 2];
        let mut tail_in_fwd = [0.0f32; 2];
        // Butterfly plate & bypass elbow loss
        const BYPASS_LOSS: f32 = 0.95;
        if is_single_pipe_i4 {
            let tip_areas = [
                self.tailpipes[0].area() * 0.65,
                self.tailpipes[1].area() * 0.65,
            ];
            let out = scatter_n(
                [self.muffler_b[0].area(), tip_areas[0], tip_areas[1]],
                [
                    mufb_fwd[0],
                    canister_w * tail_bwd[0],
                    canister_w * tail_bwd[1],
                ],
            );
            mufb_in_bwd[0] = out[0];
            let mut raw_t = [canister_w * out[1], canister_w * out[2]];
            if bypass_w > 0.0 {
                let direct = scatter_n(
                    [
                        self.midpipes[0].area(),
                        tip_areas[0],
                        tip_areas[1],
                        self.j_stubs[0].area() * self.resonator_mix,
                    ],
                    [
                        bypass_w * mid_fwd[0],
                        bypass_w * tail_bwd[0],
                        bypass_w * tail_bwd[1],
                        bypass_w * j_bwd[0],
                    ],
                );
                let w = bypass_w * BYPASS_LOSS;
                mid_in_bwd[0] += w * direct[0];
                raw_t[0] += w * direct[1];
                raw_t[1] += w * direct[2];
                j_in_fwd[0] += w * direct[3] * self.resonator_mix;
            }
            tail_in_fwd[0] = passive_soft_ceiling(raw_t[0], 0.11);
            tail_in_fwd[1] = passive_soft_ceiling(raw_t[1], 0.11);
        } else {
            for bank in 0..2 {
                let out = scatter_n(
                    [self.muffler_b[bank].area(), self.tailpipes[bank].area()],
                    [mufb_fwd[bank], canister_w * tail_bwd[bank]],
                );
                mufb_in_bwd[bank] = out[0];
                let mut raw_t = canister_w * out[1];
                if bypass_w > 0.0 {
                    let direct = scatter_n(
                        [
                            self.midpipes[bank].area(),
                            self.tailpipes[bank].area(),
                            self.j_stubs[bank].area() * self.resonator_mix,
                        ],
                        [
                            bypass_w * mid_fwd[bank],
                            bypass_w * tail_bwd[bank],
                            bypass_w * j_bwd[bank],
                        ],
                    );
                    let w = bypass_w * BYPASS_LOSS;
                    mid_in_bwd[bank] += w * direct[0];
                    raw_t += w * direct[1];
                    j_in_fwd[bank] += w * direct[2] * self.resonator_mix;
                }
                tail_in_fwd[bank] = passive_soft_ceiling(raw_t, 0.11);
            }
        }

        // 2g. Open Tailpipe Ends: Nonlinear Outflow Vortex Damping + Volume-Velocity Radiation
        let mut tail_in_bwd = [0.0f32; 2];
        let mut radiated = [0.0f32; 2];
        let tip_vel_mps = input.bulk_flow_mps
            * (pipe_area_mm(spec.main_pipe_dia_mm) / pipe_area_mm(spec.tip_dia_mm));

        let idle_refl_base = (self.open_refl_gain - 0.12) + 0.12 * flow_norm.clamp(0.0, 1.0);
        // Flow-gate metallic shell bell excitation: eliminates idle "ting-ting-ting" rattle
        // while keeping full Titanium/Inconel singing authority (and hydroformed 2-stroke chamber ping!)
        let shell_drive = if is_two_stroke {
            ((flow_norm - 0.04) / 0.42).clamp(0.32, 1.65)
        } else {
            ((flow_norm - 0.14) / 0.52).clamp(0.06, 1.0)
        };
        let eff_rad_lp_alpha = if valved_bypass > 0.01 {
            // Valved bypass opens high-frequency tailpipe radiation from Touring -> StraightPipe!
            let open_lp = WaveguidePipe::cutoff_to_alpha(
                self.config.material.radiation_lp_hz() * 1.15,
                self.sample_rate,
            );
            self.rad_lp_alpha + (open_lp - self.rad_lp_alpha) * valved_bypass
        } else {
            self.rad_lp_alpha
        };

        for bank in 0..2 {
            let p_f = tail_fwd[bank];
            self.open_refl_lp[bank] += self.open_refl_alpha * (p_f - self.open_refl_lp[bank]);

            // Nonlinear outflow vortex-ring damping + gentle low-flow idle Q taming
            let u_out_est = (p_f - self.open_refl_prev[bank]).clamp(0.0, 2.5);
            let eff_refl_gain = idle_refl_base / (1.0 + 0.22 * u_out_est * flow_norm.min(1.0));
            let p_refl = -eff_refl_gain * self.open_refl_lp[bank];
            self.open_refl_prev[bank] = p_refl;
            tail_in_bwd[bank] = p_refl;

            let u_mouth = p_f - p_refl;

            // Physical 3D open-tailpipe monopole radiation (Levine-Schwinger / Blair):
            // At idle, rotary ports radiate warm low-mid "BRAP" body; under WOT flow, hot
            // supercritical shockfronts shift radiation into searing >700 Hz `dU/dt` brilliance!
            self.rad_diff_lp[bank] += self.rad_diff_alpha * (u_mouth - self.rad_diff_lp[bank]);
            let du_dt = u_mouth - self.rad_diff_lp[bank];
            let monopole_src = if input.fuel_cycle == FuelCycle::Rotary {
                let load_bright = ((flow_norm - 0.25) / 0.50).clamp(0.0, 1.0);
                let c_du = 1.12 + 0.50 * load_bright;
                let c_u = 0.38 - 0.24 * load_bright;
                c_du * du_dt + c_u * u_mouth
            } else {
                1.32 * du_dt + 0.30 * u_mouth
            };

            let hp = self.rad_hp_coeff
                * (self.rad_hp_prev_out[bank] + monopole_src - self.rad_hp_prev_in[bank]);
            self.rad_hp_prev_in[bank] = monopole_src;
            self.rad_hp_prev_out[bank] = hp;

            self.rad_lp1[bank] += eff_rad_lp_alpha * (hp - self.rad_lp1[bank]);
            let rad_acoustic = self.bend_dispersion[bank].process(self.rad_lp1[bank]);

            let shell_exc = (0.50 * collector_pressure[bank] + 0.50 * p_f) * shell_drive;
            let shell_ring = self.shell_banks[bank].step(shell_exc);

            let jet_turb = self.jet_noise[bank].step(tip_vel_mps, u_mouth, &mut self.rng);

            radiated[bank] = rad_acoustic + shell_ring + jet_turb;
        }

        // 2h. True Dual-Stage 1D Intake Waveguide, Engine Block, Forced Induction, Screamer Pipe & Drivetrain
        let intake_bark = self.intake_plenum.step(
            input.intake_plenum_ac,
            input.intake_snap,
            input.throttle,
            input.vtec_blend,
            input.rpm,
            spec.redline_rpm,
            input.fuel_cycle,
            self.config.intake_plenum_enabled,
            self.smooth_coeff,
            &mut self.rng,
        );
        let (diesel_knock, inj_tick) = self.engine_block.step(
            input.block_pressure_ac,
            input.block_pressure_jerk,
            input.piston_slap_impulse,
            input.valve_seat_impulse,
            input.draper_cavity_hz,
            input.draper_exc,
            input.injector_impulse,
            input.rpm,
            input.crank_deg,
            spec.displacement_cc,
            input.fuel_cycle,
            input.diesel_injection,
            &mut self.rng,
        );
        let fi_sound = self.forced_induction.step_intake_sound(
            input.induction,
            self.config.intake_type,
            input.fuel_cycle,
            spec.displacement_cc,
            input.rpm,
            input.throttle,
            input.boost_bar,
            input.turbo_speed_norm,
            input.turbo_pulse_env,
            input.bov_release_env,
            &mut self.rng,
        );
        let coll_mono = if bank1_active {
            0.5 * (collector_pressure[0] + collector_pressure[1])
        } else {
            collector_pressure[0]
        };
        let screamer_sig = self.screamer_pipe.step(
            coll_mono,
            input.wastegate_open,
            self.config.screamer_pipe_enabled,
            self.smooth_coeff,
            &mut self.rng,
        );
        let starter_and_gbox = self.mech_accessory.step(
            input.rpm,
            input.rpm_rate,
            spec.idle_rpm,
            spec.redline_rpm,
            input.throttle,
            spec.displacement_cc,
            self.config.engine_mode,
            input.gear_ratio_norm,
            input.block_impulse,
            input.starter_motor_env,
            input.starter_load,
            self.config.straight_cut_gearbox,
            &mut self.rng,
        );

        // =====================================================================
        // PHASE 3: WRITE NEW WAVES INTO DELAY LINES & ADVANCE POINTERS
        // =====================================================================
        let sc = self.smooth_coeff;
        for i in 0..MAX_CYLINDERS {
            self.primaries[i].push_and_advance(
                prim_in_fwd[i],
                prim_in_bwd[i],
                sc,
                flow_norm,
                &mut self.rng,
            );
        }
        for bank in 0..2 {
            self.secondaries[bank].push_and_advance(
                sec_in_fwd[bank],
                sec_in_bwd[bank],
                sc,
                flow_norm,
                &mut self.rng,
            );
            self.midpipes[bank].push_and_advance(
                mid_in_fwd[bank],
                mid_in_bwd[bank],
                sc,
                flow_norm,
                &mut self.rng,
            );
            self.j_stubs[bank].push_and_advance(
                j_in_fwd[bank],
                j_in_bwd[bank],
                sc,
                0.0,
                &mut self.rng,
            );
            self.muffler_a[bank].push_and_advance(
                mufa_in_fwd[bank],
                mufa_in_bwd[bank],
                sc,
                flow_norm * 0.5,
                &mut self.rng,
            );
            self.muffler_b[bank].push_and_advance(
                mufb_in_fwd[bank],
                mufb_in_bwd[bank],
                sc,
                flow_norm * 0.5,
                &mut self.rng,
            );
            self.tailpipes[bank].push_and_advance(
                tail_in_fwd[bank],
                tail_in_bwd[bank],
                sc,
                flow_norm,
                &mut self.rng,
            );
        }
        self.h_bridge
            .push_and_advance(h_in_fwd, h_in_bwd, sc, flow_norm * 0.3, &mut self.rng);

        // Physical microphone position acoustics:
        // Diesel block knock & injector clatter radiate from the front engine bay — nearly
        // inaudible behind the rear tailpipe, softly damped in the cabin, rich & dense under the bonnet!
        let (ex_w, in_w, mech_w, dk_w, inj_w, fi_w, sc_w) = match self.config.mic_position {
            MicPosition::Tailpipe => (1.00, 0.80, 0.72, 0.03, 0.008, 0.65, 0.85),
            MicPosition::CabinBlend => (0.62, 1.55, 1.05, 0.11, 0.04, 1.55, 1.15),
            MicPosition::EngineBayIntake => (
                if input.fuel_cycle.is_diesel() {
                    0.42
                } else {
                    0.28
                },
                1.85,
                1.95,
                0.26,
                0.15,
                if input.fuel_cycle.is_diesel() {
                    1.35
                } else {
                    2.30
                },
                1.75,
            ),
        };
        let right_rad = radiated[0] * ex_w;
        let left_rad = radiated[1] * ex_w;
        let center_engine = intake_bark * in_w
            + starter_and_gbox * mech_w
            + diesel_knock * dk_w
            + inj_tick * inj_w
            + fi_sound * fi_w
            + screamer_sig * sc_w;
        // Authentic stereo tailpipe imaging: True Dual keeps widest L/R bank separation;
        // H-Pipe blends warmly; X-Pipe & single-midpipe present a cohesive merged tailpipe image.
        let (same_w, cross_w) = if spec.single_midpipe {
            (0.76, 0.24)
        } else {
            match self.config.crossover {
                CrossoverType::TrueDual => (0.88, 0.12),
                CrossoverType::HPipe => (0.82, 0.18),
                CrossoverType::XPipe => (0.74, 0.26),
            }
        };
        // Physical rear-bumper stereo tip cross-arrival (~0.26 ms acoustic time-of-flight across tips)
        let ti = self.tip_idx;
        self.tip_delay_l[ti] = left_rad;
        self.tip_delay_r[ti] = right_rad;
        let del_idx = ti.wrapping_sub(self.tip_cross_samples) & 63;
        let cross_from_right = self.tip_delay_r[del_idx];
        let cross_from_left = self.tip_delay_l[del_idx];
        self.tip_idx = (ti + 1) & 63;

        let stereo_left = same_w * left_rad + cross_w * cross_from_right + center_engine;
        let stereo_right = same_w * right_rad + cross_w * cross_from_left + center_engine;

        // Physical Cabin Firewall Transmission-Loss & Interior Drone Cavity (active only in CabinBlend!)
        let exhaust_mono = 0.5 * (radiated[0] + radiated[1]);
        self.cabin.process(
            stereo_left,
            stereo_right,
            exhaust_mono,
            self.config.mic_position == MicPosition::CabinBlend,
            self.smooth_coeff,
        )
    }
}

#[cfg(test)]
mod tests;
