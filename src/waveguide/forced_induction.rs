//! Forced-induction aeroacoustics: exhaust-side turbine damping, turbulent nozzle-vane
//! jet whistle & VGT vane-snap ("turbo owl"), centrifugal compressor diffuser rush,
//! tip-clearance sizzle, shaft-synchronous edge-tone whistle, physical Helmholtz
//! charge-pipe surge flutter, choked-orifice BOV, and Roots/twin-screw supercharger.

use crate::engine::{FastRng, FuelCycle, InductionType, IntakeType};

use super::accessories::MechanicalAccessoryUnit;
use super::pipe::{MufflerType, WaveguidePipe};

/// Physical Forced Induction Aeroacoustic Synthesizer (zero-allocation, real-time safe):
/// - **Turbocharger (Single & Twin):**
///   1. **Broadband Diffuser & Scroll Air Rush (`550–3,200 Hz`)** + **Tip-Clearance High-Frequency
///      Air Sizzle (`4.2–9.8 kHz`)**, pulse-modulated by live exhaust blowdown flow (`turbo_pulse_env`)
///      and coupled directly to active `IntakeType`.
///   2. **Organic `1×` Shaft-Speed Synchronous Edge-Tone Whistle (`N_turbo / 60`)** + subtle `2×`
///      diffuser shimmer: 92% turbulent shear-noise excited + 8% frequency-jittered rotor unbalance
///      through moderate-Q volute resonators — eliminating synthetic sine-wave tones completely!
///   3. **Physical Helmholtz Charge-Pipe Compressor Surge Flutter (`"TCHU-tu-tu-tu"`)** on
///      SingleTurbo open intakes: asymmetric percussive 3–5 ms blade-chop attack + hollow
///      charge-pipe reverse air thud (`240–520 Hz`) + downward-swooping aluminum pipe ring
///      (`1.2–2.6 kHz`) + decelerating stall cadence (`~19 Hz -> 8 Hz`).
///   4. **Multi-Band Choked-Orifice BOV (`"PSSSSSHHH-tsh"`)** on TwinTurbo / StockAirbox, and
///      **Turbulent Exhaust-Side VGT Nozzle Whistle + Hollow Descending "Turbo Owl"** on diesels.
/// - **Supercharger (Roots / Twin-Screw):** load-gated helical rotor-lobe excitation (or
///   continuous un-bypassed 3-lobe Roots scavenging howl on 2-stroke diesels) routed through
///   cast-aluminum blower-snout casing formants (`1.48 / 3.1 kHz`).
pub(super) struct ForcedInductionAcoustics {
    sample_rate: f32,
    dt: f32,
    turbo_phase1: f32,
    turbo_phase2: f32,
    sc_phase: f32,
    bov_flutter_phase: f32,
    /// Slowly wandering pink-noise turbulence state (~35 Hz) adding organic aero jitter.
    jitter_lp: f32,
    jitter_alpha: f32,
    jitter_makeup: f32,
    /// Sweeping compressor inducer/diffuser broadband air-suction SVF bandpass.
    ind_ic1: f32,
    ind_ic2: f32,
    /// High-frequency compressor blade tip-clearance air sizzle SVF bandpass (`4.2–9.8 kHz`).
    sizzle_ic1: f32,
    sizzle_ic2: f32,
    /// Organic `1×` shaft-speed volute edge-tone whistle SVF resonator.
    wh_ic1: f32,
    wh_ic2: f32,
    /// Subtle `2×` shaft-speed diffuser shimmer SVF resonator (noise-excited).
    wh2_ic1: f32,
    wh2_ic2: f32,
    /// 3-mode charge-pipe surge-flutter / BOV resonator bank:
    /// `[0]` hollow intake-tract thud, `[1]` aluminum pipe chop ring, `[2]` choked jet sizzle.
    surge_ic1: [f32; 3],
    surge_ic2: [f32; 3],
    /// Cast-aluminum supercharger snout casing SVF formants (`1,480 Hz` & `3,100 Hz`).
    sc_ic1: [f32; 2],
    sc_ic2: [f32; 2],
    sc_k: [f32; 2],
    sc_a1: [f32; 2],
    sc_a2: [f32; 2],
    sc_a3: [f32; 2],
    rush_lp: f32,
    /// Exhaust-side turbine-wheel low-pass acoustic impedance states (per bank).
    turbine_lp: [f32; 2],
    /// Exhaust-side turbine nozzle-vane shear & VGT vane-snap ("turbo owl") downpipe states.
    ex_wh_phase: f32,
    ex_wh_ic1: f32,
    ex_wh_ic2: f32,
    ex_owl_ic1: f32,
    ex_owl_ic2: f32,
    prev_vgt_pos: f32,
    vgt_owl_env: f32,
}

impl ForcedInductionAcoustics {
    pub(super) fn new(sample_rate: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        let (sc_k0, sc_a10, sc_a20, sc_a30) =
            MechanicalAccessoryUnit::bell_svf_coeffs(1_480.0, 2.1, sr);
        let (sc_k1, sc_a11, sc_a21, sc_a31) =
            MechanicalAccessoryUnit::bell_svf_coeffs(3_100.0, 2.5, sr);
        let jitter_alpha = WaveguidePipe::cutoff_to_alpha(35.0, sr);
        Self {
            sample_rate: sr,
            dt: 1.0 / sr,
            turbo_phase1: 0.0,
            turbo_phase2: 0.0,
            sc_phase: 0.0,
            bov_flutter_phase: 0.0,
            jitter_lp: 0.0,
            jitter_alpha,
            jitter_makeup: WaveguidePipe::noise_makeup(jitter_alpha, 1),
            ind_ic1: 0.0,
            ind_ic2: 0.0,
            sizzle_ic1: 0.0,
            sizzle_ic2: 0.0,
            wh_ic1: 0.0,
            wh_ic2: 0.0,
            wh2_ic1: 0.0,
            wh2_ic2: 0.0,
            surge_ic1: [0.0; 3],
            surge_ic2: [0.0; 3],
            sc_ic1: [0.0; 2],
            sc_ic2: [0.0; 2],
            sc_k: [sc_k0, sc_k1],
            sc_a1: [sc_a10, sc_a11],
            sc_a2: [sc_a20, sc_a21],
            sc_a3: [sc_a30, sc_a31],
            rush_lp: 0.0,
            turbine_lp: [0.0; 2],
            ex_wh_phase: 0.0,
            ex_wh_ic1: 0.0,
            ex_wh_ic2: 0.0,
            ex_owl_ic1: 0.0,
            ex_owl_ic2: 0.0,
            prev_vgt_pos: 0.20,
            vgt_owl_env: 0.0,
        }
    }

    #[inline]
    pub(super) fn svf_bandpass_step(
        x: f32,
        freq_hz: f32,
        q: f32,
        sr: f32,
        ic1: &mut f32,
        ic2: &mut f32,
    ) -> f32 {
        let f = freq_hz.clamp(120.0, sr * 0.42);
        let g = (std::f32::consts::PI * f / sr).tan();
        let k = 1.0 / q.max(0.5);
        let a1 = 1.0 / (1.0 + g * (g + k));
        let a2 = g * a1;
        let a3 = g * a2;
        let v3 = x - *ic2;
        let v1 = a1 * *ic1 + a2 * v3;
        let v2 = *ic2 + a2 * *ic1 + a3 * v3;
        *ic1 = 2.0 * v1 - *ic1;
        *ic2 = 2.0 * v2 - *ic2;
        v1 * k
    }

    /// Physical exhaust-side turbine wheel acoustic damping (smooths raw NA header rasp
    /// into deep, textured turbo exhaust growl while preserving real B58/M177 midrange bark;
    /// bypassed 100% for NA & Supercharger).
    #[inline]
    pub(super) fn filter_exhaust_turbine(
        &mut self,
        bank: usize,
        induction: InductionType,
        wave: f32,
    ) -> f32 {
        let (blend, cut_hz) = match induction {
            InductionType::SingleTurbo => (0.44, 1_950.0),
            InductionType::TwinTurbo => (0.36, 2_250.0),
            InductionType::NaturallyAspirated | InductionType::Supercharger => return wave,
        };
        let alpha = WaveguidePipe::cutoff_to_alpha(cut_hz, self.sample_rate);
        self.turbine_lp[bank] += alpha * (wave - self.turbine_lp[bank]);
        wave + (self.turbine_lp[bank] - wave) * blend
    }

    /// Physical exhaust-side turbine nozzle-vane edge-tone whistle & VGT vane-snap ("turbo owl")
    /// injected into the post-turbine downpipe so it propagates through the cat, silencer, and
    /// tailpipes! Excited by turbulent exhaust-gas shear across the nozzle ring (zero synthetic
    /// sine buzz) and pulse-modulated by live cylinder blowdown pulses (`turbo_pulse_env`).
    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub(super) fn step_exhaust_turbine_whistle(
        &mut self,
        induction: InductionType,
        fuel_cycle: FuelCycle,
        displacement_cc: u32,
        rpm: f32,
        throttle: f32,
        turbo_speed: f32,
        turbo_pulse_env: f32,
        vgt_vane_pos: f32,
        bulk_flow_mps: f32,
        muffler: MufflerType,
        valve_open: f32,
        cat_enabled: bool,
        rng: &mut FastRng,
    ) -> f32 {
        if !matches!(
            induction,
            InductionType::SingleTurbo | InductionType::TwinTurbo
        ) || rpm < 220.0
        {
            self.ex_wh_ic1 *= 0.96;
            self.ex_wh_ic2 *= 0.96;
            self.ex_owl_ic1 *= 0.96;
            self.ex_owl_ic2 *= 0.96;
            self.vgt_owl_env *= 0.96;
            self.prev_vgt_pos = vgt_vane_pos;
            return 0.0;
        }

        let is_diesel = fuel_cycle.is_diesel();
        let is_heavy = displacement_cc > 8_500;
        let pipe_open = match muffler {
            MufflerType::StraightPipe => 1.0,
            MufflerType::Sport => 0.44,
            MufflerType::Valved => 0.14 + 0.86 * valve_open,
            MufflerType::Touring => 0.09,
        } * if cat_enabled { 0.28 } else { 1.0 };

        // Detect rapid VGT vane opening on lift-off after spool -> descending hollow "turbo owl"!
        let dvgt = (vgt_vane_pos - self.prev_vgt_pos) / self.dt.max(1e-6);
        self.prev_vgt_pos = vgt_vane_pos;
        if is_diesel && dvgt > 2.2 && turbo_speed > 0.18 && throttle < 0.16 {
            let trig = (turbo_speed * 1.15).clamp(0.20, 1.0);
            if trig > self.vgt_owl_env {
                self.vgt_owl_env = trig;
            }
        }
        let owl_decay = (-self.dt / 0.28).exp();
        self.vgt_owl_env *= owl_decay;

        // 1. Turbulent Nozzle-Vane Edge-Tone Jet Whistle (shaft-speed synchronous `1× N_turbo/60`):
        //    Closing VGT vanes (`vgt_vane_pos` low) pinches the nozzle throat, raising jet velocity
        //    and producing the signature hollow straight-pipe diesel tailpipe whistle even at idle!
        let (base_hz, span_hz) = if is_heavy {
            (460.0, 1_550.0)
        } else if is_diesel {
            (880.0, 2_250.0)
        } else {
            (1_050.0, 2_650.0)
        };
        let vane_pinch = if is_diesel {
            0.80 + 0.38 * (1.0 - vgt_vane_pos).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let jitter = 1.0 + 0.014 * self.jitter_lp;
        let f_ex = ((base_hz + span_hz * turbo_speed.powf(1.12)) * vane_pinch * jitter)
            .clamp(420.0, 5_600.0);
        self.ex_wh_phase = (self.ex_wh_phase + f_ex * self.dt).fract();

        let n1 = rng.next_f32_signed();
        let n2 = rng.next_f32_signed();
        // 94% turbulent exhaust shear noise + only 6% micro-jittered shaft harmonic (ZERO sine buzz!)
        let subtle_shaft = (std::f32::consts::TAU * self.ex_wh_phase).sin();
        let wh_exc = n1 * 0.94 + subtle_shaft * (0.06 + 0.08 * n2.abs());
        let wh_bp = Self::svf_bandpass_step(
            wh_exc,
            f_ex,
            9.2,
            self.sample_rate,
            &mut self.ex_wh_ic1,
            &mut self.ex_wh_ic2,
        );

        let flow_drive = (bulk_flow_mps / 40.0).clamp(0.10, 1.6);
        let pulse_mod = (0.72 + 0.42 * turbo_pulse_env.clamp(0.0, 1.4)).min(1.35);
        let idle_vane_whistle = if is_diesel {
            0.095 * (1.0 - vgt_vane_pos).clamp(0.0, 1.0) * flow_drive.min(0.65)
        } else {
            0.0
        };
        // Spool whistle stays audibly present during coast-down (low throttle, high turbo_speed!)
        let spool_drive =
            turbo_speed.powf(1.45) * (0.45 + 0.55 * throttle) * flow_drive.sqrt() * pulse_mod;
        let spool_whistle =
            wh_bp * (idle_vane_whistle + spool_drive) * if is_diesel { 0.58 } else { 0.30 };

        // 2. Hollow Descending VGT Lift-Off "Turbo Owl / Coo" (100% noise-excited cavity sweep)
        let owl_sig = if self.vgt_owl_env > 0.015 {
            let owl_hz = if is_heavy {
                310.0 + 410.0 * self.vgt_owl_env.powf(0.85)
            } else {
                480.0 + 680.0 * self.vgt_owl_env.powf(0.85)
            };
            let owl_exc = (n1 * 0.65 + n2 * 0.35) * self.vgt_owl_env;
            let owl_bp = Self::svf_bandpass_step(
                owl_exc,
                owl_hz,
                8.2,
                self.sample_rate,
                &mut self.ex_owl_ic1,
                &mut self.ex_owl_ic2,
            );
            owl_bp * 0.92
        } else {
            self.ex_owl_ic1 *= 0.96;
            self.ex_owl_ic2 *= 0.96;
            0.0
        };

        (spool_whistle + owl_sig) * pipe_open
    }

    /// Steps centrifugal compressor aeroacoustics (diffuser air rush, high-frequency tip-clearance
    /// sizzle, shaft-synchronous edge-tone whistle, physical Helmholtz surge flutter / BOV),
    /// or cast-aluminum supercharger / 2-stroke Roots scavenging blower whine.
    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub(super) fn step_intake_sound(
        &mut self,
        induction: InductionType,
        intake_type: IntakeType,
        fuel_cycle: FuelCycle,
        displacement_cc: u32,
        rpm: f32,
        throttle: f32,
        boost_bar: f32,
        turbo_speed: f32,
        turbo_pulse_env: f32,
        bov_env: f32,
        rng: &mut FastRng,
    ) -> f32 {
        // Slowly wandering ~35 Hz aerodynamic turbulence jitter (keeps turbo pitch & air alive)
        self.jitter_lp +=
            self.jitter_alpha * (rng.next_f32_signed() * self.jitter_makeup - self.jitter_lp);

        match induction {
            InductionType::NaturallyAspirated => 0.0,
            InductionType::SingleTurbo | InductionType::TwinTurbo => {
                if turbo_speed < 1e-4 && bov_env < 1e-4 {
                    self.ind_ic1 *= 0.96;
                    self.ind_ic2 *= 0.96;
                    self.sizzle_ic1 *= 0.96;
                    self.sizzle_ic2 *= 0.96;
                    self.wh_ic1 *= 0.96;
                    self.wh_ic2 *= 0.96;
                    self.wh2_ic1 *= 0.96;
                    self.wh2_ic2 *= 0.96;
                    for m in 0..3 {
                        self.surge_ic1[m] *= 0.96;
                        self.surge_ic2[m] *= 0.96;
                    }
                    return 0.0;
                }
                let is_twin = induction == InductionType::TwinTurbo;
                let is_heavy_truck = displacement_cc > 8_500;
                let is_diesel = fuel_cycle.is_diesel();
                // Open intakes (Cone / CAI / ITBs) expose compressor rush & Helmholtz surge flutter!
                let (intake_open_gain, allow_flutter) = match intake_type {
                    IntakeType::StockAirbox => (0.50, false),
                    IntakeType::ConeFilter => (1.26, true),
                    IntakeType::ColdAirIntake => (1.32, true),
                    IntakeType::ItbCarbonPlenum => (1.08, true),
                    IntakeType::OpenItbs => (1.30, true),
                };

                let n1 = rng.next_f32_signed();
                let n2 = rng.next_f32_signed();
                let rush_alpha = WaveguidePipe::cutoff_to_alpha(2_400.0, self.sample_rate);
                self.rush_lp += rush_alpha * (n1 - self.rush_lp);

                // Exhaust-pulse & boost-coupled mass-flow envelope (real turbos breathe with firings!)
                let pulse_mod = (0.76 + 0.34 * turbo_pulse_env.clamp(0.0, 1.4)).min(1.28);
                let boost_norm = (boost_bar.max(0.0) / 1.2).min(1.5);
                let load_gate = 0.14 + 0.86 * throttle;
                // Keep subtle spool-down presence even when throttle closes while wheel is spinning fast!
                let coast_gate = (load_gate).max(turbo_speed * 0.42);

                // 1A. Broadband Compressor Diffuser & Scroll Air Rush ("FWWWOOOOSSSHHH!")
                let ind_hz = if is_heavy_truck {
                    480.0 + 1_500.0 * turbo_speed
                } else {
                    620.0 + 2_150.0 * turbo_speed
                };
                let boost_flow = (0.22 + 0.78 * boost_norm.sqrt())
                    * turbo_speed.powf(1.45)
                    * load_gate
                    * pulse_mod;
                let ind_bp = Self::svf_bandpass_step(
                    n1 * 0.65 + self.rush_lp * 0.55,
                    ind_hz,
                    1.45,
                    self.sample_rate,
                    &mut self.ind_ic1,
                    &mut self.ind_ic2,
                );
                let inducer_whoosh = ind_bp * boost_flow * 0.145 * intake_open_gain;

                // 1B. High-Frequency Blade Tip-Clearance Air Sizzle (`4.2–9.8 kHz`, silky jet rush!)
                let sizzle_hz = if is_heavy_truck {
                    3_600.0 + 3_200.0 * turbo_speed
                } else {
                    4_400.0 + 5_200.0 * turbo_speed
                };
                let sizzle_bp = Self::svf_bandpass_step(
                    n2 - self.rush_lp * 0.45,
                    sizzle_hz,
                    1.75,
                    self.sample_rate,
                    &mut self.sizzle_ic1,
                    &mut self.sizzle_ic2,
                );
                let tip_sizzle = sizzle_bp
                    * turbo_speed.powf(1.75)
                    * (0.18 + 0.82 * throttle)
                    * 0.072
                    * intake_open_gain;

                // 1C. Organic `1×` Shaft-Speed Synchronous Edge-Tone Whistle (`N_turbo / 60`) +
                //     subtle `2×` diffuser shimmer (92% turbulence-excited -> ZERO synth sine!)
                let (base_hz, span_hz, wh_gain) = if is_heavy_truck {
                    (280.0, 1_570.0, 0.068)
                } else if is_twin {
                    (540.0, 3_100.0, 0.044)
                } else if is_diesel {
                    (400.0, 2_450.0, 0.056)
                } else {
                    (460.0, 2_650.0, 0.048)
                };
                let jit_mul = 1.0 + 0.015 * self.jitter_lp;
                let f1 =
                    ((base_hz + span_hz * turbo_speed.powf(1.15)) * jit_mul).clamp(260.0, 5_400.0);
                let f2 = (f1 * 1.036).clamp(260.0, 5_600.0);
                self.turbo_phase1 = (self.turbo_phase1 + f1 * self.dt).fract();
                self.turbo_phase2 = (self.turbo_phase2 + f2 * self.dt).fract();

                let rotor_unbal = if is_twin {
                    0.54 * (std::f32::consts::TAU * self.turbo_phase1).sin()
                        + 0.46 * (std::f32::consts::TAU * self.turbo_phase2).sin()
                } else {
                    (std::f32::consts::TAU * self.turbo_phase1).sin()
                };
                // 92% turbulent air shear + 8% jittered shaft unbalance -> breathy aerodynamic jet whine!
                let wh_exc = n2 * 0.92 + rotor_unbal * (0.08 + 0.07 * self.rush_lp.abs());
                let wh_bp = Self::svf_bandpass_step(
                    wh_exc,
                    f1,
                    8.4,
                    self.sample_rate,
                    &mut self.wh_ic1,
                    &mut self.wh_ic2,
                );
                // Faint 2× shaft-speed diffuser shimmer (100% turbulence-excited, fades in above 35% spool)
                let wh2_bp = Self::svf_bandpass_step(
                    n1 * 0.7 + n2 * 0.3,
                    (f1 * 2.02).clamp(600.0, 8_200.0),
                    6.8,
                    self.sample_rate,
                    &mut self.wh2_ic1,
                    &mut self.wh2_ic2,
                );
                let wh2_gate = ((turbo_speed - 0.35) / 0.65).clamp(0.0, 1.0);
                let whistle_sig = (wh_bp + wh2_bp * 0.32 * wh2_gate)
                    * turbo_speed.powf(1.75)
                    * coast_gate
                    * (0.85 + 0.15 * pulse_mod)
                    * wh_gain
                    * (0.70 + 0.40 * intake_open_gain);

                // 2. Physical Lift-Off Helmholtz Charge-Pipe Compressor Surge Flutter vs. Choked BOV
                let bov_sig = if bov_env > 0.005 {
                    if !is_diesel && !is_twin && allow_flutter {
                        // Authentic Single-Turbo Helmholtz Compressor Surge ("TCHU-tu-tu-tu"):
                        // Decelerating discrete stall rate (`~19.5 Hz -> 8.2 Hz`) with asymmetric
                        // percussive 3–5 ms blade-chop attack, exponential decay, hollow intake
                        // reverse thud (`240–520 Hz`), and downward-chirping aluminum pipe ring!
                        let stall_hz = 8.2 + 11.4 * bov_env.powf(0.76);
                        self.bov_flutter_phase =
                            (self.bov_flutter_phase + stall_hz * self.dt).fract();
                        let u = self.bov_flutter_phase;
                        // Asymmetric percussive stall envelope (sharp leading chop -> smooth tail -> vacuum dip)
                        let pulse_env = if u < 0.12 {
                            let r = u / 0.12;
                            r * r * (3.0 - 2.0 * r)
                        } else {
                            (-((u - 0.12) * 5.4)).exp() * (1.0 - (u * 0.18))
                        };
                        // Per-pulse downward pitch swoop inside each individual "TCHUuu -> tuuu"
                        let swoop = (-u * 3.8).exp();
                        // High-speed compressor-blade chopping modulation on the leading impact
                        let blade_chop = 0.52 + 0.48 * rotor_unbal.abs();
                        let surge_exc = (n1 * 0.68 + n2 * 0.42)
                            * blade_chop
                            * bov_env.powf(0.82)
                            * (0.04 + 0.96 * pulse_env);

                        // Mode 0: Hollow charge-pipe & intercooler reverse air thud ("CHU-du-du")
                        let f_thud = 240.0 + 185.0 * swoop + 110.0 * bov_env;
                        let r_thud = Self::svf_bandpass_step(
                            surge_exc,
                            f_thud,
                            3.6,
                            self.sample_rate,
                            &mut self.surge_ic1[0],
                            &mut self.surge_ic2[0],
                        );
                        // Mode 1: Metallic aluminum charge-pipe / compressor scroll chop ring
                        let f_pipe = 1_180.0 + 780.0 * swoop + 460.0 * bov_env;
                        let r_pipe = Self::svf_bandpass_step(
                            surge_exc,
                            f_pipe,
                            5.8,
                            self.sample_rate,
                            &mut self.surge_ic1[1],
                            &mut self.surge_ic2[1],
                        );
                        // Mode 2: Sharp leading-edge blade-tip air burst ("T-ch!")
                        let f_edge = 3_100.0 + 1_650.0 * swoop;
                        let r_edge = Self::svf_bandpass_step(
                            surge_exc * (0.25 + 0.75 * swoop),
                            f_edge,
                            3.2,
                            self.sample_rate,
                            &mut self.surge_ic1[2],
                            &mut self.surge_ic2[2],
                        );
                        (r_thud * 0.76 + r_pipe * 0.94 + r_edge * 0.44) * 0.34 * intake_open_gain
                    } else if is_diesel {
                        // Deep unthrottled Diesel VGT intake back-pressure sigh (no petrol chirp!)
                        let f_vgt = 480.0 + 820.0 * bov_env;
                        let vgt_bp = Self::svf_bandpass_step(
                            (n1 * 0.7 + self.rush_lp * 0.3) * bov_env,
                            f_vgt,
                            1.8,
                            self.sample_rate,
                            &mut self.surge_ic1[0],
                            &mut self.surge_ic2[0],
                        );
                        vgt_bp * 0.13
                    } else {
                        // Twin-Turbo / StockAirbox Pressurized Diverter / Atmospheric BOV:
                        // Crisp 3-band choked-orifice supercritical air vent ("PSSSSSHHH-tsh!")
                        let body_hz = 740.0 + 960.0 * bov_env;
                        let mid_hz = 1_950.0 + 2_650.0 * bov_env.powf(0.85);
                        let hiss_hz = 4_200.0 + 3_400.0 * bov_env.powf(0.75);
                        let exc = (n1 * 0.65 + n2 * 0.35) * bov_env;
                        let body = Self::svf_bandpass_step(
                            exc,
                            body_hz,
                            1.7,
                            self.sample_rate,
                            &mut self.surge_ic1[0],
                            &mut self.surge_ic2[0],
                        );
                        let mid = Self::svf_bandpass_step(
                            exc,
                            mid_hz,
                            2.2,
                            self.sample_rate,
                            &mut self.surge_ic1[1],
                            &mut self.surge_ic2[1],
                        );
                        let hiss = Self::svf_bandpass_step(
                            exc,
                            hiss_hz,
                            1.6,
                            self.sample_rate,
                            &mut self.surge_ic1[2],
                            &mut self.surge_ic2[2],
                        );
                        (body * 0.40 + mid * 0.78 + hiss * 0.54)
                            * 0.22
                            * (0.72 + 0.34 * intake_open_gain)
                    }
                } else {
                    for m in 0..3 {
                        self.surge_ic1[m] *= 0.96;
                        self.surge_ic2[m] *= 0.96;
                    }
                    self.bov_flutter_phase = 0.0;
                    0.0
                };

                inducer_whoosh + tip_sizzle + whistle_sig + bov_sig
            }
            InductionType::Supercharger => {
                if rpm < 12.0 {
                    self.rush_lp *= 0.95;
                    self.sc_ic1[0] *= 0.95;
                    self.sc_ic2[0] *= 0.95;
                    self.sc_ic1[1] *= 0.95;
                    self.sc_ic2[1] *= 0.95;
                    return 0.0;
                }
                // Positive-displacement Roots / Eaton TVS / Twin-Screw Supercharger:
                // - On 2-stroke uniflow diesels (Detroit 8V71), the heavy 3-lobe Roots scavenging
                //   blower runs continuously with NO bypass valve (`9x/18x` deep truck blower howl!).
                // - On 4-stroke petrol engines, helical rotor lobes (`14x/28x`) stay bypassed at idle
                //   and snap shut under load through cast-aluminum snout formants!
                let is_2t_roots = fuel_cycle == FuelCycle::TwoStrokeDiesel;
                let lobe_order = if is_2t_roots { 9.0 } else { 14.0 };
                let f_lobe = ((rpm / 60.0) * lobe_order).clamp(80.0, 5_800.0);
                self.sc_phase = (self.sc_phase + f_lobe * self.dt).fract();
                let ph = std::f32::consts::TAU * self.sc_phase;

                let rush_raw = rng.next_f32_signed();
                let rush_alpha = WaveguidePipe::cutoff_to_alpha(3_400.0, self.sample_rate);
                self.rush_lp += rush_alpha * (rush_raw - self.rush_lp);

                let lobe_exc =
                    (0.32 * ph.sin() + 0.48 * (2.0 * ph).sin() + 0.24 * (3.0 * ph).sin())
                        * (0.70 + 0.30 * self.rush_lp)
                        + 0.38 * self.rush_lp;

                // Cast-aluminum supercharger housing / snout formant coloring (eliminates bare synth organ!)
                let mut casing = 0.0f32;
                const SC_W: [f32; 2] = [0.64, 1.04];
                for (m, &w) in SC_W.iter().enumerate() {
                    let v3 = lobe_exc - self.sc_ic2[m];
                    let v1 = self.sc_a1[m] * self.sc_ic1[m] + self.sc_a2[m] * v3;
                    let v2 = self.sc_ic2[m] + self.sc_a2[m] * self.sc_ic1[m] + self.sc_a3[m] * v3;
                    self.sc_ic1[m] = 2.0 * v1 - self.sc_ic1[m];
                    self.sc_ic2[m] = 2.0 * v2 - self.sc_ic2[m];
                    casing += (v1 * self.sc_k[m]) * w;
                }
                let rpm_gate = ((rpm - 12.0) / 140.0).clamp(0.0, 1.0);
                let sc_load = if is_2t_roots {
                    // Uniflow 2-stroke Roots scavenging blower pumps continuously from idle to redline!
                    (0.45 + 0.55 * boost_bar.clamp(0.0, 1.2)) * (0.75 + 0.25 * throttle)
                } else {
                    // Petrol supercharger bypass valve stays open at idle/cruise and snaps shut under load!
                    let bypass_closed = 0.02 + 0.98 * throttle.powf(1.30);
                    bypass_closed * (0.28 + 0.72 * boost_bar.clamp(0.0, 1.2))
                };
                let intake_mult = if intake_type == IntakeType::StockAirbox {
                    if is_2t_roots {
                        0.95
                    } else {
                        0.62
                    }
                } else {
                    1.15
                };
                (casing * 0.92 + lobe_exc * 0.08) * sc_load * rpm_gate * 0.052 * intake_mult
            }
        }
    }

    pub(super) fn reset(&mut self) {
        self.turbo_phase1 = 0.0;
        self.turbo_phase2 = 0.0;
        self.sc_phase = 0.0;
        self.bov_flutter_phase = 0.0;
        self.jitter_lp = 0.0;
        self.ind_ic1 = 0.0;
        self.ind_ic2 = 0.0;
        self.sizzle_ic1 = 0.0;
        self.sizzle_ic2 = 0.0;
        self.wh_ic1 = 0.0;
        self.wh_ic2 = 0.0;
        self.wh2_ic1 = 0.0;
        self.wh2_ic2 = 0.0;
        self.surge_ic1 = [0.0; 3];
        self.surge_ic2 = [0.0; 3];
        self.sc_ic1 = [0.0; 2];
        self.sc_ic2 = [0.0; 2];
        self.rush_lp = 0.0;
        self.turbine_lp = [0.0; 2];
        self.ex_wh_phase = 0.0;
        self.ex_wh_ic1 = 0.0;
        self.ex_wh_ic2 = 0.0;
        self.ex_owl_ic1 = 0.0;
        self.ex_owl_ic2 = 0.0;
        self.prev_vgt_pos = 0.20;
        self.vgt_owl_env = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn turbo_pitch_jitter_has_audible_calibrated_depth() {
        for sr in [96_000.0f32, 132_300.0] {
            let mut fi = ForcedInductionAcoustics::new(sr);
            let mut rng = FastRng::new(7);
            let (mut sum_sq, n) = (0.0f64, 400_000);
            for _ in 0..n {
                fi.step_intake_sound(
                    InductionType::SingleTurbo,
                    IntakeType::ConeFilter,
                    FuelCycle::Petrol,
                    2_000,
                    4_000.0,
                    1.0,
                    1.0,
                    0.8,
                    0.5,
                    0.0,
                    &mut rng,
                );
                sum_sq += (fi.jitter_lp as f64).powi(2);
            }
            let rms = (sum_sq / n as f64).sqrt();
            assert!((0.4..0.75).contains(&rms), "jitter rms {rms} at {sr} Hz");
        }
    }
}
