//! Starter motor, optional straight-cut gearbox & dry-clutch chatter,
//! external wastegate screamer pipe, and cabin firewall transmission-loss acoustics.

use crate::engine::{EngineMode, FastRng};

use super::pipe::WaveguidePipe;

/// Electric Starter Motor + Optional Straight-Cut Gearbox & Dry-Clutch Unit (zero-allocation):
/// - **Starter Motor (`starter_env > 0`):** magnetic solenoid pinion engage clack + flywheel
///   ring-gear mesh + planetary gear-reduction / DC armature whir + Bendix freewheel spin-down.
/// - **Optional Straight-Cut Gearbox & Dry-Clutch (`straight_cut_gearbox == true`):**
///   gear-ratio-locked motorsport/truck spur-gear whine & single-mass flywheel / dry-clutch chatter.
///   (Always-on cooling fan & belt/timing-gear synth whine removed for 100% pure combustion acoustics!)
pub(super) struct MechanicalAccessoryUnit {
    sample_rate: f32,
    dt: f32,
    starter_phase: f32,
    last_ring_hz: f32,
    prev_starter_env: f32,
    solenoid_env: f32,
    solenoid_phase: f32,
    /// Bendix one-way overrunning-clutch freewheel spin-down after catch / key release.
    bendix_spin_env: f32,
    bendix_phase: f32,
    bendix_freq_hz: f32,
    /// Damped cast-aluminum bellhousing / starter-casing SVF bandpass states (`~800 Hz`, Q=1.25).
    bell_heavy_cfg: bool,
    bell_ic1: f32,
    bell_ic2: f32,
    bell_k: f32,
    bell_a1: f32,
    bell_a2: f32,
    bell_a3: f32,
    /// Low-frequency crankcase compression-thump & ring-gear groan LPs.
    crank_thump_lp: f32,
    ring_groan_lp: f32,
    /// Optional straight-cut motorsport / heavy-truck spur-gear whine & dry-clutch idle chatter.
    gbox_phase: f32,
    gbox_ic1: f32,
    gbox_ic2: f32,
    gbox_k: f32,
    gbox_a1: f32,
    gbox_a2: f32,
    gbox_a3: f32,
    clutch_pulse: f32,
    clutch_ic1: f32,
    clutch_ic2: f32,
    clutch_k: f32,
    clutch_a1: f32,
    clutch_a2: f32,
    clutch_a3: f32,
    brush_lp: f32,
    comm_lp: f32,
}

/// Advances the freewheel phase (in fundamental cycles), wrapping every 2 cycles so the
/// 1.5x partial completes a whole 3 cycles and never jumps.
#[inline]
fn advance_bendix_phase(phase: f32, step: f32) -> f32 {
    (phase + step) % 2.0
}

impl MechanicalAccessoryUnit {
    pub(super) fn bell_svf_coeffs(freq_hz: f32, q: f32, sample_rate: f32) -> (f32, f32, f32, f32) {
        let sr = sample_rate.max(8_000.0);
        let f = freq_hz.clamp(45.0, sr * 0.42);
        let g = (std::f32::consts::PI * f / sr).tan();
        let k = 1.0 / q.max(0.5);
        let a1 = 1.0 / (1.0 + g * (g + k));
        let a2 = g * a1;
        let a3 = g * a2;
        (k, a1, a2, a3)
    }

    pub(super) fn new(sample_rate: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        let (bell_k, bell_a1, bell_a2, bell_a3) = Self::bell_svf_coeffs(820.0, 1.25, sr);
        let (gbox_k, gbox_a1, gbox_a2, gbox_a3) = Self::bell_svf_coeffs(1_850.0, 2.2, sr);
        let (clutch_k, clutch_a1, clutch_a2, clutch_a3) = Self::bell_svf_coeffs(2_100.0, 2.0, sr);
        Self {
            sample_rate: sr,
            dt: 1.0 / sr,
            starter_phase: 0.0,
            last_ring_hz: 380.0,
            prev_starter_env: 0.0,
            solenoid_env: 0.0,
            solenoid_phase: 0.0,
            bendix_spin_env: 0.0,
            bendix_phase: 0.0,
            bendix_freq_hz: 800.0,
            bell_heavy_cfg: false,
            bell_ic1: 0.0,
            bell_ic2: 0.0,
            bell_k,
            bell_a1,
            bell_a2,
            bell_a3,
            crank_thump_lp: 0.0,
            ring_groan_lp: 0.0,
            gbox_phase: 0.0,
            gbox_ic1: 0.0,
            gbox_ic2: 0.0,
            gbox_k,
            gbox_a1,
            gbox_a2,
            gbox_a3,
            clutch_pulse: 0.0,
            clutch_ic1: 0.0,
            clutch_ic2: 0.0,
            clutch_k,
            clutch_a1,
            clutch_a2,
            clutch_a3,
            brush_lp: 0.0,
            comm_lp: 0.0,
        }
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub(super) fn step(
        &mut self,
        rpm: f32,
        rpm_rate: f32,
        idle_rpm: f32,
        redline_rpm: f32,
        throttle: f32,
        displacement_cc: u32,
        engine_mode: EngineMode,
        gear_ratio_norm: f32,
        block_impulse: f32,
        starter_env: f32,
        starter_load: f32,
        straight_cut_gearbox: bool,
        rng: &mut FastRng,
    ) -> f32 {
        let is_heavy = displacement_cc > 8_500;
        if is_heavy != self.bell_heavy_cfg {
            self.bell_heavy_cfg = is_heavy;
            let (bk, ba1, ba2, ba3) =
                Self::bell_svf_coeffs(if is_heavy { 650.0 } else { 820.0 }, 1.25, self.sample_rate);
            self.bell_k = bk;
            self.bell_a1 = ba1;
            self.bell_a2 = ba2;
            self.bell_a3 = ba3;
        }

        // 1. Electric Starter Motor: Solenoid Clack + Broadband Pinion/Planetary Churn + Bendix Freewheel
        if starter_env > 0.01 && self.prev_starter_env <= 0.01 {
            self.solenoid_env = 1.0;
            self.solenoid_phase = 0.0;
            self.bendix_spin_env = 0.0;
        } else if starter_env <= 0.05 && self.prev_starter_env > 0.05 {
            // Starter just disengaged (engine caught or crank released) -> Bendix clutch freewheel!
            self.bendix_spin_env = 1.0;
            self.bendix_phase = 0.0;
            self.bendix_freq_hz = (self.last_ring_hz * 2.05).clamp(460.0, 1_100.0);
        }
        self.prev_starter_env = starter_env;

        let mut starter_sig = 0.0f32;
        if self.solenoid_env > 1e-4 {
            self.solenoid_phase = (self.solenoid_phase + 1_140.0 * self.dt).fract();
            let sp = std::f32::consts::TAU * self.solenoid_phase;
            let clack_metal =
                (0.45 * sp.sin() + 0.25 * (2.0 * sp).sin() + 0.70 * rng.next_f32_signed())
                    * self.solenoid_env;
            starter_sig += clack_metal * 0.24;
            self.solenoid_env *= (-self.dt / 0.0085).exp();
        }

        if starter_env > 1e-4 && rpm > 8.0 {
            // Ground-truthed directly to real BMW M57 cold-start (`clip3_coldstart.wav`):
            // Real starters are BROADBAND mechanical gear-tooth churning + compression thumps +
            // brushed-DC armature whir (spectral flatness 0.04–0.15, NEVER a pure FM sine!).
            // Critically, the spectrum alternates physically on every compression stroke:
            //   - Compression TDC lug (`load` high): 1× steel ring-gear groan (340–440 Hz) +
            //     crankcase compression thump (45–150 Hz) surge strongly!
            //   - Post-TDC release (`load` lower): 2× planetary reduction & armature whir (720–880 Hz)
            //     bursts cleanly through the damped bellhousing -> authentic "krrr-whir-krrr-whir"!
            let ring_teeth = if is_heavy { 144.0 } else { 122.0 };
            let f_mesh = ((rpm / 60.0) * ring_teeth).clamp(75.0, 560.0);
            self.last_ring_hz = f_mesh;
            self.starter_phase = (self.starter_phase + f_mesh * self.dt).fract();
            let ph = std::f32::consts::TAU * self.starter_phase;

            let load = starter_load.clamp(0.08, 1.0);
            let lug_weight = (0.38 + 1.12 * load * load).clamp(0.38, 1.50);
            let whir_weight = (1.22 - 0.56 * load).clamp(0.54, 1.24);

            // Broadband DC commutator & steel-on-steel tooth-contact friction noise
            let n1 = rng.next_f32_signed();
            let n2 = rng.next_f32_signed();
            let comm_a = WaveguidePipe::cutoff_to_alpha(2_800.0, self.sample_rate);
            self.comm_lp += comm_a * (n1 - self.comm_lp);

            // (a) Steel flywheel ring-gear tooth impacts (`1×` mesh @ 340–440 Hz, heavily textured!)
            // Asymmetric rectified tooth-slap impulse modulated by metal friction noise
            let tooth_slap = (ph.sin().max(0.0).powf(2.0) - 0.25) * 1.45;
            let raw_ring =
                (tooth_slap * (0.48 + 0.52 * self.comm_lp) + 0.42 * self.comm_lp) * lug_weight;
            let ring_a = WaveguidePipe::cutoff_to_alpha(520.0, self.sample_rate);
            self.ring_groan_lp += ring_a * (raw_ring - self.ring_groan_lp);

            // (b) Crankcase compression-stroke mechanical thump & air-puff body (`45–155 Hz`)
            let comp_pulse = (load - 0.34).max(0.0) * 1.85;
            let raw_thump = n2 * (0.55 + 1.45 * comp_pulse) + 0.45 * ph.sin() * comp_pulse;
            let thump_a = WaveguidePipe::cutoff_to_alpha(145.0, self.sample_rate);
            self.crank_thump_lp += thump_a * (raw_thump - self.crank_thump_lp);

            // (c) Planetary reduction gear + DC armature whir (`2×/3×` mesh @ 700–900 Hz, dry & textured!)
            let planet_tooth =
                0.52 * (2.0 * ph).sin() + 0.26 * (3.0 * ph).sin() + 0.14 * (4.0 * ph).sin();
            let planet_tex = planet_tooth * (0.44 + 0.56 * self.comm_lp)
                + 0.78 * self.comm_lp * (0.45 + 0.55 * (2.0 * ph).sin().abs());

            // Broadly damped cast-aluminum bellhousing bandpass (`Q = 1.25`, zero tonal siren!)
            let v3 = planet_tex - self.bell_ic2;
            let v1 = self.bell_a1 * self.bell_ic1 + self.bell_a2 * v3;
            let v2 = self.bell_ic2 + self.bell_a2 * self.bell_ic1 + self.bell_a3 * v3;
            self.bell_ic1 = 2.0 * v1 - self.bell_ic1;
            self.bell_ic2 = 2.0 * v2 - self.bell_ic2;
            let bell_whir = (v1 * self.bell_k) * whir_weight;

            // (d) High-frequency carbon-brush & dry gear-mesh sheen (`1.5–3.6 kHz`)
            let b_alpha = WaveguidePipe::cutoff_to_alpha(3_400.0, self.sample_rate);
            let brush_raw = n2 * (0.40 + 0.60 * load) * (0.55 + 0.45 * (2.0 * ph).sin().abs());
            self.brush_lp += b_alpha * (brush_raw - self.brush_lp);

            let heavy_boost = if is_heavy { 1.22 } else { 1.0 };
            let combined = 1.05 * bell_whir
                + 0.24 * self.ring_groan_lp
                + 0.42 * self.crank_thump_lp
                + 0.16 * self.brush_lp;
            starter_sig += combined * starter_env * 0.18 * heavy_boost;
        } else {
            self.bell_ic1 *= 0.95;
            self.bell_ic2 *= 0.95;
            self.ring_groan_lp *= 0.95;
            self.crank_thump_lp *= 0.95;
            self.brush_lp *= 0.95;
        }

        // Bendix overrunning-clutch freewheel spin-down (~75 ms descending textured metallic whir!)
        if self.bendix_spin_env > 1e-4 {
            self.bendix_phase =
                advance_bendix_phase(self.bendix_phase, self.bendix_freq_hz * self.dt);
            let bp = std::f32::consts::TAU * self.bendix_phase;
            let freewheel = (0.48 * bp.sin() + 0.22 * (1.5 * bp).sin())
                * (0.55 + 0.45 * rng.next_f32_signed())
                + 0.26 * rng.next_f32_signed();
            starter_sig += freewheel * self.bendix_spin_env * 0.055;
            self.bendix_freq_hz = (self.bendix_freq_hz * (-self.dt / 0.12).exp()).max(210.0);
            self.bendix_spin_env *= (-self.dt / 0.048).exp();
        }

        if !straight_cut_gearbox || rpm <= 10.0 {
            self.gbox_ic1 *= 0.96;
            self.gbox_ic2 *= 0.96;
            self.clutch_pulse *= 0.94;
            self.clutch_ic1 *= 0.94;
            self.clutch_ic2 *= 0.94;
            return starter_sig;
        }

        let rpm_norm = (rpm / redline_rpm.max(1000.0)).clamp(0.0, 1.1);
        let is_heavy_truck = is_heavy;

        // 2. Optional Straight-Cut Motorsport / Heavy-Truck Spur-Gear Whine & Dry-Clutch / SMF Idle Chatter
        let mut gbox_sig = 0.0f32;
        if rpm > 320.0 {
            let in_gear = gear_ratio_norm > 0.05;
            let gear_mesh_order = if in_gear {
                let ratio_term = (1.0 / gear_ratio_norm.clamp(0.6, 14.0)).powf(0.45);
                if is_heavy_truck {
                    18.0 + 16.0 * ratio_term
                } else {
                    13.5 + 14.5 * ratio_term
                }
            } else {
                11.0
            };
            let f_gbox = ((rpm / 60.0) * gear_mesh_order).clamp(180.0, 8_200.0);
            self.gbox_phase = (self.gbox_phase + f_gbox * self.dt).fract();
            let gph = std::f32::consts::TAU * self.gbox_phase;
            let overrun_load = ((-rpm_rate - 150.0) / 1_400.0).clamp(0.0, 1.0);
            let drive_load = throttle.max(0.0).powf(0.75);
            let tooth_load = if in_gear {
                (0.22 + 0.78 * drive_load.max(overrun_load * 0.92)) * (0.28 + 0.72 * rpm_norm)
            } else {
                0.14 * rpm_norm * (0.35 + 0.65 * drive_load)
            };
            let coast_bright = 0.28 + 0.36 * overrun_load;
            let raw_whine =
                (0.64 * gph.sin() + coast_bright * (2.0 * gph).sin() + 0.12 * (3.0 * gph).sin())
                    * (0.82 + 0.18 * rng.next_f32_signed());
            let v3 = raw_whine - self.gbox_ic2;
            let v1 = self.gbox_a1 * self.gbox_ic1 + self.gbox_a2 * v3;
            let v2 = self.gbox_ic2 + self.gbox_a2 * self.gbox_ic1 + self.gbox_a3 * v3;
            self.gbox_ic1 = 2.0 * v1 - self.gbox_ic1;
            self.gbox_ic2 = 2.0 * v2 - self.gbox_ic2;
            gbox_sig += (0.62 * (v1 * self.gbox_k) + 0.38 * raw_whine) * tooth_load * 0.068;
        } else {
            self.gbox_ic1 *= 0.96;
            self.gbox_ic2 *= 0.96;
        }

        let dry_clutch_active = gear_ratio_norm < 0.05 && rpm > 420.0 && rpm < idle_rpm + 600.0;
        if dry_clutch_active {
            let idle_fade = (1.0 - ((rpm - idle_rpm).max(0.0) / 550.0)).clamp(0.0, 1.0)
                * (1.0 - throttle * 2.5).clamp(0.0, 1.0);
            let decay = (-self.dt / 0.0022).exp();
            self.clutch_pulse = self.clutch_pulse * decay + block_impulse * (1.0 - decay) * 2.8;
            let rattle_exc = self.clutch_pulse * (0.28 + 0.72 * rng.next_f32_signed());
            let v3 = rattle_exc - self.clutch_ic2;
            let v1 = self.clutch_a1 * self.clutch_ic1 + self.clutch_a2 * v3;
            let v2 = self.clutch_ic2 + self.clutch_a2 * self.clutch_ic1 + self.clutch_a3 * v3;
            self.clutch_ic1 = 2.0 * v1 - self.clutch_ic1;
            self.clutch_ic2 = 2.0 * v2 - self.clutch_ic2;
            let ducati_boost = if engine_mode == EngineMode::DucatiLTwin {
                1.25
            } else {
                1.0
            };
            gbox_sig += (v1 * self.clutch_k) * idle_fade * 0.048 * ducati_boost;
        } else {
            self.clutch_pulse *= 0.94;
            self.clutch_ic1 *= 0.94;
            self.clutch_ic2 *= 0.94;
        }

        starter_sig + gbox_sig
    }

    pub(super) fn reset(&mut self) {
        self.starter_phase = 0.0;
        self.last_ring_hz = 380.0;
        self.prev_starter_env = 0.0;
        self.solenoid_env = 0.0;
        self.solenoid_phase = 0.0;
        self.bendix_spin_env = 0.0;
        self.bendix_phase = 0.0;
        self.bendix_freq_hz = 800.0;
        self.bell_ic1 = 0.0;
        self.bell_ic2 = 0.0;
        self.crank_thump_lp = 0.0;
        self.ring_groan_lp = 0.0;
        self.gbox_phase = 0.0;
        self.gbox_ic1 = 0.0;
        self.gbox_ic2 = 0.0;
        self.clutch_pulse = 0.0;
        self.clutch_ic1 = 0.0;
        self.clutch_ic2 = 0.0;
        self.brush_lp = 0.0;
        self.comm_lp = 0.0;
    }
}

/// Physical External Turbo Wastegate ("Screamer Pipe") open dump tube (zero-allocation):
/// When gauge boost hits the spring target (`wastegate_open > 0`), raw pre-turbine collector
/// pulses vent directly into a short 0.36 m thin-wall unmuffled dump pipe with supersonic
/// valve-seat shear rasp -> unmistakable raw metallic turbo scream at full boost!
pub(super) struct ScreamerPipeUnit {
    pipe: WaveguidePipe,
    hp_in: f32,
    hp_out: f32,
    hp_r: f32,
    lp_state: f32,
    lp_alpha: f32,
    shell_ic1: f32,
    shell_ic2: f32,
    shell_k: f32,
    shell_a1: f32,
    shell_a2: f32,
    shell_a3: f32,
}

impl ScreamerPipeUnit {
    pub(super) fn new(sample_rate: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        let pipe = WaveguidePipe::new(0.36, 38.0, sr, 540.0, 0.985, 16_000.0, 0.35, 0.15);
        let (shell_k, shell_a1, shell_a2, shell_a3) =
            MechanicalAccessoryUnit::bell_svf_coeffs(1_450.0, 2.8, sr);
        Self {
            pipe,
            hp_in: 0.0,
            hp_out: 0.0,
            hp_r: (-std::f32::consts::TAU * 240.0 / sr).exp(),
            lp_state: 0.0,
            lp_alpha: WaveguidePipe::cutoff_to_alpha(5_400.0, sr),
            shell_ic1: 0.0,
            shell_ic2: 0.0,
            shell_k,
            shell_a1,
            shell_a2,
            shell_a3,
        }
    }

    #[inline]
    pub(super) fn step(
        &mut self,
        collector_pressure: f32,
        wastegate_open: f32,
        enabled: bool,
        smooth_coeff: f32,
        rng: &mut FastRng,
    ) -> f32 {
        let gate = if enabled {
            wastegate_open.clamp(0.0, 1.0)
        } else {
            0.0
        };
        if gate < 1e-4 {
            self.pipe.push_and_advance(0.0, 0.0, smooth_coeff, 0.0, rng);
            self.hp_in *= 0.96;
            self.hp_out *= 0.96;
            self.lp_state *= 0.96;
            self.shell_ic1 *= 0.96;
            self.shell_ic2 *= 0.96;
            return 0.0;
        }
        let fwd_exit = self.pipe.read_fwd();
        let bwd_valve = self.pipe.read_bwd();

        // Supersonic wastegate valve-seat shear turbulence + raw collector pressure wave
        let shear = rng.next_f32_signed() * (0.28 + 0.55 * collector_pressure.abs().min(2.0));
        let in_fwd =
            ((collector_pressure * 1.15 + shear * 0.42) * gate + 0.25 * bwd_valve).clamp(-4.5, 4.5);
        let in_bwd = -0.68 * fwd_exit;
        self.pipe
            .push_and_advance(in_fwd, in_bwd, smooth_coeff, gate * 0.9, rng);

        let mouth_u = fwd_exit - in_bwd;
        let hp = self.hp_r * (self.hp_out + mouth_u - self.hp_in);
        self.hp_in = mouth_u;
        self.hp_out = hp;
        self.lp_state += self.lp_alpha * (hp - self.lp_state);

        // Thin-wall 38 mm stainless dump-pipe metallic ring
        let v3 = self.lp_state - self.shell_ic2;
        let v1 = self.shell_a1 * self.shell_ic1 + self.shell_a2 * v3;
        let v2 = self.shell_ic2 + self.shell_a2 * self.shell_ic1 + self.shell_a3 * v3;
        self.shell_ic1 = 2.0 * v1 - self.shell_ic1;
        self.shell_ic2 = 2.0 * v2 - self.shell_ic2;
        let ring = v1 * self.shell_k;

        (self.lp_state * 0.85 + ring * 0.45) * gate * 0.44
    }

    pub(super) fn reset(&mut self) {
        self.pipe.clear();
        self.hp_in = 0.0;
        self.hp_out = 0.0;
        self.lp_state = 0.0;
        self.shell_ic1 = 0.0;
        self.shell_ic2 = 0.0;
    }
}

/// Physical Cabin Firewall Transmission-Loss & Interior Air-Volume Drone Cavity (`CabinBlend`):
/// - Attenuates external high frequencies (>~2.2 kHz) passing through steel bulkhead & glass
///   while preserving warm midrange & intake induction bark.
/// - Excites two damped interior standing-wave modes (`76 Hz` floorpan/trunk sub-boom and
///   `146 Hz` longitudinal windshield-to-rear-glass cabin drone — making J-pipe Helmholtz drone
///   cancellation dramatically audible from inside the driver's seat!).
pub(super) struct CabinAcoustics {
    mix: f32,
    fw_lp1: [f32; 2],
    fw_lp2: [f32; 2],
    fw_alpha: f32,
    // 2 cabin cavity drone modes (76 Hz floorpan, 146 Hz longitudinal glass-to-glass)
    ic1: [f32; 2],
    ic2: [f32; 2],
    k: [f32; 2],
    a1: [f32; 2],
    a2: [f32; 2],
    a3: [f32; 2],
}

impl CabinAcoustics {
    pub(super) fn new(sample_rate: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        let (k0, a10, a20, a30) = MechanicalAccessoryUnit::bell_svf_coeffs(76.0, 2.3, sr);
        let (k1, a11, a21, a31) = MechanicalAccessoryUnit::bell_svf_coeffs(146.0, 2.5, sr);
        Self {
            mix: 0.0,
            fw_lp1: [0.0; 2],
            fw_lp2: [0.0; 2],
            fw_alpha: WaveguidePipe::cutoff_to_alpha(2_350.0, sr),
            ic1: [0.0; 2],
            ic2: [0.0; 2],
            k: [k0, k1],
            a1: [a10, a11],
            a2: [a20, a21],
            a3: [a30, a31],
        }
    }

    #[inline]
    pub(super) fn process(
        &mut self,
        left: f32,
        right: f32,
        exhaust_mono: f32,
        active: bool,
        smooth_coeff: f32,
    ) -> (f32, f32) {
        let target = if active { 1.0 } else { 0.0 };
        self.mix += (target - self.mix) * smooth_coeff;
        if self.mix < 1e-4 {
            return (left, right);
        }

        // 2-pole firewall & glass transmission loss
        let ins = [left, right];
        let mut fw_out = [0.0f32; 2];
        for ch in 0..2 {
            self.fw_lp1[ch] += self.fw_alpha * (ins[ch] - self.fw_lp1[ch]);
            self.fw_lp2[ch] += self.fw_alpha * (self.fw_lp1[ch] - self.fw_lp2[ch]);
            // Keep 26% direct brilliance so intake/gearbox/valvetrain stay lively through the firewall
            fw_out[ch] = 0.74 * self.fw_lp2[ch] + 0.26 * ins[ch];
        }

        // Interior air-volume cabin Helmholtz / longitudinal drone resonance fed by exhaust energy
        let mut drone = 0.0f32;
        const WEIGHTS: [f32; 2] = [0.24, 0.28];
        for (m, &w) in WEIGHTS.iter().enumerate() {
            let v3 = exhaust_mono - self.ic2[m];
            let v1 = self.a1[m] * self.ic1[m] + self.a2[m] * v3;
            let v2 = self.ic2[m] + self.a2[m] * self.ic1[m] + self.a3[m] * v3;
            self.ic1[m] = 2.0 * v1 - self.ic1[m];
            self.ic2[m] = 2.0 * v2 - self.ic2[m];
            drone += (v1 * self.k[m]) * w;
        }

        let cab_l = fw_out[0] + drone;
        let cab_r = fw_out[1] + drone;
        (
            left + (cab_l - left) * self.mix,
            right + (cab_r - right) * self.mix,
        )
    }

    pub(super) fn reset(&mut self) {
        self.fw_lp1 = [0.0; 2];
        self.fw_lp2 = [0.0; 2];
        self.ic1 = [0.0; 2];
        self.ic2 = [0.0; 2];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bendix_phase_keeps_the_1_5x_partial_continuous() {
        let partial = |p: f32| (1.5 * std::f32::consts::TAU * p).sin();
        let step = 0.01f32;
        let max_step = 1.5 * std::f32::consts::TAU * step * 1.01;
        let mut phase = 0.0f32;
        let (mut prev, mut prev_delta) = (partial(phase), None::<f32>);
        for _ in 0..1_000 {
            phase = advance_bendix_phase(phase, step);
            let y = partial(phase);
            let delta = y - prev;
            assert!(delta.abs() <= max_step);
            if let Some(pd) = prev_delta {
                assert!((delta - pd).abs() < 0.012, "slope kink at phase {phase}");
            }
            prev = y;
            prev_delta = Some(delta);
        }
    }
}
