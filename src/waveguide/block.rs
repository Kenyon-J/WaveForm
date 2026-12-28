//! First-principles structural & mechanical engine-block acoustics: Austen-Priede `d²P/dt²`
//! impedance bank, TDC piston-skirt slap, Draper bore cavity, valve seating & drive bed.

use crate::engine::{compress_jerk, DieselInjection, FastRng, FuelCycle};

use super::pipe::WaveguidePipe;

/// First-Principles Structural & Mechanical Engine-Block Acoustics Unit
/// (zero-allocation, strictly passive, 96 kHz real-time safe):
///   1. **Austen-Priede Structural Impedance Bank** (`Q = 1.5–2.0`, 4 dry cast-iron/alloy modes):
///      excited directly by the live bipolar 0D cylinder pressure jerk `d²P/dt²` (governed by
///      Arrhenius ignition delay & pilot pre-heating — ZERO fake triggered knock pulses!) plus
///      signed `dP/dt` warm crankcase thrum (`throb_hp`).
///   2. **Physical TDC Piston-Skirt Slap** (`~7–12° ATDC`, `1.5–2.5 ms` after ignition):
///      lateral conrod thrust-reversal impact across the oil film into the cylinder liner wall.
///   3. **Draper (1938) In-Cylinder Gas Cavity Resonance**:
///      live bore- & temperature-dependent transverse `(1,0)` standing wave
///      `f_{1,0} = 1.841 c(T) / (π B)` excited by rapid diesel premixed auto-ignition.
///   4. **Poppet Valve-Seating + Fuel-Pump / Timing-Drive Mechanical Bed**:
///      real IVC/EVC valve-seat closing impacts (`2 × N_cyl` per cycle), injector needle-seat
///      clicks, and crank-locked HPFP / timing-chain / Cummins helical timing-gear drive bed.
pub(super) struct EngineBlockBody {
    sample_rate: f32,
    impulse_sr_scale: f32,
    heavy_diesel_configured: bool,
    configured_injection: DieselInjection,
    /// Physical piston-skirt liner impact response (`slap_slow - slap_fast`).
    slap_fast: f32,
    slap_slow: f32,
    slap_fast_decay: f32,
    slap_slow_decay: f32,
    /// Smooth injector needle-seat & poppet valve-seating impact envelopes.
    inj_fast: f32,
    inj_slow: f32,
    inj_fast_decay: f32,
    inj_slow_decay: f32,
    valve_fast: f32,
    valve_slow: f32,
    /// Subtle per-cylinder acoustic distance tilt along the block (updated strictly on firing).
    cyl_tilt: f32,
    /// 4 dry, heavily-damped block structural modes (zero hollow cavity, zero tonal ringing).
    dk_ic1: [f32; 4],
    dk_ic2: [f32; 4],
    dk_k: [f32; 4],
    dk_a1: [f32; 4],
    dk_a2: [f32; 4],
    dk_a3: [f32; 4],
    /// Live Draper `(1,0)` in-cylinder transverse gas-cavity resonator (`f = 1.841 c(T) / πB`).
    draper_hz: f32,
    draper_ic1: f32,
    draper_ic2: f32,
    draper_k: f32,
    draper_a1: f32,
    draper_a2: f32,
    draper_a3: f32,
    /// 2 dry damped valve-cover / common-rail injector & valve-seat modes (`2.1 / 3.4 kHz`).
    inj_ic1: [f32; 2],
    inj_ic2: [f32; 2],
    inj_k: [f32; 2],
    inj_a1: [f32; 2],
    inj_a2: [f32; 2],
    inj_a3: [f32; 2],
    /// Continuous crank-locked mechanical drive bed filter (HPFP / timing chain / Cummins gears).
    mech_bed_lp: f32,
    mech_bed_lp_alpha: f32,
    mech_bed_hp_in: f32,
    mech_bed_hp_out: f32,
    mech_bed_hp_coeff: f32,
    /// Solid crankcase low-end pulse (`~135 Hz`) carrying warm signed `dP/dt` inline-6 / V8 thrum.
    throb_lp: f32,
    throb_lp_alpha: f32,
    throb_hp_in: f32,
    throb_hp_out: f32,
    throb_hp_coeff: f32,
}

impl EngineBlockBody {
    pub(super) fn svf_coeffs(freq_hz: f32, q: f32, sample_rate: f32) -> (f32, f32, f32, f32) {
        let f = freq_hz.clamp(80.0, sample_rate * 0.42);
        let g = (std::f32::consts::PI * f / sample_rate).tan();
        let k = 1.0 / q.max(0.55);
        let a1 = 1.0 / (1.0 + g * (g + k));
        let a2 = g * a1;
        let a3 = g * a2;
        (k, a1, a2, a3)
    }

    pub(super) fn new(sample_rate: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        const INJ_FREQS: [f32; 2] = [2100.0, 3400.0];
        const INJ_QS: [f32; 2] = [1.75, 1.65];
        let mut inj_k = [0.0; 2];
        let mut inj_a1 = [0.0; 2];
        let mut inj_a2 = [0.0; 2];
        let mut inj_a3 = [0.0; 2];
        for m in 0..2 {
            let (km, a1m, a2m, a3m) = Self::svf_coeffs(INJ_FREQS[m], INJ_QS[m], sr);
            inj_k[m] = km;
            inj_a1[m] = a1m;
            inj_a2[m] = a2m;
            inj_a3[m] = a3m;
        }
        let (draper_k, draper_a1, draper_a2, draper_a3) = Self::svf_coeffs(4200.0, 4.6, sr);

        let mut body = Self {
            sample_rate: sr,
            impulse_sr_scale: (sr / 96_000.0).sqrt().clamp(0.5, 2.0),
            heavy_diesel_configured: false,
            configured_injection: DieselInjection::CommonRailPilot,
            slap_fast: 0.0,
            slap_slow: 0.0,
            slap_fast_decay: (-1.0 / (0.00028 * sr)).exp(),
            slap_slow_decay: (-1.0 / (0.0034 * sr)).exp(),
            inj_fast: 0.0,
            inj_slow: 0.0,
            inj_fast_decay: (-1.0 / (0.00018 * sr)).exp(),
            inj_slow_decay: (-1.0 / (0.00115 * sr)).exp(),
            valve_fast: 0.0,
            valve_slow: 0.0,
            cyl_tilt: 0.0,
            dk_ic1: [0.0; 4],
            dk_ic2: [0.0; 4],
            dk_k: [0.0; 4],
            dk_a1: [0.0; 4],
            dk_a2: [0.0; 4],
            dk_a3: [0.0; 4],
            draper_hz: 4200.0,
            draper_ic1: 0.0,
            draper_ic2: 0.0,
            draper_k,
            draper_a1,
            draper_a2,
            draper_a3,
            inj_ic1: [0.0; 2],
            inj_ic2: [0.0; 2],
            inj_k,
            inj_a1,
            inj_a2,
            inj_a3,
            mech_bed_lp: 0.0,
            mech_bed_lp_alpha: WaveguidePipe::cutoff_to_alpha(1550.0, sr),
            mech_bed_hp_in: 0.0,
            mech_bed_hp_out: 0.0,
            mech_bed_hp_coeff: (-2.0 * std::f32::consts::PI * 240.0 / sr).exp(),
            throb_lp: 0.0,
            throb_lp_alpha: WaveguidePipe::cutoff_to_alpha(135.0, sr),
            throb_hp_in: 0.0,
            throb_hp_out: 0.0,
            throb_hp_coeff: (-2.0 * std::f32::consts::PI * 26.0 / sr).exp(),
        };
        body.configure_diesel_block(DieselInjection::CommonRailPilot, false);
        body
    }

    pub(super) fn configure_diesel_block(
        &mut self,
        injection: DieselInjection,
        is_heavy_truck: bool,
    ) {
        self.heavy_diesel_configured = is_heavy_truck;
        self.configured_injection = injection;
        // Dry, heavily damped cast-iron structural modes (`Q = 1.5–2.0`, zero tonal ringing,
        // zero hollow reverb cavity) scaled physically by block size & injection architecture:
        let (freqs, qs) = if is_heavy_truck {
            ([270.0, 520.0, 880.0, 1380.0], [1.5, 1.7, 1.9, 1.7])
        } else {
            match injection {
                DieselInjection::CommonRailPilot => {
                    ([420.0, 660.0, 960.0, 1480.0], [1.6, 1.8, 1.9, 1.7])
                }
                DieselInjection::UnitInjectorPd => {
                    ([520.0, 920.0, 1520.0, 2350.0], [1.6, 1.85, 2.0, 1.85])
                }
                DieselInjection::MechanicalDi => {
                    ([360.0, 680.0, 1140.0, 1780.0], [1.55, 1.75, 1.95, 1.75])
                }
            }
        };
        for m in 0..4 {
            let (km, a1m, a2m, a3m) = Self::svf_coeffs(freqs[m], qs[m], self.sample_rate);
            self.dk_k[m] = km;
            self.dk_a1[m] = a1m;
            self.dk_a2[m] = a2m;
            self.dk_a3[m] = a3m;
        }
    }

    /// Steps first-principles block structural impedance, TDC piston slap, Draper bore cavity,
    /// valve-seating impacts, diesel injector clicks, and crank-locked mechanical drive bed.
    /// Returns `(block_structural, valvetrain_and_inj)`. Strictly passive & silent when stopped!
    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub(super) fn step(
        &mut self,
        block_pressure_ac: f32,
        block_pressure_jerk: f32,
        piston_slap_impulse: f32,
        valve_seat_impulse: f32,
        draper_cavity_hz: f32,
        draper_exc: f32,
        injector_impulse: f32,
        rpm: f32,
        crank_deg: f32,
        displacement_cc: u32,
        fuel_cycle: FuelCycle,
        diesel_injection: DieselInjection,
        rng: &mut FastRng,
    ) -> (f32, f32) {
        let is_diesel = fuel_cycle.is_diesel();
        let is_petrol = fuel_cycle == FuelCycle::Petrol;

        if !is_diesel
            && !is_petrol
            && self.slap_slow < 1e-4
            && self.inj_slow < 1e-4
            && self.valve_slow < 1e-4
            && self.throb_lp.abs() < 1e-4
        {
            return (0.0, 0.0);
        }

        let is_heavy = displacement_cc > 8_500;
        let target_inj = if is_diesel {
            diesel_injection
        } else {
            DieselInjection::CommonRailPilot
        };
        let target_heavy = is_diesel && is_heavy;
        if target_heavy != self.heavy_diesel_configured || target_inj != self.configured_injection {
            self.configure_diesel_block(target_inj, target_heavy);
        }

        // 1. Warm signed cylinder-force crankcase thrum (`dP/dt` low-passed ~135 Hz, HP ~26 Hz)
        let dp_throb_in = if is_diesel {
            (block_pressure_ac * 0.032).clamp(-1.2, 1.2)
        } else {
            0.0
        };
        self.throb_lp += self.throb_lp_alpha * (dp_throb_in - self.throb_lp);
        let throb_hp = self.throb_hp_coeff * (self.throb_hp_out + self.throb_lp - self.throb_hp_in);
        self.throb_hp_in = self.throb_lp;
        self.throb_hp_out = throb_hp;

        // 2. Physical TDC thrust-reversal piston-skirt slap (~7–12° ATDC, 1.5–2.5 ms post-ignition!)
        if piston_slap_impulse > 0.01 {
            self.cyl_tilt = 0.25 * self.cyl_tilt + 0.75 * rng.next_f32_signed();
        }
        let slap_in = if is_diesel {
            let pilot_soften = if diesel_injection == DieselInjection::CommonRailPilot {
                0.55
            } else {
                1.0
            };
            piston_slap_impulse * pilot_soften
        } else if is_petrol {
            piston_slap_impulse * 0.08
        } else {
            0.0
        };
        self.slap_fast = (self.slap_fast * self.slap_fast_decay + slap_in).min(1.6);
        self.slap_slow = (self.slap_slow * self.slap_slow_decay + slap_in).min(1.6);
        let slap_pulse = self.slap_slow - self.slap_fast;

        // 3. Austen-Priede true bipolar structural excitation:
        //    Direct 0D cylinder pressure jerk `d²P/dt²` (Arrhenius-governed) + piston-skirt slap!
        let jerk_exc = if is_diesel {
            compress_jerk(block_pressure_jerk * 0.044, 0.7)
        } else if is_petrol {
            compress_jerk(block_pressure_jerk * 0.008, 0.14)
        } else {
            0.0
        };
        let block_exc = jerk_exc + slap_pulse * if is_diesel { 0.16 } else { 0.09 };

        let (dk_weights, dk_gain, throb_w, inj_gain): ([f32; 4], f32, f32, f32) = if !is_diesel {
            ([0.45, 0.75, 0.55, 0.22], 0.08, 0.0, 0.0)
        } else if is_heavy {
            ([1.05, 1.12, 0.85, 0.42], 0.11, 0.24, 0.07)
        } else {
            match diesel_injection {
                DieselInjection::CommonRailPilot => ([0.68, 1.35, 0.90, 0.16], 0.082, 0.24, 0.045),
                DieselInjection::UnitInjectorPd => ([0.58, 1.16, 1.16, 0.82], 0.120, 0.12, 0.110),
                DieselInjection::MechanicalDi => ([0.55, 1.18, 1.02, 0.48], 0.112, 0.26, 0.088),
            }
        };
        let tilt = self.cyl_tilt * 0.15;
        let mut dk_sum = 0.0f32;
        for (m, &w) in dk_weights.iter().enumerate() {
            let v3 = block_exc - self.dk_ic2[m];
            let v1 = self.dk_a1[m] * self.dk_ic1[m] + self.dk_a2[m] * v3;
            let v2 = self.dk_ic2[m] + self.dk_a2[m] * self.dk_ic1[m] + self.dk_a3[m] * v3;
            self.dk_ic1[m] = 2.0 * v1 - self.dk_ic1[m];
            self.dk_ic2[m] = 2.0 * v2 - self.dk_ic2[m];
            let ts = 1.0 + if m < 2 { tilt } else { -tilt };
            dk_sum += (v1 * self.dk_k[m]) * w * ts;
        }

        // 4. Live Draper (1938) In-Cylinder Gas Cavity Resonance (`f_{1,0} = 1.841 c(T) / πB`):
        //    Bore- & temperature-dependent metallic shimmer transmitted through cylinder head wall!
        let draper_sig = if is_diesel {
            let draper_target = draper_cavity_hz.clamp(1_600.0, 7_200.0);
            if (draper_target - self.draper_hz).abs() > 75.0 {
                self.draper_hz = draper_target;
                let (k, a1, a2, a3) = Self::svf_coeffs(self.draper_hz, 4.6, self.sample_rate);
                self.draper_k = k;
                self.draper_a1 = a1;
                self.draper_a2 = a2;
                self.draper_a3 = a3;
            }
            let d_in = (draper_exc * 0.055).clamp(0.0, 1.2);
            let v3 = d_in - self.draper_ic2;
            let v1 = self.draper_a1 * self.draper_ic1 + self.draper_a2 * v3;
            let v2 = self.draper_ic2 + self.draper_a2 * self.draper_ic1 + self.draper_a3 * v3;
            self.draper_ic1 = 2.0 * v1 - self.draper_ic1;
            self.draper_ic2 = 2.0 * v2 - self.draper_ic2;
            let cavity_w = match diesel_injection {
                DieselInjection::CommonRailPilot => 0.015,
                DieselInjection::UnitInjectorPd => 0.036,
                DieselInjection::MechanicalDi => 0.026,
            };
            (v1 * self.draper_k) * cavity_w
        } else {
            self.draper_ic1 *= 0.96;
            self.draper_ic2 *= 0.96;
            0.0
        };

        let raw_knock =
            (dk_sum * dk_gain + throb_hp * throb_w + draper_sig) * self.impulse_sr_scale;
        let knock_out = 0.36 * (raw_knock / 0.36).tanh();

        // 5. Poppet Valve-Seating Impacts (IVC & EVC) + Diesel Injector Needle-Seat Clicks
        let inj_in = if is_diesel { injector_impulse } else { 0.0 };
        self.inj_fast = (self.inj_fast * self.inj_fast_decay + inj_in).min(1.3);
        self.inj_slow = (self.inj_slow * self.inj_slow_decay + inj_in).min(1.3);
        let inj_exc = (self.inj_slow - self.inj_fast) * 0.62 * inj_gain;

        let valve_in = if is_diesel || is_petrol {
            valve_seat_impulse
        } else {
            0.0
        };
        self.valve_fast = (self.valve_fast * self.inj_fast_decay + valve_in).min(1.5);
        self.valve_slow = (self.valve_slow * self.inj_slow_decay + valve_in).min(1.5);
        let valve_scale = if is_diesel { 0.038 } else { 0.011 };
        let valve_exc = (self.valve_slow - self.valve_fast) * valve_scale;

        let upper_head_exc = inj_exc + valve_exc;
        const INJ_W: [f32; 2] = [0.78, 0.38];
        let mut upper_sum = 0.0f32;
        for (m, &w) in INJ_W.iter().enumerate() {
            let v3 = upper_head_exc - self.inj_ic2[m];
            let v1 = self.inj_a1[m] * self.inj_ic1[m] + self.inj_a2[m] * v3;
            let v2 = self.inj_ic2[m] + self.inj_a2[m] * self.inj_ic1[m] + self.inj_a3[m] * v3;
            self.inj_ic1[m] = 2.0 * v1 - self.inj_ic1[m];
            self.inj_ic2[m] = 2.0 * v2 - self.inj_ic2[m];
            upper_sum += (v1 * self.inj_k[m]) * w;
        }

        // 6. Crank-Locked Continuous Mechanical Drive Bed (HPFP / Timing Chain / Cummins Timing Gears):
        //    Strictly 0.0 when stopped (`rpm < 120`), providing cohesive mechanical continuity
        //    between firings so combustion pulses sit inside real running machinery!
        let mech_bed = if rpm > 120.0 && (is_diesel || is_petrol) {
            let rpm_gate = ((rpm - 120.0) / 360.0).clamp(0.0, 1.0);
            let rpm_fade = 1.0 / (1.0 + (rpm / 3_200.0));
            let crank_rad = crank_deg.to_radians();
            let raw_bed = if is_diesel {
                match diesel_injection {
                    DieselInjection::CommonRailPilot => {
                        // Bosch CP3 3-lobe radial HPFP (1.5x) + silky duplex timing chain (22x)
                        let cp3 = (1.5 * crank_rad).sin() * 0.55 + (3.0 * crank_rad).sin() * 0.28;
                        let chain = (22.0 * crank_rad).sin() * 0.14;
                        (cp3 + chain) * 0.011
                    }
                    DieselInjection::UnitInjectorPd => {
                        // Cam-driven 4-lobe PD tandem pump (2x) + valvetrain belt bed
                        let pd_cam =
                            (2.0 * crank_rad).sin() * 0.50 + (4.0 * crank_rad).sin() * 0.30;
                        let roller = (16.0 * crank_rad).sin() * 0.15;
                        (pd_cam + roller) * 0.014
                    }
                    DieselInjection::MechanicalDi => {
                        // Iconic Cummins 6BT front helical timing-gear train (14x/28x) + P7100 3x pump!
                        let p7100 = (3.0 * crank_rad).sin() * 0.45;
                        let gears =
                            (14.0 * crank_rad).sin() * 0.38 + (28.0 * crank_rad).sin() * 0.22;
                        (p7100 + gears) * 0.016
                    }
                }
            } else {
                // Ultra-subtle petrol DOHC timing chain / valvetrain silky whisper
                ((18.0 * crank_rad).sin() * 0.55 + (3.0 * crank_rad).sin() * 0.45) * 0.0028
            };
            let bed_in = raw_bed * rpm_gate * rpm_fade;
            self.mech_bed_lp += self.mech_bed_lp_alpha * (bed_in - self.mech_bed_lp);
            let bed_hp = self.mech_bed_hp_coeff
                * (self.mech_bed_hp_out + self.mech_bed_lp - self.mech_bed_hp_in);
            self.mech_bed_hp_in = self.mech_bed_lp;
            self.mech_bed_hp_out = bed_hp;
            bed_hp
        } else {
            self.mech_bed_lp *= 0.96;
            self.mech_bed_hp_out *= 0.96;
            self.mech_bed_hp_out
        };

        let upper_out = 0.22 * (((upper_sum * self.impulse_sr_scale + mech_bed) / 0.22).tanh());

        (knock_out, upper_out)
    }

    pub(super) fn reset(&mut self) {
        self.slap_fast = 0.0;
        self.slap_slow = 0.0;
        self.inj_fast = 0.0;
        self.inj_slow = 0.0;
        self.valve_fast = 0.0;
        self.valve_slow = 0.0;
        self.cyl_tilt = 0.0;
        self.dk_ic1 = [0.0; 4];
        self.dk_ic2 = [0.0; 4];
        self.draper_ic1 = 0.0;
        self.draper_ic2 = 0.0;
        self.inj_ic1 = [0.0; 2];
        self.inj_ic2 = [0.0; 2];
        self.mech_bed_lp = 0.0;
        self.mech_bed_hp_in = 0.0;
        self.mech_bed_hp_out = 0.0;
        self.throb_lp = 0.0;
        self.throb_hp_in = 0.0;
        self.throb_hp_out = 0.0;
    }
}
