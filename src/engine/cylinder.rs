//! 0D thermodynamic cylinder state, crank-slider kinematics, cam/port discharge profiles,
//! Wiebe heat release, and collector afterfire dynamics.

use std::f64::consts::PI;

use super::types::{FastRng, GAMMA};

/// Smooth C1 intake cam lift profile (`sin^2` ramp into broad nose — prevents violent overlap sloshing at idle).
#[inline]
pub(super) fn intake_cam_lift(theta_deg: f64, open_deg: f64, close_deg: f64) -> f32 {
    if theta_deg <= open_deg || theta_deg >= close_deg {
        return 0.0;
    }
    let u = (theta_deg - open_deg) / (close_deg - open_deg);
    let s = (PI * u).sin() as f32;
    let s2 = s * s;
    s2 / (s2 + 0.30 * (1.0 - s2))
}

/// Realistic exhaust valve discharge profile with load-responsive sonic blowdown flank:
/// Idle (~7.2°) stays smooth and weighty, while high-pressure WOT (~5.2°) cracks open
/// sharper to deliver authentic supercritical upper-midrange bark.
#[inline]
pub(super) fn exhaust_cam_discharge(
    theta_deg: f64,
    open_deg: f64,
    close_deg: f64,
    open_tau_deg: f32,
) -> f32 {
    if theta_deg <= open_deg || theta_deg >= close_deg {
        return 0.0;
    }
    let deg_open = (theta_deg - open_deg) as f32;
    let deg_to_close = (close_deg - theta_deg) as f32;
    let open_r = 1.0 - (-deg_open / open_tau_deg.max(3.5)).exp();
    let open_flank = open_r * open_r;
    let close_flank = (deg_to_close / 42.0).clamp(0.0, 1.0);
    let close_smooth = close_flank * close_flank * (3.0 - 2.0 * close_flank);
    open_flank * close_smooth
}

/// Volume flow through the exhaust valve orifice in series with the pipe impedance `z_pipe`:
/// solves `u^2 / g^2 + z u = |dp|` and returns `u` with the sign of `dp`.
#[inline]
pub(super) fn exhaust_port_flow(dp: f32, g_valve: f32, z_pipe: f32) -> f32 {
    let gv2 = g_valve * g_valve;
    let b = gv2 * z_pipe;
    let disc = (b * b + 4.0 * gv2 * dp.abs()).sqrt();
    dp.signum() * (2.0 * gv2 * dp.abs()) / (b + disc).max(1e-7)
}

/// Pressure wave (bar) launched into the primary: outflow (`u_rest`, the port flow with no
/// returning wave) plus the reflection of `p_bwd_bar`, whose effect on the flow is `u_flow - u_rest`.
#[inline]
pub(super) fn exhaust_port_wave(u_flow: f32, u_rest: f32, p_bwd_bar: f32, z_pipe: f32) -> f32 {
    let limit = p_bwd_bar.abs();
    let reflected = (0.78 * p_bwd_bar + z_pipe * (u_flow - u_rest)).clamp(-limit, limit);
    z_pipe * u_rest + reflected
}

/// Wankel peripheral exhaust port discharge profile:
/// Unlike a poppet valve lifting off a seat with zero initial slope (`open_r^2`), a flat apex
/// seal sweeps straight across a rectangular peripheral housing port, creating an immediate
/// linear area step (`dA/dθ > 0`) and an explosive supersonic blowdown shockfront rich in
/// 2x/3x/4x/5x firing-order harmonics (`8x/12x/16x/20x` on a 4-rotor, `4x/6x/8x/10x` on a 2-rotor).
#[inline]
pub(super) fn rotary_port_discharge(
    theta_deg: f64,
    open_deg: f64,
    close_deg: f64,
    open_tau_deg: f32,
) -> f32 {
    if theta_deg <= open_deg || theta_deg >= close_deg {
        return 0.0;
    }
    let deg_open = (theta_deg - open_deg) as f32;
    let deg_to_close = (close_deg - theta_deg) as f32;
    // Linear initial port uncovering (`1 - e^(-deg/tau)`, NO squaring!) -> sharp shockfront
    let open_flank = 1.0 - (-deg_open / open_tau_deg.max(1.5)).exp();
    let close_flank = (deg_to_close / 28.0).clamp(0.0, 1.0);
    let close_smooth = close_flank * close_flank * (3.0 - 2.0 * close_flank);
    open_flank * close_smooth
}

/// Jacobs Compression-Release Engine Brake ("Jake Brake") hydraulic slave-piston valve event:
/// Cracks the diesel exhaust valve open right near Compression TDC (`702°..720° -> 0°..56°`)
/// to vent ~45-bar compressed air directly into the 1D exhaust waveguide primary, producing
/// both thunderous machine-gun exhaust barking and strong negative compression-braking torque!
#[inline]
pub(super) fn jake_brake_valve_lift(theta_deg: f64) -> f32 {
    let deg_open = (theta_deg - 702.0).rem_euclid(720.0);
    if deg_open <= 0.0 || deg_open >= 74.0 {
        return 0.0;
    }
    let d = deg_open as f32;
    let open_r = 1.0 - (-d / 4.6).exp();
    let open_flank = open_r * open_r;
    let close_flank = ((74.0 - d) / 22.0).clamp(0.0, 1.0);
    let close_smooth = close_flank * close_flank * (3.0 - 2.0 * close_flank);
    0.72 * open_flank * close_smooth
}

/// Exact crank-slider cylinder volume `V(theta)` using the engine's real rod/stroke ratio `lambda`.
#[inline]
pub(super) fn crank_slider_volume(
    theta_deg: f64,
    compression_ratio: f32,
    lambda: f64,
) -> (f32, f32) {
    let vc = 1.0 / (compression_ratio - 1.0).max(4.0);
    let rad = theta_deg * (PI / 180.0);
    let sin_t = rad.sin();
    let cos_t = rad.cos();
    let sq = (1.0 - lambda * lambda * sin_t * sin_t).max(0.1).sqrt();
    let y = 0.5 * (1.0 - cos_t + (1.0 - sq) / lambda);
    let dy_drad = 0.5 * (sin_t + (lambda * sin_t * cos_t) / sq);
    ((vc + y as f32).max(0.04), dy_drad as f32)
}

/// Compresses the structural jerk excitation `d²P/dt²`: linear below `knee`, logarithmic above.
/// Unlike a hard clamp it keeps the waveform's shape at high RPM instead of squaring it off.
#[inline]
pub(crate) fn compress_jerk(x: f32, knee: f32) -> f32 {
    knee * (x / knee).asinh()
}

#[inline]
pub(super) fn wiebe_xb(u: f32) -> f32 {
    if u <= 0.0 {
        0.0
    } else if u >= 1.0 {
        1.0
    } else {
        // Normalised so the burn reaches exactly 1.0 at `u = 1` (no residual energy step)
        const NORM: f32 = 1.006_783_7; // 1 / (1 - e^-5)
        NORM * (1.0 - (-5.0 * u * u * u).exp())
    }
}

/// Rapid compression-ignition premixed auto-ignition phase (`m = 1.6`, sharp initial `dP/dt`!).
#[inline]
pub(super) fn wiebe_xb_diesel_premix(u: f32) -> f32 {
    if u <= 0.0 {
        0.0
    } else if u >= 1.0 {
        1.0
    } else {
        const NORM: f32 = 1.002_484_9; // 1 / (1 - e^-6)
        NORM * (1.0 - (-6.0 * u * u.sqrt()).exp())
    }
}

/// Fixed ring size for per-cylinder 1D bidirectional intake runner waveguides.
/// At 96–192 kHz and `c_in ≈ 343 m/s`, 512 samples supports runners up to `0.90 m` one-way.
pub(super) const INTAKE_RUNNER_RING: usize = 512;
const INTAKE_RUNNER_MASK: usize = INTAKE_RUNNER_RING - 1;

/// Zero-allocation 1D bidirectional acoustic waveguide for a single cylinder's intake runner.
/// Models real Blair/Winterbone induction pressure waves:
/// - Piston intake stroke launches a negative suction wave toward the plenum / open bellmouth.
/// - The open bellmouth reflects it with negative polarity (`R < 0`) back as a **positive ram wave**.
/// - When that positive wave arrives right before IVC, it supercharges trapped `fresh_air`!
#[derive(Debug, Clone)]
pub(super) struct IntakeRunnerPipe {
    /// Traveling wave heading from intake valve -> plenum / bellmouth (in bar).
    to_plenum: [f32; INTAKE_RUNNER_RING],
    /// Traveling wave returning from plenum / bellmouth -> intake valve (in bar).
    to_valve: [f32; INTAKE_RUNNER_RING],
    write_idx: usize,
    delay_samples: f32,
    lp_open: f32,
    lp_alpha: f32,
}

impl IntakeRunnerPipe {
    pub(super) fn new(sample_rate: f32, length_m: f32) -> Self {
        let lp_alpha = (1.0
            - (-2.0 * std::f32::consts::PI * 2_800.0 / sample_rate.max(8_000.0)).exp())
        .clamp(0.01, 0.95);
        let mut p = Self {
            to_plenum: [0.0; INTAKE_RUNNER_RING],
            to_valve: [0.0; INTAKE_RUNNER_RING],
            write_idx: 0,
            delay_samples: 64.0,
            lp_open: 0.0,
            lp_alpha,
        };
        p.set_length(length_m, sample_rate, 343.0);
        p
    }

    #[inline]
    pub(super) fn set_length(&mut self, length_m: f32, sample_rate: f32, c_in_mps: f32) {
        // Total acoustic length from intake valve head to open plenum / bellmouth (matches `tuning.rs`)
        let l_eff = length_m.clamp(0.10, 0.72);
        let c = c_in_mps.clamp(310.0, 440.0);
        let target = (l_eff / c) * sample_rate;
        self.delay_samples = target.clamp(2.0, (INTAKE_RUNNER_RING - 4) as f32);
    }

    #[inline]
    fn read_ring(ring: &[f32; INTAKE_RUNNER_RING], write_idx: usize, delay: f32) -> f32 {
        let d_int = delay.floor() as usize;
        let frac = delay - d_int as f32;
        let i0 = write_idx.wrapping_sub(d_int) & INTAKE_RUNNER_MASK;
        let i1 = i0.wrapping_sub(1) & INTAKE_RUNNER_MASK;
        ring[i0] + frac * (ring[i1] - ring[i0])
    }

    /// Reads the returning acoustic pressure wave arriving at the intake valve port (bar).
    #[inline]
    pub(super) fn read_at_valve(&self) -> f32 {
        Self::read_ring(&self.to_valve, self.write_idx, self.delay_samples)
    }

    /// Advances the 1D intake runner by one sample: pushes `wave_to_plenum` from the intake port,
    /// reflects the wave exiting at the open plenum / bellmouth end with reflection coefficient
    /// `-open_refl` (`0.48` stock airbox → `0.80` open velocity stack).
    #[inline]
    pub(super) fn push_and_advance(&mut self, wave_to_plenum: f32, open_refl: f32) {
        let at_open = Self::read_ring(&self.to_plenum, self.write_idx, self.delay_samples);
        self.lp_open += self.lp_alpha * (at_open - self.lp_open);
        // Open-end pressure-release reflection (`R < 0` inverts suction wave into positive ram wave!)
        let reflected_to_valve = (-open_refl.clamp(0.25, 0.86) * self.lp_open).clamp(-0.55, 0.55);

        self.write_idx = (self.write_idx + 1) & INTAKE_RUNNER_MASK;
        self.to_plenum[self.write_idx] = wave_to_plenum.clamp(-0.55, 0.55);
        self.to_valve[self.write_idx] = reflected_to_valve;
    }

    pub(super) fn clear(&mut self) {
        self.to_plenum.fill(0.0);
        self.to_valve.fill(0.0);
        self.lp_open = 0.0;
    }
}

/// 0D Finite-Volume Thermodynamic Cylinder Chamber.
#[derive(Debug, Clone, Copy)]
pub(super) struct ThermoCylinder {
    pub(super) enabled: bool,
    pub(super) mass: f32,
    /// Trapped fresh air-fuel charge admitted through the intake valve (residual exhaust
    /// gas trapped in clearance volume does NOT re-burn!).
    pub(super) fresh_air: f32,
    pub(super) energy: f32,
    /// Unsteady 1D intake port gas-column momentum velocity (`> 0` into cylinder, `< 0` reversion).
    pub(super) u_in_slug: f32,
    /// Unsteady 1D exhaust port gas-column momentum velocity (`> 0` out of cylinder, `< 0` backflow).
    pub(super) u_ex_slug: f32,
    pub(super) prev_vol: f32,
    pub(super) prev_pressure: f32,
    /// Smoothly band-limited cylinder pressure derivative `dP/dt` (bar/ms) for computing
    /// exact, sample-rate-independent bipolar structural acceleration `d²P/dt²`.
    pub(super) prev_dp_smooth: f32,
    pub(super) prev_theta_deg: f64,
    pub(super) burn_active: bool,
    /// One-shot per-cycle ignition latch (re-armed during intake stroke 360°..580°)
    /// preventing timing-jitter or advance-curve shifts from double-triggering spark!
    pub(super) fired_this_cycle: bool,
    /// One-shot per-cycle latch for diesel common-rail pilot injection (~13° before main).
    pub(super) pilot_fired_this_cycle: bool,
    /// Real Common-Rail pilot combustion charge that physically pre-heats cylinder air before main!
    pub(super) pilot_burn_energy: f32,
    pub(super) pilot_burn_prev_xb: f32,
    pub(super) pilot_burn_start_deg: f64,
    /// Local spray-zone pre-heat temperature lift (K) produced by pilot flame before main injection.
    pub(super) pilot_preheat_k: f32,
    /// Live Arrhenius ignition delay remaining (in crank degrees) before diesel auto-ignition begins.
    pub(super) diesel_delay_rem_deg: f64,
    pub(super) burn_energy_total: f32,
    pub(super) burn_prev_xb: f32,
    pub(super) burn_start_deg: f64,
    pub(super) burn_duration_deg: f64,
    /// Diesel Stage-1 rapid premixed auto-ignition heat release (`0.0` on petrol).
    pub(super) diesel_premix_energy: f32,
    pub(super) diesel_premix_prev_xb: f32,
    pub(super) diesel_premix_dur_deg: f64,
    /// Physical piston-slap TDC thrust-reversal latch (armed on compression, impacts at ~8–12° ATDC).
    pub(super) piston_slap_armed: bool,
    /// Previous intake & exhaust cam lift for exact valve-seating impact detection at IVC/EVC.
    pub(super) prev_l_in: f32,
    pub(super) prev_l_ex: f32,
    pub(super) late_burble_armed: bool,
    pub(super) late_burble_angle: f64,
    pub(super) amp_wander: f32,
    pub(super) timing_wander_deg: f64,
    /// Wankel peripheral-port overlap residual exhaust dilution accumulator (`0..1`):
    /// physically drives idle overlap misfire/recovery ("BRAP-BRAP-BRAP") at closed throttle,
    /// flushing instantaneously to `0.0` as soon as intake pressure rises under load.
    pub(super) rotary_egr: f32,
}

impl ThermoCylinder {
    pub(super) fn new(enabled: bool, initial_theta_deg: f64, cr: f32, lambda: f64) -> Self {
        let (v0, _) = crank_slider_volume(initial_theta_deg, cr, lambda);
        let p0 = 1.0f32;
        let m0 = (p0 * v0).max(0.05);
        let e0 = (p0 * v0) / (GAMMA - 1.0);
        Self {
            enabled,
            mass: m0,
            fresh_air: (m0 * 0.65).max(0.03),
            energy: e0,
            u_in_slug: 0.0,
            u_ex_slug: 0.0,
            prev_vol: v0,
            prev_pressure: p0,
            prev_dp_smooth: 0.0,
            prev_theta_deg: initial_theta_deg,
            burn_active: false,
            fired_this_cycle: !(360.0..690.0).contains(&initial_theta_deg),
            pilot_fired_this_cycle: !(360.0..675.0).contains(&initial_theta_deg),
            pilot_burn_energy: 0.0,
            pilot_burn_prev_xb: 0.0,
            pilot_burn_start_deg: 690.0,
            pilot_preheat_k: 0.0,
            diesel_delay_rem_deg: 0.0,
            burn_energy_total: 0.0,
            burn_prev_xb: 0.0,
            burn_start_deg: 702.0,
            burn_duration_deg: 56.0,
            diesel_premix_energy: 0.0,
            diesel_premix_prev_xb: 0.0,
            diesel_premix_dur_deg: 8.5,
            piston_slap_armed: false,
            prev_l_in: 0.0,
            prev_l_ex: 0.0,
            late_burble_armed: false,
            late_burble_angle: 112.0,
            amp_wander: 0.0,
            timing_wander_deg: 0.0,
            rotary_egr: 0.0,
        }
    }

    #[inline]
    pub(super) fn pressure(&self, vol: f32) -> f32 {
        (((GAMMA - 1.0) * self.energy) / vol.max(0.04)).clamp(0.08, 120.0)
    }

    #[inline]
    pub(super) fn temperature(&self) -> f32 {
        (((GAMMA - 1.0) * self.energy) / self.mass.max(0.01)).clamp(0.4, 18.0)
    }
}

#[derive(Debug, Clone, Copy)]
pub(super) struct CollectorAfterfire {
    elapsed: f32,
    amplitude: f32,
    active: bool,
}

impl CollectorAfterfire {
    pub(super) fn new() -> Self {
        Self {
            elapsed: 0.0,
            amplitude: 0.0,
            active: false,
        }
    }

    #[inline]
    pub(super) fn trigger(&mut self, amp: f32) {
        self.elapsed = 0.0;
        self.amplitude = amp;
        self.active = true;
    }

    #[inline]
    pub(super) fn clear(&mut self) {
        self.elapsed = 0.0;
        self.amplitude = 0.0;
        self.active = false;
    }

    #[inline]
    pub(super) fn step(&mut self, dt: f32, rng: &mut FastRng) -> f32 {
        if !self.active {
            return 0.0;
        }
        let t = self.elapsed;
        let pop_a = 0.00022;
        let pop_d = 0.0018;
        let r = 1.0 - (-t / pop_a).exp();
        let env = r * r * (-t / pop_d).exp() * 1.48;
        let crackle = 1.0 + 0.20 * rng.next_f32_signed();
        self.elapsed += dt;
        if self.elapsed > pop_d * 8.0 {
            self.active = false;
        }
        self.amplitude * env * crackle
    }
}
