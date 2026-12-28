//! 1D acoustic waveguide pipe, Kelly-Lochbaum scattering junctions, exhaust metallurgy,
//! junction turbulence, shell resonators, bend dispersion, and tailpipe exit jet noise.

use crate::engine::FastRng;

/// Virtual microphone placement controlling the acoustic mix between rear tailpipes,
/// intake airbox / ITBs, engine block, and forced-induction compressor / supercharger.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MicPosition {
    /// Standing behind the tailpipes (exhaust-dominant, subtle intake/spool).
    Tailpipe,
    /// Onboard driver cabin blend (balanced exhaust + vivid intake, VTEC, ITB & blower whine).
    CabinBlend,
    /// Open hood / engine bay right over the airbox / ITBs (solo intake, VTEC, BOV & supercharger!).
    EngineBayIntake,
}

/// Nominal midpipe speed of sound in hot exhaust gas (m/s).
pub const BASE_SPEED_OF_SOUND: f32 = 525.0;

/// Pipe delay-line ring buffer size (power of 2; supports > 5 m even at 192 kHz).
const MAX_DELAY_SAMPLES: usize = 2048;
const DELAY_MASK: usize = MAX_DELAY_SAMPLES - 1;

/// Exhaust header runner geometry preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeaderPreset {
    /// 4-1 / N-into-1 Equal-Length tubular collector (clean top-end scavenging & harmonic scream).
    EqualLength,
    /// 4-2-1 / Paired Tri-Y collector (staggered paired primaries + intermediate Y-secondaries
    /// for broader mid-range scavenging torque and crisp twin-harmonic bark).
    TriY,
    /// Unequal-Length (UEL) asymmetric bank crossover (iconic sub-harmonic boxer/V8 rumble).
    UnequalLength,
}

/// Mid-section crossover topology.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrossoverType {
    HPipe,
    XPipe,
    TrueDual,
}

/// Rear dual-chamber baffled expansion silencer (muffler) configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MufflerType {
    StraightPipe,
    Sport,
    Touring,
    /// Dynamic RPM/throttle-actuated butterfly valve: quiet Touring at cruise/idle,
    /// snapping open to raw Straight-Through bypass above ~40% RPM or >60% throttle!
    Valved,
}

/// Exhaust tubing metallurgy — governs wall damping, thermal retention,
/// high-frequency radiation roll-off, and damped tubular shell modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExhaustMaterial {
    MildSteel,
    Stainless304,
    Titanium,
    Inconel,
}

impl ExhaustMaterial {
    #[inline]
    pub const fn wall_loss_gain_scale(self) -> f32 {
        match self {
            ExhaustMaterial::MildSteel => 0.992,
            ExhaustMaterial::Stainless304 => 0.996,
            ExhaustMaterial::Titanium => 0.9985,
            ExhaustMaterial::Inconel => 0.9992,
        }
    }

    #[inline]
    pub const fn wall_lp_scale(self) -> f32 {
        match self {
            ExhaustMaterial::MildSteel => 0.74,
            ExhaustMaterial::Stainless304 => 1.00,
            ExhaustMaterial::Titanium => 1.22,
            ExhaustMaterial::Inconel => 1.34,
        }
    }

    #[inline]
    pub const fn thermal_c_scale(self) -> f32 {
        match self {
            ExhaustMaterial::MildSteel => 0.97,
            ExhaustMaterial::Stainless304 => 1.00,
            ExhaustMaterial::Titanium => 1.03,
            ExhaustMaterial::Inconel => 1.06,
        }
    }

    #[inline]
    pub const fn radiation_lp_hz(self) -> f32 {
        match self {
            ExhaustMaterial::MildSteel => 3_200.0,
            ExhaustMaterial::Stainless304 => 4_200.0,
            ExhaustMaterial::Titanium => 5_400.0,
            ExhaustMaterial::Inconel => 6_600.0,
        }
    }

    #[inline]
    pub const fn shell_modes(self) -> ([f32; 4], [f32; 4], f32) {
        match self {
            ExhaustMaterial::MildSteel => {
                ([310.0, 580.0, 960.0, 1480.0], [2.8, 3.2, 3.5, 3.8], 0.040)
            }
            ExhaustMaterial::Stainless304 => {
                ([480.0, 890.0, 1480.0, 2250.0], [3.5, 4.0, 4.4, 4.8], 0.055)
            }
            ExhaustMaterial::Titanium => {
                ([720.0, 1320.0, 2120.0, 3150.0], [4.2, 4.8, 5.2, 5.6], 0.072)
            }
            ExhaustMaterial::Inconel => {
                ([880.0, 1620.0, 2550.0, 3700.0], [4.8, 5.4, 6.0, 6.2], 0.082)
            }
        }
    }
}

#[inline]
pub fn pipe_area_mm(diameter_mm: f32) -> f32 {
    let r = (diameter_mm * 0.001) * 0.5;
    std::f32::consts::PI * r * r
}

/// Lossless N-way Kelly-Lochbaum acoustic pressure scattering junction.
/// Exact acoustic power conservation: `sum(A_i * p_out[i]^2) == sum(A_i * p_in[i]^2)`.
#[inline]
pub fn scatter_n<const N: usize>(areas: [f32; N], p_in: [f32; N]) -> [f32; N] {
    let mut sum_area = 0.0f32;
    let mut sum_weighted = 0.0f32;
    for i in 0..N {
        sum_area += areas[i];
        sum_weighted += areas[i] * p_in[i];
    }
    if sum_area <= 1e-12 {
        return [0.0; N];
    }
    let p_j = 2.0 * sum_weighted / sum_area;
    let mut p_out = [0.0f32; N];
    for i in 0..N {
        p_out[i] = p_j - p_in[i];
    }
    p_out
}

/// Divided twin-scroll volute: each scroll scatters against its own half of the downpipe.
/// Returns the waves reflected back up each secondary and the wave each half sends downstream
/// (merge those with [`merge_volute_halves`]).
#[inline]
pub(super) fn scatter_divided_volute(
    sec_areas: [f32; 2],
    mid_area: f32,
    sec_fwd: [f32; 2],
    mid_bwd: f32,
) -> ([f32; 2], [f32; 2]) {
    let half = mid_area * 0.5;
    // Splitting an area divides volume flow, not pressure: both halves see the full `mid_bwd`
    let out0 = scatter_n([sec_areas[0], half], [sec_fwd[0], mid_bwd]);
    let out1 = scatter_n([sec_areas[1], half], [sec_fwd[1], mid_bwd]);
    // 92% isolated scroll reflection + 8% tongue cross-coupling
    let reflected = [
        0.92 * out0[0] + 0.08 * out1[0],
        0.92 * out1[0] + 0.08 * out0[0],
    ];
    (reflected, [out0[1], out1[1]])
}

/// Area-weighted merge of two equal half-volutes into the full downpipe (never gains power).
#[inline]
pub(super) fn merge_volute_halves(halves: [f32; 2]) -> f32 {
    0.5 * (halves[0] + halves[1])
}

#[inline]
pub(super) fn passive_soft_ceiling(p: f32, drive: f32) -> f32 {
    if drive <= 1e-4 {
        return p;
    }
    let d = if p >= 0.0 { drive * 1.08 } else { drive * 0.92 };
    (p * d).tanh() / d
}

/// Bidirectional 1D acoustic waveguide pipe segment with convective flow (`c ± u`),
/// turbulent eddy phase dispersion, calibrated Burgers' shock steepening, and wall damping.
pub struct WaveguidePipe {
    fwd_buf: Box<[f32]>,
    bwd_buf: Box<[f32]>,
    write_idx: usize,
    fwd_delay_samples: f32,
    pub(super) target_fwd_delay: f32,
    bwd_delay_samples: f32,
    pub(super) target_bwd_delay: f32,
    area: f32,
    target_area: f32,
    /// Load scaling of the finite-amplitude wave-speed shift, refreshed each step.
    shock_scale: f32,
    steepen_gain: f32,
    /// Steepening shift (samples) per unit pressure and gain, per sample of pipe delay.
    steepen_per_delay: f32,
    max_steepen_shift: f32,
    /// 2-pole ultra-smooth turbulent eddy delay fluctuation (zero wideband FM zipper static).
    eddy_stage1: f32,
    eddy_jitter: f32,
    eddy_alpha: f32,
    /// RMS-calibrated drive (`eddy_scale` in samples, times the low-pass noise make-up).
    eddy_drive_gain: f32,
    fwd_loss_state: f32,
    bwd_loss_state: f32,
    base_loss_lp_hz: f32,
    base_loss_gain: f32,
    loss_alpha: f32,
    loss_gain: f32,
}

impl WaveguidePipe {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        length_m: f32,
        diameter_mm: f32,
        sample_rate: f32,
        speed_of_sound: f32,
        loss_gain: f32,
        loss_lp_hz: f32,
        steepen_gain: f32,
        eddy_scale: f32,
    ) -> Self {
        let delay = Self::length_to_samples(length_m, sample_rate, speed_of_sound);
        let loss_alpha = Self::cutoff_to_alpha(loss_lp_hz, sample_rate);
        // 2-pole 28 Hz eddy filter eliminates high-frequency FM/zipper static completely
        let eddy_alpha = Self::cutoff_to_alpha(28.0, sample_rate);
        let area = pipe_area_mm(diameter_mm);
        Self {
            fwd_buf: vec![0.0; MAX_DELAY_SAMPLES].into_boxed_slice(),
            bwd_buf: vec![0.0; MAX_DELAY_SAMPLES].into_boxed_slice(),
            write_idx: 0,
            fwd_delay_samples: delay,
            target_fwd_delay: delay,
            bwd_delay_samples: delay,
            target_bwd_delay: delay,
            area,
            target_area: area,
            shock_scale: 0.72,
            steepen_gain,
            // Gains are calibrated as a shift of 1 sample at 96 kHz per 1 ms of travel
            steepen_per_delay: 1.0 / 96.0,
            max_steepen_shift: 2.2 * sample_rate / 96_000.0,
            eddy_stage1: 0.0,
            eddy_jitter: 0.0,
            eddy_alpha,
            eddy_drive_gain: eddy_scale * Self::noise_makeup(eddy_alpha, 2),
            fwd_loss_state: 0.0,
            bwd_loss_state: 0.0,
            base_loss_lp_hz: loss_lp_hz,
            base_loss_gain: loss_gain.clamp(0.80, 0.9995),
            loss_alpha,
            loss_gain: loss_gain.clamp(0.80, 0.9995),
        }
    }

    #[inline]
    pub(super) fn length_to_samples(length_m: f32, sample_rate: f32, wave_speed: f32) -> f32 {
        let raw = (length_m.max(0.03) / wave_speed.max(220.0)) * sample_rate;
        raw.clamp(3.0, (MAX_DELAY_SAMPLES - 8) as f32)
    }

    #[inline]
    pub fn cutoff_to_alpha(cutoff_hz: f32, sample_rate: f32) -> f32 {
        let sr = sample_rate.max(8_000.0);
        let omega = 2.0 * std::f32::consts::PI * cutoff_hz.clamp(15.0, sr * 0.45) / sr;
        (1.0 - (-omega).exp()).clamp(0.0005, 1.0)
    }

    /// Gain restoring white noise to its input RMS after `poles` cascaded one-pole low-passes.
    pub fn noise_makeup(alpha: f32, poles: u32) -> f32 {
        let a = alpha as f64;
        let r2 = (1.0 - a) * (1.0 - a);
        let power = if poles == 1 {
            a * a / (1.0 - r2)
        } else {
            a.powi(4) * (1.0 + r2) / (1.0 - r2).powi(3)
        };
        (1.0 / power.sqrt()) as f32
    }

    #[inline]
    pub fn area(&self) -> f32 {
        self.area
    }

    #[inline]
    pub fn set_target_diameter_mm(&mut self, diameter_mm: f32) {
        self.target_area = pipe_area_mm(diameter_mm);
    }

    #[inline]
    pub fn set_target_convective_length(
        &mut self,
        length_m: f32,
        sample_rate: f32,
        speed_of_sound: f32,
        flow_vel_mps: f32,
    ) {
        let c = speed_of_sound.max(300.0);
        let u = flow_vel_mps.clamp(0.0, c * 0.35);
        self.target_fwd_delay = Self::length_to_samples(length_m, sample_rate, c + u);
        self.target_bwd_delay = Self::length_to_samples(length_m, sample_rate, c - u);
    }

    #[inline]
    pub fn set_wall_damping(&mut self, sample_rate: f32, gain_mult: f32, lp_scale: f32) {
        self.loss_gain = (self.base_loss_gain * gain_mult).clamp(0.75, 0.9992);
        self.loss_alpha = Self::cutoff_to_alpha(self.base_loss_lp_hz * lp_scale, sample_rate);
    }

    #[inline]
    pub fn set_steepen_gain(&mut self, gain: f32) {
        self.steepen_gain = gain.clamp(0.0, 1.45);
    }

    /// Strictly passive 4-point Catmull-Rom cubic fractional-delay interpolation (`|H(w)| <= 1.0`).
    /// Eliminates linear-interpolation HF comb-damping shimmer as exhaust heat and gas velocity vary!
    #[inline]
    pub(super) fn read_fractional(buf: &[f32], write_idx: usize, delay: f32) -> f32 {
        let d = if delay.is_finite() {
            delay.clamp(3.0, (MAX_DELAY_SAMPLES - 6) as f32)
        } else {
            3.0
        };
        let int_delay = d.floor() as usize;
        let t = d - (int_delay as f32);
        let ym1 = buf[write_idx.wrapping_sub(int_delay.wrapping_sub(1)) & DELAY_MASK];
        let y0 = buf[write_idx.wrapping_sub(int_delay) & DELAY_MASK];
        let y1 = buf[write_idx.wrapping_sub(int_delay + 1) & DELAY_MASK];
        let y2 = buf[write_idx.wrapping_sub(int_delay + 2) & DELAY_MASK];
        let c0 = y0;
        let c1 = 0.5 * (y1 - ym1);
        let c2 = ym1 - 2.5 * y0 + 2.0 * y1 - 0.5 * y2;
        let c3 = 0.5 * (y2 - ym1) + 1.5 * (y0 - y1);
        ((c3 * t + c2) * t + c1) * t + c0
    }

    /// Zero-phase triangular average around `delay`: the local pressure without the
    /// sample-to-sample turbulence noise, which must not modulate the wave speed.
    #[inline]
    fn read_smoothed(buf: &[f32], write_idx: usize, delay: f32) -> f32 {
        const TRI: [f32; 5] = [1.0 / 9.0, 2.0 / 9.0, 3.0 / 9.0, 2.0 / 9.0, 1.0 / 9.0];
        let d = if delay.is_finite() {
            delay.clamp(3.0, (MAX_DELAY_SAMPLES - 6) as f32)
        } else {
            3.0
        };
        let int_delay = d.floor() as usize;
        let t = d - int_delay as f32;
        let mut acc = 0.0f32;
        for (i, &w) in TRI.iter().enumerate() {
            let idx = write_idx.wrapping_sub(int_delay.wrapping_sub(2).wrapping_add(i));
            let near = buf[idx & DELAY_MASK];
            let far = buf[idx.wrapping_sub(1) & DELAY_MASK];
            acc += w * (near + t * (far - near));
        }
        acc
    }

    #[inline]
    pub fn read_fwd(&self) -> f32 {
        let delay = self.fwd_delay_samples + self.eddy_jitter;
        // Burgers' steepening: high-pressure parts of a wave travel faster, so the arrival time
        // of each sample shifts with ITS OWN pressure, in proportion to the distance travelled.
        let shock_delta = if self.steepen_gain > 0.0 {
            let p = Self::read_smoothed(&self.fwd_buf, self.write_idx, delay).clamp(-2.5, 2.5);
            let shift = p
                * self.shock_scale
                * self.steepen_gain
                * self.fwd_delay_samples
                * self.steepen_per_delay;
            shift.clamp(-self.max_steepen_shift, self.max_steepen_shift)
        } else {
            0.0
        };
        let mod_delay = (delay - shock_delta).clamp(2.0, (MAX_DELAY_SAMPLES - 4) as f32);
        Self::read_fractional(&self.fwd_buf, self.write_idx, mod_delay)
    }

    #[inline]
    pub fn read_bwd(&self) -> f32 {
        let mod_delay = (self.bwd_delay_samples - 0.5 * self.eddy_jitter)
            .clamp(2.0, (MAX_DELAY_SAMPLES - 4) as f32);
        Self::read_fractional(&self.bwd_buf, self.write_idx, mod_delay)
    }

    #[inline]
    pub fn push_and_advance(
        &mut self,
        fwd_in: f32,
        bwd_in: f32,
        smooth_coeff: f32,
        flow_norm: f32,
        rng: &mut FastRng,
    ) {
        self.fwd_delay_samples += (self.target_fwd_delay - self.fwd_delay_samples) * smooth_coeff;
        self.bwd_delay_samples += (self.target_bwd_delay - self.bwd_delay_samples) * smooth_coeff;
        self.area += (self.target_area - self.area) * smooth_coeff;

        if self.eddy_drive_gain > 0.0 && flow_norm > 0.20 {
            let eddy_drive = ((flow_norm - 0.20) * 1.0).clamp(0.0, 1.0);
            let target_eddy =
                rng.next_f32_signed() * self.eddy_drive_gain * eddy_drive * eddy_drive;
            self.eddy_stage1 += (target_eddy - self.eddy_stage1) * self.eddy_alpha;
            self.eddy_jitter += (self.eddy_stage1 - self.eddy_jitter) * self.eddy_alpha;
        } else {
            self.eddy_stage1 *= 0.99;
            self.eddy_jitter *= 0.99;
        }

        // Load-scaled Burgers' steepening: round & warm at idle, sharper fronts at high-flow WOT
        self.shock_scale = 0.72 + 0.68 * flow_norm.clamp(0.0, 1.25);

        self.fwd_loss_state += self.loss_alpha * (fwd_in - self.fwd_loss_state);
        self.bwd_loss_state += self.loss_alpha * (bwd_in - self.bwd_loss_state);

        let w = self.write_idx;
        self.fwd_buf[w] = self.fwd_loss_state * self.loss_gain;
        self.bwd_buf[w] = self.bwd_loss_state * self.loss_gain;

        self.write_idx = (w + 1) & DELAY_MASK;
    }

    pub fn clear(&mut self) {
        self.fwd_buf.fill(0.0);
        self.bwd_buf.fill(0.0);
        self.fwd_loss_state = 0.0;
        self.bwd_loss_state = 0.0;
        self.eddy_stage1 = 0.0;
        self.eddy_jitter = 0.0;
    }
}

/// Internal flow-separation turbulence generator injected INSIDE pipe junctions
/// (2-pole warm LP so it reads as deep gravelly snarl, never high-frequency static).
pub(super) struct JunctionTurbulence {
    lp1: f32,
    lp2: f32,
    hp_prev_in: f32,
    hp_prev_out: f32,
    lp_alpha: f32,
    hp_r: f32,
}

impl JunctionTurbulence {
    pub(super) fn new(sample_rate: f32, hp_hz: f32, lp_hz: f32) -> Self {
        Self {
            lp1: 0.0,
            lp2: 0.0,
            hp_prev_in: 0.0,
            hp_prev_out: 0.0,
            lp_alpha: WaveguidePipe::cutoff_to_alpha(lp_hz, sample_rate),
            hp_r: (-2.0 * std::f32::consts::PI * hp_hz / sample_rate).exp(),
        }
    }

    #[inline]
    pub(super) fn step(
        &mut self,
        acoustic_vel: f32,
        flow_norm: f32,
        gain: f32,
        rng: &mut FastRng,
    ) -> f32 {
        if flow_norm <= 1e-4 {
            return 0.0;
        }
        let u_excess = (acoustic_vel.abs() - 0.10).clamp(0.0, 2.0);
        let raw = if u_excess > 1e-4 {
            let intensity = (u_excess * u_excess * (0.35 + 0.65 * flow_norm.min(1.0))).min(1.0);
            rng.next_f32_signed() * intensity * gain
        } else {
            0.0
        };
        self.lp1 += self.lp_alpha * (raw - self.lp1);
        self.lp2 += self.lp_alpha * (self.lp1 - self.lp2);
        let hp = self.hp_r * (self.hp_prev_out + self.lp2 - self.hp_prev_in);
        self.hp_prev_in = self.lp2;
        self.hp_prev_out = hp;
        hp
    }

    pub(super) fn reset(&mut self) {
        self.lp1 = 0.0;
        self.lp2 = 0.0;
        self.hp_prev_in = 0.0;
        self.hp_prev_out = 0.0;
    }
}

/// Passive 4-mode damped tubular pipe-wall structural resonator bank.
pub(super) struct ShellResonatorBank {
    sample_rate: f32,
    hp_prev_in: f32,
    hp_prev_out: f32,
    hp_r: f32,
    lp_state: f32,
    lp_alpha: f32,
    ic1: [f32; 4],
    ic2: [f32; 4],
    k: [f32; 4],
    a1: [f32; 4],
    a2: [f32; 4],
    a3: [f32; 4],
    gain: f32,
}

impl ShellResonatorBank {
    pub(super) fn new(sample_rate: f32, material: ExhaustMaterial) -> Self {
        let mut bank = Self {
            sample_rate,
            hp_prev_in: 0.0,
            hp_prev_out: 0.0,
            hp_r: (-2.0 * std::f32::consts::PI * 220.0 / sample_rate).exp(),
            lp_state: 0.0,
            lp_alpha: WaveguidePipe::cutoff_to_alpha(3200.0, sample_rate),
            ic1: [0.0; 4],
            ic2: [0.0; 4],
            k: [0.0; 4],
            a1: [0.0; 4],
            a2: [0.0; 4],
            a3: [0.0; 4],
            gain: 0.064,
        };
        bank.configure(material);
        bank
    }

    pub(super) fn configure(&mut self, material: ExhaustMaterial) {
        let (freqs, qs, gain) = material.shell_modes();
        self.gain = gain;
        for m in 0..4 {
            let f = freqs[m].clamp(150.0, self.sample_rate * 0.40);
            let q = qs[m].clamp(2.0, 14.0);
            let g = (std::f32::consts::PI * f / self.sample_rate).tan();
            let k = 1.0 / q;
            let a1 = 1.0 / (1.0 + g * (g + k));
            let a2 = g * a1;
            let a3 = g * a2;
            self.k[m] = k;
            self.a1[m] = a1;
            self.a2[m] = a2;
            self.a3[m] = a3;
        }
    }

    #[inline]
    pub(super) fn step(&mut self, internal_pressure: f32) -> f32 {
        let hp = self.hp_r * (self.hp_prev_out + internal_pressure - self.hp_prev_in);
        self.hp_prev_in = internal_pressure;
        self.hp_prev_out = hp;
        self.lp_state += self.lp_alpha * (hp - self.lp_state);
        let exc = self.lp_state;

        let mut sum = 0.0f32;
        const MODE_WEIGHTS: [f32; 4] = [0.46, 0.32, 0.15, 0.07];
        for (m, &w) in MODE_WEIGHTS.iter().enumerate() {
            let v3 = exc - self.ic2[m];
            let v1 = self.a1[m] * self.ic1[m] + self.a2[m] * v3;
            let v2 = self.ic2[m] + self.a2[m] * self.ic1[m] + self.a3[m] * v3;
            self.ic1[m] = 2.0 * v1 - self.ic1[m];
            self.ic2[m] = 2.0 * v2 - self.ic2[m];
            sum += (v1 * self.k[m]) * w;
        }
        sum * self.gain
    }

    pub(super) fn reset(&mut self) {
        self.hp_prev_in = 0.0;
        self.hp_prev_out = 0.0;
        self.lp_state = 0.0;
        self.ic1 = [0.0; 4];
        self.ic2 = [0.0; 4];
    }
}

/// Lossless 2-stage 1st-order all-pass phase dispersion filter (`|H(e^{jw})| == 1.0`).
/// Models frequency-dependent phase velocity dispersion through mandrel-bent pipes
/// and oval muffler casings, smoothing harsh phase-locked impulse-train sharpness.
pub(super) struct AllPassDispersion {
    a1: f32,
    a2: f32,
    x1_prev: f32,
    y1_prev: f32,
    x2_prev: f32,
    y2_prev: f32,
}

impl AllPassDispersion {
    pub(super) fn new(a1: f32, a2: f32) -> Self {
        Self {
            a1: a1.clamp(-0.85, 0.85),
            a2: a2.clamp(-0.85, 0.85),
            x1_prev: 0.0,
            y1_prev: 0.0,
            x2_prev: 0.0,
            y2_prev: 0.0,
        }
    }

    #[inline]
    pub(super) fn process(&mut self, x: f32) -> f32 {
        let y1 = self.a1 * (x - self.y1_prev) + self.x1_prev;
        self.x1_prev = x;
        self.y1_prev = y1;

        let y2 = self.a2 * (y1 - self.y2_prev) + self.x2_prev;
        self.x2_prev = y1;
        self.y2_prev = y2;
        y2
    }

    pub(super) fn reset(&mut self) {
        self.x1_prev = 0.0;
        self.y1_prev = 0.0;
        self.x2_prev = 0.0;
        self.y2_prev = 0.0;
    }
}

/// Flow-coupled tailpipe exit Lighthill turbulent jet rush (2-pole warm LP,
/// strictly bounded so WOT high RPM sounds like rushing air, never bright static).
pub(super) struct TailpipeJetNoise {
    sample_rate: f32,
    lp1: f32,
    lp2: f32,
    hp_state: f32,
    hp_prev_in: f32,
}

impl TailpipeJetNoise {
    pub(super) fn new(sample_rate: f32) -> Self {
        Self {
            sample_rate,
            lp1: 0.0,
            lp2: 0.0,
            hp_state: 0.0,
            hp_prev_in: 0.0,
        }
    }

    #[inline]
    pub(super) fn step(
        &mut self,
        bulk_vel_mps: f32,
        acoustic_vel_proxy: f32,
        rng: &mut FastRng,
    ) -> f32 {
        let outflow_pulse = acoustic_vel_proxy.clamp(0.0, 2.0);
        let v_inst = (bulk_vel_mps + outflow_pulse * 22.0 - 24.0).max(0.0);
        let raw = if v_inst > 1.0 {
            let v_norm = (v_inst / 135.0).clamp(0.0, 1.0);
            let pulse_gate = 0.12 + 0.88 * (outflow_pulse * 0.95).clamp(0.0, 1.0);
            let energy = 0.085 * v_norm * v_norm * pulse_gate;
            rng.next_f32_signed() * energy
        } else {
            0.0
        };

        let f_st = (3.0 * (v_inst + 24.0)).clamp(160.0, 950.0);
        let lp_cut = (f_st * 1.85).clamp(420.0, 1_850.0);
        let hp_cut = (f_st * 0.45).clamp(95.0, 420.0);

        let lp_alpha = WaveguidePipe::cutoff_to_alpha(lp_cut, self.sample_rate);
        let hp_r = (-2.0 * std::f32::consts::PI * hp_cut / self.sample_rate).exp();

        self.lp1 += lp_alpha * (raw - self.lp1);
        self.lp2 += lp_alpha * (self.lp1 - self.lp2);
        let bp = hp_r * (self.hp_state + self.lp2 - self.hp_prev_in);
        self.hp_prev_in = self.lp2;
        self.hp_state = bp;

        bp
    }

    pub(super) fn reset(&mut self) {
        self.lp1 = 0.0;
        self.lp2 = 0.0;
        self.hp_state = 0.0;
        self.hp_prev_in = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eddy_delay_jitter_reaches_its_configured_depth() {
        for fs in [96_000.0f32, 132_300.0] {
            let scale = 0.30;
            let mut p = WaveguidePipe::new(0.5, 50.0, fs, 525.0, 0.98, 16_000.0, 0.0, scale);
            let mut rng = FastRng::new(3);
            let (mut sum_sq, n) = (0.0f64, 400_000);
            for _ in 0..n {
                p.push_and_advance(0.0, 0.0, 0.0, 1.2, &mut rng);
                sum_sq += (p.eddy_jitter as f64).powi(2);
            }
            let rms = (sum_sq / n as f64).sqrt() as f32;
            // Uniform [-1, 1] noise has RMS 1/sqrt(3)
            let want = scale / 3.0f32.sqrt();
            assert!(
                (rms / want - 1.0).abs() < 0.3,
                "rms {rms}, want {want} at {fs} Hz"
            );
        }
    }
}
