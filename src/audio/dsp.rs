//! Real-time DSP building blocks: oversampled Blackman-sinc FIR decimator, DC blocker,
//! acoustic environment reflections (tarmac / Hadamard FDN dyno bay), mic punch,
//! soft-clipping speaker limiter, and roadside Doppler fly-by processor.

use super::params::EnvironmentPreset;

/// Computes the integer oversampling factor so the waveguide physics step always
/// runs at >= 96 kHz (typically 2x at 48 kHz = 96 kHz, 3x at 44.1 kHz = 132.3 kHz).
pub fn compute_oversample_factor(output_sample_rate: u32) -> usize {
    if output_sample_rate >= 96_000 {
        1
    } else {
        let factor = (96_000 + output_sample_rate - 1) / output_sample_rate.max(8_000);
        (factor as usize).clamp(2, 4)
    }
}

/// Linear-phase Blackman-windowed sinc FIR decimation filter (zero allocation).
/// Length scales with the oversampling factor (`32 * os + 1` taps) so the transition band
/// is equally narrow relative to the output rate at 2x, 3x and 4x.
const FIR_TAPS_PER_FACTOR: usize = 32;
const FIR_MAX_FACTOR: usize = 4;
const FIR_MAX_TAPS: usize = FIR_TAPS_PER_FACTOR * FIR_MAX_FACTOR + 1;
const FIR_BUF_SIZE: usize = 256;
const FIR_BUF_MASK: usize = FIR_BUF_SIZE - 1;

pub struct DecimationFir {
    coeffs: [f32; FIR_MAX_TAPS],
    taps: usize,
    buf: [f32; FIR_BUF_SIZE],
    write_idx: usize,
    bypass: bool,
}

impl DecimationFir {
    pub fn new(os_factor: usize) -> Self {
        if os_factor <= 1 {
            return Self {
                coeffs: [0.0; FIR_MAX_TAPS],
                taps: 0,
                buf: [0.0; FIR_BUF_SIZE],
                write_idx: 0,
                bypass: true,
            };
        }

        let taps = FIR_TAPS_PER_FACTOR * os_factor.min(FIR_MAX_FACTOR) + 1;
        let fc = 0.45 / (os_factor as f64);
        let mid = (taps - 1) as f64 * 0.5;
        let mut coeffs = [0.0f32; FIR_MAX_TAPS];
        let mut sum = 0.0f64;

        for (i, coeff) in coeffs.iter_mut().take(taps).enumerate() {
            let n = i as f64 - mid;
            let sinc = if n.abs() < 1e-12 {
                2.0 * fc
            } else {
                let x = 2.0 * std::f64::consts::PI * fc * n;
                x.sin() / (std::f64::consts::PI * n)
            };
            let w_arg = 2.0 * std::f64::consts::PI * (i as f64) / ((taps - 1) as f64);
            let window = 0.42 - 0.5 * w_arg.cos() + 0.08 * (2.0 * w_arg).cos();
            let c = sinc * window;
            *coeff = c as f32;
            sum += c;
        }

        let inv_sum = (1.0 / sum) as f32;
        for c in &mut coeffs {
            *c *= inv_sum;
        }

        Self {
            coeffs,
            taps,
            buf: [0.0; FIR_BUF_SIZE],
            write_idx: 0,
            bypass: false,
        }
    }

    #[inline]
    pub fn push(&mut self, sample: f32) {
        self.buf[self.write_idx] = sample;
        self.write_idx = (self.write_idx + 1) & FIR_BUF_MASK;
    }

    #[inline]
    pub fn evaluate(&self) -> f32 {
        if self.bypass {
            return self.buf[self.write_idx.wrapping_sub(1) & FIR_BUF_MASK];
        }
        let mut acc = 0.0f32;
        let newest = self.write_idx.wrapping_sub(1);
        for (i, &c) in self.coeffs[..self.taps].iter().enumerate() {
            acc += self.buf[newest.wrapping_sub(i) & FIR_BUF_MASK] * c;
        }
        acc
    }

    pub fn clear(&mut self) {
        self.buf.fill(0.0);
    }
}

/// First-order DC blocker filter (`y[n] = x[n] - x[n-1] + R * y[n-1]`).
#[derive(Debug, Clone, Copy)]
pub struct DcBlocker {
    r: f32,
    prev_in: f32,
    prev_out: f32,
}

impl DcBlocker {
    pub fn new(sample_rate: f32, cutoff_hz: f32) -> Self {
        let r = (-2.0 * std::f32::consts::PI * cutoff_hz / sample_rate.max(1.0))
            .exp()
            .clamp(0.90, 0.9995);
        Self {
            r,
            prev_in: 0.0,
            prev_out: 0.0,
        }
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let y = x - self.prev_in + self.r * self.prev_out;
        self.prev_in = x;
        self.prev_out = y;
        y
    }

    pub fn clear(&mut self) {
        self.prev_in = 0.0;
        self.prev_out = 0.0;
    }
}

/// Physical ground-plane reflection + orthogonal 4-line Hadamard FDN acoustic space
/// (zero allocations on audio thread, strictly passive/stable).
///
/// Holds the longest (34.7 ms) reverb line at 192 kHz.
const ENV_BUF_SIZE: usize = 8192;
const ENV_BUF_MASK: usize = ENV_BUF_SIZE - 1;

pub(super) struct AcousticEnvironment {
    preset: EnvironmentPreset,
    /// Early reflection delay buffers (Left & Right), heap-allocated once at startup.
    early_l: Box<[f32]>,
    early_r: Box<[f32]>,
    early_idx: usize,
    /// Asphalt / diffuser / bumper / undertray micro-reflection tap delays in samples.
    tap_ground: usize,
    tap_diffuser: usize,
    tap_bumper: usize,
    tap_undertray: usize,
    tap_curb_l: usize,
    tap_curb_r: usize,
    /// Asphalt surface HF absorption low-pass states.
    asphalt_lp_l: f32,
    asphalt_lp_r: f32,
    asphalt_alpha: f32,

    /// 4-channel Hadamard Feedback Delay Network for Dyno Bay / Garage concrete acoustics.
    fdn_bufs: [Box<[f32]>; 4],
    fdn_idx: [usize; 4],
    fdn_delays: [usize; 4],
    fdn_lp: [f32; 4],
    fdn_lp_alpha: f32,

    /// Smoothed wet gains for click-free preset transitions.
    ground_mix: f32,
    fdn_mix: f32,
    smooth_coeff: f32,
}

impl AcousticEnvironment {
    pub(super) fn new(sample_rate: f32, preset: EnvironmentPreset) -> Self {
        let ms = |t_ms: f32| -> usize {
            ((t_ms * 0.001 * sample_rate).round() as usize).clamp(4, ENV_BUF_SIZE - 8)
        };
        let asphalt_alpha =
            (1.0 - (-2.0 * std::f32::consts::PI * 5_800.0 / sample_rate).exp()).clamp(0.05, 1.0);
        let fdn_lp_alpha =
            (1.0 - (-2.0 * std::f32::consts::PI * 3_400.0 / sample_rate).exp()).clamp(0.05, 1.0);
        let smooth_coeff = (1.0 - (-1.0 / (0.030 * sample_rate)).exp()).clamp(1e-4, 0.25);

        let (g_mix, f_mix) = Self::target_mixes(preset);

        Self {
            preset,
            early_l: vec![0.0; ENV_BUF_SIZE].into_boxed_slice(),
            early_r: vec![0.0; ENV_BUF_SIZE].into_boxed_slice(),
            early_idx: 0,
            tap_ground: ms(0.76),    // ~0.26 m tarmac ground-plane reflection
            tap_diffuser: ms(1.34),  // rear valance / diffuser cavity bounce
            tap_bumper: ms(2.18),    // bumper lip micro-diffraction
            tap_undertray: ms(3.42), // spare-wheel well / undertray bounce
            tap_curb_l: ms(13.4),    // subtle outdoor diffuse scatter
            tap_curb_r: ms(19.2),
            asphalt_lp_l: 0.0,
            asphalt_lp_r: 0.0,
            asphalt_alpha,
            fdn_bufs: std::array::from_fn(|_| vec![0.0; ENV_BUF_SIZE].into_boxed_slice()),
            fdn_idx: [0; 4],
            // Mutually prime concrete dyno-bay path lengths (~3.8 m to 11.8 m)
            fdn_delays: [ms(11.3), ms(17.9), ms(25.1), ms(34.7)],
            fdn_lp: [0.0; 4],
            fdn_lp_alpha,
            ground_mix: g_mix,
            fdn_mix: f_mix,
            smooth_coeff,
        }
    }

    #[inline]
    pub(super) fn target_mixes(preset: EnvironmentPreset) -> (f32, f32) {
        match preset {
            EnvironmentPreset::DryMic => (0.0, 0.0),
            EnvironmentPreset::TarmacOutdoor => (1.0, 0.0),
            EnvironmentPreset::DynoBay => (1.0, 1.0),
        }
    }

    #[inline]
    pub(super) fn set_preset(&mut self, preset: EnvironmentPreset) {
        self.preset = preset;
    }

    #[inline]
    pub(super) fn process(&mut self, in_l: f32, in_r: f32) -> (f32, f32) {
        let (tg, tf) = Self::target_mixes(self.preset);
        self.ground_mix += (tg - self.ground_mix) * self.smooth_coeff;
        self.fdn_mix += (tf - self.fdn_mix) * self.smooth_coeff;

        // Write current dry signal into early-reflection ring buffer
        let w = self.early_idx;
        self.early_l[w] = in_l;
        self.early_r[w] = in_r;

        let g_l = self.early_l[w.wrapping_sub(self.tap_ground) & ENV_BUF_MASK];
        let g_r = self.early_r[w.wrapping_sub(self.tap_ground) & ENV_BUF_MASK];
        let d_l = self.early_l[w.wrapping_sub(self.tap_diffuser) & ENV_BUF_MASK];
        let d_r = self.early_r[w.wrapping_sub(self.tap_diffuser) & ENV_BUF_MASK];
        let b_l = self.early_l[w.wrapping_sub(self.tap_bumper) & ENV_BUF_MASK];
        let b_r = self.early_r[w.wrapping_sub(self.tap_bumper) & ENV_BUF_MASK];
        let u_l = self.early_l[w.wrapping_sub(self.tap_undertray) & ENV_BUF_MASK];
        let u_r = self.early_r[w.wrapping_sub(self.tap_undertray) & ENV_BUF_MASK];
        let c_l = self.early_l[w.wrapping_sub(self.tap_curb_l) & ENV_BUF_MASK];
        let c_r = self.early_r[w.wrapping_sub(self.tap_curb_r) & ENV_BUF_MASK];
        self.early_idx = (w + 1) & ENV_BUF_MASK;

        // Dense rear-valance, diffuser, bumper & asphalt micro-scattering cluster
        let refl_raw_l = 0.36 * g_l + 0.16 * d_l - 0.10 * b_r + 0.11 * u_l + 0.06 * c_r;
        let refl_raw_r = 0.36 * g_r + 0.16 * d_r - 0.10 * b_l + 0.11 * u_r + 0.06 * c_l;
        self.asphalt_lp_l += self.asphalt_alpha * (refl_raw_l - self.asphalt_lp_l);
        self.asphalt_lp_r += self.asphalt_alpha * (refl_raw_r - self.asphalt_lp_r);

        // Orthogonal 4-line Hadamard FDN (unconditionally passive: feedback = 0.56 < 1.0)
        for i in 0..4 {
            let r_idx = self.fdn_idx[i].wrapping_sub(self.fdn_delays[i]) & ENV_BUF_MASK;
            let raw = self.fdn_bufs[i][r_idx];
            self.fdn_lp[i] += self.fdn_lp_alpha * (raw - self.fdn_lp[i]);
        }
        let d = self.fdn_lp;

        // Unitary 4x4 Hadamard matrix H4 / 2 (preserves L2 norm exactly)
        const FB: f32 = 0.56;
        let h0 = 0.5 * (d[0] + d[1] + d[2] + d[3]);
        let h1 = 0.5 * (d[0] - d[1] + d[2] - d[3]);
        let h2 = 0.5 * (d[0] + d[1] - d[2] - d[3]);
        let h3 = 0.5 * (d[0] - d[1] - d[2] + d[3]);

        let mono_in = 0.5 * (in_l + in_r);
        let fdn_in = [
            in_l * 0.5 + h0 * FB,
            in_r * 0.5 + h1 * FB,
            mono_in * 0.5 + h2 * FB,
            (in_l - in_r) * 0.35 + h3 * FB,
        ];
        for (i, &val) in fdn_in.iter().enumerate() {
            let idx = self.fdn_idx[i];
            self.fdn_bufs[i][idx] = val;
            self.fdn_idx[i] = (idx + 1) & ENV_BUF_MASK;
        }

        let dyno_l = 0.24 * (d[0] + d[2] - 0.5 * d[3]);
        let dyno_r = 0.24 * (d[1] + d[2] + 0.5 * d[3]);

        // Normalize composite direct + reflections gently so loudness stays consistent across spaces
        let direct_scale = 1.0 - 0.16 * self.ground_mix - 0.08 * self.fdn_mix;
        let out_l =
            direct_scale * in_l + self.ground_mix * self.asphalt_lp_l + self.fdn_mix * dyno_l;
        let out_r =
            direct_scale * in_r + self.ground_mix * self.asphalt_lp_r + self.fdn_mix * dyno_r;
        (out_l, out_r)
    }

    pub(super) fn clear(&mut self) {
        self.early_l.fill(0.0);
        self.early_r.fill(0.0);
        self.asphalt_lp_l = 0.0;
        self.asphalt_lp_r = 0.0;
        for b in &mut self.fdn_bufs {
            b.fill(0.0);
        }
        self.fdn_lp = [0.0; 4];
    }
}

/// Mic limiter ceiling; the final safety clipper stays linear up to this level.
const LIM_CEIL: f32 = 0.86;

/// Two-stage stereo-linked acoustic microphone compliance + transparent peak safety limiter.
/// Stage 1 captures tactile high-SPL exhaust punch (`4 ms / 48 ms`, 2.3:1);
/// Stage 2 (`0.6 ms / 65 ms` ceiling @ `0.86`) keeps loud WOT pulls out of memoryless `tanh` IMD grit!
pub(super) struct AcousticMicPunch {
    env: f32,
    attack_coeff: f32,
    release_coeff: f32,
    peak_env: f32,
    lim_attack: f32,
    lim_release: f32,
}

impl AcousticMicPunch {
    pub(super) fn new(sample_rate: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        Self {
            env: 0.0,
            attack_coeff: (1.0 - (-1.0 / (0.004 * sr)).exp()).clamp(1e-4, 0.5),
            release_coeff: (1.0 - (-1.0 / (0.048 * sr)).exp()).clamp(1e-5, 0.2),
            peak_env: 0.0,
            lim_attack: (1.0 - (-1.0 / (0.0006 * sr)).exp()).clamp(1e-3, 0.85),
            lim_release: (1.0 - (-1.0 / (0.065 * sr)).exp()).clamp(1e-5, 0.2),
        }
    }

    #[inline]
    pub(super) fn process(&mut self, l: f32, r: f32) -> (f32, f32) {
        let det = l.abs().max(r.abs());
        let coeff = if det > self.env {
            self.attack_coeff
        } else {
            self.release_coeff
        };
        self.env += (det - self.env) * coeff;

        // Stage 1: Gentle ~2.3:1 soft-knee compliance above 0.34 with subtle 1.10x presence makeup
        const THRESH: f32 = 0.34;
        let comp_gain = if self.env > THRESH {
            let over = self.env / THRESH;
            over.powf(-0.565) * 1.10
        } else {
            1.10
        };
        let cl = l * comp_gain;
        let cr = r * comp_gain;

        // Stage 2: Transparent stereo-linked peak ceiling (`0.86`) eliminating harsh `tanh` WOT IMD
        let pk = cl.abs().max(cr.abs());
        let lc = if pk > self.peak_env {
            self.lim_attack
        } else {
            self.lim_release
        };
        self.peak_env += (pk - self.peak_env) * lc;
        let lim_gain = if self.peak_env > LIM_CEIL {
            LIM_CEIL / self.peak_env
        } else {
            1.0
        };
        (cl * lim_gain, cr * lim_gain)
    }

    pub(super) fn clear(&mut self) {
        self.env = 0.0;
        self.peak_env = 0.0;
    }
}

/// Soft-clipping safety limiter ensuring output can never blow out speakers.
/// Exactly linear up to the mic limiter ceiling, then a `tanh` knee (continuous slope)
/// that catches attack overshoots, strictly bounded in `[-0.98, 0.98]`.
#[inline]
pub fn soft_clip_limiter(x: f32) -> f32 {
    if !x.is_finite() {
        return 0.0;
    }
    const CEILING: f32 = 0.97;
    const RANGE: f32 = CEILING - LIM_CEIL;
    let mag = x.abs();
    if mag <= LIM_CEIL {
        return x;
    }
    (LIM_CEIL + RANGE * ((mag - LIM_CEIL) / RANGE).tanh()).copysign(x)
}

/// Physical Roadside Fly-By / Pass-By Doppler Acoustic Engine (zero-allocation, real-time safe):
/// - Propagates stereo engine audio through an exact retarded-time delay line (`tau = d(t) / 343 m/s`)
///   with 4-point Catmull-Rom cubic interpolation -> true acoustic Doppler frequency glide!
/// - Applies spherical spreading (`1/d`), ISO atmospheric HF air absorption, front-to-rear
///   approach/tailpipe directivity, constant-power stereo panning, and human binaural ITD (`±0.58 ms`).
///
/// Holds 0.68 s at 192 kHz (longest retarded-time path is ~0.5 s).
const FLYBY_BUF_SIZE: usize = 131_072;
const FLYBY_BUF_MASK: usize = FLYBY_BUF_SIZE - 1;
const FLYBY_C_AIR: f32 = 343.0;
const FLYBY_Y_OBS_M: f32 = 5.5;
const FLYBY_MAX_SPEED_MPS: f32 = 150.0;

pub(super) struct FlybyProcessor {
    sample_rate: f32,
    dt: f32,
    buf_l: Box<[f32]>,
    buf_r: Box<[f32]>,
    write_idx: usize,
    x_m: f32,
    half_span_m: f32,
    mix: f32,
    mix_coeff: f32,
    doppler_ratio: f32,
    /// Smoothed source speed for the retarded-time solution (a speed step must not jump the delay).
    v_smooth: f32,
    v_smooth_coeff: f32,
    air_lp_l: f32,
    air_lp_r: f32,
    auto_pass_active: bool,
    prev_loop_enabled: bool,
}

impl FlybyProcessor {
    pub(super) fn new(sample_rate: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        Self {
            sample_rate: sr,
            dt: 1.0 / sr,
            buf_l: vec![0.0f32; FLYBY_BUF_SIZE].into_boxed_slice(),
            buf_r: vec![0.0f32; FLYBY_BUF_SIZE].into_boxed_slice(),
            write_idx: 0,
            x_m: -95.0,
            half_span_m: 100.0,
            mix: 0.0,
            mix_coeff: (1.0 - (-1.0 / (0.045 * sr)).exp()).clamp(1e-4, 0.2),
            doppler_ratio: 1.0,
            v_smooth: 0.0,
            v_smooth_coeff: 1.0 - (-1.0 / (0.30 * sr)).exp(),
            air_lp_l: 0.0,
            air_lp_r: 0.0,
            auto_pass_active: false,
            prev_loop_enabled: false,
        }
    }

    #[inline]
    pub(super) fn span_for_v_top(v_top_mps: f32) -> f32 {
        (v_top_mps * 1.32).clamp(48.0, 118.0)
    }

    pub(super) fn trigger_auto_pass(&mut self, v_top_mps: f32) {
        self.half_span_m = Self::span_for_v_top(v_top_mps);
        self.x_m = -self.half_span_m;
        self.v_smooth = 0.0;
        self.auto_pass_active = true;
        // Start fully wet at `edge_env = 0` so there is zero dry close-mic thump on launch!
        self.mix = 1.0;
        self.air_lp_l = 0.0;
        self.air_lp_r = 0.0;
    }

    #[inline]
    pub(super) fn is_auto_passing(&self) -> bool {
        self.auto_pass_active
    }

    pub(super) fn cancel_auto_pass(&mut self) {
        self.auto_pass_active = false;
        self.doppler_ratio = 1.0;
    }

    #[inline]
    pub(super) fn is_active(&self, loop_enabled: bool) -> bool {
        loop_enabled || self.auto_pass_active
    }

    #[inline]
    pub(super) fn auto_pass_wot(&self) -> bool {
        self.auto_pass_active && self.x_m < self.half_span_m * 0.78
    }

    #[inline]
    pub(super) fn pos_norm(&self) -> f32 {
        (self.x_m / self.half_span_m.max(1.0)).clamp(-1.0, 1.0)
    }

    #[inline]
    pub(super) fn doppler_ratio(&self) -> f32 {
        self.doppler_ratio
    }

    #[inline]
    pub(super) fn read_cubic(buf: &[f32], write_idx: usize, delay_samples: f32) -> f32 {
        let max_d = (FLYBY_BUF_SIZE - 8) as f32;
        let d = delay_samples.clamp(4.0, max_d);
        let idx_i = d.floor() as usize;
        let f = d - (idx_i as f32);
        // 4-point Catmull-Rom cubic Hermite interpolation around `write_idx - idx_i`
        let xm1 = buf[write_idx.wrapping_sub(idx_i.wrapping_sub(1)) & FLYBY_BUF_MASK];
        let x0 = buf[write_idx.wrapping_sub(idx_i) & FLYBY_BUF_MASK];
        let x1 = buf[write_idx.wrapping_sub(idx_i + 1) & FLYBY_BUF_MASK];
        let x2 = buf[write_idx.wrapping_sub(idx_i + 2) & FLYBY_BUF_MASK];
        let c0 = x0;
        let c1 = 0.5 * (x1 - xm1);
        let c2 = xm1 - 2.5 * x0 + 2.0 * x1 - 0.5 * x2;
        let c3 = 0.5 * (x2 - xm1) + 1.5 * (x0 - x1);
        ((c3 * f + c2) * f + c1) * f + c0
    }

    /// Processes one stereo output frame through exact roadside wave propagation.
    /// Returns `(out_l, out_r, auto_pass_just_finished)`.
    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub(super) fn process(
        &mut self,
        in_l: f32,
        in_r: f32,
        loop_enabled: bool,
        live_speed_mps: f32,
        rpm: f32,
        redline_rpm: f32,
        v_top_mps: f32,
    ) -> (f32, f32, bool) {
        // Always feed the delay line so toggling Fly-By ON has zero initial silence!
        let w = self.write_idx;
        self.buf_l[w] = in_l;
        self.buf_r[w] = in_r;

        let target_span = Self::span_for_v_top(v_top_mps);
        if loop_enabled && !self.prev_loop_enabled && !self.auto_pass_active {
            self.half_span_m = target_span;
            self.x_m = -self.half_span_m;
            self.v_smooth = 0.0;
        }
        self.prev_loop_enabled = loop_enabled;

        let active = self.is_active(loop_enabled);
        let target_mix = if active { 1.0 } else { 0.0 };
        self.mix += (target_mix - self.mix) * self.mix_coeff;

        let mut auto_finished = false;
        if active {
            // In Gear Pull / Auto Pass, integrate true Newtonian road speed;
            // in Neutral/Dyno (speed == 0), derive a vivid trackside pass speed from RPM!
            let v_mps = if live_speed_mps > 4.5 {
                // External telemetry is unchecked: stay well below Mach 1 so `tau` has a solution
                live_speed_mps.min(FLYBY_MAX_SPEED_MPS)
            } else {
                let rpm_frac = (rpm / redline_rpm.max(1000.0)).clamp(0.18, 1.0);
                (rpm_frac * v_top_mps * 0.68).clamp(16.0, 75.0)
            };
            self.x_m += v_mps * self.dt;

            let end_x = self.half_span_m * 1.08;
            if self.x_m >= end_x {
                if self.auto_pass_active {
                    self.auto_pass_active = false;
                    auto_finished = true;
                }
                if loop_enabled {
                    self.half_span_m = target_span;
                    self.x_m = -self.half_span_m;
                } else {
                    self.x_m = end_x;
                }
            }

            if self.v_smooth <= 0.0 {
                self.v_smooth = v_mps;
            } else {
                self.v_smooth += (v_mps - self.v_smooth) * self.v_smooth_coeff;
            }

            // Exact retarded time: the sound heard now left the car `tau` seconds ago, when it
            // was at `x_e = x - v tau`, with `|(x_e, y)| = c tau`. Solve that quadratic for `tau`.
            let (x, v) = (self.x_m, self.v_smooth);
            let c2_v2 = FLYBY_C_AIR * FLYBY_C_AIR - v * v;
            let r2 = x * x + FLYBY_Y_OBS_M * FLYBY_Y_OBS_M;
            let tau = ((x * x * v * v + c2_v2 * r2).sqrt() - x * v) / c2_v2;
            let x_e = x - v * tau;
            let d = FLYBY_C_AIR * tau;
            let sin_theta = (x_e / d).clamp(-1.0, 1.0);
            let v_r = v * sin_theta;
            self.doppler_ratio = (FLYBY_C_AIR / (FLYBY_C_AIR + v_r).max(60.0)).clamp(0.55, 1.65);

            // Retarded-time delay + human binaural Interaural Time Difference (±0.58 ms)
            let tau_center = tau * self.sample_rate;
            let itd_samples = 0.00058 * self.sample_rate * sin_theta;
            let del_l = Self::read_cubic(&self.buf_l, w, tau_center + 0.5 * itd_samples);
            let del_r = Self::read_cubic(&self.buf_r, w, tau_center - 0.5 * itd_samples);
            let mono_src = 0.5 * (del_l + del_r);

            // Distance spreading + atmospheric HF absorption + front/rear tailpipe directivity
            let dist_gain = (FLYBY_Y_OBS_M / d).powf(0.84).clamp(0.04, 1.0);
            let rear_dir = 0.5 + 0.5 * (x_e / 11.0).tanh();
            let dir_gain = 0.80 + 0.36 * rear_dir;

            // Smooth raised-cosine fade at track endpoints for click-free loop wrap / pass finish
            let fade_m = (self.half_span_m * 0.14).max(8.0);
            let start_fade = ((self.x_m + self.half_span_m) / fade_m).clamp(0.0, 1.0);
            let end_fade = ((end_x - self.x_m) / fade_m).clamp(0.0, 1.0);
            let edge_env = (start_fade * start_fade * (3.0 - 2.0 * start_fade))
                * (end_fade * end_fade * (3.0 - 2.0 * end_fade));

            let total_gain = dist_gain * dir_gain * edge_env * 1.28;
            let air_cut_hz =
                (16_500.0 / (1.0 + 0.048 * (d - FLYBY_Y_OBS_M).max(0.0))).clamp(950.0, 16_500.0);
            let air_alpha = (1.0
                - (-2.0 * std::f32::consts::PI * air_cut_hz / self.sample_rate).exp())
            .clamp(0.01, 1.0);

            // Constant-power Left -> Center -> Right binaural pan with subtle stereo tailpipe width
            let pan_angle = 0.5 * (1.0 + sin_theta) * std::f32::consts::FRAC_PI_2;
            let pan_l = pan_angle.cos();
            let pan_r = pan_angle.sin();
            let raw_l = (0.78 * mono_src + 0.22 * del_l) * pan_l * total_gain;
            let raw_r = (0.78 * mono_src + 0.22 * del_r) * pan_r * total_gain;

            self.air_lp_l += air_alpha * (raw_l - self.air_lp_l);
            self.air_lp_r += air_alpha * (raw_r - self.air_lp_r);

            self.write_idx = (w + 1) & FLYBY_BUF_MASK;
            let out_l = in_l + (self.air_lp_l - in_l) * self.mix;
            let out_r = in_r + (self.air_lp_r - in_r) * self.mix;
            (out_l, out_r, auto_finished)
        } else {
            self.doppler_ratio = 1.0;
            self.write_idx = (w + 1) & FLYBY_BUF_MASK;
            if self.mix > 1e-4 {
                self.air_lp_l *= 0.96;
                self.air_lp_r *= 0.96;
                let out_l = in_l + (self.air_lp_l - in_l) * self.mix;
                let out_r = in_r + (self.air_lp_r - in_r) * self.mix;
                (out_l, out_r, false)
            } else {
                self.mix = 0.0;
                (in_l, in_r, false)
            }
        }
    }

    pub(super) fn clear(&mut self) {
        self.buf_l.fill(0.0);
        self.buf_r.fill(0.0);
        self.air_lp_l = 0.0;
        self.air_lp_r = 0.0;
        self.auto_pass_active = false;
        self.mix = 0.0;
        self.doppler_ratio = 1.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dyno_bay_reverb_delays_stay_distinct_at_192_khz() {
        let env = AcousticEnvironment::new(192_000.0, EnvironmentPreset::DynoBay);
        let want = [11.3f32, 17.9, 25.1, 34.7].map(|ms| (ms * 192.0).round() as usize);
        assert_eq!(env.fdn_delays, want);
    }
}
