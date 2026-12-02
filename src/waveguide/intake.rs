//! Dual-stage 1D intake runner, Helmholtz plenum, snorkel/airbox, and velocity-stack
//! / telescoping ITB trumpet waveguide acoustics.

use crate::engine::{FastRng, FuelCycle, IntakeType};

use super::accessories::MechanicalAccessoryUnit;
use super::pipe::{passive_soft_ceiling, WaveguidePipe};

/// True 1D Intake Snorkel Waveguide with Dynamic Throttle-Butterfly Reflection
/// + Helmholtz Plenum Resonance (343 m/s ambient intake air).
///
/// At closed throttle (`0.0`), the butterfly acts as a rigid wall (`R ≈ +0.86`, quiet).
/// At WOT (`1.0`), the butterfly opens into an inverting radiating airbox horn
/// (`R ≈ -0.78 * LP`), unleashing the unmistakable deep induction "bwaaah"!
/// Dual-stage 1D Intake Runner + Helmholtz Plenum + Snorkel / Velocity-Stack Waveguide.
/// Models per-runner quarter-wave inertial ram oscillations (`runner`), Helmholtz plenum cavity,
/// snorkel/filter/trumpet mouth radiation (`snorkel`), sonic vacuum-release throttle-snap gulp,
/// and 5 physically distinct swappable intake architectures (`StockAirbox` through `OpenItbs`).
pub(super) struct IntakeWaveguide {
    sample_rate: f32,
    runner: WaveguidePipe,
    snorkel: WaveguidePipe,
    butterfly_lp: f32,
    butterfly_lp_alpha: f32,
    // Single damped Helmholtz plenum chamber resonance
    ic1: f32,
    ic2: f32,
    k: f32,
    a1: f32,
    a2: f32,
    a3: f32,
    /// Open-airbox / ITB trumpet monopole `dU/dt` radiation leaky differentiator.
    rad_diff_lp: f32,
    rad_diff_alpha: f32,
    rad_lp: f32,
    /// Damped carbon-airbox / cold-air-tube / open-aluminum-trumpet acoustic shell modes.
    intake_type: IntakeType,
    cb_ic1: [f32; 3],
    cb_ic2: [f32; 3],
    cb_k: [f32; 3],
    cb_a1: [f32; 3],
    cb_a2: [f32; 3],
    cb_a3: [f32; 3],
    /// Resonant air-column suction & throttle-snap SVF bandpass (velvety cone/CAI air inrush!).
    suc_ic1: f32,
    suc_ic2: f32,
    suc_k: f32,
    suc_a1: f32,
    suc_a2: f32,
    suc_a3: f32,
    /// Individual velocity-stack / telescoping ITB trumpet quarter-wave modes (`f1` & `3*f1`).
    stack_base_len_m: f32,
    trumpet_hz: f32,
    trumpet_ic1: [f32; 2],
    trumpet_ic2: [f32; 2],
    trumpet_k: [f32; 2],
    trumpet_a1: [f32; 2],
    trumpet_a2: [f32; 2],
    trumpet_a3: [f32; 2],
    snap_lp: f32,
    mix: f32,
}

impl IntakeWaveguide {
    pub(super) fn new(
        sample_rate: f32,
        snorkel_len_m: f32,
        runner_len_m: f32,
        plenum_hz: f32,
        intake_type: IntakeType,
    ) -> Self {
        const C_AIR: f32 = 343.0;
        let runner = WaveguidePipe::new(
            (snorkel_len_m * 0.56).clamp(0.14, 0.34),
            48.0,
            sample_rate,
            C_AIR,
            0.905,
            4_800.0,
            0.0,
            0.0,
        );
        let snorkel = WaveguidePipe::new(
            snorkel_len_m,
            70.0,
            sample_rate,
            C_AIR,
            0.922,
            5_400.0,
            0.0,
            0.0,
        );
        let (suc_k, suc_a1, suc_a2, suc_a3) =
            MechanicalAccessoryUnit::bell_svf_coeffs(1_450.0, 1.35, sample_rate);
        let mut p = Self {
            sample_rate,
            runner,
            snorkel,
            butterfly_lp: 0.0,
            butterfly_lp_alpha: WaveguidePipe::cutoff_to_alpha(3_400.0, sample_rate),
            ic1: 0.0,
            ic2: 0.0,
            k: 0.8,
            a1: 0.0,
            a2: 0.0,
            a3: 0.0,
            rad_diff_lp: 0.0,
            rad_diff_alpha: WaveguidePipe::cutoff_to_alpha(580.0, sample_rate),
            rad_lp: 0.0,
            intake_type,
            cb_ic1: [0.0; 3],
            cb_ic2: [0.0; 3],
            cb_k: [0.5; 3],
            cb_a1: [0.0; 3],
            cb_a2: [0.0; 3],
            cb_a3: [0.0; 3],
            suc_ic1: 0.0,
            suc_ic2: 0.0,
            suc_k,
            suc_a1,
            suc_a2,
            suc_a3,
            stack_base_len_m: (snorkel_len_m * 0.56).clamp(0.18, 0.36),
            trumpet_hz: 310.0,
            trumpet_ic1: [0.0; 2],
            trumpet_ic2: [0.0; 2],
            trumpet_k: [0.25; 2],
            trumpet_a1: [0.0; 2],
            trumpet_a2: [0.0; 2],
            trumpet_a3: [0.0; 2],
            snap_lp: 0.0,
            mix: 1.0,
        };
        p.configure(snorkel_len_m, runner_len_m, plenum_hz, intake_type);
        p
    }

    pub(super) fn configure(
        &mut self,
        snorkel_len_m: f32,
        runner_len_m: f32,
        plenum_hz: f32,
        intake_type: IntakeType,
    ) {
        const C_AIR: f32 = 343.0;
        self.intake_type = intake_type;
        let (
            runner_scale,
            len_scale,
            hz_scale,
            q_plenum,
            bfly_hz,
            shell_freqs,
            shell_qs,
            suc_hz,
            suc_q,
        ) = match intake_type {
            // 1. Sealed OEM plastic airbox + paper filter: quiet, heavily damped, refined low thrum
            IntakeType::StockAirbox => (
                0.62,
                1.38,
                0.86,
                1.00,
                1_250.0,
                [340.0, 740.0, 1_300.0],
                [1.1, 1.2, 1.2],
                1_050.0,
                1.10,
            ),
            // 2. Open pleated cotton cone filter: punchy short-ram growl + velvety turbulent air-suction whoosh!
            IntakeType::ConeFilter => (
                0.56,
                0.68,
                1.12,
                1.20,
                3_400.0,
                [460.0, 1_050.0, 2_050.0],
                [1.6, 1.9, 1.8],
                1_650.0,
                1.35,
            ),
            // 3. Long mandrel-bent aluminum fender pipe: deep, hollow, booming organ-pipe induction roar!
            IntakeType::ColdAirIntake => (
                0.72,
                1.68,
                0.62,
                1.85,
                2_450.0,
                [215.0, 495.0, 1_040.0],
                [2.6, 2.8, 2.2],
                1_150.0,
                1.65,
            ),
            // 4. Woven carbon-fiber ITB airbox (E92 M3 S65 / E46 CSL): woody-metallic resonant drum bark!
            IntakeType::ItbCarbonPlenum => (
                0.52,
                0.84,
                0.96,
                1.45,
                3_100.0,
                [365.0, 845.0, 1_580.0],
                [2.5, 3.0, 2.3],
                1_400.0,
                1.50,
            ),
            // 5. Bare flared aluminum velocity stacks (4AGE / S2000): singing harmonic trumpet horn, ZERO static!
            IntakeType::OpenItbs => (
                0.48,
                0.58,
                0.94,
                1.12,
                4_300.0,
                [315.0, 790.0, 1_560.0],
                [2.2, 2.8, 2.4],
                1_800.0,
                1.45,
            ),
        };
        let eff_runner = runner_len_m.clamp(0.10, 0.65);
        let eff_len = (snorkel_len_m * len_scale).clamp(0.14, 1.25);
        self.runner
            .set_target_convective_length(eff_runner, self.sample_rate, C_AIR, 0.0);
        self.snorkel
            .set_target_convective_length(eff_len, self.sample_rate, C_AIR, 0.0);
        self.butterfly_lp_alpha = WaveguidePipe::cutoff_to_alpha(bfly_hz, self.sample_rate);

        let f = (plenum_hz * hz_scale).clamp(60.0, self.sample_rate * 0.35);
        let g = (std::f32::consts::PI * f / self.sample_rate).tan();
        let k = 1.0 / q_plenum;
        let a1 = 1.0 / (1.0 + g * (g + k));
        let a2 = g * a1;
        let a3 = g * a2;
        self.k = k;
        self.a1 = a1;
        self.a2 = a2;
        self.a3 = a3;

        for m in 0..3 {
            let (km, a1m, a2m, a3m) = MechanicalAccessoryUnit::bell_svf_coeffs(
                shell_freqs[m],
                shell_qs[m],
                self.sample_rate,
            );
            self.cb_k[m] = km;
            self.cb_a1[m] = a1m;
            self.cb_a2[m] = a2m;
            self.cb_a3[m] = a3m;
        }
        let (sk, sa1, sa2, sa3) =
            MechanicalAccessoryUnit::bell_svf_coeffs(suc_hz, suc_q, self.sample_rate);
        self.suc_k = sk;
        self.suc_a1 = sa1;
        self.suc_a2 = sa2;
        self.suc_a3 = sa3;
        let _ = runner_scale;
        self.stack_base_len_m = eff_runner;
        self.retune_trumpets(343.0 / (4.0 * self.stack_base_len_m));
    }

    #[inline]
    pub(super) fn retune_trumpets(&mut self, f1_hz: f32) {
        let f1 = f1_hz.clamp(125.0, 920.0);
        self.trumpet_hz = f1;
        let freqs = [f1, (f1 * 3.0).min(3_200.0)];
        let qs = [3.6, 4.4];
        for m in 0..2 {
            let (km, a1m, a2m, a3m) =
                MechanicalAccessoryUnit::bell_svf_coeffs(freqs[m], qs[m], self.sample_rate);
            self.trumpet_k[m] = km;
            self.trumpet_a1[m] = a1m;
            self.trumpet_a2[m] = a2m;
            self.trumpet_a3[m] = a3m;
        }
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub(super) fn step(
        &mut self,
        plenum_ac: f32,
        intake_snap: f32,
        throttle: f32,
        vtec_blend: f32,
        rpm: f32,
        redline_rpm: f32,
        fuel_cycle: FuelCycle,
        enabled: bool,
        smooth_coeff: f32,
        rng: &mut FastRng,
    ) -> f32 {
        let target = if enabled { 1.0 } else { 0.0 };
        self.mix += (target - self.mix) * smooth_coeff;
        if self.mix < 1e-4 && plenum_ac.abs() < 1e-6 && intake_snap < 1e-4 {
            return 0.0;
        }

        let thr = throttle.clamp(0.0, 1.0);

        // 1. Stage 1 — Individual intake runner 1D standing quarter-wave ram resonance
        //    (gives authentic 3D hollow runner depth after each intake valve closes!)
        let run_fwd = self.runner.read_fwd();
        let run_bwd = self.runner.read_bwd();
        let runner_refl = match self.intake_type {
            IntakeType::OpenItbs => -0.44 * run_fwd,
            IntakeType::ItbCarbonPlenum => -0.38 * run_fwd,
            IntakeType::ColdAirIntake => -0.34 * run_fwd,
            _ => -0.26 * run_fwd,
        };
        let runner_in = (plenum_ac + 0.34 * run_bwd).clamp(-3.0, 3.0);
        self.runner
            .push_and_advance(runner_in, runner_refl, smooth_coeff, 0.0, rng);
        let runner_out = 0.56 * plenum_ac + 0.44 * (run_fwd - runner_refl);

        // 2. Read 1D intake snorkel / fender-pipe / velocity-stack waveguide ends
        let fwd_at_butterfly = self.snorkel.read_fwd();
        let bwd_at_plenum = self.snorkel.read_bwd();

        // 3. Broad damped Helmholtz plenum cavity response (minimal box damping on Open ITBs!)
        let v3 = runner_out - self.ic2;
        let v1 = self.a1 * self.ic1 + self.a2 * v3;
        let v2 = self.ic2 + self.a2 * self.ic1 + self.a3 * v3;
        self.ic1 = 2.0 * v1 - self.ic1;
        self.ic2 = 2.0 * v2 - self.ic2;
        let svf_w = match self.intake_type {
            IntakeType::OpenItbs => 0.08,
            IntakeType::ConeFilter => 0.34,
            IntakeType::ColdAirIntake => 0.68,
            IntakeType::ItbCarbonPlenum => 0.48,
            IntakeType::StockAirbox => 0.64,
        };
        let plenum_wave = (v1 * self.k) * svf_w + runner_out * (1.0 - svf_w);

        // 4. Airbox/filter/trumpet mouth boundary (unthrottled open mouth on Diesels!)
        self.butterfly_lp += self.butterfly_lp_alpha * (fwd_at_butterfly - self.butterfly_lp);
        let r_closed = 0.30 * fwd_at_butterfly;
        let r_open = match self.intake_type {
            IntakeType::OpenItbs => -0.36 * self.butterfly_lp,
            IntakeType::ColdAirIntake => -0.38 * self.butterfly_lp,
            IntakeType::ItbCarbonPlenum => -0.30 * self.butterfly_lp,
            _ => -0.22 * self.butterfly_lp,
        };
        let open_blend = if fuel_cycle.is_diesel() {
            0.22 + 0.78 * thr.powf(0.85)
        } else if self.intake_type == IntakeType::OpenItbs {
            // Individual butterflies sit right at the base of the trumpets: quiet when closed at idle/decel,
            // instant open-mouth roar the moment you crack the pedal!
            0.03 + 0.97 * thr.powf(0.62)
        } else {
            thr.powf(0.82)
        };
        let bwd_from_butterfly = r_closed * (1.0 - open_blend) + r_open * open_blend;

        // 5. Advance 1D intake snorkel / velocity-stack waveguide
        let fwd_into_snorkel = (plenum_wave + 0.18 * bwd_at_plenum).clamp(-3.0, 3.0);
        self.snorkel
            .push_and_advance(fwd_into_snorkel, bwd_from_butterfly, smooth_coeff, 0.0, rng);

        // 6. Architecture-specific acoustic radiation, resonant shell body, air-column suction & throttle snap!
        let (
            arch_shell_drive,
            arch_lp_hz,
            arch_suction_mult,
            arch_aper_scale,
            arch_rad_w,
            snap_gain,
        ) = match self.intake_type {
            // Truly quiet, refined OEM sealed box
            IntakeType::StockAirbox => (0.0, 1_100.0, 0.12, 0.42, 0.85, 0.14),
            // Punchy open pleated cone + rich velvety turbulent air-inrush whoosh
            IntakeType::ConeFilter => (0.48, 3_050.0, 1.45, 0.92, 0.78, 0.88),
            // Deep, booming, hollow fender-well aluminum pipe resonance
            IntakeType::ColdAirIntake => (1.12, 2_150.0, 0.58, 1.06, 0.74, 0.82),
            // Iconic woody-metallic hollow carbon-fiber drum bark (E92 M3 / E46 CSL)
            IntakeType::ItbCarbonPlenum => (1.26, 2_750.0, 0.44, 1.08, 0.68, 0.96),
            // Raw unfiltered singing aluminum velocity-stack trumpets, ZERO static hiss!
            IntakeType::OpenItbs => (1.42, 3_800.0, 0.24, 0.96, 0.62, 1.08),
        };
        let eff_bark = vtec_blend.max(match self.intake_type {
            IntakeType::ItbCarbonPlenum => thr.powf(0.60) * 0.90,
            IntakeType::OpenItbs => thr.powf(0.46).clamp(0.0, 1.0),
            IntakeType::ColdAirIntake => thr.powf(0.68) * 0.78,
            IntakeType::ConeFilter => thr.powf(0.70) * 0.62,
            IntakeType::StockAirbox => 0.0,
        });

        let airbox_vel = fwd_at_butterfly - bwd_from_butterfly;
        // Pure deterministic asymmetric harmonic mouth shaping (clean 2x/3x/4x horn overtones)
        let asym_coeff = 0.14 + 0.24 * eff_bark;
        let dc_bias = 0.12 * airbox_vel.abs().min(1.0);
        let asym_vel = airbox_vel
            + asym_coeff * (airbox_vel * airbox_vel - dc_bias)
            + (0.07 * eff_bark) * airbox_vel * airbox_vel * airbox_vel;
        let shaped_vel = passive_soft_ceiling(asym_vel, 0.22);

        self.rad_diff_lp += self.rad_diff_alpha * (shaped_vel - self.rad_diff_lp);
        let du_dt = shaped_vel - self.rad_diff_lp;
        let (du_w, base_w) = match self.intake_type {
            IntakeType::OpenItbs => (1.45 + 0.72 * eff_bark, 0.38),
            IntakeType::ItbCarbonPlenum => (1.10 + 0.55 * eff_bark, 0.66),
            IntakeType::ColdAirIntake => (0.72 + 0.35 * eff_bark, 0.92),
            _ => (0.90 + 0.45 * eff_bark, 0.80),
        };
        let monopole = du_w * du_dt + base_w * shaped_vel;

        let lp_cut = (arch_lp_hz + 750.0 * vtec_blend).min(4_500.0);
        let dyn_lp_alpha = WaveguidePipe::cutoff_to_alpha(lp_cut, self.sample_rate);
        self.rad_lp += dyn_lp_alpha * (monopole - self.rad_lp);

        // Physical sonic manifold vacuum-release throttle-snap transient ("CHUH-BWAAAP!")
        let snap_noise = rng.next_f32_signed();
        let snap_lp_a = WaveguidePipe::cutoff_to_alpha(
            match self.intake_type {
                IntakeType::ColdAirIntake => 620.0,
                IntakeType::ItbCarbonPlenum => 920.0,
                IntakeType::OpenItbs => 1_350.0,
                _ => 1_150.0,
            },
            self.sample_rate,
        );
        self.snap_lp += snap_lp_a * (snap_noise - self.snap_lp);
        let snap_exc = intake_snap * snap_gain * (0.65 * self.snap_lp + 0.35 * snap_noise);

        // Pure harmonically-driven acoustic shell / carbon-plenum / CAI pipe / open aluminum trumpet body
        let mut shell_body = 0.0f32;
        if arch_shell_drive > 0.01 && (eff_bark > 0.02 || intake_snap > 0.02) {
            let stack_wave = match self.intake_type {
                IntakeType::OpenItbs => {
                    du_dt * 1.55
                        + 0.30 * shaped_vel
                        + 0.32 * (du_dt * shaped_vel.abs())
                        + snap_exc * 1.15
                }
                IntakeType::ColdAirIntake => {
                    du_dt * 0.78
                        + 0.86 * shaped_vel
                        + 0.22 * (shaped_vel * shaped_vel.abs())
                        + snap_exc * 1.25
                }
                IntakeType::ItbCarbonPlenum => {
                    du_dt * 1.28
                        + 0.56 * shaped_vel
                        + 0.26 * (shaped_vel * shaped_vel.abs())
                        + snap_exc * 1.35
                }
                _ => du_dt * 1.15 + 0.48 * shaped_vel + snap_exc * 0.90,
            };
            let cb_w: [f32; 3] = match self.intake_type {
                IntakeType::ColdAirIntake => [1.22, 0.78, 0.24],
                IntakeType::OpenItbs => [0.64, 1.22, 0.86],
                IntakeType::ItbCarbonPlenum => [0.96, 0.94, 0.42],
                _ => [0.58, 0.72, 0.42],
            };
            for (m, &w) in cb_w.iter().enumerate() {
                let v3 = stack_wave - self.cb_ic2[m];
                let v1 = self.cb_a1[m] * self.cb_ic1[m] + self.cb_a2[m] * v3;
                let v2 = self.cb_ic2[m] + self.cb_a2[m] * self.cb_ic1[m] + self.cb_a3[m] * v3;
                self.cb_ic1[m] = 2.0 * v1 - self.cb_ic1[m];
                self.cb_ic2[m] = 2.0 * v2 - self.cb_ic2[m];
                shell_body += (v1 * self.cb_k[m]) * w;
            }
            let shell_env = eff_bark.max(intake_snap * 0.85);
            shell_body *= shell_env * arch_shell_drive;
        } else {
            for m in 0..3 {
                self.cb_ic1[m] *= 0.96;
                self.cb_ic2[m] *= 0.96;
            }
        }

        // Velvety resonant duct-filtered air-column suction whoosh (prominent & tactile on ConeFilter,
        // deep on CAI, ultra-clean on OpenItbs so velocity stacks never sound static-y!)
        let suction_raw = (rng.next_f32_signed()
            * thr.powf(1.55)
            * (0.24 + 0.76 * airbox_vel.abs().min(1.5))
            * (0.18 + 0.22 * eff_bark)
            * arch_suction_mult)
            + snap_exc * (0.48 * arch_suction_mult.max(0.35));
        let sv3 = suction_raw - self.suc_ic2;
        let sv1 = self.suc_a1 * self.suc_ic1 + self.suc_a2 * sv3;
        let sv2 = self.suc_ic2 + self.suc_a2 * self.suc_ic1 + self.suc_a3 * sv3;
        self.suc_ic1 = 2.0 * sv1 - self.suc_ic1;
        self.suc_ic2 = 2.0 * sv2 - self.suc_ic2;
        let suc_bp = sv1 * self.suc_k;

        let aperture = if fuel_cycle.is_diesel() {
            (0.008 + 0.082 * thr.powf(1.05)) * arch_aper_scale
        } else {
            (0.008 + 0.088 * thr.powf(1.02) + 0.042 * intake_snap)
                * arch_aper_scale
                * (1.0 + 0.22 * vtec_blend)
        };
        let suc_out_w = if self.intake_type == IntakeType::ConeFilter {
            0.74
        } else {
            0.52
        };

        // Individual velocity-stack / telescoping ITB quarter-wave trumpet resonance (`f1 = c / 4L`, `3*f1`):
        // On Wankel rotaries (Mazda 787B R26B), telescoping intake trumpets physically shorten from
        // `0.40 m -> 0.21 m` with RPM, sweeping `f1` from `~215 -> 410 Hz` & `3*f1` `~645 -> 1,230 Hz`!
        let is_itb_trumpet = matches!(
            self.intake_type,
            IntakeType::OpenItbs | IntakeType::ItbCarbonPlenum
        ) || fuel_cycle == FuelCycle::Rotary;
        let trumpet_sig = if is_itb_trumpet && (eff_bark > 0.02 || intake_snap > 0.02) {
            let target_f1 = if fuel_cycle == FuelCycle::Rotary {
                let rpm_u =
                    ((rpm - 2_000.0) / (redline_rpm - 2_000.0).max(1_000.0)).clamp(0.0, 1.0);
                let l_tele = 0.40 - 0.19 * rpm_u;
                343.0 / (4.0 * l_tele)
            } else {
                343.0 / (4.0 * self.stack_base_len_m)
            };
            if (target_f1 - self.trumpet_hz).abs() > 8.0 {
                self.retune_trumpets(target_f1);
            }
            let t_exc = du_dt * 1.15 + snap_exc * 0.75;
            let tw = if self.intake_type == IntakeType::OpenItbs || fuel_cycle == FuelCycle::Rotary
            {
                [0.42, 0.56]
            } else {
                [0.34, 0.36]
            };
            let mut t_sum = 0.0f32;
            for (m, &w) in tw.iter().enumerate() {
                let v3 = t_exc - self.trumpet_ic2[m];
                let v1 = self.trumpet_a1[m] * self.trumpet_ic1[m] + self.trumpet_a2[m] * v3;
                let v2 = self.trumpet_ic2[m]
                    + self.trumpet_a2[m] * self.trumpet_ic1[m]
                    + self.trumpet_a3[m] * v3;
                self.trumpet_ic1[m] = 2.0 * v1 - self.trumpet_ic1[m];
                self.trumpet_ic2[m] = 2.0 * v2 - self.trumpet_ic2[m];
                t_sum += (v1 * self.trumpet_k[m]) * w;
            }
            let t_gain = if self.intake_type == IntakeType::OpenItbs {
                0.68
            } else if fuel_cycle == FuelCycle::Rotary {
                0.52
            } else {
                0.42
            };
            t_sum * t_gain * eff_bark.max(intake_snap * 0.75)
        } else {
            self.trumpet_ic1[0] *= 0.96;
            self.trumpet_ic2[0] *= 0.96;
            self.trumpet_ic1[1] *= 0.96;
            self.trumpet_ic2[1] *= 0.96;
            0.0
        };

        (self.rad_lp * arch_rad_w + shell_body + trumpet_sig + suc_bp * suc_out_w)
            * aperture
            * self.mix
    }

    pub(super) fn reset(&mut self) {
        self.runner.clear();
        self.snorkel.clear();
        self.butterfly_lp = 0.0;
        self.ic1 = 0.0;
        self.ic2 = 0.0;
        self.rad_diff_lp = 0.0;
        self.rad_lp = 0.0;
        self.cb_ic1 = [0.0; 3];
        self.cb_ic2 = [0.0; 3];
        self.suc_ic1 = 0.0;
        self.suc_ic2 = 0.0;
        self.trumpet_ic1 = [0.0; 2];
        self.trumpet_ic2 = [0.0; 2];
        self.snap_lp = 0.0;
    }
}
