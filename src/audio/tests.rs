//! Acoustic, harmonic, passivity, and DSP integration tests.

use crate::engine::{
    CustomBlueprint, CustomEngineConfig, CylinderFault, EngineMode, GearboxType, InductionType,
    IntakeType, LoadMode,
};
use crate::waveguide::{CrossoverType, ExhaustMaterial, HeaderPreset, MicPosition};

use super::*;

#[test]
fn oversample_factor_always_meets_96khz_minimum() {
    for sr in [22_050u32, 32_000, 44_100, 48_000, 88_200, 96_000, 192_000] {
        let f = compute_oversample_factor(sr);
        assert!(sr * (f as u32) >= 96_000 || f == 4);
    }
    assert_eq!(compute_oversample_factor(48_000), 2);
    assert_eq!(compute_oversample_factor(44_100), 3);
    assert_eq!(compute_oversample_factor(96_000), 1);
}

#[test]
fn dc_blocker_removes_constant_offset() {
    let mut dc = DcBlocker::new(48_000.0, 14.0);
    let mut last = 0.0f32;
    for _ in 0..48_000 {
        last = dc.process(0.75);
    }
    assert!(last.abs() < 1e-4);
}

#[test]
fn soft_clip_limiter_protects_against_extreme_and_nan_inputs() {
    assert_eq!(soft_clip_limiter(f32::NAN), 0.0);
    assert_eq!(soft_clip_limiter(f32::INFINITY), 0.0);
    assert_eq!(soft_clip_limiter(f32::NEG_INFINITY), 0.0);
    assert!(soft_clip_limiter(1_000_000.0) <= 0.98);
    assert!(soft_clip_limiter(-1_000_000.0) >= -0.98);
    assert!((soft_clip_limiter(0.05) - 0.05).abs() < 1e-3);
}

#[test]
fn decimation_fir_attenuates_aliasing_band_and_preserves_passband() {
    let os = 2usize;
    let fs_sim = 96_000.0f32;
    let mut fir_pass = DecimationFir::new(os);
    let mut fir_stop = DecimationFir::new(os);

    let mut pass_peak = 0.0f32;
    let mut stop_peak = 0.0f32;

    for n in 0..4000 {
        let s_pass = (2.0 * std::f32::consts::PI * 2_000.0 * (n as f32) / fs_sim).sin();
        let s_stop = (2.0 * std::f32::consts::PI * 35_000.0 * (n as f32) / fs_sim).sin();
        fir_pass.push(s_pass);
        fir_stop.push(s_stop);
        if n % os == 0 && n > 500 {
            pass_peak = pass_peak.max(fir_pass.evaluate().abs());
            stop_peak = stop_peak.max(fir_stop.evaluate().abs());
        }
    }

    assert!(pass_peak > 0.95 && pass_peak < 1.05);
    assert!(stop_peak < 0.01);
}

#[test]
fn dyno_fdn_environment_is_strictly_passive_and_decays() {
    let mut env = AcousticEnvironment::new(48_000.0, EnvironmentPreset::DynoBay);
    let mut tail_sq = 0.0f64;
    for n in 0..48_000 {
        let (l, r) = env.process(
            if n == 0 { 1.0 } else { 0.0 },
            if n == 0 { 1.0 } else { 0.0 },
        );
        assert!(l.is_finite() && r.is_finite());
        assert!(l.abs() < 4.0 && r.abs() < 4.0);
        if n >= 44_000 {
            tail_sq += (l as f64) * (l as f64) + (r as f64) * (r as f64);
        }
    }
    assert!((tail_sq / 8_000.0).sqrt() < 1e-3);
}

#[test]
fn flat_plane_v8_6000_rpm_dyno_wot_stays_clean_and_harmonic() {
    let p = ControlParams {
        engine_mode: EngineMode::FlatPlaneV8,
        load_mode: LoadMode::DynoHold,
        target_rpm: 6000.0,
        hold_to_rev: true,
        crossover: CrossoverType::XPipe,
        muffler: MufflerType::Sport,
        material: ExhaustMaterial::Stainless304,
        ..Default::default()
    };

    let mut proc = ExhaustDspProcessor::new(48_000, p);
    // Settle 0.5 s at 6000 RPM Dyno Hold WOT
    for _ in 0..24_000 {
        proc.next_stereo_sample();
    }
    // Measure harmonic tonal energy vs high-frequency (>3.5 kHz) static energy via simple 1st-diff ratio
    let mut sig_sq = 0.0f64;
    let mut diff_sq = 0.0f64;
    let mut prev = 0.0f32;
    for _ in 0..12_000 {
        let (l, r) = proc.next_stereo_sample();
        let m = 0.5 * (l + r);
        assert!(m.is_finite() && m.abs() <= 0.98);
        sig_sq += (m as f64) * (m as f64);
        let d = (m - prev) as f64;
        diff_sq += d * d;
        prev = m;
    }
    let rms = (sig_sq / 12_000.0).sqrt();
    let diff_ratio = (diff_sq / sig_sq.max(1e-9)).sqrt();
    assert!(
        rms > 0.08,
        "Expected strong audible signal, got rms={rms:.4}"
    );
    // Clean harmonic signal at 400-1600 Hz has diff_ratio ~0.08-0.25; static hiss pushes >0.55
    assert!(
        diff_ratio < 0.30,
        "Excessive high-frequency static/hash detected at 6000 RPM WOT: diff_ratio={diff_ratio:.3}"
    );
}

#[test]
#[ignore]
fn vet_full_signal_chain_diagnostics() {
    use rustfft::{num_complex::Complex, FftPlanner};
    let mut planner = FftPlanner::<f32>::new();
    let fft = planner.plan_fft_forward(4096);

    let scenarios = [
        (
            "Cosworth V6 1000 idle",
            EngineMode::EvenFire60,
            LoadMode::Neutral,
            1000.0,
            false,
            MufflerType::Sport,
        ),
        (
            "Cosworth V6 3500 Dyno WOT",
            EngineMode::EvenFire60,
            LoadMode::DynoHold,
            3500.0,
            true,
            MufflerType::Sport,
        ),
        (
            "Cosworth V6 6000 Dyno WOT",
            EngineMode::EvenFire60,
            LoadMode::DynoHold,
            6000.0,
            true,
            MufflerType::Sport,
        ),
        (
            "CrossPlane V8 900 idle",
            EngineMode::CrossPlaneV8,
            LoadMode::Neutral,
            900.0,
            false,
            MufflerType::Sport,
        ),
        (
            "CrossPlane V8 4000 Dyno WOT",
            EngineMode::CrossPlaneV8,
            LoadMode::DynoHold,
            4000.0,
            true,
            MufflerType::Sport,
        ),
        (
            "FlatPlane V8 6000 Dyno WOT",
            EngineMode::FlatPlaneV8,
            LoadMode::DynoHold,
            6000.0,
            true,
            MufflerType::Sport,
        ),
        (
            "FlatPlane V8 6000 Straight",
            EngineMode::FlatPlaneV8,
            LoadMode::DynoHold,
            6000.0,
            true,
            MufflerType::StraightPipe,
        ),
        (
            "Boxer6 7000 Dyno WOT",
            EngineMode::Boxer6,
            LoadMode::DynoHold,
            7000.0,
            true,
            MufflerType::Sport,
        ),
    ];

    for (label, mode, load, rpm, wot, muf) in scenarios {
        let p = ControlParams {
            engine_mode: mode,
            load_mode: load,
            target_rpm: rpm,
            hold_to_rev: wot,
            muffler: muf,
            ..Default::default()
        };
        let mut proc = ExhaustDspProcessor::new(48_000, p);

        // Settle 0.6 s
        for _ in 0..28_800 {
            proc.next_stereo_sample();
        }

        // Collect 4096 output samples + component diagnostics
        let mut samples = Vec::with_capacity(4096);
        let mut pre_lim_peak = 0.0f32;
        let mut clipped = 0usize;
        let mut intake_rms_sq = 0.0f64;
        let mut block_rms_sq = 0.0f64;
        let mut prim_min = 999.0f32;
        let mut prim_max = -999.0f32;

        for _ in 0..4096 {
            // Step manually to inspect internals
            let bwd = proc.waveguide.read_primary_bwd_waves();
            let eo = proc.engine.step_coupled(p.target_rpm, p.hold_to_rev, &bwd);
            prim_min = prim_min.min(eo.primary_fwd_waves[0]);
            prim_max = prim_max.max(eo.primary_fwd_waves[0]);
            intake_rms_sq += (eo.intake_plenum_ac as f64).powi(2);
            block_rms_sq += (eo.block_impulse as f64).powi(2);
            let (wl, wr) = proc.waveguide.step(&eo);
            proc.fir_left.push(wl);
            proc.fir_right.push(wr);
            // second oversample tick
            let bwd2 = proc.waveguide.read_primary_bwd_waves();
            let eo2 = proc.engine.step_coupled(p.target_rpm, p.hold_to_rev, &bwd2);
            let (wl2, wr2) = proc.waveguide.step(&eo2);
            proc.fir_left.push(wl2);
            proc.fir_right.push(wr2);

            let dl = proc.dc_left.process(proc.fir_left.evaluate());
            let dr = proc.dc_right.process(proc.fir_right.evaluate());
            let (el, er) = proc.env.process(dl, dr);
            let g = ExhaustDspProcessor::effective_gain(p);
            let (pl, pr) = proc.mic_punch.process(el * g, er * g);
            pre_lim_peak = pre_lim_peak.max(pl.abs()).max(pr.abs());
            if pl.abs() > 0.85 || pr.abs() > 0.85 {
                clipped += 1;
            }
            let ol = soft_clip_limiter(pl);
            let or = soft_clip_limiter(pr);
            samples.push(0.5 * (ol + or));
        }

        let out_rms = (samples
            .iter()
            .map(|&s| (s as f64) * (s as f64))
            .sum::<f64>()
            / 4096.0)
            .sqrt();
        let out_peak = samples.iter().map(|s| s.abs()).fold(0.0f32, f32::max);
        let intake_rms = (intake_rms_sq / 4096.0).sqrt();
        let block_rms = (block_rms_sq / 4096.0).sqrt();

        // FFT band energies & top 3 peaks
        let mut buf: Vec<Complex<f32>> = samples
            .iter()
            .enumerate()
            .map(|(i, &s)| {
                let w = 0.5 * (1.0 - (2.0 * std::f32::consts::PI * i as f32 / 4095.0).cos());
                Complex::new(s * w, 0.0)
            })
            .collect();
        fft.process(&mut buf);

        let bin_hz = 48_000.0 / 4096.0;
        let mut e_sub = 0.0f64; // 25..150 Hz
        let mut e_low = 0.0f64; // 150..500 Hz
        let mut e_mid = 0.0f64; // 500..1500 Hz
        let mut e_hi = 0.0f64; // 1500..4000 Hz
        let mut e_air = 0.0f64; // 4000..12000 Hz
        let mut peaks: Vec<(f32, f32)> = Vec::new();
        for k in 2..1024 {
            let f = k as f32 * bin_hz;
            let m2 = (buf[k].norm_sqr()) as f64;
            if (25.0..150.0).contains(&f) {
                e_sub += m2;
            } else if f < 500.0 {
                e_low += m2;
            } else if f < 1500.0 {
                e_mid += m2;
            } else if f < 4000.0 {
                e_hi += m2;
            } else if f < 12000.0 {
                e_air += m2;
            }
            if (30.0..=4000.0).contains(&f)
                && buf[k].norm() > buf[k - 1].norm()
                && buf[k].norm() > buf[k + 1].norm()
            {
                peaks.push((f, buf[k].norm()));
            }
        }
        peaks.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap());
        let tot = (e_sub + e_low + e_mid + e_hi + e_air).max(1e-12);
        let top3: String = peaks
            .iter()
            .take(4)
            .map(|(f, _)| format!("{f:.0}Hz"))
            .collect::<Vec<_>>()
            .join(", ");

        eprintln!(
            "\n[{label}] rpm={:.0} thr={:.2} flow={:.0}m/s\n  prim0=[{:.2}..{:.2}] intake_ac_rms={:.3} block_rms={:.3}\n  pre_lim_peak={:.2} out_peak={:.2} out_rms={:.3} clipped={:.1}%\n  bands: sub(25-150)={:4.1}% low(150-500)={:4.1}% mid(500-1.5k)={:4.1}% hi(1.5-4k)={:4.1}% air(4-12k)={:4.1}%\n  top peaks: {top3}",
            proc.engine.rpm(),
            proc.engine.throttle(),
            proc.engine.bulk_flow_mps(),
            prim_min,
            prim_max,
            intake_rms,
            block_rms,
            pre_lim_peak,
            out_peak,
            out_rms,
            (clipped as f32 / 4096.0) * 100.0,
            100.0 * e_sub / tot,
            100.0 * e_low / tot,
            100.0 * e_mid / tot,
            100.0 * e_hi / tot,
            100.0 * e_air / tot,
        );
    }
}

#[test]
fn full_dsp_processor_runs_cleanly_across_materials_mufflers_and_spaces() {
    let mut proc = ExhaustDspProcessor::new(48_000, ControlParams::default());
    let p = ControlParams {
        hold_to_rev: true,
        crossover: CrossoverType::HPipe,
        header_preset: HeaderPreset::UnequalLength,
        muffler: MufflerType::Sport,
        material: ExhaustMaterial::Titanium,
        environment: EnvironmentPreset::DynoBay,
        resonator_enabled: true,
        ..Default::default()
    };
    proc.update_params(p);

    let mut max_out = 0.0f32;
    let mut energy = 0.0f64;
    for _ in 0..24_000 {
        let (l, r) = proc.next_stereo_sample();
        assert!(l.is_finite() && r.is_finite());
        assert!(l.abs() <= 0.98 && r.abs() <= 0.98);
        max_out = max_out.max(l.abs()).max(r.abs());
        energy += (l as f64) * (l as f64) + (r as f64) * (r as f64);
    }
    assert!(energy > 1.0 && max_out > 0.05);
}

#[test]
fn engine_presets_configure_real_world_exhaust_hardware() {
    let mut p = ControlParams::default();
    p.apply_engine_preset(EngineMode::FlatPlaneV8);
    assert_eq!(p.material, ExhaustMaterial::Inconel);
    assert_eq!(p.crossover, CrossoverType::XPipe);
    assert_eq!(p.gearbox, GearboxType::Dct);

    p.apply_engine_preset(EngineMode::CrossPlaneV8);
    assert_eq!(p.material, ExhaustMaterial::Stainless304);
    assert_eq!(p.crossover, CrossoverType::HPipe);
    assert_eq!(p.gearbox, GearboxType::Manual);

    p.apply_engine_preset(EngineMode::BmwS65V8);
    assert_eq!(p.material, ExhaustMaterial::Titanium);
    assert_eq!(p.crossover, CrossoverType::XPipe);
    assert_eq!(p.gearbox, GearboxType::Dct);

    p.apply_engine_preset(EngineMode::Inline4S2000);
    assert_eq!(p.material, ExhaustMaterial::Stainless304);
    assert_eq!(p.muffler, MufflerType::Sport);
    assert_eq!(p.gearbox, GearboxType::Manual);

    p.apply_engine_preset(EngineMode::OddFire90);
    assert_eq!(p.material, ExhaustMaterial::MildSteel);
    assert_eq!(p.header_preset, HeaderPreset::UnequalLength);
    assert_eq!(p.gearbox, GearboxType::Auto);
    assert_eq!(p.induction, InductionType::NaturallyAspirated);

    p.apply_engine_preset(EngineMode::Inline6B58);
    assert_eq!(p.material, ExhaustMaterial::Stainless304);
    assert_eq!(p.muffler, MufflerType::Sport);
    assert_eq!(p.gearbox, GearboxType::Auto);
    assert_eq!(p.induction, InductionType::SingleTurbo);

    p.apply_engine_preset(EngineMode::AmgM177V8);
    assert_eq!(p.material, ExhaustMaterial::Stainless304);
    assert_eq!(p.crossover, CrossoverType::HPipe);
    assert_eq!(p.gearbox, GearboxType::Dct);
    assert_eq!(p.induction, InductionType::TwinTurbo);

    p.apply_engine_preset(EngineMode::BmwM57I6);
    assert_eq!(p.material, ExhaustMaterial::Stainless304);
    assert_eq!(p.muffler, MufflerType::Sport);
    assert_eq!(p.gearbox, GearboxType::Auto);
    assert_eq!(p.induction, InductionType::SingleTurbo);

    p.apply_engine_preset(EngineMode::ScaniaDc16V8);
    assert_eq!(p.material, ExhaustMaterial::MildSteel);
    assert_eq!(p.muffler, MufflerType::StraightPipe);
    assert_eq!(p.header_preset, HeaderPreset::UnequalLength);
    assert!(p.engine_mode.spec().single_midpipe);
    assert_eq!(p.gearbox, GearboxType::Auto);
    assert_eq!(p.induction, InductionType::SingleTurbo);

    p.apply_engine_preset(EngineMode::SubaruEj257);
    assert_eq!(p.header_preset, HeaderPreset::UnequalLength);
    assert_eq!(p.induction, InductionType::SingleTurbo);
    assert_eq!(p.gearbox, GearboxType::Manual);

    p.apply_engine_preset(EngineMode::NissanVq37Vhr);
    assert_eq!(p.induction, InductionType::NaturallyAspirated);
    assert_eq!(p.gearbox, GearboxType::Manual);

    p.apply_engine_preset(EngineMode::AudiInline5);
    assert_eq!(p.induction, InductionType::SingleTurbo);
    assert_eq!(p.gearbox, GearboxType::Dct);

    p.apply_engine_preset(EngineMode::LexusLfaV10);
    assert_eq!(p.material, ExhaustMaterial::Titanium);
    assert_eq!(p.crossover, CrossoverType::XPipe);

    p.apply_engine_preset(EngineMode::FerrariV12);
    assert_eq!(p.material, ExhaustMaterial::Inconel);
    assert_eq!(p.crossover, CrossoverType::XPipe);

    p.apply_engine_preset(EngineMode::Mazda13bRotary);
    assert_eq!(p.induction, InductionType::TwinTurbo);
    assert_eq!(p.material, ExhaustMaterial::Titanium);
}

#[test]
fn cosworth_x_pipe_cancels_1_5x_half_order_compared_to_true_dual() {
    use rustfft::{num_complex::Complex, FftPlanner};
    let sr = 48_000u32;
    let n = 16_384usize;
    let mut planner = FftPlanner::<f32>::new();
    let fft = planner.plan_fft_forward(n);

    let measure_1_5x_vs_3x = |crossover: CrossoverType| -> (f32, f32) {
        let mut p = ControlParams::default();
        p.apply_engine_preset(EngineMode::EvenFire60);
        p.crossover = crossover;
        p.environment = EnvironmentPreset::DryMic;
        p.intake_plenum_enabled = false;
        p.load_mode = LoadMode::DynoHold;
        p.target_rpm = 4000.0;
        p.hold_to_rev = true;

        let mut proc = ExhaustDspProcessor::new(sr, p);
        for _ in 0..(sr / 2) {
            proc.next_stereo_sample();
        }
        // Measure Left tailpipe channel (`l`) specifically so mono air-sum doesn't hide TrueDual 1.5x!
        let mut buf = Vec::with_capacity(n);
        for i in 0..n {
            let (l, _) = proc.next_stereo_sample();
            let w = 0.5 * (1.0 - (2.0 * std::f32::consts::PI * i as f32 / (n - 1) as f32).cos());
            buf.push(Complex::new(l * w, 0.0));
        }
        let actual_rpm = proc.telemetry().actual_rpm;
        fft.process(&mut buf);
        let bin_hz = sr as f32 / n as f32;
        let band_peak = |target_hz: f32| -> f32 {
            let lo = ((target_hz * 0.92) / bin_hz).max(1.0) as usize;
            let hi = ((target_hz * 1.08) / bin_hz).min((n / 2 - 1) as f32) as usize;
            (lo..=hi).map(|k| buf[k].norm()).fold(0.0f32, f32::max)
        };
        let f15 = (actual_rpm / 60.0) * 1.5;
        let f30 = (actual_rpm / 60.0) * 3.0;
        (band_peak(f15), band_peak(f30))
    };

    let (td_15, td_30) = measure_1_5x_vs_3x(CrossoverType::TrueDual);
    let (xp_15, xp_30) = measure_1_5x_vs_3x(CrossoverType::XPipe);
    let td_ratio_db = 20.0 * ((td_15 + 1e-6) / (td_30 + 1e-6)).log10();
    let xp_ratio_db = 20.0 * ((xp_15 + 1e-6) / (xp_30 + 1e-6)).log10();
    assert!(
        xp_ratio_db < td_ratio_db - 6.0,
        "Cosworth X-Pipe should sharply attenuate bank-alternating 1.5x vs 3x compared to True Dual: TrueDual={td_ratio_db:+.1} dB, XPipe={xp_ratio_db:+.1} dB"
    );
}

#[test]
fn subaru_ej257_uel_header_produces_boxer_rumble_subharmonic_compared_to_el() {
    use rustfft::{num_complex::Complex, FftPlanner};
    let sr = 48_000u32;
    let n = 16_384usize;
    let mut planner = FftPlanner::<f32>::new();
    let fft = planner.plan_fft_forward(n);

    // On a 1-3-2-4 Boxer-4 (`Bank 0 = {0°,180°}`, `Bank 1 = {360°+Δ, 540°+Δ}`),
    // Equal-Length (Δ=0) cancels half-orders (`0.5x`, `1.5x`, `2.5x`), whereas
    // Unequal-Length (UEL) Bank-1 crossover lag breaks that cancellation -> massive 1.5x Boxer Rumble!
    let measure_1_5x_vs_2x = |hdr: HeaderPreset| -> f32 {
        let mut p = ControlParams::default();
        p.apply_engine_preset(EngineMode::SubaruEj257);
        p.header_preset = hdr;
        p.environment = EnvironmentPreset::DryMic;
        p.intake_plenum_enabled = false;
        p.load_mode = LoadMode::DynoHold;
        p.target_rpm = 3000.0;
        p.hold_to_rev = true;

        let mut proc = ExhaustDspProcessor::new(sr, p);
        for _ in 0..(sr / 2) {
            proc.next_stereo_sample();
        }
        let mut buf = Vec::with_capacity(n);
        for i in 0..n {
            let (l, r) = proc.next_stereo_sample();
            let w = 0.5 * (1.0 - (2.0 * std::f32::consts::PI * i as f32 / (n - 1) as f32).cos());
            buf.push(Complex::new(0.5 * (l + r) * w, 0.0));
        }
        let actual_rpm = proc.telemetry().actual_rpm;
        fft.process(&mut buf);
        let bin_hz = sr as f32 / n as f32;
        let band_peak = |ord: f32| -> f32 {
            let hz = (actual_rpm / 60.0) * ord;
            let lo = ((hz * 0.92) / bin_hz).max(1.0) as usize;
            let hi = ((hz * 1.08) / bin_hz).min((n / 2 - 1) as f32) as usize;
            (lo..=hi).map(|k| buf[k].norm()).fold(1e-6f32, f32::max)
        };
        20.0 * (band_peak(1.5) / band_peak(2.0)).log10()
    };

    let uel_db = measure_1_5x_vs_2x(HeaderPreset::UnequalLength);
    let el_db = measure_1_5x_vs_2x(HeaderPreset::EqualLength);
    assert!(
        uel_db > el_db + 8.0,
        "Subaru EJ257 UEL header must excite strong 1.5x Boxer Rumble vs EL: UEL={uel_db:+.1} dB, EL={el_db:+.1} dB"
    );
}

#[test]
fn flyby_doppler_shifts_frequency_and_pans_left_to_right() {
    use rustfft::{num_complex::Complex, FftPlanner};
    let sr = 48_000.0f32;
    let mut fb = FlybyProcessor::new(sr);
    fb.trigger_auto_pass(80.0); // span = 105.6 m

    let src_hz = 500.0f32;
    let speed_mps = 60.0f32; // ~216 km/h -> theoretical Doppler: 500 * 343/(343-60) = 606 Hz -> 425 Hz!
    let total_sec = 4.2f32;
    let total_n = (sr * total_sec) as usize;
    let mut out_l = Vec::with_capacity(total_n);
    let mut out_r = Vec::with_capacity(total_n);

    for i in 0..total_n {
        let s = (2.0 * std::f32::consts::PI * src_hz * (i as f32) / sr).sin();
        let (l, r, _) = fb.process(s, s, false, speed_mps, 7000.0, 9000.0, 80.0);
        out_l.push(l);
        out_r.push(r);
    }

    let measure_peak_hz = |slice: &[f32]| -> f32 {
        let n = slice.len();
        let mut planner = FftPlanner::<f32>::new();
        let fft = planner.plan_fft_forward(n);
        let mut buf: Vec<Complex<f32>> = slice
            .iter()
            .enumerate()
            .map(|(i, &x)| {
                let w =
                    0.5 * (1.0 - (2.0 * std::f32::consts::PI * i as f32 / (n - 1) as f32).cos());
                Complex::new(x * w, 0.0)
            })
            .collect();
        fft.process(&mut buf);
        let mut best_k = 1usize;
        let mut best_mag = 0.0f32;
        for (k, c) in buf.iter().enumerate().take(n / 2).skip(5) {
            let m = c.norm();
            if m > best_mag {
                best_mag = m;
                best_k = k;
            }
        }
        best_k as f32 * sr / n as f32
    };

    // Approach window (t = 0.7..1.05s, x ≈ -64..-43 m) vs Recede window (t = 2.6..2.95s, x ≈ +50..+71 m)
    let n_win = 16_384usize;
    let app_start = (sr * 0.70) as usize;
    let rec_start = (sr * 2.55) as usize;
    let f_approach = measure_peak_hz(&out_l[app_start..(app_start + n_win)]);
    let f_recede = measure_peak_hz(&out_r[rec_start..(rec_start + n_win)]);
    assert!(
        f_approach > 575.0 && f_approach < 620.0,
        "Approaching 500 Hz @ 60 m/s should Doppler-shift near ~604 Hz, got {f_approach:.1} Hz"
    );
    assert!(
        f_recede > 410.0 && f_recede < 445.0,
        "Receding 500 Hz @ 60 m/s should Doppler-shift near ~426 Hz, got {f_recede:.1} Hz"
    );

    // Stereo binaural panning: Left louder on approach, Right louder on recede!
    let rms = |s: &[f32]| (s.iter().map(|&x| x * x).sum::<f32>() / s.len() as f32).sqrt();
    assert!(
        rms(&out_l[app_start..(app_start + n_win)])
            > rms(&out_r[app_start..(app_start + n_win)]) * 2.5,
        "Approaching car should pan strongly Left"
    );
    assert!(
        rms(&out_r[rec_start..(rec_start + n_win)])
            > rms(&out_l[rec_start..(rec_start + n_win)]) * 2.5,
        "Receding car should pan strongly Right"
    );
}

#[test]
fn diesel_idles_stay_subsonic_without_spurious_blowing_flow() {
    let sr = 48_000u32;
    for mode in [
        EngineMode::VwTdiPdI4,
        EngineMode::BmwM57I6,
        EngineMode::Cummins6btI6,
        EngineMode::ScaniaDc16V8,
    ] {
        let mut p = ControlParams::default();
        p.apply_engine_preset(mode);
        let mut proc = ExhaustDspProcessor::new(sr, p);
        for _ in 0..sr {
            proc.next_stereo_sample();
        }
        let tel = proc.telemetry();
        assert!(
            tel.bulk_flow_mps < 14.0,
            "{mode:?} idle bulk flow should stay calm & subsonic (<14 m/s), got {:.1} m/s",
            tel.bulk_flow_mps
        );
        assert!(
            tel.boost_bar < 0.05,
            "{mode:?} should not build boost at idle, got {:.2} bar",
            tel.boost_bar
        );
    }
}

#[test]
fn engine_ignition_off_spins_down_to_zero_and_on_cranks_to_idle() {
    let sr = 48_000u32;
    let mut p = ControlParams::default();
    p.apply_engine_preset(EngineMode::BmwM57I6);
    p.mic_position = MicPosition::EngineBayIntake;
    let mut proc = ExhaustDspProcessor::new(sr, p);

    // 1. Run briefly at idle, then turn Ignition OFF -> must physically spin down to 0 RPM & silence!
    for _ in 0..(sr / 2) {
        proc.next_stereo_sample();
    }
    assert!(proc.telemetry().actual_rpm > 500.0);

    p.ignition_on = false;
    proc.update_params(p);
    for _ in 0..(sr * 2) {
        proc.next_stereo_sample();
    }
    let stopped_tel = proc.telemetry();
    assert!(
        stopped_tel.engine_stopped,
        "Engine should reach Stopped state after Ignition OFF"
    );
    assert!(
        stopped_tel.actual_rpm < 0.5,
        "Stopped engine must rest at 0 RPM, got {:.1}",
        stopped_tel.actual_rpm
    );

    // Measure 0.25s silence at 0 RPM
    let mut sum_sq = 0.0f64;
    let n_sil = (sr / 4) as usize;
    for _ in 0..n_sil {
        let (l, r) = proc.next_stereo_sample();
        sum_sq += (l as f64) * (l as f64) + (r as f64) * (r as f64);
    }
    let silent_rms = (sum_sq / (2.0 * n_sil as f64)).sqrt();
    assert!(
        silent_rms < 1e-4,
        "Engine at 0 RPM must be completely silent, got RMS = {silent_rms:.6}"
    );

    // 2. Hold Crank while Ignition OFF -> dry-cranks against real 0D compression without firing!
    p.hold_crank = true;
    proc.update_params(p);
    let mut dry_min = 9999.0f32;
    let mut dry_max = 0.0f32;
    let mut dry_sq = 0.0f64;
    for i in 0..sr {
        let (l, r) = proc.next_stereo_sample();
        if i > sr / 4 {
            let rpm = proc.telemetry().actual_rpm;
            dry_min = dry_min.min(rpm);
            dry_max = dry_max.max(rpm);
            dry_sq += (l as f64) * (l as f64) + (r as f64) * (r as f64);
        }
    }
    assert!(
        proc.telemetry().is_cranking,
        "Hold-Crank with Ignition OFF should stay cranking"
    );
    assert!(
        dry_min > 120.0 && dry_max < 290.0 && (dry_max - dry_min) > 10.0,
        "Real 0D compression should visibly modulate cranking RPM: {dry_min:.1}–{dry_max:.1} RPM"
    );
    let dry_rms = (dry_sq / (2.0 * (sr * 3 / 4) as f64)).sqrt();
    assert!(
        dry_rms > 0.008,
        "Starter motor + compression puffs must be clearly audible, got RMS={dry_rms:.4}"
    );

    // Release Hold Crank -> spins back down to 0 RPM
    p.hold_crank = false;
    proc.update_params(p);
    for _ in 0..sr {
        proc.next_stereo_sample();
    }
    assert!(
        proc.telemetry().engine_stopped,
        "Releasing dry crank should spin back down to Stopped"
    );

    // 3. Turn Ignition ON -> automatically cranks, catches, flares, and settles to idle!
    p.ignition_on = true;
    proc.update_params(p);
    assert!(
        proc.telemetry().is_cranking,
        "Turning Ignition ON from Stopped should start cranking"
    );
    let mut peak_rpm = 0.0f32;
    for _ in 0..(sr * 3) {
        proc.next_stereo_sample();
        peak_rpm = peak_rpm.max(proc.telemetry().actual_rpm);
    }
    let running_tel = proc.telemetry();
    assert!(!running_tel.is_cranking && !running_tel.engine_stopped);
    assert!(
        peak_rpm > 850.0,
        "Cold start should catch & flare cleanly above idle, got peak {peak_rpm:.0}"
    );
    assert!(
        running_tel.actual_rpm > 580.0 && running_tel.actual_rpm < 920.0,
        "Engine should settle near warm M57 idle, got {:.0} RPM",
        running_tel.actual_rpm
    );
}

#[test]
fn pre_phase4_physics_expansion_suite() {
    let sr = 48_000u32;

    // 1. Wildcard engine firing intervals & healthy operation
    assert_eq!(
        EngineMode::Gp250TwoStroke.firing_intervals_deg(),
        vec![180.0, 180.0]
    );
    assert_eq!(
        EngineMode::DucatiLTwin.firing_intervals_deg(),
        vec![270.0, 450.0]
    );
    assert_eq!(
        EngineMode::ToyotaGrYarisI3.firing_intervals_deg(),
        vec![240.0, 240.0, 240.0]
    );
    for mode in [
        EngineMode::Gp250TwoStroke,
        EngineMode::DucatiLTwin,
        EngineMode::ToyotaGrYarisI3,
    ] {
        let mut p = ControlParams::default();
        p.apply_engine_preset(mode);
        let mut proc = ExhaustDspProcessor::new(sr, p);
        for _ in 0..(sr / 2) {
            let (l, r) = proc.next_stereo_sample();
            assert!(l.is_finite() && r.is_finite());
        }
        p.hold_to_rev = true;
        proc.update_params(p);
        let mut max_rpm = 0.0f32;
        for _ in 0..(sr * 2) {
            proc.next_stereo_sample();
            max_rpm = max_rpm.max(proc.telemetry().actual_rpm);
        }
        assert!(
            max_rpm > mode.spec().redline_rpm * 0.85,
            "{mode:?} should rev cleanly toward redline, reached {max_rpm:.0}"
        );
    }

    // 2. Per-Cylinder Dead Compression Test during dry cranking (exact 720°-cycle DFT):
    //    Healthy 4-cyl has uniform compression every 180° (tiny 0.5x cycle-asymmetry component);
    //    killing compression on Cyl #1 removes 1 of every 4 troughs -> huge 0.5x (720°) ripple!
    let measure_crank_720_ripple = |fault_c1: CylinderFault| -> (f32, f32) {
        let mut p = ControlParams::default();
        p.apply_engine_preset(EngineMode::SubaruEj257);
        p.ignition_on = false;
        p.hold_crank = true;
        p.cyl_faults[0] = fault_c1;
        let mut proc = ExhaustDspProcessor::new(sr, p);
        let mut rpms = Vec::new();
        let start = (sr * 65 / 100) as usize;
        let total = (sr * 305 / 100) as usize;
        for i in 0..total {
            proc.next_stereo_sample();
            if i >= start && i % 48 == 0 {
                rpms.push(proc.telemetry().actual_rpm as f64);
            }
        }
        let n = rpms.len().max(1);
        let mean = rpms.iter().sum::<f64>() / n as f64;
        // Hann-windowed DFT magnitude at exact 720° cycle frequency (`mean / 120.0 Hz`, fs_sub = 1000 Hz)
        let f_720 = mean / 120.0;
        let mut re = 0.0f64;
        let mut im = 0.0f64;
        for (k, &r) in rpms.iter().enumerate() {
            let w =
                0.5 * (1.0 - (2.0 * std::f64::consts::PI * k as f64 / (n - 1).max(1) as f64).cos());
            let ang = 2.0 * std::f64::consts::PI * f_720 * (k as f64) / 1000.0;
            let x = (r - mean) * w;
            re += x * ang.cos();
            im -= x * ang.sin();
        }
        let amp_720 = (4.0 * (re * re + im * im).sqrt() / n as f64) as f32;
        (mean as f32, amp_720)
    };
    let (healthy_mean, healthy_720) = measure_crank_720_ripple(CylinderFault::Healthy);
    let (dead_mean, dead_720) = measure_crank_720_ripple(CylinderFault::LowCompression);
    assert!(
        dead_720 > healthy_720 * 10.0 + 1.5,
        "Dead compression cylinder should create strong 720°-cycle cranking asymmetry: healthy=({healthy_mean:.1}, 720_amp={healthy_720:.2}), dead=({dead_mean:.1}, 720_amp={dead_720:.2})"
    );

    // 3. 2-Step Launch Control / Anti-Lag builds boost at standstill + Screamer Pipe vents it!
    let mut p = ControlParams::default();
    p.apply_engine_preset(EngineMode::ToyotaGrYarisI3);
    p.launch_control_enabled = true;
    p.screamer_pipe_enabled = true;
    p.hold_to_rev = true;
    let mut proc = ExhaustDspProcessor::new(sr, p);
    let mut peak_launch_boost = 0.0f32;
    let mut saw_launch = false;
    let mut max_launch_rpm = 0.0f32;
    for _ in 0..(sr * 2) {
        proc.next_stereo_sample();
        let t = proc.telemetry();
        if t.launch_active {
            saw_launch = true;
        }
        peak_launch_boost = peak_launch_boost.max(t.boost_bar);
        max_launch_rpm = max_launch_rpm.max(t.actual_rpm);
    }
    assert!(
        saw_launch,
        "2-Step Launch Control should engage at WOT in Neutral"
    );
    assert!(
        max_launch_rpm < 5_000.0,
        "2-Step should hold launch RPM well below redline, got {max_launch_rpm:.0}"
    );
    assert!(
        peak_launch_boost > 0.35,
        "2-Step Anti-Lag should physically build standstill boost, got +{peak_launch_boost:.2} bar"
    );

    // 4. Dynamic Valved Muffler stays closed at idle & snaps open at WOT!
    let mut pv = ControlParams::default();
    pv.apply_engine_preset(EngineMode::Boxer6);
    pv.muffler = MufflerType::Valved;
    let mut pv_proc = ExhaustDspProcessor::new(sr, pv);
    for _ in 0..(sr / 2) {
        pv_proc.next_stereo_sample();
    }
    assert!(
        pv_proc.telemetry().exhaust_valve_open < 0.15,
        "Valved exhaust should stay closed at idle"
    );
    pv.hold_to_rev = true;
    pv_proc.update_params(pv);
    for _ in 0..(sr * 3 / 2) {
        pv_proc.next_stereo_sample();
    }
    assert!(
        pv_proc.telemetry().exhaust_valve_open > 0.85,
        "Valved exhaust should open cleanly under WOT pull"
    );
}

#[test]
fn swappable_intake_architectures_produce_distinct_acoustic_signatures() {
    let sr = 48_000u32;
    let measure_intake = |intake: IntakeType| -> (f32, f32, f32) {
        let mut p = ControlParams::default();
        p.apply_engine_preset(EngineMode::BmwS65V8);
        p.mic_position = MicPosition::EngineBayIntake;
        p.load_mode = LoadMode::DynoHold;
        p.target_rpm = 5_500.0;
        p.intake_type = intake;
        p.hold_to_rev = true;
        let mut proc = ExhaustDspProcessor::new(sr, p);
        // Settle 0.6s then measure 0.5s RMS & high-mid energy (>1.0 kHz)
        for _ in 0..(sr * 6 / 10) {
            proc.next_stereo_sample();
        }
        let n = 16_384usize;
        let mut buf = Vec::with_capacity(n);
        let mut sum_sq = 0.0f64;
        for _ in 0..n {
            let (l, r) = proc.next_stereo_sample();
            let m = 0.5 * (l + r);
            sum_sq += (m as f64) * (m as f64);
            buf.push(m);
        }
        let rms = (sum_sq / n as f64).sqrt() as f32;
        let mut planner = rustfft::FftPlanner::<f32>::new();
        let fft = planner.plan_fft_forward(n);
        let mut cbuf: Vec<rustfft::num_complex::Complex<f32>> = buf
            .iter()
            .enumerate()
            .map(|(i, &s)| {
                let w =
                    0.5 * (1.0 - (2.0 * std::f32::consts::PI * i as f32 / (n - 1) as f32).cos());
                rustfft::num_complex::Complex::new(s * w, 0.0)
            })
            .collect();
        fft.process(&mut cbuf);
        let bin_hz = sr as f32 / n as f32;
        let mut tot = 1e-12f64;
        let mut hf = 0.0f64;
        let mut log_sum = 0.0f64;
        let mut bin_cnt = 0usize;
        for (k, c) in cbuf.iter().enumerate().take(n / 2).skip(1) {
            let f = k as f32 * bin_hz;
            if (40.0..=8_000.0).contains(&f) {
                let e = c.norm_sqr() as f64;
                tot += e;
                log_sum += (e + 1e-18).ln();
                bin_cnt += 1;
                if f >= 1_000.0 {
                    hf += e;
                }
            }
        }
        let mean_e = tot / bin_cnt.max(1) as f64;
        let flatness = ((log_sum / bin_cnt.max(1) as f64).exp() / (mean_e + 1e-18)) as f32;
        (rms, (100.0 * hf / tot) as f32, flatness)
    };

    let (stock_rms, stock_hf, _) = measure_intake(IntakeType::StockAirbox);
    let (cone_rms, _cone_hf, _) = measure_intake(IntakeType::ConeFilter);
    let (cai_rms, _cai_hf, _) = measure_intake(IntakeType::ColdAirIntake);
    let (carbon_rms, carbon_hf, _) = measure_intake(IntakeType::ItbCarbonPlenum);
    let (open_rms, open_hf, open_flat) = measure_intake(IntakeType::OpenItbs);

    assert!(
        cone_rms > stock_rms * 1.15 && cai_rms > stock_rms * 1.15 && carbon_rms > stock_rms * 1.15,
        "Performance intakes should radiate significantly louder than sealed StockAirbox: stock={stock_rms:.4}, cone={cone_rms:.4}, cai={cai_rms:.4}, carbon={carbon_rms:.4}"
    );
    let stock_hf_pow = stock_rms * stock_rms * stock_hf;
    let open_hf_pow = open_rms * open_rms * open_hf;
    assert!(
        open_rms > stock_rms * 1.35 && open_hf_pow > stock_hf_pow * 2.5 && open_hf > carbon_hf * 2.5,
        "Open ITBs should deliver widest unfiltered >1 kHz velocity-stack harmonic bite: stock_hf={stock_hf:.1}%, carbon_hf={carbon_hf:.1}%, open_hf={open_hf:.1}%"
    );
    assert!(
        open_flat < 0.025,
        "Open ITBs must stay harmonically tonal with zero static/white-noise fuzz (flatness={open_flat:.4})"
    );
}

#[test]
fn phase4_custom_engine_builder_all_blueprints_and_live_morph_run_cleanly() {
    let sr = 48_000u32;

    // 1. All 5 exotic blueprints must idle cleanly, rev past 82% of custom redline at WOT,
    //    and stay strictly finite across 0D thermodynamics + 1D waveguide!
    for bp in [
        CustomBlueprint::Mazda787bFourRotor,
        CustomBlueprint::F1V10,
        CustomBlueprint::MotoGpCrossplaneI4,
        CustomBlueprint::Gp500TwoStrokeV4,
        CustomBlueprint::DieselV12,
    ] {
        let mut p = ControlParams::default();
        p.apply_custom_blueprint(bp);
        p.load_mode = LoadMode::Neutral;
        let spec = p.active_spec();
        let mut proc = ExhaustDspProcessor::new(sr, p);

        // Settle 0.35s idle
        for _ in 0..(sr * 35 / 100) {
            let (l, r) = proc.next_stereo_sample();
            assert!(
                l.is_finite() && r.is_finite(),
                "{bp:?} produced non-finite sample at idle"
            );
        }
        let idle_rpm = proc.telemetry().actual_rpm;
        assert!(
            idle_rpm > spec.idle_rpm * 0.60 && idle_rpm < spec.idle_rpm * 1.45,
            "{bp:?} idle drifted unexpectedly: got {idle_rpm:.0} vs target {:.0}",
            spec.idle_rpm
        );

        // 1.6s WOT pull in Neutral -> must rev briskly toward redline!
        p.hold_to_rev = true;
        proc.update_params(p);
        let mut max_rpm = 0.0f32;
        let mut sum_sq = 0.0f64;
        let n_wot = (sr as usize) * 16 / 10;
        for _ in 0..n_wot {
            let (l, r) = proc.next_stereo_sample();
            assert!(
                l.is_finite() && r.is_finite(),
                "{bp:?} produced non-finite sample at WOT"
            );
            sum_sq += (l as f64) * (l as f64) + (r as f64) * (r as f64);
            max_rpm = max_rpm.max(proc.telemetry().actual_rpm);
        }
        let rms = (sum_sq / (2 * n_wot) as f64).sqrt();
        assert!(
            max_rpm > spec.redline_rpm * 0.82,
            "{bp:?} failed to pull briskly toward redline: max={max_rpm:.0} vs redline={:.0}",
            spec.redline_rpm
        );
        assert!(
            rms > 0.015,
            "{bp:?} produced near-silent audio at WOT (rms={rms:.4})"
        );
    }

    // 2. Verify physical flywheel inertia direction (heavier flywheel_scale -> lower inverse inertia)
    //    and realistic heavy 7.0L V12 diesel rotational mass!
    let d_v12 = CustomEngineConfig::from_blueprint(CustomBlueprint::DieselV12);
    assert!(
        d_v12.build_spec().inertia_factor < 18.0,
        "7.0L V12 Diesel should have heavy diesel rotational mass (inertia_factor={:.1})",
        d_v12.build_spec().inertia_factor
    );
    let mut d_heavy = d_v12;
    d_heavy.flywheel_scale = 2.0;
    assert!(
        d_heavy.build_spec().inertia_factor < d_v12.build_spec().inertia_factor * 0.75,
        "Increasing flywheel_scale must strictly increase rotational inertia (lower inertia_factor)"
    );

    // 3. Cloning a factory engine into Custom preserves its exact bore/stroke/redline/cylinders
    //    and live-morphing cylinder count on the fly stays strictly finite!
    let mut p = ControlParams::default();
    p.apply_engine_preset(EngineMode::BmwS65V8);
    p.clone_current_to_custom();
    assert_eq!(p.engine_mode, EngineMode::Custom);
    assert_eq!(p.active_spec().num_cylinders, 8);
    assert_eq!(p.active_spec().displacement_cc, 3999);

    let mut proc = ExhaustDspProcessor::new(sr, p);
    for &cnt in &[10u8, 12, 4, 3, 6] {
        if cnt == 3 {
            p.custom_engine.layout = crate::engine::CustomLayout::Inline;
        } else {
            p.custom_engine.layout = crate::engine::CustomLayout::Vee;
        }
        p.custom_engine.num_cylinders = cnt;
        p.hold_to_rev = true;
        proc.update_params(p);
        for _ in 0..(sr / 5) {
            let (l, r) = proc.next_stereo_sample();
            assert!(
                l.is_finite() && r.is_finite(),
                "Live morph to {cnt} cyl produced non-finite audio"
            );
        }
    }
}

#[test]
fn wankel_787b_four_rotor_produces_pure_4x_harmonic_series_without_2x_contamination() {
    let sr = 48_000u32;
    let mut p = ControlParams::default();
    p.apply_custom_blueprint(CustomBlueprint::Mazda787bFourRotor);
    p.load_mode = LoadMode::DynoHold;
    p.target_rpm = 8_600.0;
    p.hold_to_rev = true;

    let mut proc = ExhaustDspProcessor::new(sr, p);
    for _ in 0..(sr * 7 / 10) {
        let _ = proc.next_stereo_sample();
    }
    let n = sr as usize / 2;
    let mut mono = Vec::with_capacity(n);
    for _ in 0..n {
        let (l, r) = proc.next_stereo_sample();
        mono.push(0.5 * (l + r));
    }
    let f1 = proc.telemetry().actual_rpm / 60.0;
    let mag_at = |f_hz: f32| -> f32 {
        let w = 2.0 * std::f64::consts::PI * (f_hz as f64) / (sr as f64);
        let (mut re, mut im) = (0.0f64, 0.0f64);
        for (i, &x) in mono.iter().enumerate() {
            let a = w * (i as f64);
            re += (x as f64) * a.cos();
            im += (x as f64) * a.sin();
        }
        ((re * re + im * im).sqrt() / (n as f64)) as f32
    };
    let m2 = mag_at(f1 * 2.0);
    let m4 = mag_at(f1 * 4.0);
    let m8 = mag_at(f1 * 8.0);
    assert!(
        m4 > m2 * 5.0,
        "787B 4-rotor must have pure 4x firing order without bogus 2x bank asymmetry (m4={m4:.5}, m2={m2:.5})"
    );
    assert!(
        m8 > m4 * 0.45,
        "787B 4-rotor must sustain strong 8x harmonic scream at 8600 RPM (m8={m8:.5}, m4={m4:.5})"
    );
}

#[test]
fn switching_from_high_idle_race_engine_to_diesel_resets_target_and_idles_smoothly() {
    let sr = 48_000u32;
    let mut p = ControlParams::default();
    p.apply_custom_blueprint(CustomBlueprint::Mazda787bFourRotor);
    assert!(p.target_rpm >= 1800.0);

    for mode in [
        EngineMode::VwTdiPdI4,
        EngineMode::BmwM57I6,
        EngineMode::Cummins6btI6,
        EngineMode::ScaniaDc16V8,
    ] {
        let expected_idle = mode.spec().idle_rpm;
        p.apply_engine_preset(mode);
        assert!(
            (p.target_rpm - expected_idle).abs() < 1.0,
            "{mode:?} should reset target_rpm to factory idle {expected_idle}, got {}",
            p.target_rpm
        );
        let mut proc = ExhaustDspProcessor::new(sr, p);
        for _ in 0..(sr * 2) {
            let _ = proc.next_stereo_sample();
        }
        let settled = proc.telemetry().actual_rpm;
        assert!(
            (settled - expected_idle).abs() < 80.0,
            "{mode:?} should settle smoothly near {expected_idle} RPM, got {settled:.1}"
        );
    }
}

#[test]
fn diesel_injection_architectures_produce_distinct_4cyl_vs_6cyl_bay_acoustics() {
    let sr = 48_000u32;
    let a_weight_sq = |f: f64| -> f64 {
        let f2 = f * f;
        let num = 12194.0f64.powi(2) * f2 * f2;
        let den = (f2 + 20.6f64.powi(2))
            * ((f2 + 107.7f64.powi(2)) * (f2 + 737.9f64.powi(2))).sqrt()
            * (f2 + 12194.0f64.powi(2));
        let ra = num / den.max(1e-30);
        let f0 = 1000.0f64 * 1000.0;
        let ra0 = (12194.0f64.powi(2) * f0 * f0)
            / ((f0 + 20.6f64.powi(2))
                * ((f0 + 107.7f64.powi(2)) * (f0 + 737.9f64.powi(2))).sqrt()
                * (f0 + 12194.0f64.powi(2)));
        (ra / ra0).powi(2)
    };
    let measure = |mode: EngineMode, mic: MicPosition| -> (f64, f64, f64, f64, f64) {
        let mut p = ControlParams::default();
        p.apply_engine_preset(mode);
        p.mic_position = mic;
        let mut proc = ExhaustDspProcessor::new(sr, p);
        for _ in 0..(sr * 2) {
            let _ = proc.next_stereo_sample();
        }
        let n = 32_768usize;
        let mut buf = Vec::with_capacity(n);
        for _ in 0..n {
            let (l, r) = proc.next_stereo_sample();
            buf.push(0.5 * (l + r));
        }
        let rms = (buf.iter().map(|&x| (x as f64).powi(2)).sum::<f64>() / n as f64).sqrt();
        let peak = buf.iter().map(|x| x.abs()).fold(0.0f32, f32::max) as f64;
        let cf = peak / rms.max(1e-12);
        let mut planner = rustfft::FftPlanner::<f32>::new();
        let fft = planner.plan_fft_forward(n);
        let mut data: Vec<rustfft::num_complex::Complex<f32>> = buf
            .iter()
            .enumerate()
            .map(|(i, &x)| {
                let w =
                    0.5 * (1.0 - (2.0 * std::f32::consts::PI * i as f32 / (n as f32 - 1.0)).cos());
                rustfft::num_complex::Complex::new(x * w, 0.0)
            })
            .collect();
        fft.process(&mut data);
        let df = sr as f64 / n as f64;
        let mut sum_u = 0.0f64;
        let mut sum_a = 0.0f64;
        let mut b_low = 0.0f64;
        let mut b_hi = 0.0f64;
        for (k, c) in data.iter().enumerate().take(n / 2).skip(1) {
            let f = k as f64 * df;
            if !(20.0..=12_000.0).contains(&f) {
                continue;
            }
            let pwr = (c.re as f64).powi(2) + (c.im as f64).powi(2);
            sum_u += pwr;
            sum_a += pwr * a_weight_sq(f);
            if f < 500.0 {
                b_low += pwr;
            } else if (1000.0..4000.0).contains(&f) {
                b_hi += pwr;
            }
        }
        let dbfs = 20.0 * rms.max(1e-12).log10();
        let dba = dbfs + 10.0 * (sum_a / sum_u.max(1e-18)).max(1e-12).log10();
        let tot = sum_u.max(1e-18);
        (dbfs, dba, cf, 100.0 * b_low / tot, 100.0 * b_hi / tot)
    };

    let (b58_rms, b58_dba, b58_cf, _, _) =
        measure(EngineMode::Inline6B58, MicPosition::EngineBayIntake);
    let (f20_rms, f20_dba, f20_cf, _, _) =
        measure(EngineMode::Inline4S2000, MicPosition::EngineBayIntake);
    let (vw_rms, vw_dba, vw_cf, vw_low500, vw_hi) =
        measure(EngineMode::VwTdiPdI4, MicPosition::EngineBayIntake);
    let (m57_rms, m57_dba, m57_cf, m57_low500, m57_hi) =
        measure(EngineMode::BmwM57I6, MicPosition::EngineBayIntake);
    let (cum_rms, cum_dba, cum_cf, cum_low500, cum_hi) =
        measure(EngineMode::Cummins6btI6, MicPosition::EngineBayIntake);

    let (_, _, _, _, vw_tp_hi) = measure(EngineMode::VwTdiPdI4, MicPosition::Tailpipe);
    let (_, _, _, _, m57_tp_hi) = measure(EngineMode::BmwM57I6, MicPosition::Tailpipe);
    let (_, _, _, _, cum_tp_hi) = measure(EngineMode::Cummins6btI6, MicPosition::Tailpipe);

    println!("PETROL B58  BAY: RMS={b58_rms:5.1}dB dBA={b58_dba:5.1}dB CF={b58_cf:.2}");
    println!("PETROL F20C BAY: RMS={f20_rms:5.1}dB dBA={f20_dba:5.1}dB CF={f20_cf:.2}");
    println!("DIESEL VW   BAY: RMS={vw_rms:5.1}dB dBA={vw_dba:5.1}dB CF={vw_cf:.2} <500={vw_low500:.1}% 1-4k={vw_hi:.2}% (tp={vw_tp_hi:.2}%)");
    println!("DIESEL M57  BAY: RMS={m57_rms:5.1}dB dBA={m57_dba:5.1}dB CF={m57_cf:.2} <500={m57_low500:.1}% 1-4k={m57_hi:.2}% (tp={m57_tp_hi:.2}%)");
    println!("DIESEL 6BT  BAY: RMS={cum_rms:5.1}dB dBA={cum_dba:5.1}dB CF={cum_cf:.2} <500={cum_low500:.1}% 1-4k={cum_hi:.2}% (tp={cum_tp_hi:.2}%)");

    // 1. Monotonic injection clatter ladder: PD 4-cyl > Mechanical DI 6-cyl > Pilot Common-Rail 6-cyl
    assert!(
        vw_hi > cum_hi * 1.20 && cum_hi > m57_hi * 1.8,
        "Expected PD > MechDI > CommonRail 1-4 kHz clatter (vw={vw_hi:.2}%, 6bt={cum_hi:.2}%, m57={m57_hi:.2}%)"
    );
    assert!(
        m57_low500 > 85.0 && cum_low500 > vw_low500,
        "I6 diesels should carry deeper <500 Hz body than 1.9 TDI I4 (m57={m57_low500:.1}%, 6bt={cum_low500:.1}%, vw={vw_low500:.1}%)"
    );
    // 2. Petrol vs Diesel Engine Bay gain parity (realistic +5..+15 dBA diesel lift, never +20 dBA blast!)
    let m57_delta = m57_dba - b58_dba;
    let vw_delta = vw_dba - f20_dba;
    let cum_delta = cum_dba - b58_dba;
    assert!(
        (5.0..=14.0).contains(&m57_delta)
            && (7.0..=15.0).contains(&vw_delta)
            && (7.0..=15.0).contains(&cum_delta),
        "Diesel bay idle should sit realistically +5..+15 dBA above petrol (m57={m57_delta:+.1}, vw={vw_delta:+.1}, 6bt={cum_delta:+.1} dBA)"
    );
    // 3. Cohesive cast-iron waveform crest factor (no isolated drumstick spikes!)
    assert!(
        m57_cf < 6.2 && vw_cf < 6.5 && cum_cf < 6.2,
        "Diesel bay crest factor must stay cohesive & natural (m57={m57_cf:.2}, vw={vw_cf:.2}, 6bt={cum_cf:.2})"
    );
    // 4. Tailpipe clatter stays virtually inaudible across all diesels
    assert!(
        m57_tp_hi < 0.5 && vw_tp_hi < 0.8 && cum_tp_hi < 0.8,
        "Tailpipe clatter must remain tucked (m57={m57_tp_hi:.2}%, vw={vw_tp_hi:.2}%, 6bt={cum_tp_hi:.2}%)"
    );
}

#[test]
fn scania_dc16_v8_uel_single_pipe_produces_authentic_cross_plane_chop_and_6x_bark() {
    let sr = 48_000u32;
    let run_scania = |hdr: HeaderPreset, dyno_rpm: Option<f32>| -> (f32, [f64; 10], [f64; 4]) {
        let mut p = ControlParams::default();
        p.apply_engine_preset(EngineMode::ScaniaDc16V8);
        p.header_preset = hdr;
        p.mic_position = MicPosition::Tailpipe;
        if let Some(rpm) = dyno_rpm {
            p.load_mode = LoadMode::DynoHold;
            p.target_rpm = rpm;
            p.hold_to_rev = true;
        }
        let mut proc = ExhaustDspProcessor::new(sr, p);
        for _ in 0..(sr * 2) {
            let _ = proc.next_stereo_sample();
        }
        let n = 32_768usize;
        let mut buf = Vec::with_capacity(n);
        for _ in 0..n {
            let (l, r) = proc.next_stereo_sample();
            buf.push(0.5 * (l + r));
        }
        let rpm = proc.telemetry().actual_rpm;
        let mut planner = rustfft::FftPlanner::<f32>::new();
        let fft = planner.plan_fft_forward(n);
        let mut data: Vec<rustfft::num_complex::Complex<f32>> = buf
            .iter()
            .enumerate()
            .map(|(i, &x)| {
                let w =
                    0.5 * (1.0 - (2.0 * std::f32::consts::PI * i as f32 / (n as f32 - 1.0)).cos());
                rustfft::num_complex::Complex::new(x * w, 0.0)
            })
            .collect();
        fft.process(&mut data);
        let df = sr as f64 / n as f64;
        let f1 = rpm as f64 / 60.0;
        let orders = [1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 5.0, 6.0, 8.0];
        let mut mags = [0.0f64; 10];
        for (oi, &ord) in orders.iter().enumerate() {
            let fc = f1 * ord;
            let k0 = ((fc - 4.0) / df).max(1.0) as usize;
            let k1 = ((fc + 4.0) / df).min((n / 2 - 1) as f64) as usize;
            let mut best = 0.0f64;
            for c in &data[k0..=k1] {
                let m = ((c.re as f64).powi(2) + (c.im as f64).powi(2)).sqrt();
                if m > best {
                    best = m;
                }
            }
            mags[oi] = best;
        }
        let mut bands = [0.0f64; 4]; // 20-80, 80-200, 200-500, 500-2k
        for (k, c) in data.iter().enumerate().take(n / 2).skip(1) {
            let f = k as f64 * df;
            if !(20.0..=2000.0).contains(&f) {
                continue;
            }
            let pwr = (c.re as f64).powi(2) + (c.im as f64).powi(2);
            if f < 80.0 {
                bands[0] += pwr;
            } else if f < 200.0 {
                bands[1] += pwr;
            } else if f < 500.0 {
                bands[2] += pwr;
            } else {
                bands[3] += pwr;
            }
        }
        let tot = (bands[0] + bands[1] + bands[2] + bands[3]).max(1e-18);
        for b in &mut bands {
            *b = 100.0 * *b / tot;
        }
        (rpm, mags, bands)
    };

    let (rpm_idle, m_idle, b_idle) = run_scania(HeaderPreset::UnequalLength, None);
    let (rpm_uel, m_uel, b_uel) = run_scania(HeaderPreset::UnequalLength, Some(1450.0));
    let (rpm_el, m_el, b_el) = run_scania(HeaderPreset::EqualLength, Some(1450.0));

    let m4_uel = m_uel[6].max(1e-9);
    let m4_el = m_el[6].max(1e-9);
    // Cross-plane V8 per-bank 90°–180°–270°–180° uneven firing lives primarily on half-orders
    // (1.5x, 2.5x, 3.5x) plus intra-bank log-manifold 2x/3x/6x asymmetry!
    let half_uel = (m_uel[1] + m_uel[3] + m_uel[5]) / m4_uel;
    let half_el = (m_el[1] + m_el[3] + m_el[5]) / m4_el;
    let sub_uel = (m_uel[1] + m_uel[2] + m_uel[3] + m_uel[4] + m_uel[5] + m_uel[8]) / m4_uel;
    let sub_el = (m_el[1] + m_el[2] + m_el[3] + m_el[4] + m_el[5] + m_el[8]) / m4_el;

    println!(
        "SCANIA UEL IDLE ({rpm_idle:.0}): 1.5x={:.2} 2x={:.2} 2.5x={:.2} 3.5x={:.2} 4x=1.00 6x={:.2} 8x={:.2} | 20-80={:.1}% 80-200={:.1}% 200-500={:.1}%",
        m_idle[1]/m_idle[6].max(1e-9), m_idle[2]/m_idle[6].max(1e-9), m_idle[3]/m_idle[6].max(1e-9),
        m_idle[5]/m_idle[6].max(1e-9), m_idle[8]/m_idle[6].max(1e-9), m_idle[9]/m_idle[6].max(1e-9),
        b_idle[0], b_idle[1], b_idle[2]
    );
    println!(
        "SCANIA UEL 1450 ({rpm_uel:.0}): 1.5x={:.2} 2x={:.2} 2.5x={:.2} 3.5x={:.2} 4x=1.00 6x={:.2} 8x={:.2} | 20-80={:.1}% 80-200={:.1}% 200-500={:.1}% (half={half_uel:.2})",
        m_uel[1]/m4_uel, m_uel[2]/m4_uel, m_uel[3]/m4_uel, m_uel[5]/m4_uel, m_uel[8]/m4_uel, m_uel[9]/m4_uel,
        b_uel[0], b_uel[1], b_uel[2]
    );
    println!(
        "SCANIA EL  1450 ({rpm_el:.0}): 1.5x={:.2} 2x={:.2} 2.5x={:.2} 3.5x={:.2} 4x=1.00 6x={:.2} 8x={:.2} | 20-80={:.1}% 80-200={:.1}% 200-500={:.1}% (half={half_el:.2})",
        m_el[1]/m4_el, m_el[2]/m4_el, m_el[3]/m4_el, m_el[5]/m4_el, m_el[8]/m4_el, m_el[9]/m4_el,
        b_el[0], b_el[1], b_el[2]
    );

    // Authentic UEL cross-bank Scania V8 single-pipe must preserve dramatic cross-plane half-order
    // chop (1.5x/2.5x/3.5x uneven bank orders) compared to symmetric equal-length cancellation!
    assert!(
        half_uel > half_el * 2.5 && half_uel > 0.45 && sub_uel > sub_el * 1.8,
        "Scania UEL single-pipe must preserve strong cross-plane half-order V8 chop (half_uel={half_uel:.2}, half_el={half_el:.2})"
    );
    // Deep 16.4L low-end weight at 550 RPM idle (<80 Hz dominant!)
    assert!(
        b_idle[0] > 55.0,
        "Scania 16.4L idle must carry thunderous sub-80 Hz V8 weight, got {:.1}%",
        b_idle[0]
    );
}

#[test]
fn cold_soak_indicator_diagram_and_exhaust_turbine_whistle_behave_physically() {
    let sr = 48_000u32;

    // 1. Live Indicator Diagram (P-theta / P-V) + Cold-Soak vs Heat-Soak Arrhenius delay:
    //    Cold-soaked BMW M57 Common-Rail has quenched pilot pre-heat & longer Arrhenius delay,
    //    producing measurably crisper 500-4kHz cold clatter than a heat-soaked 92°C engine!
    let run_diesel_temp = |heat: f32, fault: CylinderFault| -> (IndicatorFrame, f64) {
        let mut p = ControlParams::default();
        p.apply_engine_preset(EngineMode::BmwM57I6);
        p.mic_position = MicPosition::EngineBayIntake;
        p.cyl_faults[0] = fault;
        p.temp_override_target = heat;
        p.temp_override_seq = 1;
        let mut proc = ExhaustDspProcessor::new(sr, p);
        for _ in 0..(sr * 2) {
            let _ = proc.next_stereo_sample();
        }
        let n = 16_384usize;
        let mut planner = rustfft::FftPlanner::<f32>::new();
        let fft = planner.plan_fft_forward(n);
        let mut data: Vec<rustfft::num_complex::Complex<f32>> = (0..n)
            .map(|i| {
                let (l, r) = proc.next_stereo_sample();
                let w =
                    0.5 * (1.0 - (2.0 * std::f32::consts::PI * i as f32 / (n as f32 - 1.0)).cos());
                rustfft::num_complex::Complex::new(0.5 * (l + r) * w, 0.0)
            })
            .collect();
        fft.process(&mut data);
        let df = sr as f64 / n as f64;
        let mut clatter_pwr = 0.0f64;
        for (k, c) in data.iter().enumerate().take(n / 2).skip(1) {
            let f = k as f64 * df;
            if (500.0..=4000.0).contains(&f) {
                clatter_pwr += (c.re as f64).powi(2) + (c.im as f64).powi(2);
            }
        }
        (proc.indicator_frame(), clatter_pwr.sqrt())
    };

    let (ind_cold, clatter_cold) = run_diesel_temp(0.04, CylinderFault::Healthy);
    let (ind_hot, clatter_hot) = run_diesel_temp(0.93, CylinderFault::Healthy);
    let (ind_dead, _) = run_diesel_temp(0.50, CylinderFault::LowCompression);

    assert!(
        ind_cold.peak_p_bar > 30.0 && ind_hot.peak_p_bar > 30.0,
        "Healthy diesel Cyl 1 must show high firing pressure (cold={:.1}, hot={:.1} bar)",
        ind_cold.peak_p_bar,
        ind_hot.peak_p_bar
    );
    assert!(
        ind_dead.peak_p_bar < ind_hot.peak_p_bar * 0.45,
        "LowCompression fault must collapse Cyl 1 indicator trace (dead={:.1}, healthy={:.1} bar)",
        ind_dead.peak_p_bar,
        ind_hot.peak_p_bar
    );
    assert!(
        clatter_cold > clatter_hot * 1.12,
        "Cold-soak Arrhenius delay & cold piston clearance must produce crisper 500-4kHz cold clatter (cold={clatter_cold:.4}, hot={clatter_hot:.4})"
    );

    // 2. Exhaust-side turbine whistle & VGT open-pipe presence at Tailpipe:
    //    Straight-piped uncatted BMW M57 under boost must radiate markedly more 1–4.5 kHz
    //    exhaust-side turbine shear than a catted Touring-silenced M57!
    let measure_tail_turbo_hi = |muffler: MufflerType, cat: bool| -> f64 {
        let mut p = ControlParams::default();
        p.apply_engine_preset(EngineMode::BmwM57I6);
        p.mic_position = MicPosition::Tailpipe;
        p.muffler = muffler;
        p.cat_enabled = cat;
        p.load_mode = LoadMode::DynoHold;
        p.target_rpm = 3000.0;
        p.hold_to_rev = true;
        let mut proc = ExhaustDspProcessor::new(sr, p);
        for _ in 0..(sr * 2) {
            let _ = proc.next_stereo_sample();
        }
        let n = 16_384usize;
        let mut planner = rustfft::FftPlanner::<f32>::new();
        let fft = planner.plan_fft_forward(n);
        let mut data: Vec<rustfft::num_complex::Complex<f32>> = (0..n)
            .map(|i| {
                let (l, r) = proc.next_stereo_sample();
                let w =
                    0.5 * (1.0 - (2.0 * std::f32::consts::PI * i as f32 / (n as f32 - 1.0)).cos());
                rustfft::num_complex::Complex::new(0.5 * (l + r) * w, 0.0)
            })
            .collect();
        fft.process(&mut data);
        let df = sr as f64 / n as f64;
        let mut hi = 0.0f64;
        for (k, c) in data.iter().enumerate().take(n / 2).skip(1) {
            let f = k as f64 * df;
            if (1200.0..=5000.0).contains(&f) {
                hi += (c.re as f64).powi(2) + (c.im as f64).powi(2);
            }
        }
        hi.sqrt()
    };
    let hi_open = measure_tail_turbo_hi(MufflerType::StraightPipe, false);
    let hi_tour = measure_tail_turbo_hi(MufflerType::Touring, true);
    assert!(
        hi_open > hi_tour * 1.35,
        "Straight-piped uncatted turbo diesel must radiate stronger exhaust-side turbine whistle even after Touring makeup gain (open={hi_open:.4}, touring={hi_tour:.4})"
    );
}

#[test]
fn dyno_pull_sweeps_to_redline_and_fault_reduces_live_torque() {
    let sr = 48_000u32;
    let run_pull_peak_tq = |fault: CylinderFault| -> (f32, f32, f32) {
        let mut p = ControlParams::default();
        p.apply_engine_preset(EngineMode::EvenFire60);
        p.load_mode = LoadMode::DynoPull;
        p.cyl_faults[0] = fault;
        p.dyno_pull_seq = 1;
        let mut proc = ExhaustDspProcessor::new(sr, p);
        let mut saw_active = false;
        let mut max_rpm = 0.0f32;
        let mut max_tq = 0.0f32;
        let mut max_hp = 0.0f32;
        // 6.5 s covers settle (~0.4 s) + 5.2 s WOT sweep + lift-off
        for step in 0..(sr * 6 + sr / 2) {
            let (l, r) = proc.next_stereo_sample();
            assert!(l.is_finite() && r.is_finite());
            if step % 480 == 0 {
                let t = proc.telemetry();
                if t.dyno_pull_active {
                    saw_active = true;
                }
                max_rpm = max_rpm.max(t.actual_rpm);
                max_tq = max_tq.max(t.torque_nm);
                max_hp = max_hp.max(t.power_hp);
            }
        }
        assert!(saw_active, "Dyno Pull sweep should become active");
        (max_rpm, max_tq, max_hp)
    };

    let (rpm_ok, tq_ok, hp_ok) = run_pull_peak_tq(CylinderFault::Healthy);
    let (_, tq_fault, _) = run_pull_peak_tq(CylinderFault::NoSpark);
    assert!(
        rpm_ok > 6_200.0,
        "Automated Dyno Pull should sweep Cosworth V6 near 6800 RPM redline, got {rpm_ok:.0}"
    );
    assert!(
        tq_ok > 140.0 && hp_ok > 120.0,
        "Expected realistic calibrated dyno output, got {tq_ok:.1} Nm / {hp_ok:.1} hp"
    );
    assert!(
        tq_fault < tq_ok * 0.92,
        "Dead NoSpark cylinder must measurably drop live dyno torque (fault={tq_fault:.1}, ok={tq_ok:.1} Nm)"
    );

    // Hardware swap verification on Cosworth BOB V6:
    // Decat Straight Pipe + X-Pipe + Open ITBs + short headers MUST gain real top-end HP
    // over a catted Touring + Stock Airbox baseline (never lose HP!)
    let measure_bob_hp = |muf: MufflerType,
                          cat: bool,
                          xover: CrossoverType,
                          intake: IntakeType,
                          prim_len: f32,
                          heat: f32|
     -> f32 {
        let mut p = ControlParams::default();
        p.apply_engine_preset(EngineMode::EvenFire60);
        p.muffler = muf;
        p.cat_enabled = cat;
        p.crossover = xover;
        p.intake_type = intake;
        p.primary_length_m = prim_len;
        p.load_mode = LoadMode::DynoHold;
        p.target_rpm = 6200.0;
        p.hold_to_rev = true;
        p.temp_override_target = heat;
        p.temp_override_seq = 1;
        let mut proc = ExhaustDspProcessor::new(sr, p);
        let settle = (sr * 3) / 2;
        let window = sr / 2;
        for _ in 0..settle {
            let _ = proc.next_stereo_sample();
        }
        // Average over the final 0.5 s so single-cycle COV_IMEP scatter never causes
        // platform-dependent ULP flakes between Linux, Windows MSVC, and macOS.
        let mut hp_sum = 0.0f64;
        let mut hp_cnt = 0u32;
        for n in 0..window {
            let _ = proc.next_stereo_sample();
            if n % 480 == 0 {
                hp_sum += proc.telemetry().power_hp as f64;
                hp_cnt += 1;
            }
        }
        (hp_sum / hp_cnt.max(1) as f64) as f32
    };
    let hp_stock_tour = measure_bob_hp(
        MufflerType::Touring,
        true,
        CrossoverType::HPipe,
        IntakeType::StockAirbox,
        0.62,
        0.85,
    );
    let hp_race_itb = measure_bob_hp(
        MufflerType::StraightPipe,
        false,
        CrossoverType::XPipe,
        IntakeType::OpenItbs,
        0.46,
        0.85,
    );
    let hp_cold_oil = measure_bob_hp(
        MufflerType::Touring,
        true,
        CrossoverType::HPipe,
        IntakeType::StockAirbox,
        0.62,
        0.05,
    );
    println!(
        "COSWORTH BOB @ 6200 RPM: Catted Touring+Airbox={hp_stock_tour:.1} hp | Decat Straight+X+ITBs={hp_race_itb:.1} hp (+{:.1} hp) | Cold Oil={hp_cold_oil:.1} hp",
        hp_race_itb - hp_stock_tour
    );
    assert!(
        hp_race_itb > hp_stock_tour + 12.0,
        "Straight Pipe + Decat + X-Pipe + Open ITBs must gain substantial top-end HP over catted Touring+Airbox (race={hp_race_itb:.1}, stock={hp_stock_tour:.1})"
    );
    assert!(
        hp_cold_oil < hp_stock_tour - 2.0,
        "Cold-soak oil viscosity drag must reduce brake HP vs heat-soaked engine (cold={hp_cold_oil:.1}, warm={hp_stock_tour:.1})"
    );
}

#[test]
fn detroit_8v71_radiates_8x_two_stroke_fundamental_and_als_deposits_unburnt_fuel() {
    let sr = 48_000u32;
    // 1. Detroit 8V71 2-Stroke V8 Diesel at 1800 RPM -> 8x firing order = 240 Hz!
    let mut p = ControlParams::default();
    p.apply_engine_preset(EngineMode::Detroit8v71);
    p.load_mode = LoadMode::DynoHold;
    p.target_rpm = 1800.0;
    p.hold_to_rev = true;
    p.mic_position = MicPosition::Tailpipe;
    let mut proc = ExhaustDspProcessor::new(sr, p);
    for _ in 0..(sr * 2) {
        let _ = proc.next_stereo_sample();
    }
    let n = 16_384usize;
    let mut planner = rustfft::FftPlanner::<f32>::new();
    let fft = planner.plan_fft_forward(n);
    let mut data: Vec<rustfft::num_complex::Complex<f32>> = (0..n)
        .map(|i| {
            let (l, r) = proc.next_stereo_sample();
            let w = 0.5 * (1.0 - (2.0 * std::f32::consts::PI * i as f32 / (n as f32 - 1.0)).cos());
            rustfft::num_complex::Complex::new(0.5 * (l + r) * w, 0.0)
        })
        .collect();
    fft.process(&mut data);
    let rpm = proc.telemetry().actual_rpm;
    let f8x = rpm as f64 * 8.0 / 60.0;
    let df = sr as f64 / n as f64;
    let k0 = ((f8x - 10.0) / df).max(1.0) as usize;
    let k1 = ((f8x + 10.0) / df).min((n / 2 - 1) as f64) as usize;
    let peak_8x = data[k0..=k1]
        .iter()
        .map(|c| ((c.re as f64).powi(2) + (c.im as f64).powi(2)).sqrt())
        .fold(0.0f64, f64::max);
    assert!(
        peak_8x > 10.0,
        "Detroit 8V71 must radiate strong 8x two-stroke V8 firing fundamental near {f8x:.0} Hz, got mag={peak_8x:.2}"
    );

    // 2. Physical 2-Step Anti-Lag on Twin-Scroll B58 heats EGT & builds standstill boost cleanly
    let mut p_als = ControlParams::default();
    p_als.apply_engine_preset(EngineMode::Inline6B58);
    p_als.launch_control_enabled = true;
    p_als.hold_to_rev = true;
    let mut proc_als = ExhaustDspProcessor::new(sr, p_als);
    for _ in 0..(sr * 2) {
        let (l, r) = proc_als.next_stereo_sample();
        assert!(l.is_finite() && r.is_finite());
    }
    let t_als = proc_als.telemetry();
    assert!(
        t_als.launch_active && t_als.boost_bar > 0.35 && t_als.egt_c > 500.0,
        "Twin-scroll 2-Step ALS should build standstill boost & high EGT (active={}, boost={:.2} bar, egt={:.0}C)",
        t_als.launch_active,
        t_als.boost_bar,
        t_als.egt_c
    );
}

#[test]
fn custom_blueprint_resets_stale_hardware_and_flyby_survives_gain_edits() {
    let sr = 48_000u32;

    // 1. Switching from Subaru EJ257 (UnequalLength) to F1 V10 must reset header_preset to EqualLength
    let mut p = ControlParams::default();
    p.apply_engine_preset(EngineMode::SubaruEj257);
    assert_eq!(p.header_preset, HeaderPreset::UnequalLength);
    p.apply_custom_blueprint(crate::engine::CustomBlueprint::F1V10);
    assert_eq!(p.header_preset, HeaderPreset::EqualLength);
    assert!(!p.jake_brake_enabled && !p.screamer_pipe_enabled);

    // 2. Adjusting master_gain mid-Fly-By must NOT kick the car out of rolling SixSpeedPull into Neutral
    let mut p_fb = ControlParams::default();
    p_fb.apply_engine_preset(EngineMode::FlatPlaneV8);
    p_fb.load_mode = LoadMode::Neutral;
    let mut proc = ExhaustDspProcessor::new(sr, p_fb);
    p_fb.flyby_trigger_seq = 1;
    proc.update_params(p_fb);
    for _ in 0..(sr / 4) {
        let _ = proc.next_stereo_sample();
    }
    assert!(proc.telemetry().flyby_active && proc.telemetry().gear >= 1);

    p_fb.master_gain = 0.65;
    proc.update_params(p_fb);
    for _ in 0..(sr / 4) {
        let _ = proc.next_stereo_sample();
    }
    let tel = proc.telemetry();
    assert!(
        tel.flyby_active && tel.gear >= 1 && tel.speed_kmh > 40.0,
        "Mid-flyby gain tweak must keep rolling SixSpeedPull active (flyby={}, gear={}, speed={:.1} km/h)",
        tel.flyby_active,
        tel.gear,
        tel.speed_kmh
    );
}

#[test]
fn tri_y_cam_jpipe_waveguide_vis_and_sim_bridge_work_end_to_end() {
    let sr = 48_000u32;
    let mut p = ControlParams::default();
    p.apply_engine_preset(EngineMode::CrossPlaneV8);
    p.header_preset = HeaderPreset::TriY;
    p.resonator_enabled = true;
    p.j_pipe_target_hz = 128.0;
    p.cam_duration_offset_deg = 24.0;
    p.cam_lsa_offset_deg = -5.0;
    p.load_mode = LoadMode::SimBridge;
    p.sim_rpm = 4_800.0;
    p.throttle_pedal = 0.85;
    p.sim_gear = 3;
    p.sim_speed_kmh = 132.0;

    let mut proc = ExhaustDspProcessor::new(sr, p);
    for _ in 0..(sr / 2) {
        let (l, r) = proc.next_stereo_sample();
        assert!(l.is_finite() && r.is_finite());
    }
    let tel = proc.telemetry();

    // 1. SimBridge tracks external RPM, gear, and speed smoothly
    assert!(
        (tel.actual_rpm - 4_800.0).abs() < 120.0,
        "SimBridge should track 4800 RPM, got {:.1}",
        tel.actual_rpm
    );
    assert_eq!(tel.gear, 3);
    assert!((tel.speed_kmh - 132.0).abs() < 0.5);

    // 2. Explicit J-pipe target frequency tunes the physical quarter-wave stub
    assert!(
        (tel.j_pipe_cancel_hz - 128.0).abs() < 4.0,
        "J-pipe cancel frequency should track 128 Hz, got {:.1} Hz (L={:.2} m)",
        tel.j_pipe_cancel_hz,
        tel.j_stub_length_m
    );

    // 3. 0°–720° Gas-Exchange frame captures real live port wave oscillations, valve lift & VE
    let ind = proc.indicator_frame();
    let max_in_lift = ind.in_lift.iter().copied().fold(0.0_f32, f32::max);
    let max_ex_lift = ind.ex_lift.iter().copied().fold(0.0_f32, f32::max);
    let ex_p_min = ind.p_ex_port_bar.iter().copied().fold(f32::MAX, f32::min);
    let ex_p_max = ind.p_ex_port_bar.iter().copied().fold(0.0_f32, f32::max);
    assert!(
        max_in_lift > 0.5 && max_ex_lift > 0.5 && (ex_p_max - ex_p_min) > 0.05 && ind.trapped_ve_pct > 40.0,
        "Expected live 720° gas-exchange port waves & valve lifts (in_lift={max_in_lift:.2}, ex_lift={max_ex_lift:.2}, ex_span={:.3}, ve={:.1}%)",
        ex_p_max - ex_p_min,
        ind.trapped_ve_pct
    );
}

#[test]
fn soft_clip_is_linear_below_the_mic_limiter_ceiling() {
    for i in -86..=86 {
        let x = i as f32 / 100.0;
        assert!(
            (soft_clip_limiter(x) - x).abs() < 1e-4,
            "{x} -> {}",
            soft_clip_limiter(x)
        );
    }
    let mut prev = 0.86;
    for i in 87..400 {
        let y = soft_clip_limiter(i as f32 / 100.0);
        assert!(y >= prev && y <= 0.98);
        prev = y;
    }
}

#[test]
fn decimator_is_flat_to_16_khz_and_rejects_aliases_at_44_1_and_48_khz() {
    let gain_db = |out_sr: f64, f: f64| {
        let os = compute_oversample_factor(out_sr as u32);
        let mut fir = DecimationFir::new(os);
        let w = std::f64::consts::TAU * f / (out_sr * os as f64);
        let (mut sum_sq, mut count) = (0.0f64, 0.0f64);
        for n in 0..6_000 {
            fir.push((w * n as f64).sin() as f32);
            if n >= 500 {
                sum_sq += (fir.evaluate() as f64).powi(2);
                count += 1.0;
            }
        }
        10.0 * (2.0 * sum_sq / count).log10()
    };
    for sr in [44_100.0, 48_000.0] {
        assert!(
            gain_db(sr, 16_000.0) > -0.5,
            "{sr}: {}",
            gain_db(sr, 16_000.0)
        );
        let alias = gain_db(sr, sr - 18_000.0);
        assert!(alias < -60.0, "{sr}: alias {alias} dB");
    }
}

#[test]
fn flyby_audio_pitch_matches_exact_doppler_and_telemetry() {
    let sr = 48_000.0f32;
    for (x_probe, approaching) in [(-55.0f32, true), (55.0, false)] {
        let (v, span) = (60.0f32, 79.2f32);
        let mut fb = FlybyProcessor::new(sr);
        fb.trigger_auto_pass(v);
        let n_probe = ((x_probe + span) / v * sr) as usize;
        let half = 2_400;
        let (mut crossings, mut prev) = (Vec::new(), 0.0f32);
        let mut ratio_sum = 0.0f64;
        for n in 0..n_probe + half {
            let x = (std::f64::consts::TAU * 1_000.0 * n as f64 / sr as f64).sin() as f32;
            let (l, r, _) = fb.process(x, x, false, v, 5_000.0, 7_000.0, v);
            let y = l + r;
            if n >= n_probe - half {
                ratio_sum += fb.doppler_ratio() as f64;
                if prev < 0.0 && y >= 0.0 {
                    crossings.push(n as f64 - (y / (y - prev)) as f64);
                }
            }
            prev = y;
        }
        let periods = (crossings.len() - 1) as f64;
        let hz = periods * sr as f64 / (crossings[crossings.len() - 1] - crossings[0]);
        let shown = 1_000.0 * ratio_sum / (2 * half) as f64;
        let cents = 1_200.0 * (hz / shown).log2();
        assert!(
            cents.abs() < 4.0,
            "heard {hz:.1} Hz, telemetry {shown:.1} Hz"
        );
        assert_eq!(hz > 1_000.0, approaching);
    }
}

#[test]
fn flyby_stays_finite_for_absurd_telemetry_speeds() {
    for speed in [340.0f32, 343.0, 5_000.0, f32::INFINITY] {
        let mut fb = FlybyProcessor::new(48_000.0);
        for n in 0..24_000 {
            let x = (n as f32 * 0.05).sin();
            let (l, r, _) = fb.process(x, x, true, speed, 5_000.0, 7_000.0, 80.0);
            assert!(l.is_finite() && r.is_finite(), "speed {speed}, sample {n}");
        }
    }
}
