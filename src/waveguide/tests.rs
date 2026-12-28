//! Unit tests for the 1D acoustic waveguide exhaust network.

use crate::engine::{DieselInjection, InductionType};

use super::*;

fn acoustic_power<const N: usize>(areas: [f32; N], waves: [f32; N]) -> f64 {
    let mut total = 0.0f64;
    for i in 0..N {
        let a = areas[i] as f64;
        let p = waves[i] as f64;
        total += a * p * p;
    }
    total
}

#[test]
fn scattering_junction_conserves_energy_3_4_5_and_6_into_1_collectors() {
    let a_p = pipe_area_mm(40.0);
    let a_s = pipe_area_mm(56.0);

    let areas_v6 = [a_p, a_p, a_p, 0.0, 0.0, 0.0, a_s];
    let in_v6 = [0.8, -0.35, 0.42, 0.0, 0.0, 0.0, -0.61];
    let out_v6 = scatter_n(areas_v6, in_v6);
    assert!(
        (acoustic_power(areas_v6, in_v6) - acoustic_power(areas_v6, out_v6)).abs()
            < 1e-6 * acoustic_power(areas_v6, in_v6)
    );

    let areas_v10 = [a_p, a_p, a_p, a_p, a_p, 0.0, a_s];
    let in_v10 = [0.95, -0.40, 0.55, -0.22, 0.38, 0.0, -0.71];
    let out_v10 = scatter_n(areas_v10, in_v10);
    assert!(
        (acoustic_power(areas_v10, in_v10) - acoustic_power(areas_v10, out_v10)).abs()
            < 1e-6 * acoustic_power(areas_v10, in_v10)
    );

    let areas_v12 = [a_p, a_p, a_p, a_p, a_p, a_p, a_s];
    let in_v12 = [0.95, -0.40, 0.55, -0.22, 0.38, -0.51, -0.71];
    let out_v12 = scatter_n(areas_v12, in_v12);
    assert!(
        (acoustic_power(areas_v12, in_v12) - acoustic_power(areas_v12, out_v12)).abs()
            < 1e-6 * acoustic_power(areas_v12, in_v12)
    );
}

#[test]
fn scattering_junction_conserves_energy_h_pipe_x_pipe_and_muffler_baffle() {
    let areas_h = [pipe_area_mm(52.0), pipe_area_mm(55.0), pipe_area_mm(46.0)];
    let in_h = [0.95, -0.42, 0.31];
    let out_h = scatter_n(areas_h, in_h);
    assert!(
        (acoustic_power(areas_h, in_h) - acoustic_power(areas_h, out_h)).abs()
            < 1e-6 * acoustic_power(areas_h, in_h)
    );

    let areas_x = [
        pipe_area_mm(52.0),
        pipe_area_mm(52.0) * 1.045,
        pipe_area_mm(52.0) * 0.965,
        pipe_area_mm(52.0) * 1.025,
    ];
    let in_x = [1.1, -0.65, 0.28, -0.83];
    let out_x = scatter_n(areas_x, in_x);
    assert!(
        (acoustic_power(areas_x, in_x) - acoustic_power(areas_x, out_x)).abs()
            < 1e-6 * acoustic_power(areas_x, in_x)
    );

    let areas_baffle = [pipe_area_mm(168.0), pipe_area_mm(142.0)];
    let in_b = [1.3, -0.4];
    let out_b = scatter_n(areas_baffle, in_b);
    assert!(
        (acoustic_power(areas_baffle, in_b) - acoustic_power(areas_baffle, out_b)).abs()
            < 1e-6 * acoustic_power(areas_baffle, in_b)
    );
}

#[test]
fn convective_flow_creates_forward_backward_delay_asymmetry() {
    let mut pipe = WaveguidePipe::new(1.0, 52.0, 96_000.0, 525.0, 0.99, 5_500.0, 0.0, 0.0);
    pipe.set_target_convective_length(1.0, 96_000.0, 525.0, 90.0);
    assert!(pipe.target_fwd_delay < pipe.target_bwd_delay - 40.0);
}

#[test]
fn waveguide_impulse_response_is_strictly_passive_across_all_engine_modes() {
    let fs = 96_000.0;
    for (mode, crossover, muffler, material) in [
        (
            EngineMode::Gp250TwoStroke,
            CrossoverType::TrueDual,
            MufflerType::StraightPipe,
            ExhaustMaterial::Titanium,
        ),
        (
            EngineMode::DucatiLTwin,
            CrossoverType::TrueDual,
            MufflerType::Sport,
            ExhaustMaterial::Titanium,
        ),
        (
            EngineMode::Mazda13bRotary,
            CrossoverType::XPipe,
            MufflerType::Sport,
            ExhaustMaterial::Titanium,
        ),
        (
            EngineMode::ToyotaGrYarisI3,
            CrossoverType::XPipe,
            MufflerType::Valved,
            ExhaustMaterial::Stainless304,
        ),
        (
            EngineMode::Inline4S2000,
            CrossoverType::XPipe,
            MufflerType::Sport,
            ExhaustMaterial::Stainless304,
        ),
        (
            EngineMode::VwTdiPdI4,
            CrossoverType::XPipe,
            MufflerType::Sport,
            ExhaustMaterial::Stainless304,
        ),
        (
            EngineMode::SubaruEj257,
            CrossoverType::XPipe,
            MufflerType::Sport,
            ExhaustMaterial::Stainless304,
        ),
        (
            EngineMode::AudiInline5,
            CrossoverType::XPipe,
            MufflerType::Sport,
            ExhaustMaterial::Stainless304,
        ),
        (
            EngineMode::EvenFire60,
            CrossoverType::XPipe,
            MufflerType::Sport,
            ExhaustMaterial::Stainless304,
        ),
        (
            EngineMode::NissanVq37Vhr,
            CrossoverType::XPipe,
            MufflerType::Sport,
            ExhaustMaterial::Stainless304,
        ),
        (
            EngineMode::Inline6B58,
            CrossoverType::XPipe,
            MufflerType::Sport,
            ExhaustMaterial::Stainless304,
        ),
        (
            EngineMode::BmwM57I6,
            CrossoverType::XPipe,
            MufflerType::Sport,
            ExhaustMaterial::Stainless304,
        ),
        (
            EngineMode::Cummins6btI6,
            CrossoverType::XPipe,
            MufflerType::StraightPipe,
            ExhaustMaterial::MildSteel,
        ),
        (
            EngineMode::Boxer6,
            CrossoverType::XPipe,
            MufflerType::StraightPipe,
            ExhaustMaterial::Titanium,
        ),
        (
            EngineMode::CrossPlaneV8,
            CrossoverType::HPipe,
            MufflerType::Sport,
            ExhaustMaterial::MildSteel,
        ),
        (
            EngineMode::BmwS65V8,
            CrossoverType::XPipe,
            MufflerType::Sport,
            ExhaustMaterial::Stainless304,
        ),
        (
            EngineMode::AmgM177V8,
            CrossoverType::HPipe,
            MufflerType::Sport,
            ExhaustMaterial::Stainless304,
        ),
        (
            EngineMode::FlatPlaneV8,
            CrossoverType::TrueDual,
            MufflerType::StraightPipe,
            ExhaustMaterial::Inconel,
        ),
        (
            EngineMode::ScaniaDc16V8,
            CrossoverType::HPipe,
            MufflerType::StraightPipe,
            ExhaustMaterial::MildSteel,
        ),
        (
            EngineMode::Detroit8v71,
            CrossoverType::TrueDual,
            MufflerType::StraightPipe,
            ExhaustMaterial::MildSteel,
        ),
        (
            EngineMode::LexusLfaV10,
            CrossoverType::XPipe,
            MufflerType::Sport,
            ExhaustMaterial::Titanium,
        ),
        (
            EngineMode::FerrariV12,
            CrossoverType::XPipe,
            MufflerType::Sport,
            ExhaustMaterial::Inconel,
        ),
    ] {
        let mut wg = ExhaustWaveguide::new(fs);
        let spec = mode.spec();
        wg.apply_config(
            ExhaustConfig {
                engine_mode: mode,
                crossover,
                muffler,
                material,
                cat_enabled: true,
                resonator_enabled: true,
                intake_plenum_enabled: true,
                ..Default::default()
            },
            BASE_SPEED_OF_SOUND,
            0.0,
        );

        let mut prim_imp = [0.0f32; MAX_CYLINDERS];
        prim_imp[0] = 2.0;
        let impulse = EngineStepOutput {
            primary_fwd_waves: prim_imp,
            collector_pops: [0.0, 0.0],
            intake_plenum_ac: -0.5,
            intake_snap: 0.0,
            block_impulse: 0.5,
            block_pressure_ac: 0.5,
            block_pressure_jerk: 0.5,
            piston_slap_impulse: 0.5,
            valve_seat_impulse: 0.5,
            draper_cavity_hz: 4200.0,
            draper_exc: 0.5,
            injector_impulse: 0.5,
            rpm: 0.0,
            rpm_rate: 0.0,
            crank_deg: 0.0,
            gear: 0,
            gear_ratio_norm: 0.0,
            speed_kmh: 0.0,
            throttle: 0.8,
            exhaust_heat: 0.5,
            bulk_flow_mps: 0.0,
            fuel_cycle: spec.fuel_cycle,
            diesel_injection: mode.diesel_injection(),
            induction: mode.default_induction(),
            intake_type: mode.default_intake(),
            boost_bar: 0.0,
            turbo_speed_norm: 0.0,
            turbo_pulse_env: 0.0,
            bov_release_env: 0.0,
            wastegate_open: 0.0,
            vgt_vane_pos: 0.2,
            vtec_blend: 0.0,
            starter_motor_env: 0.0,
            starter_load: 0.0,
            jake_brake_active: false,
            launch_active: false,
        };
        let zero = EngineStepOutput {
            primary_fwd_waves: [0.0; MAX_CYLINDERS],
            collector_pops: [0.0, 0.0],
            intake_plenum_ac: 0.0,
            intake_snap: 0.0,
            block_impulse: 0.0,
            block_pressure_ac: 0.0,
            block_pressure_jerk: 0.0,
            piston_slap_impulse: 0.0,
            valve_seat_impulse: 0.0,
            draper_cavity_hz: 4200.0,
            draper_exc: 0.0,
            injector_impulse: 0.0,
            rpm: 0.0,
            rpm_rate: 0.0,
            crank_deg: 0.0,
            gear: 0,
            gear_ratio_norm: 0.0,
            speed_kmh: 0.0,
            throttle: 0.0,
            exhaust_heat: 0.5,
            bulk_flow_mps: 0.0,
            fuel_cycle: spec.fuel_cycle,
            diesel_injection: mode.diesel_injection(),
            induction: mode.default_induction(),
            intake_type: mode.default_intake(),
            boost_bar: 0.0,
            turbo_speed_norm: 0.0,
            turbo_pulse_env: 0.0,
            bov_release_env: 0.0,
            wastegate_open: 0.0,
            vgt_vane_pos: 0.2,
            vtec_blend: 0.0,
            starter_motor_env: 0.0,
            starter_load: 0.0,
            jake_brake_active: false,
            launch_active: false,
        };

        let mut max_abs = 0.0f32;
        let mut tail_rms_sq = 0.0f64;

        for n in 0..48_000 {
            let (l, r) = wg.step(if n == 0 { &impulse } else { &zero });
            assert!(l.is_finite() && r.is_finite());
            max_abs = max_abs.max(l.abs()).max(r.abs());
            if n >= 40_000 {
                tail_rms_sq += (l as f64) * (l as f64) + (r as f64) * (r as f64);
            }
        }

        assert!(max_abs > 1e-4 && max_abs < 10.0);
        assert!((tail_rms_sq / 16_000.0).sqrt() < 1e-3);
    }
}

#[test]
fn j_pipe_resonator_attenuates_quarter_wave_frequency() {
    let fs = 96_000.0f32;
    let heat = 0.52;
    let mut wg_off = ExhaustWaveguide::new(fs);
    let mut wg_on = ExhaustWaveguide::new(fs);

    let base_cfg = ExhaustConfig {
        engine_mode: EngineMode::EvenFire60,
        crossover: CrossoverType::TrueDual,
        muffler: MufflerType::StraightPipe,
        material: ExhaustMaterial::Stainless304,
        cat_enabled: false,
        resonator_enabled: false,
        intake_plenum_enabled: false,
        ..Default::default()
    };
    let mut on_cfg = base_cfg;
    on_cfg.resonator_enabled = true;

    let c_mid = ExhaustWaveguide::speed_of_sound_for_heat(heat);
    wg_off.apply_config(base_cfg, c_mid, 0.0);
    wg_on.apply_config(on_cfg, c_mid, 0.0);

    let f_cancel = wg_on.j_pipe_cancel_hz(heat);

    let total_samples = 48_000usize;
    let measure_start = 24_000usize;
    let mut energy_off = 0.0f64;
    let mut energy_on = 0.0f64;

    for n in 0..total_samples {
        let s = (2.0 * std::f32::consts::PI * f_cancel * (n as f32) / fs).sin() * 0.18;
        let mut pw = [0.0f32; MAX_CYLINDERS];
        pw[0] = s;
        let inp = EngineStepOutput {
            primary_fwd_waves: pw,
            collector_pops: [0.0, 0.0],
            intake_plenum_ac: 0.0,
            intake_snap: 0.0,
            block_impulse: 0.0,
            block_pressure_ac: 0.0,
            block_pressure_jerk: 0.0,
            piston_slap_impulse: 0.0,
            valve_seat_impulse: 0.0,
            draper_cavity_hz: 4200.0,
            draper_exc: 0.0,
            injector_impulse: 0.0,
            rpm: 0.0,
            rpm_rate: 0.0,
            crank_deg: 0.0,
            gear: 0,
            gear_ratio_norm: 0.0,
            speed_kmh: 0.0,
            throttle: 0.0,
            exhaust_heat: heat,
            bulk_flow_mps: 0.0,
            fuel_cycle: FuelCycle::Petrol,
            diesel_injection: DieselInjection::CommonRailPilot,
            induction: InductionType::NaturallyAspirated,
            intake_type: IntakeType::StockAirbox,
            boost_bar: 0.0,
            turbo_speed_norm: 0.0,
            turbo_pulse_env: 0.0,
            bov_release_env: 0.0,
            wastegate_open: 0.0,
            vgt_vane_pos: 0.2,
            vtec_blend: 0.0,
            starter_motor_env: 0.0,
            starter_load: 0.0,
            jake_brake_active: false,
            launch_active: false,
        };
        let (_, r_off) = wg_off.step(&inp);
        let (_, r_on) = wg_on.step(&inp);
        if n >= measure_start {
            energy_off += (r_off as f64) * (r_off as f64);
            energy_on += (r_on as f64) * (r_on as f64);
        }
    }

    let ratio = (energy_on / energy_off).sqrt();
    assert!(ratio < 0.48);
}

/// Returns (steepest rise, steepest fall) of a 0.6 ms raised-cosine pulse after one pipe.
fn pulse_slopes_per_ms(fs: f32, length_m: f32, steepen_gain: f32) -> (f32, f32) {
    let mut p = WaveguidePipe::new(length_m, 50.0, fs, 525.0, 0.98, 16_000.0, steepen_gain, 0.0);
    let mut rng = FastRng::new(1);
    let width = 0.0006 * fs;
    let (mut rise, mut fall, mut prev) = (0.0f32, 0.0f32, 0.0f32);
    for n in 0..(0.012 * fs) as usize {
        let u = n as f32 / width;
        let x = if u < 1.0 {
            0.5 * (1.0 - (std::f32::consts::TAU * u).cos())
        } else {
            0.0
        };
        let y = p.read_fwd();
        rise = rise.max(y - prev);
        fall = fall.max(prev - y);
        prev = y;
        p.push_and_advance(x, 0.0, 0.0, 1.0, &mut rng);
    }
    (rise * fs / 1000.0, fall * fs / 1000.0)
}

#[test]
fn shock_steepening_sharpens_pulse_fronts_and_grows_with_length() {
    let front_ratio = |fs, len, gain| {
        let (rise, fall) = pulse_slopes_per_ms(fs, len, gain);
        rise / fall
    };
    assert!((front_ratio(96_000.0, 0.5, 0.0) - 1.0).abs() < 0.01);
    let short = front_ratio(96_000.0, 0.25, 0.8);
    let long = front_ratio(96_000.0, 0.5, 0.8);
    assert!(short > 1.02, "short pipe front ratio {short}");
    assert!(long > short + 0.02, "long {long} vs short {short}");
    let long_192k = front_ratio(192_000.0, 0.5, 0.8);
    assert!((long_192k - long).abs() < 0.04, "{long_192k} vs {long}");
}

#[test]
fn divided_volute_never_creates_energy() {
    let (sec, mid) = ([1.0f32, 1.0], 1.0f32);
    for (s0, s1, m) in [
        (1.0, 0.0, 0.0),
        (1.0, 1.0, 0.0),
        (1.0, 1.0, -1.0),
        (0.0, 0.0, 1.0),
        (1.0, -1.0, 0.5),
    ] {
        let (r, halves) = pipe::scatter_divided_volute(sec, mid, [s0, s1], m);
        let out = pipe::merge_volute_halves(halves);
        let e_in = acoustic_power([sec[0], sec[1], mid], [s0, s1, m]);
        let e_out = acoustic_power([sec[0], sec[1], mid], [r[0], r[1], out]);
        assert!(e_out <= e_in * 1.0001, "{e_out} > {e_in} for {s0},{s1},{m}");
    }
}

/// Energy radiated by one exhaust pulse, with 0.78 reflection at the closed exhaust valves.
fn radiated_pulse_energy(mode: EngineMode, muffler: MufflerType) -> f64 {
    let mut wg = ExhaustWaveguide::new(96_000.0);
    let cfg = ExhaustConfig {
        muffler,
        cat_enabled: false,
        intake_plenum_enabled: false,
        ..ExhaustConfig::preset_for_engine(mode)
    };
    wg.apply_config(cfg, 525.0, 0.0);
    let mut inp = silent_input(mode);
    inp.throttle = 0.8;
    let slots = mode.bank_cylinder_slots();
    let mut energy = 0.0f64;
    // Let the valve finish opening (68 ms time constant) before the pulse
    for n in 0..72_000 {
        let bwd = wg.read_primary_bwd_waves();
        for i in 0..MAX_CYLINDERS {
            inp.primary_fwd_waves[i] = if slots[i].is_some() {
                0.78 * bwd[i]
            } else {
                0.0
            };
        }
        if (48_000..48_020).contains(&n) {
            inp.primary_fwd_waves[0] += 0.3;
        }
        let (l, r) = wg.step(&inp);
        if n >= 48_000 {
            energy += (l * l + r * r) as f64;
        }
    }
    energy
}

fn silent_input(mode: EngineMode) -> EngineStepOutput {
    let mut inp = crate::engine::V6Engine::new(96_000.0).step(1_000.0, false);
    inp.primary_fwd_waves = [0.0; MAX_CYLINDERS];
    inp.collector_pops = [0.0; 2];
    inp.intake_plenum_ac = 0.0;
    inp.intake_snap = 0.0;
    inp.block_impulse = 0.0;
    inp.block_pressure_ac = 0.0;
    inp.block_pressure_jerk = 0.0;
    inp.piston_slap_impulse = 0.0;
    inp.valve_seat_impulse = 0.0;
    inp.draper_exc = 0.0;
    inp.injector_impulse = 0.0;
    inp.rpm = 0.0;
    inp.bulk_flow_mps = 0.0;
    inp.exhaust_heat = 0.5;
    inp.boost_bar = 0.0;
    inp.turbo_speed_norm = 0.0;
    inp.starter_motor_env = 0.0;
    inp.fuel_cycle = mode.spec().fuel_cycle;
    inp.induction = mode.default_induction();
    inp
}

#[test]
fn open_exhaust_valve_radiates_no_more_than_a_straight_pipe() {
    for mode in [
        EngineMode::CrossPlaneV8,
        EngineMode::ToyotaGrYarisI3,
        EngineMode::Inline6B58,
    ] {
        let straight = radiated_pulse_energy(mode, MufflerType::StraightPipe);
        let valved = radiated_pulse_energy(mode, MufflerType::Valved);
        let ratio = valved / straight;
        assert!(
            (0.6..1.1).contains(&ratio),
            "{mode:?}: valved/straight energy {ratio:.2}"
        );
    }
}
