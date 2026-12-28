//! Unit tests for the 0D thermodynamic multi-architecture engine model.

use super::*;

#[test]
fn even_fire_60_v6_and_boxer_6_firing_orders_and_120_deg_spacing() {
    let order_v6: Vec<usize> = EngineMode::EvenFire60
        .firing_schedule()
        .iter()
        .map(|&(c, _)| c)
        .collect();
    assert_eq!(order_v6, vec![1, 4, 2, 5, 3, 6]);
    for iv in EngineMode::EvenFire60.firing_intervals_deg() {
        assert!((iv - 120.0).abs() < 1e-9);
    }

    let order_b6: Vec<usize> = EngineMode::Boxer6
        .firing_schedule()
        .iter()
        .map(|&(c, _)| c)
        .collect();
    assert_eq!(order_b6, vec![1, 6, 2, 4, 3, 5]);
    for iv in EngineMode::Boxer6.firing_intervals_deg() {
        assert!((iv - 120.0).abs() < 1e-9);
    }
}

#[test]
fn odd_fire_90_v6_alternating_90_150_spacing() {
    let intervals = EngineMode::OddFire90.firing_intervals_deg();
    let expected = [90.0, 150.0, 90.0, 150.0, 90.0, 150.0];
    for (got, exp) in intervals.iter().zip(expected.iter()) {
        assert!((got - exp).abs() < 1e-9);
    }
}

#[test]
fn ls3_cross_plane_v8_has_90_overall_and_asymmetric_bank_rumble_intervals() {
    let mode = EngineMode::CrossPlaneV8;
    let order: Vec<usize> = mode.firing_schedule().iter().map(|&(c, _)| c).collect();
    assert_eq!(order, vec![1, 8, 7, 2, 6, 5, 4, 3]);
    for iv in mode.firing_intervals_deg() {
        assert!((iv - 90.0).abs() < 1e-9);
    }
    assert_eq!(mode.bank_intervals_deg(0), vec![180.0, 90.0, 180.0, 270.0]);
    assert_eq!(mode.bank_intervals_deg(1), vec![180.0, 270.0, 180.0, 90.0]);
}

#[test]
fn ferrari_458_flat_plane_v8_has_90_overall_and_180_symmetric_bank_intervals() {
    let mode = EngineMode::FlatPlaneV8;
    let order: Vec<usize> = mode.firing_schedule().iter().map(|&(c, _)| c).collect();
    assert_eq!(order, vec![1, 5, 3, 7, 4, 8, 2, 6]);
    for iv in mode.firing_intervals_deg() {
        assert!((iv - 90.0).abs() < 1e-9);
    }
    assert_eq!(mode.bank_intervals_deg(0), vec![180.0, 180.0, 180.0, 180.0]);
    assert_eq!(mode.bank_intervals_deg(1), vec![180.0, 180.0, 180.0, 180.0]);
}

#[test]
fn honda_s2000_f20c_has_1_3_4_2_tri_y_intervals_and_vtec() {
    let mode = EngineMode::Inline4S2000;
    let spec = mode.spec();
    assert_eq!(spec.num_cylinders, 4);
    assert_eq!(spec.per_bank, 2);
    assert_eq!(spec.vtec_rpm, Some(6000.0));
    let order: Vec<usize> = mode.firing_schedule().iter().map(|&(c, _)| c).collect();
    assert_eq!(order, vec![1, 3, 4, 2]);
    for iv in mode.firing_intervals_deg() {
        assert!((iv - 180.0).abs() < 1e-9);
    }
    assert_eq!(mode.bank_intervals_deg(0), vec![360.0, 360.0]);
    assert_eq!(mode.bank_intervals_deg(1), vec![360.0, 360.0]);
}

#[test]
fn bmw_s65b40_v8_has_1_5_4_8_7_2_6_3_cross_plane_intervals() {
    let mode = EngineMode::BmwS65V8;
    let order: Vec<usize> = mode.firing_schedule().iter().map(|&(c, _)| c).collect();
    assert_eq!(order, vec![1, 5, 4, 8, 7, 2, 6, 3]);
    for iv in mode.firing_intervals_deg() {
        assert!((iv - 90.0).abs() < 1e-9);
    }
    assert_eq!(mode.bank_intervals_deg(0), vec![180.0, 270.0, 180.0, 90.0]);
    assert_eq!(mode.bank_intervals_deg(1), vec![180.0, 90.0, 180.0, 270.0]);
}

#[test]
fn bmw_b58_inline6_has_1_5_3_6_2_4_twin_scroll_intervals() {
    let mode = EngineMode::Inline6B58;
    let spec = mode.spec();
    assert_eq!(spec.num_cylinders, 6);
    assert!(spec.single_midpipe);
    assert_eq!(mode.default_induction(), InductionType::SingleTurbo);
    let order: Vec<usize> = mode.firing_schedule().iter().map(|&(c, _)| c).collect();
    assert_eq!(order, vec![1, 5, 3, 6, 2, 4]);
    for iv in mode.firing_intervals_deg() {
        assert!((iv - 120.0).abs() < 1e-9);
    }
    // Front 3 cylinders (1-2-3) & Rear 3 cylinders (4-5-6) each pulse evenly every 240°!
    assert_eq!(mode.bank_intervals_deg(0), vec![240.0, 240.0, 240.0]);
    assert_eq!(mode.bank_intervals_deg(1), vec![240.0, 240.0, 240.0]);
}

#[test]
fn amg_m177_v8_has_1_5_4_2_6_3_7_8_cross_plane_intervals() {
    let mode = EngineMode::AmgM177V8;
    let spec = mode.spec();
    assert_eq!(spec.num_cylinders, 8);
    assert!(!spec.single_midpipe);
    assert_eq!(mode.default_induction(), InductionType::TwinTurbo);
    let order: Vec<usize> = mode.firing_schedule().iter().map(|&(c, _)| c).collect();
    assert_eq!(order, vec![1, 5, 4, 2, 6, 3, 7, 8]);
    for iv in mode.firing_intervals_deg() {
        assert!((iv - 90.0).abs() < 1e-9);
    }
    assert_eq!(mode.bank_intervals_deg(0), vec![180.0, 90.0, 180.0, 270.0]);
    assert_eq!(mode.bank_intervals_deg(1), vec![270.0, 180.0, 90.0, 180.0]);
}

#[test]
fn bmw_m57_and_scania_dc16_diesels_have_exact_specs_unthrottled_air_and_premix_knock() {
    let m57 = EngineMode::BmwM57I6;
    let m57_spec = m57.spec();
    assert_eq!(m57_spec.fuel_cycle, FuelCycle::Diesel);
    assert_eq!(m57_spec.displacement_cc, 2993);
    assert!(m57_spec.single_midpipe);
    assert_eq!(m57.default_induction(), InductionType::SingleTurbo);
    let m57_order: Vec<usize> = m57.firing_schedule().iter().map(|&(c, _)| c).collect();
    assert_eq!(m57_order, vec![1, 5, 3, 6, 2, 4]);

    let scania = EngineMode::ScaniaDc16V8;
    let sc_spec = scania.spec();
    assert_eq!(sc_spec.fuel_cycle, FuelCycle::Diesel);
    assert_eq!(sc_spec.displacement_cc, 16353);
    assert_eq!(sc_spec.idle_rpm, 550.0);
    assert_eq!(sc_spec.redline_rpm, 2300.0);
    assert_eq!(sc_spec.main_pipe_dia_mm, 114.0);
    assert_eq!(sc_spec.tip_dia_mm, 127.0);
    let sc_order: Vec<usize> = scania.firing_schedule().iter().map(|&(c, _)| c).collect();
    assert_eq!(sc_order, vec![1, 5, 4, 2, 6, 3, 7, 8]);
    assert_eq!(
        scania.bank_intervals_deg(0),
        vec![180.0, 90.0, 180.0, 270.0]
    );
    assert_eq!(
        scania.bank_intervals_deg(1),
        vec![270.0, 180.0, 90.0, 180.0]
    );

    // Verify Scania DC16 heavy-duty diesel builds > 1.4 bar boost under Dyno WOT,
    // generates real premixed dP/dt block clatter, and produces ZERO petrol overrun pops on lift!
    let fs = 96_000.0;
    let mut eng = V6Engine::new(fs);
    eng.set_mode(EngineMode::ScaniaDc16V8);
    eng.set_induction(InductionType::SingleTurbo);
    eng.set_load_mode(LoadMode::DynoHold);
    eng.set_rpm_immediate(1750.0);

    let mut max_boost = 0.0f32;
    let mut max_knock = 0.0f32;
    for _ in 0..((fs * 1.5) as usize) {
        let out = eng.step(1750.0, true);
        max_boost = max_boost.max(out.boost_bar);
        max_knock = max_knock.max(out.block_impulse);
    }
    assert!(
        max_boost > 1.35,
        "Scania DC16 should build heavy truck boost, got {max_boost:.2} bar"
    );
    assert!(
        max_knock > 0.15,
        "Diesel should produce physical dP/dt block knock, got {max_knock:.3}"
    );

    // Overrun lift-off -> zero collector afterfire pops!
    eng.set_load_mode(LoadMode::Neutral);
    for _ in 0..((fs * 0.6) as usize) {
        let out = eng.step(550.0, false);
        assert_eq!(out.collector_pops[0], 0.0);
        assert_eq!(out.collector_pops[1], 0.0);
    }
}

#[test]
fn phase1_engines_have_exact_firing_orders_and_intervals() {
    // Subaru EJ257: 1-3-2-4 (Bank 0 fires back-to-back 0°/180°, Bank 1 fires 360°/540°)
    let ej = EngineMode::SubaruEj257;
    assert_eq!(
        ej.firing_schedule()
            .iter()
            .map(|&(c, _)| c)
            .collect::<Vec<_>>(),
        vec![1, 3, 2, 4]
    );
    assert_eq!(ej.bank_intervals_deg(0), vec![180.0, 540.0]);
    assert_eq!(ej.bank_intervals_deg(1), vec![180.0, 540.0]);

    // Nissan VQ37VHR: 1-2-3-4-5-6 (120° even-fire, single Y-pipe midpipe)
    let vq = EngineMode::NissanVq37Vhr;
    assert!(vq.spec().single_midpipe);
    assert_eq!(
        vq.firing_schedule()
            .iter()
            .map(|&(c, _)| c)
            .collect::<Vec<_>>(),
        vec![1, 2, 3, 4, 5, 6]
    );
    for iv in vq.firing_intervals_deg() {
        assert!((iv - 120.0).abs() < 1e-9);
    }

    // Audi RS3 2.5 TFSI Inline-5: 1-2-4-5-3 (144° even spacing, all 5 in Bank 0 -> 5-into-1!)
    let i5 = EngineMode::AudiInline5;
    assert_eq!(i5.spec().num_cylinders, 5);
    assert_eq!(
        i5.firing_schedule()
            .iter()
            .map(|&(c, _)| c)
            .collect::<Vec<_>>(),
        vec![1, 2, 4, 5, 3]
    );
    for iv in i5.firing_intervals_deg() {
        assert!((iv - 144.0).abs() < 1e-9);
    }

    // Lexus LFA 4.8L V10: 1-6-5-10-2-7-3-8-4-9 (72° overall, 144° per bank)
    let v10 = EngineMode::LexusLfaV10;
    assert_eq!(v10.spec().num_cylinders, 10);
    assert_eq!(
        v10.firing_schedule()
            .iter()
            .map(|&(c, _)| c)
            .collect::<Vec<_>>(),
        vec![1, 6, 5, 10, 2, 7, 3, 8, 4, 9]
    );
    for iv in v10.firing_intervals_deg() {
        assert!((iv - 72.0).abs() < 1e-9);
    }
    assert_eq!(
        v10.bank_intervals_deg(0),
        vec![144.0, 144.0, 144.0, 144.0, 144.0]
    );

    // Ferrari F140 6.5L V12: 1-7-5-11-3-9-6-12-2-8-4-10 (60° overall, 120° per bank)
    let v12 = EngineMode::FerrariV12;
    assert_eq!(v12.spec().num_cylinders, 12);
    assert_eq!(
        v12.firing_schedule()
            .iter()
            .map(|&(c, _)| c)
            .collect::<Vec<_>>(),
        vec![1, 7, 5, 11, 3, 9, 6, 12, 2, 8, 4, 10]
    );
    for iv in v12.firing_intervals_deg() {
        assert!((iv - 60.0).abs() < 1e-9);
    }
    assert_eq!(
        v12.bank_intervals_deg(0),
        vec![120.0, 120.0, 120.0, 120.0, 120.0, 120.0]
    );

    // Mazda RX-7 13B-REW 2-Rotor Rotary: 180° per 360° e-shaft -> 2.0x firing order!
    let r13 = EngineMode::Mazda13bRotary;
    assert_eq!(r13.spec().fuel_cycle, FuelCycle::Rotary);
    assert_eq!(r13.firing_order_mult(), 2.0);
    assert_eq!(r13.firing_intervals_deg(), vec![180.0, 180.0]);
}

#[test]
fn all_engines_idle_smoothly_near_factory_idle_rpm() {
    let fs = 96_000.0;
    for mode in [
        EngineMode::Mazda13bRotary,
        EngineMode::Inline4S2000,
        EngineMode::VwTdiPdI4,
        EngineMode::SubaruEj257,
        EngineMode::AudiInline5,
        EngineMode::EvenFire60,
        EngineMode::OddFire90,
        EngineMode::NissanVq37Vhr,
        EngineMode::Inline6B58,
        EngineMode::BmwM57I6,
        EngineMode::Cummins6btI6,
        EngineMode::Boxer6,
        EngineMode::CrossPlaneV8,
        EngineMode::BmwS65V8,
        EngineMode::AmgM177V8,
        EngineMode::FlatPlaneV8,
        EngineMode::ScaniaDc16V8,
        EngineMode::Detroit8v71,
        EngineMode::LexusLfaV10,
        EngineMode::FerrariV12,
    ] {
        let spec = mode.spec();
        let mut engine = V6Engine::new(fs);
        engine.set_mode(mode);
        engine.set_induction(mode.default_induction());
        engine.set_rpm_immediate(spec.idle_rpm as f64);

        // Settle 2.0 seconds at idle
        for _ in 0..((fs * 2.0) as usize) {
            engine.step(spec.idle_rpm, false);
        }
        let mut min_rpm = f32::INFINITY;
        let mut max_rpm = 0.0f32;
        for _ in 0..((fs * 0.5) as usize) {
            engine.step(spec.idle_rpm, false);
            min_rpm = min_rpm.min(engine.rpm());
            max_rpm = max_rpm.max(engine.rpm());
        }
        let avg = 0.5 * (min_rpm + max_rpm);
        assert!(
            (avg - spec.idle_rpm).abs() < 85.0 && (max_rpm - min_rpm) < 95.0,
            "{mode:?} rough or creeping idle: target={:.0}, range=[{min_rpm:.0}..{max_rpm:.0}]",
            spec.idle_rpm
        );
    }
}

#[test]
fn all_engine_modes_reach_redline_briskly_at_wot_and_decay_on_liftoff() {
    let fs = 96_000.0;
    for mode in [
        EngineMode::Mazda13bRotary,
        EngineMode::Inline4S2000,
        EngineMode::VwTdiPdI4,
        EngineMode::SubaruEj257,
        EngineMode::AudiInline5,
        EngineMode::EvenFire60,
        EngineMode::OddFire90,
        EngineMode::NissanVq37Vhr,
        EngineMode::Inline6B58,
        EngineMode::BmwM57I6,
        EngineMode::Cummins6btI6,
        EngineMode::Boxer6,
        EngineMode::CrossPlaneV8,
        EngineMode::BmwS65V8,
        EngineMode::AmgM177V8,
        EngineMode::FlatPlaneV8,
        EngineMode::ScaniaDc16V8,
        EngineMode::Detroit8v71,
        EngineMode::LexusLfaV10,
        EngineMode::FerrariV12,
    ] {
        let spec = mode.spec();
        let mut engine = V6Engine::new(fs);
        engine.set_mode(mode);
        engine.set_induction(mode.default_induction());
        engine.set_load_mode(LoadMode::Neutral);
        engine.set_rpm_immediate(spec.idle_rpm as f64);

        // Progressive neutral acceleration reaches redline cleanly within ~2.3 s
        let mut max_rpm = 0.0f32;
        for _ in 0..((fs * 2.3) as usize) {
            engine.step(spec.idle_rpm, true);
            max_rpm = max_rpm.max(engine.rpm());
        }
        assert!(
            max_rpm >= spec.redline_rpm - 120.0,
            "{mode:?} failed to reach redline ({:.0} RPM): max={max_rpm:.0}",
            spec.redline_rpm
        );

        let peak_before_lift = engine.rpm();
        for _ in 0..((fs * 0.6) as usize) {
            engine.step(spec.idle_rpm, false);
        }
        let coasted = engine.rpm();
        let min_drop = ((spec.redline_rpm - spec.idle_rpm) * 0.14).min(700.0);
        assert!(
            coasted < peak_before_lift - min_drop,
            "{mode:?} failed to decelerate briskly: before={peak_before_lift:.0}, after={coasted:.0}"
        );
    }
}

#[test]
fn dyno_hold_pins_rpm_near_target_under_full_wot_load() {
    let fs = 96_000.0;
    let mut engine = V6Engine::new(fs);
    engine.set_load_mode(LoadMode::DynoHold);
    engine.set_rpm_immediate(3500.0);

    for _ in 0..(fs as usize) {
        engine.step(3500.0, true);
    }
    let held_rpm = engine.rpm();
    assert!(held_rpm > 3450.0 && held_rpm < 4250.0);
    assert!(engine.throttle() > 0.95);
}

#[test]
fn six_speed_pull_shifts_cleanly_through_gears_1_to_6_with_increasing_resistance() {
    let fs = 96_000.0;
    for mode in [
        EngineMode::Inline4S2000,
        EngineMode::EvenFire60,
        EngineMode::Boxer6,
        EngineMode::CrossPlaneV8,
        EngineMode::BmwS65V8,
        EngineMode::FlatPlaneV8,
    ] {
        let spec = mode.spec();
        let mut engine = V6Engine::new(fs);
        engine.set_mode(mode);
        engine.set_load_mode(LoadMode::SixSpeedPull);
        engine.set_rpm_immediate(spec.idle_rpm as f64);

        let mut max_gear = 0u8;
        let mut max_speed = 0.0f32;
        let mut gear_entry_step = [0usize; 7];
        for step_i in 0..((fs * 34.0) as usize) {
            let out = engine.step(spec.idle_rpm, true);
            if out.gear > max_gear && (out.gear as usize) < gear_entry_step.len() {
                gear_entry_step[out.gear as usize] = step_i;
            }
            max_gear = max_gear.max(out.gear);
            max_speed = max_speed.max(out.speed_kmh);
        }
        assert_eq!(
            max_gear, 6,
            "{mode:?} failed to reach 6th gear (max_gear={max_gear})"
        );
        let min_expected_kmh = (spec.v_top_mps * 3.6 * 0.78) as f32;
        assert!(
            max_speed > min_expected_kmh,
            "{mode:?} max_speed={max_speed:.1} (expected > {min_expected_kmh:.1})"
        );
        // Verify increasing acceleration resistance: 5th gear pull takes longer than 2nd gear pull!
        let dur_g2 = gear_entry_step[3].saturating_sub(gear_entry_step[2]);
        let dur_g5 = gear_entry_step[6].saturating_sub(gear_entry_step[5]);
        assert!(
            dur_g5 > dur_g2 * 2,
            "{mode:?} expected strong increasing resistance from 2nd ({dur_g2}) to 5th ({dur_g5})"
        );

        for _ in 0..((fs * 4.5) as usize) {
            engine.step(spec.idle_rpm, false);
        }
        assert!(engine.current_gear() < 6);
    }
}

#[test]
fn manual_dct_and_auto_gearboxes_have_distinct_shift_and_m3_downshift_dynamics() {
    let fs = 96_000.0;

    // 1. BMW S65B40 7-speed M-DCT: pulls to 7th gear & manual paddle downshifts produce
    //    explosive ITB throttle snap + RPM overshoot!
    let mut dct = V6Engine::new(fs);
    dct.set_mode(EngineMode::BmwS65V8);
    dct.set_gearbox(GearboxType::Dct);
    dct.set_load_mode(LoadMode::SixSpeedPull);
    dct.set_rpm_immediate(5000.0);
    // Upshift manually to 4th gear then test rapid DCT downshift blip
    assert!(dct.trigger_upshift());
    for _ in 0..((fs * 0.20) as usize) {
        dct.step(780.0, true);
    }
    assert!(dct.trigger_upshift());
    for _ in 0..((fs * 0.20) as usize) {
        dct.step(780.0, true);
    }
    assert_eq!(dct.current_gear(), 3);
    dct.set_rpm_immediate(5200.0);

    // Fire M-DCT paddle downshift 3 -> 2
    assert!(dct.trigger_downshift());
    assert_eq!(dct.current_gear(), 2);
    let mut peak_blip_rpm = 0.0f32;
    let mut peak_blip_thr = 0.0f32;
    for _ in 0..((fs * 0.14) as usize) {
        let out = dct.step(780.0, false);
        peak_blip_rpm = peak_blip_rpm.max(out.rpm);
        peak_blip_thr = peak_blip_thr.max(out.throttle);
    }
    assert!(
        peak_blip_thr > 0.94,
        "M-DCT downshift should snap ITBs wide open, got peak_thr={peak_blip_thr:.2}"
    );
    assert!(
        peak_blip_rpm > 7000.0,
        "M-DCT 3->2 downshift should whip RPM up past 7000 RPM, got {peak_blip_rpm:.0}"
    );

    // 2. Manual 6MT upshift lifts throttle during clutch swap; Auto keeps smooth overlap
    let mut man = V6Engine::new(fs);
    man.set_mode(EngineMode::Inline4S2000);
    man.set_gearbox(GearboxType::Manual);
    man.set_load_mode(LoadMode::SixSpeedPull);
    man.set_rpm_immediate(8500.0);
    assert!(man.trigger_upshift());
    let mut min_man_thr = 1.0f32;
    for _ in 0..((fs * 0.20) as usize) {
        min_man_thr = min_man_thr.min(man.step(900.0, true).throttle);
    }
    assert!(
        min_man_thr < 0.08,
        "Manual upshift should lift throttle: min_thr={min_man_thr:.2}"
    );

    let mut auto = V6Engine::new(fs);
    auto.set_mode(EngineMode::OddFire90);
    auto.set_gearbox(GearboxType::Auto);
    auto.set_load_mode(LoadMode::SixSpeedPull);
    auto.set_rpm_immediate(5200.0);
    for _ in 0..((fs * 0.15) as usize) {
        auto.step(700.0, true);
    }
    assert!(auto.trigger_upshift());
    let mut min_auto_thr = 1.0f32;
    for _ in 0..((fs * 0.20) as usize) {
        min_auto_thr = min_auto_thr.min(auto.step(700.0, true).throttle);
    }
    assert!(
        min_auto_thr > 0.65,
        "Auto upshift should keep smooth overlap: min_thr={min_auto_thr:.2}"
    );
}

#[test]
fn manual_shift_only_locks_gear_and_hits_rev_limiter_without_auto_shift() {
    let fs = 96_000.0;
    let mut engine = V6Engine::new(fs);
    engine.set_mode(EngineMode::BmwS65V8);
    engine.set_gearbox(GearboxType::Dct);
    engine.set_load_mode(LoadMode::SixSpeedPull);
    engine.set_manual_shift_only(true);
    engine.set_rpm_immediate(2000.0);

    // Hold WOT for 3.5s in 1st gear -> must bounce off 8400 RPM limiter & stay in 1st!
    let mut max_rpm = 0.0f32;
    for _ in 0..((fs * 3.5) as usize) {
        let out = engine.step(780.0, true);
        max_rpm = max_rpm.max(out.rpm);
        assert_eq!(out.gear, 1, "Manual Shift Only must never auto-upshift!");
    }
    assert!(
        max_rpm > 8300.0,
        "Expected limiter bounce in 1st gear, got {max_rpm:.0}"
    );

    // Manual upshift still works when locked
    assert!(engine.trigger_upshift());
    assert_eq!(engine.current_gear(), 2);

    // Coast down for 2.0s -> must never auto-downshift back to 1st!
    for _ in 0..((fs * 2.0) as usize) {
        let out = engine.step(780.0, false);
        assert_eq!(out.gear, 2, "Manual Shift Only must never auto-downshift!");
    }
}

#[test]
fn forced_induction_builds_boost_bov_and_supercharger_instant_response() {
    let fs = 96_000.0;

    // 1. BMW B58 Single Turbo: builds boost under Dyno WOT, triggers BOV on throttle lift!
    let mut b58 = V6Engine::new(fs);
    b58.set_mode(EngineMode::Inline6B58);
    b58.set_induction(InductionType::SingleTurbo);
    b58.set_load_mode(LoadMode::DynoHold);
    b58.set_rpm_immediate(4500.0);

    let mut peak_boost = 0.0f32;
    for _ in 0..((fs * 1.2) as usize) {
        let out = b58.step(4500.0, true);
        peak_boost = peak_boost.max(out.boost_bar);
    }
    assert!(
        peak_boost > 0.65,
        "B58 SingleTurbo should build strong boost under load, got {peak_boost:.2} bar"
    );

    // Lift throttle -> BOV release envelope must spike!
    let mut peak_bov = 0.0f32;
    for _ in 0..((fs * 0.25) as usize) {
        let out = b58.step(680.0, false);
        peak_bov = peak_bov.max(out.bov_release_env);
    }
    assert!(
        peak_bov > 0.25,
        "Expected BOV release spike on throttle lift, got {peak_bov:.2}"
    );

    // 2. Supercharger on stock LS3 V8: instant zero-lag boost within 120 ms!
    let mut sc = V6Engine::new(fs);
    sc.set_mode(EngineMode::CrossPlaneV8);
    sc.set_induction(InductionType::Supercharger);
    sc.set_load_mode(LoadMode::DynoHold);
    sc.set_rpm_immediate(4200.0);
    let mut sc_boost_fast = 0.0f32;
    for _ in 0..((fs * 0.12) as usize) {
        sc_boost_fast = sc_boost_fast.max(sc.step(4200.0, true).boost_bar);
    }
    assert!(
        sc_boost_fast > 0.45,
        "Supercharger should build instant zero-lag boost, got {sc_boost_fast:.2} bar"
    );
}

#[test]
fn phase2_newtonian_gearing_cold_start_jake_brake_and_analog_throttle() {
    let fs = 96_000.0;

    // 1. Realistic Newtonian Gearing: Lexus LFA 1st gear must take >= 1.4 s (not 0.4 s!)
    //    and Scania DC16 loaded 24-ton semi must take >= 5.5 s to climb through 1st->4th!
    let mut lfa = V6Engine::new(fs);
    lfa.set_mode(EngineMode::LexusLfaV10);
    lfa.set_gearbox(GearboxType::Dct);
    lfa.set_load_mode(LoadMode::SixSpeedPull);
    lfa.set_rpm_immediate(800.0);
    let mut lfa_shift_1_2_s = 0.0f64;
    for step_i in 0..((fs * 6.0) as usize) {
        let out = lfa.step(800.0, true);
        if lfa_shift_1_2_s == 0.0 && out.gear >= 2 {
            lfa_shift_1_2_s = step_i as f64 / fs;
            break;
        }
    }
    assert!(
        lfa_shift_1_2_s > 1.3 && lfa_shift_1_2_s < 4.0,
        "LFA 1st gear pull should be realistically paced (1.3–4.0s), got {lfa_shift_1_2_s:.2}s"
    );

    let mut scania = V6Engine::new(fs);
    scania.set_mode(EngineMode::ScaniaDc16V8);
    scania.set_gearbox(GearboxType::Auto);
    scania.set_induction(InductionType::SingleTurbo);
    scania.set_load_mode(LoadMode::SixSpeedPull);
    scania.set_rpm_immediate(550.0);
    let mut scania_g4_s = 0.0f64;
    for step_i in 0..((fs * 16.0) as usize) {
        let out = scania.step(550.0, true);
        if scania_g4_s == 0.0 && out.gear >= 4 {
            scania_g4_s = step_i as f64 / fs;
            break;
        }
    }
    assert!(
        scania_g4_s > 4.5 && scania_g4_s < 14.0,
        "Scania DC16 loaded 1st->4th pull should take realistic truck seconds (4.5–14s), got {scania_g4_s:.2}s"
    );

    // 2. Cold-Start Cranking: starter cranks with compression pulses -> flares above idle -> settles!
    let mut cs = V6Engine::new(fs);
    cs.set_mode(EngineMode::FerrariV12);
    cs.trigger_cold_start();
    assert!(cs.is_cranking());
    let mut peak_starter_env = 0.0f32;
    let mut min_crank_rpm = 9999.0f32;
    let mut max_crank_rpm = 0.0f32;
    for step_i in 0..((fs * 0.85) as usize) {
        let out = cs.step(800.0, false);
        peak_starter_env = peak_starter_env.max(out.starter_motor_env);
        if step_i > (fs * 0.25) as usize {
            min_crank_rpm = min_crank_rpm.min(out.rpm);
            max_crank_rpm = max_crank_rpm.max(out.rpm);
        }
    }
    assert!(
        peak_starter_env > 0.9,
        "Starter motor should engage during cranking"
    );
    assert!(
        max_crank_rpm < 450.0 && min_crank_rpm > 80.0,
        "Cranking RPM should stay in realistic starter band: {min_crank_rpm:.0}–{max_crank_rpm:.0}"
    );
    // Continue through catch & cold-enrichment flare
    let mut flare_peak = 0.0f32;
    for _ in 0..((fs * 1.4) as usize) {
        let out = cs.step(800.0, false);
        flare_peak = flare_peak.max(out.rpm);
    }
    assert!(
        !cs.is_cranking(),
        "Engine should have caught and exited cranking"
    );
    assert!(
        flare_peak > 1400.0,
        "Cold start should flare cleanly above warm idle, got peak {flare_peak:.0} RPM"
    );

    // 3. Scania DC16 Compression-Release Jake Brake: blasts strong exhaust pulses & brakes harder!
    let run_scania_overrun = |jake: bool| -> (f32, f32) {
        let mut e = V6Engine::new(fs);
        e.set_mode(EngineMode::ScaniaDc16V8);
        e.set_induction(InductionType::SingleTurbo);
        e.set_load_mode(LoadMode::SixSpeedPull);
        e.set_manual_shift_only(true);
        e.set_jake_brake(jake);
        e.set_rpm_immediate(2000.0);
        // Put in 3rd gear at 2000 RPM and coast off-throttle for 0.8s
        e.trigger_upshift();
        e.trigger_upshift();
        e.set_rpm_immediate(2000.0);
        let mut sum_sq = 0.0f64;
        let mut n_meas = 0usize;
        for step_i in 0..((fs * 0.8) as usize) {
            let out = e.step(550.0, false);
            if step_i > (fs * 0.15) as usize {
                let w: f64 = out
                    .primary_fwd_waves
                    .iter()
                    .map(|&x| (x as f64) * (x as f64))
                    .sum();
                sum_sq += w;
                n_meas += 1;
            }
        }
        ((sum_sq / n_meas.max(1) as f64).sqrt() as f32, e.rpm())
    };
    let (rms_off, rpm_off) = run_scania_overrun(false);
    let (rms_jake, rpm_jake) = run_scania_overrun(true);
    assert!(
        rms_jake > rms_off * 1.8,
        "Jake Brake must blast compressed TDC air into exhaust primaries: jake_rms={rms_jake:.3}, off_rms={rms_off:.3}"
    );
    assert!(
        rpm_jake < rpm_off - 40.0,
        "Jake Brake must apply noticeably stronger retarding torque: jake_rpm={rpm_jake:.0}, off_rpm={rpm_off:.0}"
    );

    // 4. Analog Throttle Pedal (35% part-throttle): holds smooth intermediate throttle without WOT!
    let mut an = V6Engine::new(fs);
    an.set_mode(EngineMode::Inline6B58);
    an.set_induction(InductionType::SingleTurbo);
    an.set_load_mode(LoadMode::DynoHold);
    an.set_rpm_immediate(3500.0);
    an.set_analog_throttle(0.35);
    for _ in 0..((fs * 0.4) as usize) {
        an.step(3500.0, false);
    }
    assert!(
        (an.throttle() - 0.35).abs() < 0.05,
        "Analog throttle should track 35% pedal cleanly, got {:.2}",
        an.throttle()
    );
}

#[test]
fn every_cylinder_fires_consistently_without_double_spark_misfires() {
    let fs = 96_000.0;
    for mode in [
        EngineMode::Mazda13bRotary,
        EngineMode::Inline4S2000,
        EngineMode::VwTdiPdI4,
        EngineMode::SubaruEj257,
        EngineMode::AudiInline5,
        EngineMode::EvenFire60,
        EngineMode::NissanVq37Vhr,
        EngineMode::Inline6B58,
        EngineMode::BmwM57I6,
        EngineMode::Cummins6btI6,
        EngineMode::CrossPlaneV8,
        EngineMode::BmwS65V8,
        EngineMode::AmgM177V8,
        EngineMode::FlatPlaneV8,
        EngineMode::ScaniaDc16V8,
        EngineMode::Detroit8v71,
        EngineMode::LexusLfaV10,
        EngineMode::FerrariV12,
    ] {
        let spec = mode.spec();
        let test_rpm = (spec.redline_rpm * 0.72).min(4500.0);
        let mut engine = V6Engine::new(fs);
        engine.set_mode(mode);
        engine.set_induction(mode.default_induction());
        engine.set_load_mode(LoadMode::DynoHold);
        engine.set_rpm_immediate(test_rpm as f64);

        // Settle 0.4 s
        for _ in 0..((fs * 0.4) as usize) {
            engine.step(test_rpm, true);
        }
        let slots = mode.bank_cylinder_slots();
        let samples_per_cycle = ((120.0 / engine.rpm().max(300.0)) * (fs as f32)) as usize;
        for cyc in 0..4 {
            let mut peaks = [0.0f32; MAX_CYLINDERS];
            for _ in 0..samples_per_cycle {
                let eo = engine.step(test_rpm, true);
                for (peak, &wave) in peaks.iter_mut().zip(eo.primary_fwd_waves.iter()) {
                    *peak = peak.max(wave);
                }
            }
            for (i, (&slot, &peak)) in slots.iter().zip(peaks.iter()).enumerate() {
                if slot.is_some() {
                    assert!(
                        peak > 2.0,
                        "{mode:?} cyl {i} misfired on cycle {cyc}: peak={peak:.2}",
                    );
                }
            }
        }
    }
}

#[test]
fn detroit_8v71_two_stroke_roots_diesel_has_exact_63_5_deg_firing_and_constant_scavenge_boost() {
    let mode = EngineMode::Detroit8v71;
    let spec = mode.spec();
    assert_eq!(spec.fuel_cycle, FuelCycle::TwoStrokeDiesel);
    assert_eq!(mode.default_induction(), InductionType::Supercharger);
    assert_eq!(mode.diesel_injection(), DieselInjection::UnitInjectorPd);
    assert!((mode.firing_order_mult() - 8.0).abs() < 1e-6);

    // 63.5° V-angle with 90° shared-pin 2-stroke crank -> alternating 63.5° / 26.5° intervals across 360°!
    let intervals = mode.firing_intervals_deg();
    assert_eq!(intervals.len(), 8);
    for (idx, &iv) in intervals.iter().enumerate() {
        let expected = if idx % 2 == 0 { 63.5 } else { 26.5 };
        assert!(
            (iv - expected).abs() < 1e-6,
            "8V71 interval[{idx}] expected {expected}°, got {iv}°"
        );
    }

    // Idle stability & continuous positive Roots scavenging airbox pressure even at 600 RPM idle
    let mut eng = V6Engine::new(96_000.0);
    eng.set_mode(mode);
    eng.set_induction(mode.default_induction());
    eng.set_rpm_immediate(spec.idle_rpm as f64);
    for _ in 0..96_000 {
        eng.step(spec.idle_rpm, false);
    }
    assert!(
        (eng.rpm() - spec.idle_rpm).abs() < 70.0,
        "Detroit 8V71 should idle smoothly near 600 RPM, got {:.1}",
        eng.rpm()
    );
    assert!(
        eng.boost_bar() > 0.14,
        "Detroit 8V71 Roots scavenging blower must maintain positive airbox pressure at idle, got {:.3} bar",
        eng.boost_bar()
    );
    assert_eq!(
        eng.unburnt_fuel_total(),
        0.0,
        "Diesel overrun must never accumulate unburnt manifold fuel"
    );
}

#[test]
fn dyno_torque_and_power_calibration_matches_factory_specs() {
    let fs = 96_000.0;
    let cases = [
        (EngineMode::EvenFire60, 285.0, 207.0),
        (EngineMode::Inline4S2000, 208.0, 240.0),
        (EngineMode::CrossPlaneV8, 575.0, 430.0),
        (EngineMode::FlatPlaneV8, 540.0, 562.0),
        (EngineMode::Inline6B58, 500.0, 382.0),
        (EngineMode::BmwM57I6, 520.0, 231.0),
        (EngineMode::ScaniaDc16V8, 3500.0, 730.0),
        (EngineMode::Detroit8v71, 1250.0, 318.0),
    ];
    for (mode, real_nm, real_hp) in cases {
        let spec = mode.spec();
        let mut eng = V6Engine::new(fs);
        eng.set_mode(mode);
        eng.set_induction(mode.default_induction());
        eng.set_load_mode(LoadMode::DynoHold);
        let mut best_nm = 0.0f32;
        let mut best_nm_rpm = 0.0f32;
        let mut best_hp = 0.0f32;
        let mut best_hp_rpm = 0.0f32;
        for step_i in 0..8 {
            let frac = 0.25 + 0.10 * step_i as f32;
            let r = spec.idle_rpm + frac * (spec.redline_rpm - spec.idle_rpm);
            eng.set_rpm_immediate(r as f64);
            for _ in 0..((fs * 0.45) as usize) {
                eng.step(r, true);
            }
            let nm = eng.brake_torque_nm();
            let hp = eng.brake_power_hp();
            if nm > best_nm {
                best_nm = nm;
                best_nm_rpm = eng.rpm();
            }
            if hp > best_hp {
                best_hp = hp;
                best_hp_rpm = eng.rpm();
            }
        }
        println!(
            "{:22} | peak {:6.1} Nm @ {:5.0} (real {:6.0}) | peak {:5.1} hp @ {:5.0} (real {:5.0})",
            mode.short_label(),
            best_nm,
            best_nm_rpm,
            real_nm,
            best_hp,
            best_hp_rpm,
            real_hp,
        );
        let nm_err = ((best_nm - real_nm) / real_nm).abs();
        let hp_err = ((best_hp - real_hp) / real_hp).abs();
        assert!(
            nm_err < 0.12 && hp_err < 0.12,
            "{mode:?} dyno output drifted from factory spec: got {best_nm:.1} Nm (real {real_nm:.0}), {best_hp:.1} hp (real {real_hp:.0})"
        );
    }
}

#[test]
fn acoustic_tuning_advisor_computes_realistic_runner_primary_and_crossover_lengths() {
    let bob = EngineMode::EvenFire60.spec();
    let bob_mid =
        compute_acoustic_tuning_advice(bob, 0.80, 62.0, 0.0, 1.0, 0.34, 0.62, 0.45, 4500.0);
    let bob_hi =
        compute_acoustic_tuning_advice(bob, 0.80, 78.0, 0.0, 1.0, 0.34, 0.62, 0.45, 6200.0);
    assert!(
        (0.28..=0.40).contains(&bob_mid.ideal_intake_runner_m),
        "Cosworth BOB @ 4500 RPM ideal intake runner should be ~0.34 m, got {:.3} m",
        bob_mid.ideal_intake_runner_m
    );
    assert!(
        (0.55..=0.90).contains(&bob_mid.ideal_primary_len_m),
        "Cosworth BOB @ 4500 RPM ideal primary should be ~0.70 m, got {:.3} m",
        bob_mid.ideal_primary_len_m
    );
    assert!(
        bob_hi.ideal_intake_runner_m < bob_mid.ideal_intake_runner_m
            && bob_hi.ideal_primary_len_m < bob_mid.ideal_primary_len_m
            && bob_hi.ideal_crossover_pos < bob_mid.ideal_crossover_pos,
        "Higher target RPM must shorten ideal intake runner, header primary, and slide crossover forward: mid=({:.3}, {:.3}, {:.2}) hi=({:.3}, {:.3}, {:.2})",
        bob_mid.ideal_intake_runner_m,
        bob_mid.ideal_primary_len_m,
        bob_mid.ideal_crossover_pos,
        bob_hi.ideal_intake_runner_m,
        bob_hi.ideal_primary_len_m,
        bob_hi.ideal_crossover_pos
    );

    let f458 = EngineMode::FlatPlaneV8.spec();
    let f458_hi =
        compute_acoustic_tuning_advice(f458, 0.85, 86.0, 0.0, 1.03, 0.24, 0.50, 0.25, 8000.0);
    assert!(
        (0.16..=0.28).contains(&f458_hi.ideal_intake_runner_m),
        "Ferrari 458 @ 8000 RPM ideal intake runner should be ~0.22 m, got {:.3} m",
        f458_hi.ideal_intake_runner_m
    );
}

#[test]
fn emergent_1d_intake_runner_length_shifts_cylinder_ve_and_torque_by_rpm() {
    let fs = 96_000.0;
    let measure_tq = |runner_len_m: f32, rpm: f32| -> f32 {
        let mut eng = V6Engine::new(fs);
        eng.set_mode(EngineMode::EvenFire60);
        eng.set_induction(InductionType::NaturallyAspirated);
        eng.set_intake_type(IntakeType::OpenItbs);
        eng.set_intake_runner_length(runner_len_m);
        eng.set_load_mode(LoadMode::DynoHold);
        eng.set_rpm_immediate(rpm as f64);
        eng.set_exhaust_heat(0.85);
        for _ in 0..((fs * 0.45) as usize) {
            eng.step(rpm, true);
        }
        let n_avg = (fs * 0.25) as usize;
        let mut tq_sum = 0.0f64;
        for _ in 0..n_avg {
            eng.step(rpm, true);
            tq_sum += eng.brake_torque_nm() as f64;
        }
        (tq_sum / n_avg as f64) as f32
    };

    let tq_short_hi = measure_tq(0.22, 6400.0);
    let tq_long_hi = measure_tq(0.56, 6400.0);
    let tq_short_lo = measure_tq(0.22, 3200.0);
    let tq_long_lo = measure_tq(0.56, 3200.0);
    println!(
        "1D INTAKE RUNNER SCAVENGING: @6400 RPM short(0.22m)={tq_short_hi:.1} Nm vs long(0.56m)={tq_long_hi:.1} Nm | @3200 RPM short={tq_short_lo:.1} Nm vs long={tq_long_lo:.1} Nm"
    );
    assert!(
        tq_short_hi > tq_long_hi + 2.0,
        "Short 0.22 m intake runner must outperform long 0.56 m runner at 6400 RPM (short={tq_short_hi:.1}, long={tq_long_hi:.1})"
    );
    assert!(
        (tq_long_lo - tq_short_lo).abs() > 1.0 || (tq_short_hi - tq_long_hi).abs() > 2.0,
        "Changing 1D intake runner length must measurably shift emergent cylinder torque"
    );
}

#[test]
fn rotary_two_stroke_and_custom_blueprints_match_real_world_dyno_specs() {
    let fs = 96_000.0;
    let sweep = |eng: &mut V6Engine, spec: EngineSpec| -> (f32, f32, f32, f32) {
        eng.set_load_mode(LoadMode::DynoHold);
        let mut best_nm = 0.0f32;
        let mut best_nm_rpm = 0.0f32;
        let mut best_hp = 0.0f32;
        let mut best_hp_rpm = 0.0f32;
        for step_i in 0..8 {
            let frac = 0.25 + 0.10 * step_i as f32;
            let r = spec.idle_rpm + frac * (spec.redline_rpm - spec.idle_rpm);
            eng.set_rpm_immediate(r as f64);
            for _ in 0..((fs * 0.45) as usize) {
                eng.step(r, true);
            }
            let nm = eng.brake_torque_nm();
            let hp = eng.brake_power_hp();
            if nm > best_nm {
                best_nm = nm;
                best_nm_rpm = eng.rpm();
            }
            if hp > best_hp {
                best_hp = hp;
                best_hp_rpm = eng.rpm();
            }
        }
        (best_nm, best_nm_rpm, best_hp, best_hp_rpm)
    };

    let mut failures = Vec::new();
    // 1. Factory 2-Stroke GP250 & Factory Twin-Turbo 13B-REW Rotary
    let factory_cases = [
        (EngineMode::Gp250TwoStroke, 46.0f32, 72.0f32),
        (EngineMode::Mazda13bRotary, 314.0f32, 280.0f32),
    ];
    for (mode, real_nm, real_hp) in factory_cases {
        let spec = mode.spec();
        let mut eng = V6Engine::new(fs);
        eng.set_mode(mode);
        eng.set_induction(mode.default_induction());
        eng.set_intake_type(mode.default_intake());
        let (nm, nm_r, hp, hp_r) = sweep(&mut eng, spec);
        println!(
            "{:24} | peak {:6.1} Nm @ {:5.0} (real {:5.0}) | peak {:5.1} hp @ {:5.0} (real {:5.0})",
            mode.short_label(),
            nm,
            nm_r,
            real_nm,
            hp,
            hp_r,
            real_hp
        );
        if ((nm - real_nm) / real_nm).abs() >= 0.18 || ((hp - real_hp) / real_hp).abs() >= 0.18 {
            failures.push(format!(
                "{mode:?}: got {nm:.1} Nm / {hp:.1} hp (real {real_nm:.0} Nm / {real_hp:.0} hp)"
            ));
        }
    }

    // 2. All 5 Custom Blueprints (787B 4-Rotor, F1 V10, MotoGP I4, GP500 2T V4, Diesel V12)
    let custom_cases = [
        (
            CustomBlueprint::Mazda787bFourRotor,
            InductionType::NaturallyAspirated,
            IntakeType::OpenItbs,
            607.0f32,
            700.0f32,
        ),
        (
            CustomBlueprint::F1V10,
            InductionType::NaturallyAspirated,
            IntakeType::OpenItbs,
            375.0f32,
            885.0f32,
        ),
        (
            CustomBlueprint::MotoGpCrossplaneI4,
            InductionType::NaturallyAspirated,
            IntakeType::OpenItbs,
            125.0f32,
            245.0f32,
        ),
        (
            CustomBlueprint::Gp500TwoStrokeV4,
            InductionType::NaturallyAspirated,
            IntakeType::ConeFilter,
            118.0f32,
            195.0f32,
        ),
        (
            CustomBlueprint::DieselV12,
            InductionType::TwinTurbo,
            IntakeType::StockAirbox,
            1295.0f32,
            560.0f32,
        ),
    ];
    for (bp, ind, intake, real_nm, real_hp) in custom_cases {
        let cfg = CustomEngineConfig::from_blueprint(bp).sanitized();
        let spec = cfg.build_spec();
        let mut eng = V6Engine::new(fs);
        eng.set_custom_config(cfg);
        eng.set_mode(EngineMode::Custom);
        eng.set_induction(ind);
        eng.set_intake_type(intake);
        eng.set_intake_runner_length(default_intake_runner_len_m(spec));
        let (nm, nm_r, hp, hp_r) = sweep(&mut eng, spec);
        println!(
            "{:24} | peak {:6.1} Nm @ {:5.0} (real {:5.0}) | peak {:5.1} hp @ {:5.0} (real {:5.0})",
            format!("{bp:?}"),
            nm,
            nm_r,
            real_nm,
            hp,
            hp_r,
            real_hp
        );
        if ((nm - real_nm) / real_nm).abs() >= 0.18 || ((hp - real_hp) / real_hp).abs() >= 0.18 {
            failures.push(format!(
                "{bp:?}: got {nm:.1} Nm / {hp:.1} hp (real {real_nm:.0} Nm / {real_hp:.0} hp)"
            ));
        }
    }
    assert!(
        failures.is_empty(),
        "Dyno blueprint mismatches:\n{}",
        failures.join("\n")
    );
}

#[test]
fn bughunt_regressions_clamp_safety_dyno_stall_f1_flare_diesel_pops_and_ls3_cyl1() {
    let fs = 96_000.0;

    // 1. High-idle / low-redline Custom config must never panic on `f64::clamp` in `step()` or `trigger_dyno_pull()`
    let mut edge_cfg = CustomEngineConfig::from_blueprint(CustomBlueprint::F1V10);
    edge_cfg.idle_rpm = 2800.0;
    edge_cfg.redline_rpm = 4200.0;
    let mut eng = V6Engine::new(fs);
    eng.set_custom_config(edge_cfg);
    eng.set_mode(EngineMode::Custom);
    eng.trigger_dyno_pull();
    for _ in 0..4_800 {
        let out = eng.step(2800.0, false);
        assert!(out.rpm.is_finite());
    }

    // 2. DynoPull with 5 dead cylinders must terminate cleanly via stall timeout rather than hanging forever
    let mut lame = V6Engine::new(fs);
    lame.set_mode(EngineMode::EvenFire60);
    let mut faults = [CylinderFault::NoSpark; MAX_CYLINDERS];
    faults[0] = CylinderFault::Healthy;
    lame.set_cylinder_faults(faults);
    lame.trigger_dyno_pull();
    for _ in 0..((fs * 8.0) as usize) {
        lame.step(850.0, false);
    }
    assert!(
        !lame.dyno_pull_active(),
        "Stalled DynoPull with dead cylinders must exit Sweeping cleanly via stall timeout"
    );

    // 3. F1 V10 (2,800 RPM idle) ColdFlare must flare ABOVE 2,800 RPM
    let mut f1 = V6Engine::new(fs);
    f1.set_custom_config(CustomEngineConfig::from_blueprint(CustomBlueprint::F1V10));
    f1.set_mode(EngineMode::Custom);
    f1.trigger_cold_start();
    let mut f1_peak = 0.0f32;
    for _ in 0..((fs * 2.2) as usize) {
        let out = f1.step(2800.0, false);
        f1_peak = f1_peak.max(out.rpm);
    }
    assert!(
        f1_peak > 3050.0,
        "F1 V10 (2800 RPM idle) cold start must flare above idle, got peak {f1_peak:.0} RPM"
    );

    // 4. Diesel manual/DCT downshifts must NEVER fire petrol exhaust `collector_pops`
    let mut d = V6Engine::new(fs);
    d.set_mode(EngineMode::Cummins6btI6);
    d.set_gearbox(GearboxType::Dct);
    d.set_load_mode(LoadMode::SixSpeedPull);
    d.set_rpm_immediate(2200.0);
    d.set_exhaust_heat(0.85);
    assert!(d.trigger_upshift());
    for _ in 0..((fs * 0.25) as usize) {
        d.step(750.0, true);
    }
    assert!(d.trigger_downshift());
    let mut max_pop = 0.0f32;
    for _ in 0..((fs * 0.45) as usize) {
        let out = d.step(750.0, false);
        max_pop = max_pop.max(out.collector_pops[0].abs().max(out.collector_pops[1].abs()));
    }
    assert_eq!(
        max_pop, 0.0,
        "Diesel downshifts must never trigger petrol collector_pops, got {max_pop}"
    );

    // 5. LS3 CrossPlaneV8 indicator diagram must capture Cylinder 1 (slot 6), NOT Cylinder 8 (slot 0)
    let measure_ls3_ind_peak = |dead_cyl_idx: Option<usize>| -> f32 {
        let mut v8 = V6Engine::new(fs);
        v8.set_mode(EngineMode::CrossPlaneV8);
        v8.set_load_mode(LoadMode::DynoHold);
        v8.set_rpm_immediate(3500.0);
        let mut flt = [CylinderFault::Healthy; MAX_CYLINDERS];
        if let Some(idx) = dead_cyl_idx {
            flt[idx] = CylinderFault::NoSpark;
        }
        v8.set_cylinder_faults(flt);
        for _ in 0..((fs * 0.35) as usize) {
            v8.step(3500.0, true);
        }
        v8.indicator_frame().peak_p_bar
    };
    let p_healthy = measure_ls3_ind_peak(None);
    let p_cyl1_dead = measure_ls3_ind_peak(Some(0)); // Cylinder 1 (`cyl_num == 1`)
    let p_cyl8_dead = measure_ls3_ind_peak(Some(7)); // Cylinder 8 (`cyl_num == 8`)
    assert!(
        p_cyl1_dead < p_healthy * 0.55 && p_cyl8_dead > p_healthy * 0.80,
        "LS3 Indicator must track Cyl 1 not Cyl 8 (healthy={p_healthy:.1}, cyl1_dead={p_cyl1_dead:.1}, cyl8_dead={p_cyl8_dead:.1})"
    );

    // 6. Cloned 13B Rotary keeps 1308 cc & cloned Detroit 8V71 keeps exact 26.5°/63.5° firing intervals
    let r13 = CustomEngineConfig::from_factory_mode(EngineMode::Mazda13bRotary);
    assert_eq!(r13.displacement_cc(), 1308);
    let d8 = CustomEngineConfig::from_factory_mode(EngineMode::Detroit8v71);
    let mut angles: Vec<f64> = d8
        .bank_cylinder_slots()
        .iter()
        .filter_map(|s| s.map(|(_, a)| a.rem_euclid(360.0)))
        .collect();
    angles.sort_by(f64::total_cmp);
    let mut diffs: Vec<f64> = (0..angles.len())
        .map(|i| {
            let nxt = if i + 1 < angles.len() {
                angles[i + 1]
            } else {
                angles[0] + 360.0
            };
            nxt - angles[i]
        })
        .collect();
    diffs.sort_by(f64::total_cmp);
    assert!(
        (diffs[0] - 26.5).abs() < 0.2 && (diffs[diffs.len() - 1] - 63.5).abs() < 0.2,
        "Cloned Detroit 8V71 must preserve 26.5°/63.5° firing intervals, got {diffs:?}"
    );
}

#[test]
fn wiebe_burn_fractions_finish_without_a_step() {
    for f in [wiebe_xb as fn(f32) -> f32, wiebe_xb_diesel_premix] {
        assert!(
            (f(1.0) - f(0.9999)).abs() < 1e-4,
            "step {}",
            1.0 - f(0.9999)
        );
        assert_eq!(f(0.0), 0.0);
    }
}

#[test]
fn exhaust_port_reflection_is_passive_at_any_valve_opening() {
    let z = 0.45f32;
    for wave_gain in [1.6f32, 2.3, 3.0] {
        for g in [0.05f32, 0.5, 2.65, 5.0] {
            for p_drive in [-0.5f32, 0.02, 0.3, 2.0, 6.0] {
                for p_bwd in [-0.6f32, -0.01, 0.01, 0.6] {
                    let u_rest = exhaust_port_flow(p_drive, g, z);
                    let u_flow = exhaust_port_flow(p_drive - wave_gain * p_bwd, g, z);
                    let reflected = exhaust_port_wave(u_flow, u_rest, p_bwd, z)
                        - exhaust_port_wave(u_rest, u_rest, 0.0, z);
                    let r = reflected / p_bwd;
                    assert!(
                        r.abs() <= 1.001,
                        "R={r} gain={wave_gain} g={g} p={p_drive} bwd={p_bwd}"
                    );
                }
            }
        }
    }
}

#[test]
fn structural_jerk_compression_never_flat_tops() {
    let mut prev = compress_jerk(0.0, 28.0);
    for i in 1..400 {
        let y = compress_jerk(i as f32 * 5.0, 28.0);
        assert!(y > prev, "flat at {}", i as f32 * 5.0);
        assert_eq!(compress_jerk(-(i as f32) * 5.0, 28.0), -y);
        prev = y;
    }
    assert!((compress_jerk(1.0, 28.0) - 1.0).abs() < 0.01);
    assert!(prev < 200.0);
}
