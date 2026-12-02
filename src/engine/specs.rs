//! Factory `EngineSpec` tables, firing schedules, and hardware defaults for all built-in engines.

use super::types::{
    DieselInjection, EngineMode, FuelCycle, GearboxType, InductionType, IntakeType, BANK_SLOTS,
    MAX_CYLINDERS,
};

/// Exact real-world mechanical & gas-dynamics specification for an engine.
#[derive(Debug, Clone, Copy)]
pub struct EngineSpec {
    pub fuel_cycle: FuelCycle,
    pub num_cylinders: usize,
    pub per_bank: usize,
    /// True for inline engines (I4 4-2-1, I6 Twin-Scroll) that merge into ONE single main downpipe/midpipe.
    pub single_midpipe: bool,
    pub displacement_cc: u32,
    pub bore_mm: f32,
    pub stroke_mm: f32,
    /// Connecting-rod ratio `lambda = crank_radius / conrod_length`.
    pub rod_ratio_lambda: f64,
    pub compression_ratio: f32,
    pub idle_rpm: f32,
    pub redline_rpm: f32,
    pub inertia_factor: f64,
    /// Relative per-cylinder displacement weight (`(V_cyl / 488.8 cc)^0.35`).
    pub displacement_scale: f32,
    /// Packaging scale for downstream pipes (front-engine ≈ 1.0, rear/mid-engine ≈ 0.48–0.56).
    pub rear_engine_pipe_scale: f32,
    pub primary_dia_mm: f32,
    pub main_pipe_dia_mm: f32,
    pub tip_dia_mm: f32,
    /// Exact cam timing in 720° 4-stroke degrees (0° = TDC firing).
    pub evo_deg: f64,
    pub evc_deg: f64,
    pub ivo_deg: f64,
    pub ivc_deg: f64,
    /// Shared intake plenum normalized volume (in units of single-cylinder displacement).
    pub plenum_vol_norm: f32,
    /// 1D intake snorkel length (m) & plenum Helmholtz resonance (Hz).
    pub intake_snorkel_len_m: f32,
    pub intake_plenum_hz: f32,
    /// Relative induction bark presence (higher on 8-ITB S65B40, VTEC F20C & GT3).
    pub intake_gain_scale: f32,
    /// Optional high-cam VTEC switchover RPM (`Some(6000.0)` on Honda F20C).
    pub vtec_rpm: Option<f32>,
    pub limiter_hz: f32,
    /// Real-world vehicle curb/operating mass (kg) for exact Newtonian Gear Pull acceleration.
    pub curb_mass_kg: f64,
    /// Real-world factory peak crank torque (Nm) governing loaded pull rate & aero top speed.
    pub peak_torque_nm: f64,
    /// Real-world frontal aerodynamic drag area `Cd * A` (m²).
    pub aero_cda: f64,
    /// Top-gear redline road speed (m/s) defining exact gear spacing `v(RPM, gear)`.
    pub v_top_mps: f64,
}

impl EngineMode {
    #[inline]
    pub const fn spec(self) -> EngineSpec {
        match self {
            EngineMode::Gp250TwoStroke => EngineSpec {
                // Aprilia RS250 / Suzuki RGV250 90° V-Twin 2-Stroke Expansion-Chamber GP Racer
                fuel_cycle: FuelCycle::TwoStroke,
                num_cylinders: 2, // 2 cylinders firing every 360° crank rev -> 2x fundamental!
                per_bank: 1,
                single_midpipe: false, // Dedicated twin expansion chambers (1 per cylinder!)
                displacement_cc: 249,
                bore_mm: 56.0,
                stroke_mm: 50.6,
                rod_ratio_lambda: 0.241, // 25.3 / 105.0 mm
                compression_ratio: 11.4,
                idle_rpm: 1450.0,
                redline_rpm: 12500.0,
                inertia_factor: 64.0, // Featherweight 2-stroke crank -> instant snap!
                displacement_scale: 0.82,
                rear_engine_pipe_scale: 0.44, // Compact twin GP expansion chambers
                primary_dia_mm: 36.0,
                main_pipe_dia_mm: 52.0,
                tip_dia_mm: 24.0, // Crisp thin 2-stroke stinger tailpipes
                // Sharp piston-uncovered exhaust & transfer port timing (mapped 360° -> 720°)
                evo_deg: 112.0,
                evc_deg: 378.0,
                ivo_deg: 328.0,
                ivc_deg: 565.0,
                plenum_vol_norm: 3.4,
                intake_snorkel_len_m: 0.26,
                intake_plenum_hz: 295.0,
                intake_gain_scale: 1.18,
                vtec_rpm: None,
                limiter_hz: 22.0,
                curb_mass_kg: 242.0,  // 167 kg wet + 75 kg rider
                peak_torque_nm: 44.0, // ~68–72 hp @ 11,500 RPM on the pipe!
                aero_cda: 0.34,
                v_top_mps: 60.0, // ~216 km/h
            },
            EngineMode::DucatiLTwin => EngineSpec {
                // Ducati 1199 Panigale Superquadro 1198cc 90° Odd-Fire L-Twin (270° / 450°!)
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 2,
                per_bank: 1,
                single_midpipe: false, // Twin under-belly Termignoni exhausts
                displacement_cc: 1198,
                bore_mm: 112.0,
                stroke_mm: 60.8,
                rod_ratio_lambda: 0.292,
                compression_ratio: 12.5,
                idle_rpm: 1350.0,
                redline_rpm: 10750.0,
                inertia_factor: 52.0,
                displacement_scale: 1.08,
                rear_engine_pipe_scale: 0.46,
                primary_dia_mm: 54.0,
                main_pipe_dia_mm: 58.0,
                tip_dia_mm: 54.0,
                // High-overlap Desmodromic race cams -> visceral 270°/450° twin thump & howl!
                evo_deg: 124.0,
                evc_deg: 376.0,
                ivo_deg: 344.0,
                ivc_deg: 604.0,
                plenum_vol_norm: 4.8,
                intake_snorkel_len_m: 0.28,
                intake_plenum_hz: 260.0,
                intake_gain_scale: 1.44,
                vtec_rpm: None,
                limiter_hz: 19.0,
                curb_mass_kg: 264.0,   // 189 kg wet + 75 kg rider
                peak_torque_nm: 132.0, // Superquadro 1198
                aero_cda: 0.35,
                v_top_mps: 83.0, // ~299 km/h
            },
            EngineMode::Mazda13bRotary => EngineSpec {
                // Mazda RX-7 FD3S 13B-REW 1.3L Sequential Twin-Turbo 2-Rotor Wankel
                fuel_cycle: FuelCycle::Rotary,
                num_cylinders: 2, // 2 rotors firing every 360° e-shaft -> 2x fundamental!
                per_bank: 1,
                single_midpipe: true,
                displacement_cc: 1308,
                bore_mm: 80.0,           // Equivalent rotor housing width (mm)
                stroke_mm: 105.0,        // Equivalent rotor radius R (mm)
                rod_ratio_lambda: 0.143, // e/R = 15 / 105 mm epitrochoid eccentricity
                compression_ratio: 9.0,
                idle_rpm: 850.0,
                redline_rpm: 8500.0,
                inertia_factor: 46.0, // Ultra-low reciprocating mass -> snappy rotary spin!
                displacement_scale: 0.96,
                rear_engine_pipe_scale: 0.92,
                primary_dia_mm: 48.0,
                main_pipe_dia_mm: 76.0, // 3-inch free-flowing rotary downpipe
                tip_dia_mm: 85.0,
                // Wide peripheral exhaust port timing -> high overlap & iconic rotary brap!
                evo_deg: 116.0,
                evc_deg: 392.0,
                ivo_deg: 342.0,
                ivc_deg: 595.0,
                plenum_vol_norm: 5.0,
                intake_snorkel_len_m: 0.38,
                intake_plenum_hz: 210.0,
                intake_gain_scale: 1.12,
                vtec_rpm: None,
                limiter_hz: 18.0,
                curb_mass_kg: 1300.0,  // Mazda RX-7 FD3S
                peak_torque_nm: 314.0, // 13B-REW twin-turbo
                aero_cda: 0.62,
                v_top_mps: 76.0, // ~274 km/h
            },
            EngineMode::ToyotaGrYarisI3 => EngineSpec {
                // Toyota GR Yaris G16E-GTS 1.6L DOHC Inline-3 Turbo (1-2-3, 1.5x off-beat thrum!)
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 3,
                per_bank: 3, // True 3-into-1 collector -> single midpipe -> dual rear tips!
                single_midpipe: true,
                displacement_cc: 1618,
                bore_mm: 87.5,
                stroke_mm: 89.7,
                rod_ratio_lambda: 0.312,
                compression_ratio: 10.5,
                idle_rpm: 820.0,
                redline_rpm: 7200.0,
                inertia_factor: 38.0,
                displacement_scale: 1.03,
                rear_engine_pipe_scale: 0.84,
                primary_dia_mm: 40.0,
                main_pipe_dia_mm: 65.0,
                tip_dia_mm: 76.0,
                evo_deg: 134.0,
                evc_deg: 365.0,
                ivo_deg: 354.0,
                ivc_deg: 586.0,
                plenum_vol_norm: 4.8,
                intake_snorkel_len_m: 0.38,
                intake_plenum_hz: 205.0,
                intake_gain_scale: 1.28,
                vtec_rpm: None,
                limiter_hz: 16.0,
                curb_mass_kg: 1280.0,  // Toyota GR Yaris AWD
                peak_torque_nm: 390.0, // G16E-GTS 1.6T
                aero_cda: 0.69,
                v_top_mps: 69.0, // ~248 km/h
            },
            EngineMode::Inline4S2000 => EngineSpec {
                // Honda S2000 AP1 F20C 2.0L DOHC VTEC Inline-4 (1999–2003)
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 4,
                per_bank: 2,
                single_midpipe: true,
                displacement_cc: 1997,
                bore_mm: 87.0,
                stroke_mm: 84.0,
                rod_ratio_lambda: 0.275, // 42.0 / 153.0 mm
                compression_ratio: 11.1,
                idle_rpm: 900.0,
                redline_rpm: 9000.0,
                inertia_factor: 46.0,
                displacement_scale: 1.01,
                rear_engine_pipe_scale: 0.88,
                primary_dia_mm: 42.0,
                main_pipe_dia_mm: 54.0,
                tip_dia_mm: 60.0,
                evo_deg: 136.0,
                evc_deg: 365.0,
                ivo_deg: 355.0,
                ivc_deg: 586.0,
                plenum_vol_norm: 5.2,
                intake_snorkel_len_m: 0.36,
                intake_plenum_hz: 235.0,
                intake_gain_scale: 1.48,
                vtec_rpm: Some(6000.0),
                limiter_hz: 16.0,
                curb_mass_kg: 1275.0,  // Honda S2000 AP1
                peak_torque_nm: 218.0, // F20C high-revving NA
                aero_cda: 0.68,
                v_top_mps: 71.0, // ~256 km/h
            },
            EngineMode::VwTdiPdI4 => EngineSpec {
                // Volkswagen ARL 1.9L TDI Pumpe-Düse 8v Inline-4 Turbodiesel (Golf Mk4 GTI TDI 150)
                fuel_cycle: FuelCycle::Diesel,
                num_cylinders: 4,
                per_bank: 2, // 4-into-1 cast manifold -> VNT17 turbo -> single 55mm downpipe
                single_midpipe: true,
                displacement_cc: 1896,
                bore_mm: 79.5,
                stroke_mm: 95.5,
                rod_ratio_lambda: 0.332, // 47.75 / 144.0 mm long-stroke forged diesel rods
                compression_ratio: 19.0,
                idle_rpm: 830.0,
                redline_rpm: 4600.0,
                inertia_factor: 21.5, // Heavy dual-mass flywheel + 4-cyl diesel crank
                displacement_scale: 0.94,
                rear_engine_pipe_scale: 0.94,
                primary_dia_mm: 36.0,
                main_pipe_dia_mm: 55.0,
                tip_dia_mm: 62.0,
                evo_deg: 138.0,
                evc_deg: 362.0,
                ivo_deg: 358.0,
                ivc_deg: 582.0,
                plenum_vol_norm: 5.4,
                intake_snorkel_len_m: 0.46,
                intake_plenum_hz: 165.0,
                intake_gain_scale: 1.06,
                vtec_rpm: None,
                limiter_hz: 10.0,
                curb_mass_kg: 1360.0,  // VW Golf Mk4 1.9 TDI ARL
                peak_torque_nm: 320.0, // PD150
                aero_cda: 0.64,
                v_top_mps: 60.0, // ~216 km/h
            },
            EngineMode::SubaruEj257 => EngineSpec {
                // Subaru Impreza WRX STI EJ257 2.5L 180° Boxer-4 Turbo (GD/GR/VA)
                // Bank 0 (1,3) short path vs Bank 1 (2,4) long under-pan UEL crossover -> Subie Rumble!
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 4,
                per_bank: 2,
                single_midpipe: true,
                displacement_cc: 2457,
                bore_mm: 99.5,
                stroke_mm: 79.0,
                rod_ratio_lambda: 0.303, // 39.5 / 130.5 mm
                compression_ratio: 8.2,
                idle_rpm: 750.0,
                redline_rpm: 7000.0,
                inertia_factor: 31.0,
                displacement_scale: 1.07,
                rear_engine_pipe_scale: 1.04,
                primary_dia_mm: 41.0,
                main_pipe_dia_mm: 76.0, // 3.0-inch STI turbo-back single midpipe
                tip_dia_mm: 102.0,      // Iconic 4.0-inch STI / Tomei N1 cannon exit
                evo_deg: 136.0,
                evc_deg: 364.0,
                ivo_deg: 356.0,
                ivc_deg: 586.0,
                plenum_vol_norm: 6.2,
                intake_snorkel_len_m: 0.44,
                intake_plenum_hz: 165.0,
                intake_gain_scale: 1.12,
                vtec_rpm: None,
                limiter_hz: 15.0,
                curb_mass_kg: 1510.0,  // Subaru WRX STI AWD
                peak_torque_nm: 407.0, // EJ257 300 ft-lb
                aero_cda: 0.74,
                v_top_mps: 74.0, // ~266 km/h
            },
            EngineMode::AudiInline5 => EngineSpec {
                // Audi RS3 / TT RS EA855 2.5L TFSI Inline-5 Turbo (1-2-4-5-3, true 5-into-1!)
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 5,
                per_bank: 5, // All 5 runners feed ONE 5-into-1 collector -> authentic 2.5x warble!
                single_midpipe: true,
                displacement_cc: 2480,
                bore_mm: 82.5,
                stroke_mm: 92.8,
                rod_ratio_lambda: 0.322, // 46.4 / 144.0 mm
                compression_ratio: 10.0,
                idle_rpm: 750.0,
                redline_rpm: 7000.0,
                inertia_factor: 32.0,
                displacement_scale: 1.02,
                rear_engine_pipe_scale: 0.94,
                primary_dia_mm: 40.0,
                main_pipe_dia_mm: 72.0,
                tip_dia_mm: 76.0,
                evo_deg: 134.0,
                evc_deg: 366.0,
                ivo_deg: 354.0,
                ivc_deg: 588.0,
                plenum_vol_norm: 6.6,
                intake_snorkel_len_m: 0.42,
                intake_plenum_hz: 195.0,
                intake_gain_scale: 1.24,
                vtec_rpm: None,
                limiter_hz: 15.5,
                curb_mass_kg: 1565.0,  // Audi RS3 8V/8Y
                peak_torque_nm: 500.0, // EA855 2.5 TFSI
                aero_cda: 0.70,
                v_top_mps: 82.0, // ~295 km/h
            },
            EngineMode::EvenFire60 => EngineSpec {
                // Ford Cologne 2.9i 24v Cosworth BOB (1994–1998)
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 6,
                per_bank: 3,
                single_midpipe: false,
                displacement_cc: 2933,
                bore_mm: 93.0,
                stroke_mm: 72.0,
                rod_ratio_lambda: 0.276,
                compression_ratio: 9.7,
                idle_rpm: 750.0,
                redline_rpm: 6800.0,
                inertia_factor: 28.0,
                displacement_scale: 1.00,
                rear_engine_pipe_scale: 1.00,
                primary_dia_mm: 38.0,
                main_pipe_dia_mm: 52.0,
                tip_dia_mm: 55.0,
                evo_deg: 134.0,
                evc_deg: 367.0,
                ivo_deg: 353.0,
                ivc_deg: 589.0,
                plenum_vol_norm: 7.4,
                intake_snorkel_len_m: 0.48,
                intake_plenum_hz: 165.0,
                intake_gain_scale: 1.00,
                vtec_rpm: None,
                limiter_hz: 14.0,
                curb_mass_kg: 1490.0,  // Ford Scorpio / Sierra 2.9 Cosworth
                peak_torque_nm: 285.0, // BOB 24v Cosworth
                aero_cda: 0.70,
                v_top_mps: 65.0, // ~234 km/h (real Scorpio 2.9 24v Cosworth top speed!)
            },
            EngineMode::OddFire90 => EngineSpec {
                // Buick 231 3.8L Odd-Fire 90° V6 (1975–1977)
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 6,
                per_bank: 3,
                single_midpipe: false,
                displacement_cc: 3785,
                bore_mm: 96.5,
                stroke_mm: 86.4,
                rod_ratio_lambda: 0.285,
                compression_ratio: 8.5,
                idle_rpm: 700.0,
                redline_rpm: 5600.0,
                inertia_factor: 23.0,
                displacement_scale: 1.09,
                rear_engine_pipe_scale: 1.02,
                primary_dia_mm: 41.0,
                main_pipe_dia_mm: 54.0,
                tip_dia_mm: 57.0,
                evo_deg: 138.0,
                evc_deg: 365.0,
                ivo_deg: 355.0,
                ivc_deg: 582.0,
                plenum_vol_norm: 6.5,
                intake_snorkel_len_m: 0.56,
                intake_plenum_hz: 140.0,
                intake_gain_scale: 0.85,
                vtec_rpm: None,
                limiter_hz: 12.0,
                curb_mass_kg: 1680.0,  // 1970s Buick Century / Regal
                peak_torque_nm: 265.0, // 231 Odd-Fire V6
                aero_cda: 0.85,
                v_top_mps: 58.0, // ~209 km/h
            },
            EngineMode::NissanVq37Vhr => EngineSpec {
                // Nissan 370Z / Infiniti G37 VQ37VHR 3.7L 60° V6 (VVEL + Y-Pipe trombone formant!)
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 6,
                per_bank: 3,
                single_midpipe: true, // Factory 370Z Y-pipe -> high-velocity single midpipe -> dual rear!
                displacement_cc: 3696,
                bore_mm: 95.5,
                stroke_mm: 86.0,
                rod_ratio_lambda: 0.281, // 43.0 / 153.2 mm
                compression_ratio: 11.0,
                idle_rpm: 650.0,
                redline_rpm: 7500.0,
                inertia_factor: 32.5,
                displacement_scale: 1.08,
                rear_engine_pipe_scale: 0.84, // Compact 370Z short wheelbase -> lively brassy formants!
                primary_dia_mm: 40.5,
                main_pipe_dia_mm: 58.0, // High-velocity single Y-pipe merge creates the brassy VQ trumpet!
                tip_dia_mm: 63.5,
                evo_deg: 130.0,
                evc_deg: 370.0,
                ivo_deg: 350.0,
                ivc_deg: 596.0,
                plenum_vol_norm: 7.4,
                intake_snorkel_len_m: 0.40,
                intake_plenum_hz: 215.0,
                intake_gain_scale: 1.38,
                vtec_rpm: None,
                limiter_hz: 15.5,
                curb_mass_kg: 1500.0,  // Nissan 370Z Nismo
                peak_torque_nm: 374.0, // VQ37VHR
                aero_cda: 0.65,
                v_top_mps: 78.0, // ~281 km/h
            },
            EngineMode::Inline6B58 => EngineSpec {
                // BMW B58B30 3.0L DOHC Inline-6 Twin-Scroll Turbo (M340i / GR Supra)
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 6,
                per_bank: 3, // Twin-Scroll 3+3 divided manifold (Cyls 1-2-3 & 4-5-6) -> single 76mm downpipe
                single_midpipe: true,
                displacement_cc: 2998,
                bore_mm: 82.0,
                stroke_mm: 94.6,
                rod_ratio_lambda: 0.320, // 47.3 / 148.0 mm (long-stroke inline-6 torque)
                compression_ratio: 11.0,
                idle_rpm: 680.0,
                redline_rpm: 7000.0,
                inertia_factor: 27.5,
                displacement_scale: 1.02,
                rear_engine_pipe_scale: 0.98,
                primary_dia_mm: 40.0,
                main_pipe_dia_mm: 72.0, // Single 3-inch B58 downpipe/midpipe
                tip_dia_mm: 70.0,
                // Valvetronic + Double-VANOS turbo cam (low overlap to prevent blow-through)
                evo_deg: 136.0,
                evc_deg: 364.0,
                ivo_deg: 356.0,
                ivc_deg: 588.0,
                plenum_vol_norm: 7.2,
                intake_snorkel_len_m: 0.44,
                intake_plenum_hz: 185.0,
                intake_gain_scale: 1.15,
                vtec_rpm: None,
                limiter_hz: 14.5,
                curb_mass_kg: 1620.0,  // BMW M340i / GR Supra
                peak_torque_nm: 500.0, // B58B30
                aero_cda: 0.64,
                v_top_mps: 82.0, // ~295 km/h
            },
            EngineMode::BmwM57I6 => EngineSpec {
                // BMW M57D30TÜ2 3.0L DOHC 24v Common-Rail Inline-6 Turbodiesel (E39/E46/E60/E90 330d/530d)
                fuel_cycle: FuelCycle::Diesel,
                num_cylinders: 6,
                per_bank: 3, // 3+3 cast manifold -> single Garrett VGT turbo -> single 65mm downpipe/midpipe
                single_midpipe: true,
                displacement_cc: 2993,
                bore_mm: 84.0,
                stroke_mm: 90.0,
                rod_ratio_lambda: 0.304, // 45.0 / 148.0 mm forged steel fracture-split conrods
                compression_ratio: 17.0,
                idle_rpm: 700.0,
                redline_rpm: 4800.0,
                inertia_factor: 18.5, // Heavier diesel forged crank & dual-mass flywheel
                displacement_scale: 1.05,
                rear_engine_pipe_scale: 1.02,
                primary_dia_mm: 38.0,
                main_pipe_dia_mm: 65.0,
                tip_dia_mm: 68.0,
                // Low-overlap diesel camshaft (prevents piston-to-valve clash at 17:1 CR)
                evo_deg: 138.0,
                evc_deg: 362.0,
                ivo_deg: 358.0,
                ivc_deg: 584.0,
                plenum_vol_norm: 7.6,
                intake_snorkel_len_m: 0.50,
                intake_plenum_hz: 155.0,
                intake_gain_scale: 1.08,
                vtec_rpm: None,
                limiter_hz: 10.0,
                curb_mass_kg: 1650.0,  // BMW E90/E60 330d/530d
                peak_torque_nm: 520.0, // M57D30TÜ2
                aero_cda: 0.65,
                v_top_mps: 74.0, // ~266 km/h
            },
            EngineMode::Cummins6btI6 => EngineSpec {
                // Cummins 6BT 5.9L 12-Valve Mechanical Direct-Injection Inline-6 Turbodiesel (Bosch P7100 + Holset HX35)
                fuel_cycle: FuelCycle::Diesel,
                num_cylinders: 6,
                per_bank: 3, // Divided 3+3 cast manifold -> Holset HX35 -> single 4-inch exhaust!
                single_midpipe: true,
                displacement_cc: 5883,
                bore_mm: 102.0,
                stroke_mm: 120.0,
                rod_ratio_lambda: 0.312, // 60.0 / 192.0 mm massive forged I-beam rods
                compression_ratio: 17.5,
                idle_rpm: 740.0,
                redline_rpm: 3200.0,
                inertia_factor: 12.2, // Heavy cast-iron 5.9L rotating assembly & flywheel
                displacement_scale: 1.24,
                rear_engine_pipe_scale: 1.14,
                primary_dia_mm: 46.0,
                main_pipe_dia_mm: 101.6, // Iconic 4-inch straight/sport Cummins pipe
                tip_dia_mm: 114.0,
                evo_deg: 136.0,
                evc_deg: 364.0,
                ivo_deg: 356.0,
                ivc_deg: 584.0,
                plenum_vol_norm: 9.2,
                intake_snorkel_len_m: 0.56,
                intake_plenum_hz: 128.0,
                intake_gain_scale: 1.12,
                vtec_rpm: None,
                limiter_hz: 9.0,
                curb_mass_kg: 3150.0,  // Dodge Ram 2500 HD 12-Valve
                peak_torque_nm: 600.0, // 6BT P7100
                aero_cda: 1.35,
                v_top_mps: 52.0, // ~187 km/h
            },
            EngineMode::Boxer6 => EngineSpec {
                // Porsche 997.1 GT3 3.6L Mezger M97/76
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 6,
                per_bank: 3,
                single_midpipe: false,
                displacement_cc: 3600,
                bore_mm: 100.0,
                stroke_mm: 76.4,
                rod_ratio_lambda: 0.294,
                compression_ratio: 12.0,
                idle_rpm: 820.0,
                redline_rpm: 8400.0,
                inertia_factor: 38.0,
                displacement_scale: 1.07,
                rear_engine_pipe_scale: 0.48,
                primary_dia_mm: 42.0,
                main_pipe_dia_mm: 56.0,
                tip_dia_mm: 60.0,
                evo_deg: 128.0,
                evc_deg: 372.0,
                ivo_deg: 348.0,
                ivc_deg: 598.0,
                plenum_vol_norm: 7.0,
                intake_snorkel_len_m: 0.38,
                intake_plenum_hz: 225.0,
                intake_gain_scale: 1.32,
                vtec_rpm: None,
                limiter_hz: 16.5,
                curb_mass_kg: 1395.0,  // Porsche 997.1 GT3
                peak_torque_nm: 405.0, // Mezger 3.6
                aero_cda: 0.62,
                v_top_mps: 87.5, // ~315 km/h
            },
            EngineMode::CrossPlaneV8 => EngineSpec {
                // Chevrolet LS3 6.2L Cross-Plane 90° V8 (Corvette C6 / Camaro SS)
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 8,
                per_bank: 4,
                single_midpipe: false,
                displacement_cc: 6162,
                bore_mm: 103.25,
                stroke_mm: 92.0,
                rod_ratio_lambda: 0.297,
                compression_ratio: 10.7,
                idle_rpm: 650.0,
                redline_rpm: 6600.0,
                inertia_factor: 21.5,
                displacement_scale: 1.18,
                rear_engine_pipe_scale: 1.06,
                primary_dia_mm: 44.5,
                main_pipe_dia_mm: 63.5,
                tip_dia_mm: 70.0,
                evo_deg: 132.0,
                evc_deg: 368.0,
                ivo_deg: 352.0,
                ivc_deg: 594.0,
                plenum_vol_norm: 8.5,
                intake_snorkel_len_m: 0.58,
                intake_plenum_hz: 122.0,
                intake_gain_scale: 0.95,
                vtec_rpm: None,
                limiter_hz: 13.5,
                curb_mass_kg: 1470.0,  // Chevrolet Corvette C6 LS3
                peak_torque_nm: 575.0, // LS3 6.2L
                aero_cda: 0.58,
                v_top_mps: 86.0, // ~310 km/h
            },
            EngineMode::BmwS65V8 => EngineSpec {
                // BMW E92 M3 S65B40 4.0L 90° Cross-Plane 8-ITB V8 (2007–2013)
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 8,
                per_bank: 4,
                single_midpipe: false,
                displacement_cc: 3999,
                bore_mm: 92.0,
                stroke_mm: 75.2,
                rod_ratio_lambda: 0.267,
                compression_ratio: 12.0,
                idle_rpm: 780.0,
                redline_rpm: 8400.0,
                inertia_factor: 41.5, // Lightweight S65 flywheel + 8-ITB razor-sharp blip snap!
                displacement_scale: 1.03,
                rear_engine_pipe_scale: 0.94,
                primary_dia_mm: 44.0,
                main_pipe_dia_mm: 60.0,
                tip_dia_mm: 63.5,
                evo_deg: 125.0,
                evc_deg: 375.0,
                ivo_deg: 345.0,
                ivc_deg: 600.0,
                plenum_vol_norm: 6.4,
                intake_snorkel_len_m: 0.30,
                intake_plenum_hz: 265.0, // Iconic E92 M3 carbon plenum induction roar
                intake_gain_scale: 1.98,
                vtec_rpm: None,
                limiter_hz: 16.5,
                curb_mass_kg: 1615.0,  // BMW E92 M3
                peak_torque_nm: 400.0, // S65B40
                aero_cda: 0.67,
                v_top_mps: 79.5, // ~286 km/h (real E92 M3 6MT gearing!)
            },
            EngineMode::AmgM177V8 => EngineSpec {
                // Mercedes-AMG M177 4.0L Hot-V Biturbo Cross-Plane V8 (C63 S / AMG GT)
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 8,
                per_bank: 4,
                single_midpipe: false,
                displacement_cc: 3982,
                bore_mm: 83.0,
                stroke_mm: 92.0,
                rod_ratio_lambda: 0.313, // 46.0 / 147.0 mm (long-stroke thunderous AMG torque)
                compression_ratio: 10.5,
                idle_rpm: 650.0,
                redline_rpm: 7000.0,
                inertia_factor: 25.0,
                displacement_scale: 1.04,
                rear_engine_pipe_scale: 1.02,
                primary_dia_mm: 42.0,
                main_pipe_dia_mm: 65.0,
                tip_dia_mm: 72.0,
                evo_deg: 134.0,
                evc_deg: 365.0,
                ivo_deg: 355.0,
                ivc_deg: 590.0,
                plenum_vol_norm: 7.8,
                intake_snorkel_len_m: 0.46,
                intake_plenum_hz: 155.0,
                intake_gain_scale: 1.15,
                vtec_rpm: None,
                limiter_hz: 14.5,
                curb_mass_kg: 1710.0,  // Mercedes-AMG C63 S
                peak_torque_nm: 700.0, // M177 Hot-V Biturbo
                aero_cda: 0.68,
                v_top_mps: 87.0, // ~313 km/h
            },
            EngineMode::FlatPlaneV8 => EngineSpec {
                // Ferrari 458 Italia 4.5L F136 FB Flat-Plane 90° V8
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 8,
                per_bank: 4,
                single_midpipe: false,
                displacement_cc: 4497,
                bore_mm: 94.0,
                stroke_mm: 81.0,
                rod_ratio_lambda: 0.296,
                compression_ratio: 12.5,
                idle_rpm: 850.0,
                redline_rpm: 9000.0,
                inertia_factor: 37.5,
                displacement_scale: 1.05,
                rear_engine_pipe_scale: 0.54,
                primary_dia_mm: 42.0,
                main_pipe_dia_mm: 58.0,
                tip_dia_mm: 60.0,
                evo_deg: 126.0,
                evc_deg: 373.0,
                ivo_deg: 347.0,
                ivc_deg: 600.0,
                plenum_vol_norm: 8.0,
                intake_snorkel_len_m: 0.34,
                intake_plenum_hz: 245.0,
                intake_gain_scale: 1.25,
                vtec_rpm: None,
                limiter_hz: 17.5,
                curb_mass_kg: 1485.0,  // Ferrari 458 Italia
                peak_torque_nm: 540.0, // F136 FB
                aero_cda: 0.64,
                v_top_mps: 91.0, // ~328 km/h
            },
            EngineMode::ScaniaDc16V8 => EngineSpec {
                // Scania DC16 16.4L 90° Cross-Plane Heavy-Duty Turbodiesel V8 (R580 / R730 / 770S)
                // Real Scania V8 exhaust: UEL cross-bank 4+4 -> SINGLE rear VGT turbo -> 5" open pipe!
                fuel_cycle: FuelCycle::Diesel,
                num_cylinders: 8,
                per_bank: 4,
                single_midpipe: true,
                displacement_cc: 16353,
                bore_mm: 130.0,
                stroke_mm: 154.0,
                rod_ratio_lambda: 0.302, // 77.0 / 255.0 mm forged I-section heavy diesel conrods
                compression_ratio: 16.7,
                idle_rpm: 550.0,
                redline_rpm: 2300.0,
                inertia_factor: 7.2, // Massive 16.4L commercial truck flywheel & rotating mass
                displacement_scale: 1.48,
                rear_engine_pipe_scale: 1.38, // Long commercial truck chassis & vertical stack routing
                primary_dia_mm: 58.0,
                main_pipe_dia_mm: 114.0, // 4.5-inch heavy truck exhaust pipe
                tip_dia_mm: 127.0,       // 5.0-inch chrome exhaust stack
                evo_deg: 140.0,
                evc_deg: 362.0,
                ivo_deg: 358.0,
                ivc_deg: 580.0,
                plenum_vol_norm: 9.2,
                intake_snorkel_len_m: 0.78, // Long cab-rear truck air-cleaner snorkel
                intake_plenum_hz: 88.0,
                intake_gain_scale: 1.18,
                vtec_rpm: None,
                limiter_hz: 8.0,
                curb_mass_kg: 24_000.0, // Loaded Scania 730S heavy semi-truck rig!
                peak_torque_nm: 3500.0, // DC16 730S V8 massive 3,500 Nm torque!
                aero_cda: 5.80,         // Commercial semi-truck cab + trailer frontal drag
                v_top_mps: 34.0,        // ~122 km/h @ 2300 RPM
            },
            EngineMode::Detroit8v71 => EngineSpec {
                // Detroit Diesel Series 71 8V71N 9.3L 63.5° V8 2-Stroke Roots-Blown Uniflow Diesel
                // Fires 8 times per crank revolution (`63.5°/26.5°` paired odd-fire -> iconic "Screaming Jimmy"!)
                fuel_cycle: FuelCycle::TwoStrokeDiesel,
                num_cylinders: 8,
                per_bank: 4,
                single_midpipe: false, // Classic twin 4" vertical chrome truck stacks!
                displacement_cc: 9308, // 8 × 71 cu in (568 cu in)
                bore_mm: 107.95,       // 4.25 in
                stroke_mm: 127.0,      // 5.00 in
                rod_ratio_lambda: 0.249,
                compression_ratio: 18.7,
                idle_rpm: 600.0,
                redline_rpm: 2300.0,
                inertia_factor: 8.6, // Heavy cast-iron commercial diesel flywheel
                displacement_scale: 1.34,
                rear_engine_pipe_scale: 1.04,
                primary_dia_mm: 54.0,
                main_pipe_dia_mm: 102.0, // Dual 4-inch straight pipes
                tip_dia_mm: 102.0,       // Dual 4-inch vertical stacks
                // Uniflow 2-stroke port/valve timing mapped 360° -> 720° (4 poppet exhaust valves + liner ports)
                evo_deg: 118.0,
                evc_deg: 374.0,
                ivo_deg: 318.0,
                ivc_deg: 540.0,
                plenum_vol_norm: 8.8, // Roots blower airbox gallery
                intake_snorkel_len_m: 0.56,
                intake_plenum_hz: 118.0,
                intake_gain_scale: 1.24,
                vtec_rpm: None,
                limiter_hz: 10.0,
                curb_mass_kg: 22_000.0, // Classic Kenworth / Peterbilt cabover rig
                peak_torque_nm: 1250.0, // ~318 hp @ 2100 RPM Screaming 8V71N
                aero_cda: 5.90,
                v_top_mps: 32.5, // ~117 km/h @ 2300 RPM
            },
            EngineMode::LexusLfaV10 => EngineSpec {
                // Lexus LFA 1LR-GUE 4.8L 72° V10 (Yamaha-tuned 10-ITB, 5-into-1 per bank, 9000 RPM!)
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 10,
                per_bank: 5,
                single_midpipe: false,
                displacement_cc: 4805,
                bore_mm: 88.0,
                stroke_mm: 79.0,
                rod_ratio_lambda: 0.286, // 39.5 / 138.0 mm titanium conrods
                compression_ratio: 12.0,
                idle_rpm: 800.0,
                redline_rpm: 9000.0,
                inertia_factor: 45.0, // Legendary 0.6s idle-to-9000-RPM lightweight F1 rotating assembly!
                displacement_scale: 0.99,
                rear_engine_pipe_scale: 0.86,
                primary_dia_mm: 41.0,
                main_pipe_dia_mm: 62.0,
                tip_dia_mm: 65.0,
                evo_deg: 126.0,
                evc_deg: 374.0,
                ivo_deg: 346.0,
                ivc_deg: 602.0,
                plenum_vol_norm: 8.2,
                intake_snorkel_len_m: 0.30,
                intake_plenum_hz: 295.0,
                intake_gain_scale: 1.65, // 10 individual throttle bodies + Yamaha sound-channel ribs!
                vtec_rpm: None,
                limiter_hz: 18.0,
                curb_mass_kg: 1480.0,  // Lexus LFA carbon-fiber monocoque
                peak_torque_nm: 480.0, // 1LR-GUE 4.8L V10
                aero_cda: 0.63,
                v_top_mps: 90.5, // ~326 km/h @ 9000 RPM
            },
            EngineMode::FerrariV12 => EngineSpec {
                // Ferrari 812 Superfast / F12 F140 6.5L 65° V12 (6-into-1 per bank, 8900 RPM!)
                fuel_cycle: FuelCycle::Petrol,
                num_cylinders: 12,
                per_bank: 6,
                single_midpipe: false,
                displacement_cc: 6496,
                bore_mm: 94.0,
                stroke_mm: 78.0,
                rod_ratio_lambda: 0.278, // 39.0 / 140.5 mm titanium conrods
                compression_ratio: 13.6,
                idle_rpm: 800.0,
                redline_rpm: 8900.0,
                inertia_factor: 38.0,
                displacement_scale: 1.03,
                rear_engine_pipe_scale: 0.92,
                primary_dia_mm: 42.0,
                main_pipe_dia_mm: 65.0,
                tip_dia_mm: 68.0,
                evo_deg: 125.0,
                evc_deg: 375.0,
                ivo_deg: 345.0,
                ivc_deg: 602.0,
                plenum_vol_norm: 9.6,
                intake_snorkel_len_m: 0.34,
                intake_plenum_hz: 265.0,
                intake_gain_scale: 1.45,
                vtec_rpm: None,
                limiter_hz: 18.5,
                curb_mass_kg: 1630.0,  // Ferrari 812 Superfast / F12
                peak_torque_nm: 718.0, // F140 GA 6.5L V12
                aero_cda: 0.66,
                v_top_mps: 95.0, // ~342 km/h @ 8900 RPM
            },
            EngineMode::Custom => EngineSpec {
                // Fallback default spec when queried statically without CustomEngineConfig (4-Rotor 26B)
                fuel_cycle: FuelCycle::Rotary,
                num_cylinders: 4,
                per_bank: 2,
                single_midpipe: true,
                displacement_cc: 2616,
                bore_mm: 80.0,
                stroke_mm: 80.0,
                rod_ratio_lambda: 0.268,
                compression_ratio: 10.0,
                idle_rpm: 1550.0,
                redline_rpm: 9500.0,
                inertia_factor: 65.0,
                displacement_scale: 1.11,
                rear_engine_pipe_scale: 0.54,
                primary_dia_mm: 46.0,
                main_pipe_dia_mm: 64.0,
                tip_dia_mm: 72.0,
                evo_deg: 109.0,
                evc_deg: 415.0,
                ivo_deg: 323.0,
                ivc_deg: 597.0,
                plenum_vol_norm: 5.1,
                intake_snorkel_len_m: 0.36,
                intake_plenum_hz: 245.0,
                intake_gain_scale: 1.42,
                vtec_rpm: None,
                limiter_hz: 18.5,
                curb_mass_kg: 830.0,
                peak_torque_nm: 353.0,
                aero_cda: 0.66,
                v_top_mps: 86.0,
            },
        }
    }

    #[inline]
    pub const fn diesel_injection(self) -> DieselInjection {
        match self {
            EngineMode::VwTdiPdI4 | EngineMode::Detroit8v71 => DieselInjection::UnitInjectorPd,
            EngineMode::Cummins6btI6 => DieselInjection::MechanicalDi,
            // BMW M57D30 (Bosch CR), Scania DC16 XPI (high-pressure CR w/ pilot), Custom V12 TDI
            _ => DieselInjection::CommonRailPilot,
        }
    }

    #[inline]
    pub const fn default_gearbox(self) -> GearboxType {
        match self {
            EngineMode::AudiInline5
            | EngineMode::BmwS65V8
            | EngineMode::AmgM177V8
            | EngineMode::FlatPlaneV8
            | EngineMode::LexusLfaV10
            | EngineMode::FerrariV12 => GearboxType::Dct,
            EngineMode::OddFire90
            | EngineMode::Inline6B58
            | EngineMode::BmwM57I6
            | EngineMode::ScaniaDc16V8 => GearboxType::Auto,
            EngineMode::Gp250TwoStroke
            | EngineMode::DucatiLTwin
            | EngineMode::Mazda13bRotary
            | EngineMode::ToyotaGrYarisI3
            | EngineMode::Inline4S2000
            | EngineMode::VwTdiPdI4
            | EngineMode::SubaruEj257
            | EngineMode::EvenFire60
            | EngineMode::NissanVq37Vhr
            | EngineMode::Cummins6btI6
            | EngineMode::Boxer6
            | EngineMode::CrossPlaneV8
            | EngineMode::Detroit8v71
            | EngineMode::Custom => GearboxType::Manual,
        }
    }

    #[inline]
    pub const fn default_induction(self) -> InductionType {
        match self {
            EngineMode::ToyotaGrYarisI3
            | EngineMode::VwTdiPdI4
            | EngineMode::SubaruEj257
            | EngineMode::AudiInline5
            | EngineMode::Inline6B58
            | EngineMode::BmwM57I6
            | EngineMode::Cummins6btI6
            | EngineMode::ScaniaDc16V8 => InductionType::SingleTurbo,
            EngineMode::Mazda13bRotary | EngineMode::AmgM177V8 => InductionType::TwinTurbo,
            EngineMode::Detroit8v71 => InductionType::Supercharger,
            _ => InductionType::NaturallyAspirated,
        }
    }

    #[inline]
    pub const fn default_intake(self) -> IntakeType {
        match self {
            EngineMode::BmwS65V8
            | EngineMode::Boxer6
            | EngineMode::FlatPlaneV8
            | EngineMode::LexusLfaV10
            | EngineMode::FerrariV12
            | EngineMode::DucatiLTwin => IntakeType::ItbCarbonPlenum,
            EngineMode::Gp250TwoStroke
            | EngineMode::Mazda13bRotary
            | EngineMode::Inline4S2000
            | EngineMode::EvenFire60
            | EngineMode::NissanVq37Vhr => IntakeType::ConeFilter,
            _ => IntakeType::StockAirbox,
        }
    }

    #[inline]
    pub const fn short_label(self) -> &'static str {
        match self {
            EngineMode::Gp250TwoStroke => "Suzuki VJ22A V2 2T",
            EngineMode::DucatiLTwin => "Ducati Superquadro V2",
            EngineMode::Mazda13bRotary => "Mazda 13B-REW 2R",
            EngineMode::ToyotaGrYarisI3 => "Toyota G16E-GTS I3",
            EngineMode::Inline4S2000 => "Honda F20C I4",
            EngineMode::VwTdiPdI4 => "VW ARL 1.9 TDI I4d",
            EngineMode::SubaruEj257 => "Subaru EJ257 F4",
            EngineMode::AudiInline5 => "Audi EA855 I5",
            EngineMode::EvenFire60 => "Ford Cosworth BOB V6",
            EngineMode::OddFire90 => "Buick 231 Odd V6",
            EngineMode::NissanVq37Vhr => "Nissan VQ37VHR V6",
            EngineMode::Inline6B58 => "BMW B58B30 I6",
            EngineMode::BmwM57I6 => "BMW M57D30 I6d",
            EngineMode::Cummins6btI6 => "Cummins 6BT 5.9 I6d",
            EngineMode::Boxer6 => "Porsche M97/76 F6",
            EngineMode::CrossPlaneV8 => "GM LS3 V8",
            EngineMode::BmwS65V8 => "BMW S65B40 V8",
            EngineMode::AmgM177V8 => "AMG M177 V8",
            EngineMode::FlatPlaneV8 => "Ferrari F136 V8",
            EngineMode::ScaniaDc16V8 => "Scania DC16 V8d",
            EngineMode::Detroit8v71 => "Detroit 8V71 2T V8d",
            EngineMode::LexusLfaV10 => "Lexus 1LR-GUE V10",
            EngineMode::FerrariV12 => "Ferrari F140 V12",
            EngineMode::Custom => "Custom Sandbox",
        }
    }

    #[inline]
    pub const fn description_line(self) -> &'static str {
        match self {
            EngineMode::Gp250TwoStroke => {
                "VJ22A 249cc V-Twin 2-Stroke | Exp. Chamber | 180°/360° | 12500 RPM"
            }
            EngineMode::DucatiLTwin => {
                "Superquadro 1198cc 90° L-Twin | 12.5:1 | 270°/450° | 10750 RPM"
            }
            EngineMode::Mazda13bRotary => {
                "13B-REW 1308cc 2-Rotor Wankel | 9.0:1 | 180°/360° | 8500 RPM"
            }
            EngineMode::ToyotaGrYarisI3 => {
                "G16E-GTS 1618cc I3 Turbo | 10.5:1 | 1-2-3 (240°) | 7200 RPM"
            }
            EngineMode::Inline4S2000 => "F20C 1997cc I4 VTEC | 11.1:1 | 1-3-4-2 | 9000 RPM",
            EngineMode::VwTdiPdI4 => {
                "ARL 1896cc I4 Pumpe-Düse Diesel | 19.0:1 | 1-3-4-2 | 4600 RPM"
            }
            EngineMode::SubaruEj257 => {
                "EJ257 2457cc Boxer-4 UEL Turbo | 8.2:1 | 1-3-2-4 | 7000 RPM"
            }
            EngineMode::AudiInline5 => {
                "EA855 2480cc I5 5-into-1 Turbo | 10.0:1 | 1-2-4-5-3 | 7000 RPM"
            }
            EngineMode::EvenFire60 => "Cosworth BOB 2933cc 60° V6 | 9.7:1 | 1-4-2-5-3-6 | 6800 RPM",
            EngineMode::OddFire90 => "Buick 231 3785cc 90° Odd V6 | 8.5:1 | 90°/150° | 5600 RPM",
            EngineMode::NissanVq37Vhr => {
                "VQ37VHR 3696cc 60° V6 Y-Pipe | 11.0:1 | 1-2-3-4-5-6 | 7500 RPM"
            }
            EngineMode::Inline6B58 => "B58B30 2998cc I6 Turbo | 11.0:1 | 1-5-3-6-2-4 | 7000 RPM",
            EngineMode::BmwM57I6 => {
                "M57D30 2993cc I6 Common-Rail Diesel | 17.0:1 | 1-5-3-6-2-4 | 4800 RPM"
            }
            EngineMode::Cummins6btI6 => {
                "6BT 5883cc I6 12v Mechanical Diesel | 17.5:1 | 1-5-3-6-2-4 | 3200 RPM"
            }
            EngineMode::Boxer6 => "M97/76 Mezger 3600cc Flat-6 | 12.0:1 | 1-6-2-4-3-5 | 8400 RPM",
            EngineMode::CrossPlaneV8 => "LS3 6162cc Cross-V8 | 10.7:1 | 1-8-7-2-6-5-4-3 | 6600 RPM",
            EngineMode::BmwS65V8 => "S65B40 3999cc 8-ITB V8 | 12.0:1 | 1-5-4-8-7-2-6-3 | 8400 RPM",
            EngineMode::AmgM177V8 => {
                "M177 3982cc Hot-V Biturbo | 10.5:1 | 1-5-4-2-6-3-7-8 | 7000 RPM"
            }
            EngineMode::FlatPlaneV8 => "F136 4497cc Flat-V8 | 12.5:1 | 1-5-3-7-4-8-2-6 | 9000 RPM",
            EngineMode::ScaniaDc16V8 => {
                "DC16 16353cc V8 Diesel | 16.7:1 | 1-5-4-2-6-3-7-8 | 2300 RPM"
            }
            EngineMode::Detroit8v71 => {
                "8V71 9308cc 63.5° 2-Stroke Roots V8 Diesel | 18.7:1 | 8x/rev | 2300 RPM"
            }
            EngineMode::LexusLfaV10 => {
                "1LR-GUE 4805cc 72° 10-ITB V10 | 12.0:1 | 1-6-5-10-2-7-3-8-4-9 | 9000 RPM"
            }
            EngineMode::FerrariV12 => {
                "F140 6496cc 65° V12 | 13.6:1 | 1-7-5-11-3-9-6-12-2-8-4-10 | 8900 RPM"
            }
            EngineMode::Custom => {
                "Custom EngineSpec Sandbox — Live 0D Thermodynamics & 1D Waveguide"
            }
        }
    }

    #[inline]
    pub const fn bank_cylinder_slots(self) -> [Option<(usize, f64)>; MAX_CYLINDERS] {
        // Bank 0 = slots 0..6, Bank 1 = slots 6..12
        match self {
            EngineMode::Gp250TwoStroke => [
                // 250cc 90° V-Twin 2-Stroke: Cyl 1 @ 0°, Cyl 2 @ 180° (fires every 360° crank rev!)
                Some((1, 0.0)),
                None,
                None,
                None,
                None,
                None,
                Some((2, 180.0)),
                None,
                None,
                None,
                None,
                None,
            ],
            EngineMode::DucatiLTwin => [
                // Ducati 90° Odd-Fire L-Twin: Cyl 1 @ 0°, Cyl 2 @ 270° (270° / 450° firing spacing!)
                Some((1, 0.0)),
                None,
                None,
                None,
                None,
                None,
                Some((2, 270.0)),
                None,
                None,
                None,
                None,
                None,
            ],
            EngineMode::Mazda13bRotary => [
                // 2-Rotor 13B-REW: Rotor 1 @ 0°, Rotor 2 @ 180° (per 360° e-shaft revolution!)
                Some((1, 0.0)),
                None,
                None,
                None,
                None,
                None,
                Some((2, 180.0)),
                None,
                None,
                None,
                None,
                None,
            ],
            EngineMode::ToyotaGrYarisI3 => [
                // Authentic Toyota G16E-GTS Inline-3 1-2-3 (240° even spacing -> 3-into-1 collector!)
                Some((1, 0.0)),
                Some((2, 240.0)),
                Some((3, 480.0)),
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                None,
            ],
            EngineMode::Inline4S2000 | EngineMode::VwTdiPdI4 => [
                // 1-3-4-2 Inline-4: Outer pair (1,4) @ 0°/360° | Inner pair (3,2) @ 180°/540°
                Some((1, 0.0)),
                Some((4, 360.0)),
                None,
                None,
                None,
                None,
                Some((3, 180.0)),
                Some((2, 540.0)),
                None,
                None,
                None,
                None,
            ],
            EngineMode::SubaruEj257 => [
                // Authentic Subaru Boxer-4 1-3-2-4:
                // Right Bank (1,3): 0° & 180° (short path to turbo!)
                // Left Bank  (2,4): 360° & 540° (long under-pan UEL crossover -> Subie Rumble!)
                Some((1, 0.0)),
                Some((3, 180.0)),
                None,
                None,
                None,
                None,
                Some((2, 360.0)),
                Some((4, 540.0)),
                None,
                None,
                None,
                None,
            ],
            EngineMode::AudiInline5 => [
                // Authentic Audi 2.5 TFSI Inline-5 1-2-4-5-3 (144° even spacing -> 5-into-1 collector!)
                Some((1, 0.0)),
                Some((2, 144.0)),
                Some((4, 288.0)),
                Some((5, 432.0)),
                Some((3, 576.0)),
                None,
                None,
                None,
                None,
                None,
                None,
                None,
            ],
            EngineMode::EvenFire60 => [
                Some((1, 0.0)),
                Some((2, 240.0)),
                Some((3, 480.0)),
                None,
                None,
                None,
                Some((4, 120.0)),
                Some((5, 360.0)),
                Some((6, 600.0)),
                None,
                None,
                None,
            ],
            EngineMode::OddFire90 => [
                Some((1, 0.0)),
                Some((2, 240.0)),
                Some((3, 480.0)),
                None,
                None,
                None,
                Some((4, 90.0)),
                Some((5, 330.0)),
                Some((6, 570.0)),
                None,
                None,
                None,
            ],
            EngineMode::NissanVq37Vhr => [
                // Authentic Nissan VQ37VHR 1-2-3-4-5-6 (Bank 0: 1,3,5 | Bank 1: 2,4,6 -> Y-Pipe!)
                Some((1, 0.0)),
                Some((3, 240.0)),
                Some((5, 480.0)),
                None,
                None,
                None,
                Some((2, 120.0)),
                Some((4, 360.0)),
                Some((6, 600.0)),
                None,
                None,
                None,
            ],
            EngineMode::Inline6B58 | EngineMode::BmwM57I6 | EngineMode::Cummins6btI6 => [
                // Authentic Inline-6 3+3 divided manifold (1-5-3-6-2-4)
                Some((1, 0.0)),
                Some((3, 240.0)),
                Some((2, 480.0)),
                None,
                None,
                None,
                Some((5, 120.0)),
                Some((6, 360.0)),
                Some((4, 600.0)),
                None,
                None,
                None,
            ],
            EngineMode::Boxer6 => [
                Some((1, 0.0)),
                Some((2, 240.0)),
                Some((3, 480.0)),
                None,
                None,
                None,
                Some((6, 120.0)),
                Some((4, 360.0)),
                Some((5, 600.0)),
                None,
                None,
                None,
            ],
            EngineMode::CrossPlaneV8 => [
                Some((8, 90.0)),
                Some((2, 270.0)),
                Some((6, 360.0)),
                Some((4, 540.0)),
                None,
                None,
                Some((1, 0.0)),
                Some((7, 180.0)),
                Some((5, 450.0)),
                Some((3, 630.0)),
                None,
                None,
            ],
            EngineMode::BmwS65V8 => [
                Some((1, 0.0)),
                Some((4, 180.0)),
                Some((2, 450.0)),
                Some((3, 630.0)),
                None,
                None,
                Some((5, 90.0)),
                Some((8, 270.0)),
                Some((7, 360.0)),
                Some((6, 540.0)),
                None,
                None,
            ],
            EngineMode::AmgM177V8 | EngineMode::ScaniaDc16V8 => [
                // Authentic AMG M177 & Scania DC16 V8 firing order: 1-5-4-2-6-3-7-8
                Some((1, 0.0)),
                Some((4, 180.0)),
                Some((2, 270.0)),
                Some((3, 450.0)),
                None,
                None,
                Some((5, 90.0)),
                Some((6, 360.0)),
                Some((7, 540.0)),
                Some((8, 630.0)),
                None,
                None,
            ],
            EngineMode::Detroit8v71 => [
                // Authentic Detroit Diesel 8V71 63.5° V-angle, 90° shared-pin 2-stroke crank (360° cycle):
                // Bank 0 (1L, 3L, 4L, 2L) @ 0°, 90°, 180°, 270°
                // Bank 1 (1R, 3R, 4R, 2R) @ 63.5°, 153.5°, 243.5°, 333.5° -> iconic 63.5°/26.5° 8x buzzsaw!
                Some((1, 0.0)),
                Some((3, 90.0)),
                Some((4, 180.0)),
                Some((2, 270.0)),
                None,
                None,
                Some((5, 63.5)),
                Some((7, 153.5)),
                Some((8, 243.5)),
                Some((6, 333.5)),
                None,
                None,
            ],
            EngineMode::FlatPlaneV8 => [
                Some((1, 0.0)),
                Some((3, 180.0)),
                Some((4, 360.0)),
                Some((2, 540.0)),
                None,
                None,
                Some((5, 90.0)),
                Some((7, 270.0)),
                Some((8, 450.0)),
                Some((6, 630.0)),
                None,
                None,
            ],
            EngineMode::LexusLfaV10 => [
                // Authentic Lexus LFA 72° V10 firing order: 1-6-5-10-2-7-3-8-4-9 (72° spacing, 5-into-1/bank!)
                Some((1, 0.0)),
                Some((5, 144.0)),
                Some((2, 288.0)),
                Some((3, 432.0)),
                Some((4, 576.0)),
                None,
                Some((6, 72.0)),
                Some((10, 216.0)),
                Some((7, 360.0)),
                Some((8, 504.0)),
                Some((9, 648.0)),
                None,
            ],
            EngineMode::FerrariV12 => [
                // Authentic Ferrari F140 65° V12 firing order: 1-7-5-11-3-9-6-12-2-8-4-10 (60° spacing, 6-into-1/bank!)
                Some((1, 0.0)),
                Some((5, 120.0)),
                Some((3, 240.0)),
                Some((6, 360.0)),
                Some((2, 480.0)),
                Some((4, 600.0)),
                Some((7, 60.0)),
                Some((11, 180.0)),
                Some((9, 300.0)),
                Some((12, 420.0)),
                Some((8, 540.0)),
                Some((10, 660.0)),
            ],
            EngineMode::Custom => [
                // Default 4-Rotor 26B slots when queried statically without CustomEngineConfig
                Some((1, 0.0)),
                Some((3, 180.0)),
                None,
                None,
                None,
                None,
                Some((2, 90.0)),
                Some((4, 270.0)),
                None,
                None,
                None,
                None,
            ],
        }
    }

    pub fn firing_schedule(self) -> Vec<(usize, f64)> {
        let mut list: Vec<(usize, f64)> =
            self.bank_cylinder_slots().into_iter().flatten().collect();
        list.sort_by(|a, b| a.1.total_cmp(&b.1));
        list
    }

    pub fn firing_intervals_deg(self) -> Vec<f64> {
        let cycle_deg = if self.spec().fuel_cycle.is_360_cycle() {
            360.0
        } else {
            720.0
        };
        let schedule = self.firing_schedule();
        let n = schedule.len();
        let mut intervals = Vec::with_capacity(n);
        for i in 0..n {
            let cur = schedule[i].1;
            let next = if i + 1 < n {
                schedule[i + 1]
            } else {
                (schedule[0].0, schedule[0].1 + cycle_deg)
            };
            intervals.push(next.1 - cur);
        }
        intervals
    }

    pub fn bank_intervals_deg(self, bank: usize) -> Vec<f64> {
        let cycle_deg = if self.spec().fuel_cycle.is_360_cycle() {
            360.0
        } else {
            720.0
        };
        let slots = self.bank_cylinder_slots();
        let range = if bank == 0 {
            0..BANK_SLOTS
        } else {
            BANK_SLOTS..MAX_CYLINDERS
        };
        let mut angles: Vec<f64> = slots[range]
            .iter()
            .filter_map(|opt| opt.map(|(_, deg)| deg))
            .collect();
        angles.sort_by(|a, b| a.total_cmp(b));
        let n = angles.len();
        let mut intervals = Vec::with_capacity(n);
        for i in 0..n {
            let cur = angles[i];
            let next = if i + 1 < n {
                angles[i + 1]
            } else {
                angles[0] + cycle_deg
            };
            intervals.push(next - cur);
        }
        intervals
    }

    #[inline]
    pub const fn firing_order_mult(self) -> f32 {
        let spec = self.spec();
        if spec.fuel_cycle.is_360_cycle() {
            spec.num_cylinders as f32
        } else {
            (spec.num_cylinders as f32) * 0.5
        }
    }
}
