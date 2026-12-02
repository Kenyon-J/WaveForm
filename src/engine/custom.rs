//! Phase 4 Custom Engine Builder: user-defined geometry, crank schedule, blueprints, and spec synthesis.

use super::specs::EngineSpec;
use super::types::{EngineMode, FuelCycle, BANK_SLOTS, MAX_CYLINDERS};

/// Cylinder bank layout for the Phase 4 Custom Engine Builder.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CustomLayout {
    Inline,
    Vee,
    FlatBoxer,
    WankelRotary,
}

impl CustomLayout {
    #[inline]
    pub const fn short_label(self) -> &'static str {
        match self {
            CustomLayout::Inline => "Inline",
            CustomLayout::Vee => "V-Engine",
            CustomLayout::FlatBoxer => "Flat / Boxer",
            CustomLayout::WankelRotary => "Wankel Rotary",
        }
    }

    /// Valid cylinder / rotor counts supported by this bank architecture.
    #[inline]
    pub const fn valid_counts(self) -> &'static [u8] {
        match self {
            CustomLayout::Inline => &[2, 3, 4, 5, 6],
            CustomLayout::Vee => &[2, 4, 6, 8, 10, 12],
            CustomLayout::FlatBoxer => &[2, 4, 6],
            CustomLayout::WankelRotary => &[2, 3, 4],
        }
    }

    #[inline]
    pub fn snap_count(self, n: u8) -> u8 {
        let valid = self.valid_counts();
        let mut best = valid[0];
        let mut best_diff = n.abs_diff(best);
        for &v in valid.iter().skip(1) {
            let d = n.abs_diff(v);
            if d < best_diff {
                best = v;
                best_diff = d;
            }
        }
        best
    }
}

/// Crankshaft firing-phase cadence for the Phase 4 Custom Engine Builder.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CustomCrankSchedule {
    /// Uniform `cycle / N` firing spacing.
    EvenFire,
    /// Asymmetric cross-plane bank pairing (authentic burbling V8 / V4 cadence).
    CrossPlane,
    /// Symmetric 180°-bank flat-plane crank (exotic high-rev scream).
    FlatPlane,
    /// Uneven bank-split odd-fire cadence controlled by `odd_fire_offset_deg`.
    OddFire,
    /// Clustered firing bursts (e.g. Yamaha R1 / MotoGP `270°-180°-90°-180°` crossplane I4).
    BigBang,
}

impl CustomCrankSchedule {
    #[inline]
    pub const fn short_label(self) -> &'static str {
        match self {
            CustomCrankSchedule::EvenFire => "Even-Fire",
            CustomCrankSchedule::CrossPlane => "Cross-Plane",
            CustomCrankSchedule::FlatPlane => "Flat-Plane",
            CustomCrankSchedule::OddFire => "Odd-Fire",
            CustomCrankSchedule::BigBang => "Big-Bang",
        }
    }
}

/// Instant one-click exotic blueprints for the Phase 4 Custom Engine Builder.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CustomBlueprint {
    Mazda787bFourRotor,
    F1V10,
    MotoGpCrossplaneI4,
    Gp500TwoStrokeV4,
    DieselV12,
}

impl CustomBlueprint {
    #[inline]
    pub const fn short_label(self) -> &'static str {
        match self {
            CustomBlueprint::Mazda787bFourRotor => "Mazda R26B 4-Rotor",
            CustomBlueprint::F1V10 => "3.0L F1 V10 (18.5k)",
            CustomBlueprint::MotoGpCrossplaneI4 => "1.0L Cross-Plane I4 (14.5k)",
            CustomBlueprint::Gp500TwoStrokeV4 => "500cc 2-Stroke V4",
            CustomBlueprint::DieselV12 => "7.0L V12 Diesel",
        }
    }
}

/// Full user-editable, zero-allocation (`Copy`) custom engine specification for Phase 4.
/// Synthesizes a 100% physics-consistent `EngineSpec` and exact bank firing slots on the fly.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CustomEngineConfig {
    pub layout: CustomLayout,
    pub fuel_cycle: FuelCycle,
    pub crank: CustomCrankSchedule,
    pub num_cylinders: u8,
    /// Odd-fire bank split offset (`0..=90°`), active when `crank == CustomCrankSchedule::OddFire`.
    pub odd_fire_offset_deg: f32,
    pub bore_mm: f32,
    pub stroke_mm: f32,
    pub compression_ratio: f32,
    pub idle_rpm: f32,
    pub redline_rpm: f32,
    /// Camshaft profile (`0.0` = mild street/truck, `0.5` = sporty DOHC, `1.0` = wild motorsport overlap).
    pub cam_profile: f32,
    /// Rotational flywheel inertia multiplier (`0.35` ultra-light carbon race ↔ `2.50` heavy flywheel).
    pub flywheel_scale: f32,
    pub vtec_enabled: bool,
    pub vtec_rpm: f32,
    pub single_midpipe: bool,
    pub curb_mass_kg: f32,
}

impl Default for CustomEngineConfig {
    fn default() -> Self {
        Self::from_blueprint(CustomBlueprint::Mazda787bFourRotor)
    }
}

impl CustomEngineConfig {
    /// Instant exotic sandbox blueprints showcasing the 0D + 1D physics engine's full range.
    pub const fn from_blueprint(bp: CustomBlueprint) -> Self {
        match bp {
            CustomBlueprint::Mazda787bFourRotor => Self {
                layout: CustomLayout::WankelRotary,
                fuel_cycle: FuelCycle::Rotary,
                crank: CustomCrankSchedule::EvenFire,
                num_cylinders: 4,
                odd_fire_offset_deg: 0.0,
                bore_mm: 80.0,
                stroke_mm: 80.0,
                compression_ratio: 10.0,
                idle_rpm: 1850.0,
                redline_rpm: 9500.0,
                cam_profile: 0.94,
                flywheel_scale: 0.72,
                vtec_enabled: false,
                vtec_rpm: 6000.0,
                single_midpipe: true,
                curb_mass_kg: 830.0,
            },
            CustomBlueprint::F1V10 => Self {
                layout: CustomLayout::Vee,
                fuel_cycle: FuelCycle::Petrol,
                crank: CustomCrankSchedule::EvenFire,
                num_cylinders: 10,
                odd_fire_offset_deg: 0.0,
                bore_mm: 97.0,
                stroke_mm: 40.5,
                compression_ratio: 13.8,
                idle_rpm: 2800.0,
                redline_rpm: 18500.0,
                cam_profile: 0.98,
                flywheel_scale: 0.65,
                vtec_enabled: false,
                vtec_rpm: 11500.0,
                single_midpipe: false,
                curb_mass_kg: 615.0,
            },
            CustomBlueprint::MotoGpCrossplaneI4 => Self {
                layout: CustomLayout::Inline,
                fuel_cycle: FuelCycle::Petrol,
                crank: CustomCrankSchedule::BigBang,
                num_cylinders: 4,
                odd_fire_offset_deg: 0.0,
                bore_mm: 79.0,
                stroke_mm: 50.9,
                compression_ratio: 13.0,
                idle_rpm: 1550.0,
                redline_rpm: 14500.0,
                cam_profile: 0.86,
                flywheel_scale: 0.85,
                vtec_enabled: false,
                vtec_rpm: 9000.0,
                single_midpipe: true,
                curb_mass_kg: 195.0,
            },
            CustomBlueprint::Gp500TwoStrokeV4 => Self {
                layout: CustomLayout::Vee,
                fuel_cycle: FuelCycle::TwoStroke,
                crank: CustomCrankSchedule::EvenFire,
                num_cylinders: 4,
                odd_fire_offset_deg: 0.0,
                bore_mm: 56.0,
                stroke_mm: 50.6,
                compression_ratio: 11.8,
                idle_rpm: 1650.0,
                redline_rpm: 12800.0,
                cam_profile: 0.90,
                flywheel_scale: 0.90,
                vtec_enabled: false,
                vtec_rpm: 8000.0,
                single_midpipe: false,
                curb_mass_kg: 165.0,
            },
            CustomBlueprint::DieselV12 => Self {
                layout: CustomLayout::Vee,
                fuel_cycle: FuelCycle::Diesel,
                crank: CustomCrankSchedule::EvenFire,
                num_cylinders: 12,
                odd_fire_offset_deg: 0.0,
                bore_mm: 88.0,
                stroke_mm: 96.0,
                compression_ratio: 17.5,
                idle_rpm: 650.0,
                redline_rpm: 4600.0,
                cam_profile: 0.22,
                flywheel_scale: 1.15,
                vtec_enabled: false,
                vtec_rpm: 3000.0,
                single_midpipe: false,
                curb_mass_kg: 2550.0,
            },
        }
    }

    /// Clones any of the 23 factory engines into an editable Custom Builder configuration.
    pub fn from_factory_mode(mode: EngineMode) -> Self {
        let spec = mode.spec();
        let layout = match mode {
            EngineMode::Mazda13bRotary => CustomLayout::WankelRotary,
            EngineMode::SubaruEj257 | EngineMode::Boxer6 => CustomLayout::FlatBoxer,
            EngineMode::ToyotaGrYarisI3
            | EngineMode::Inline4S2000
            | EngineMode::VwTdiPdI4
            | EngineMode::AudiInline5
            | EngineMode::Inline6B58
            | EngineMode::BmwM57I6
            | EngineMode::Cummins6btI6 => CustomLayout::Inline,
            _ => CustomLayout::Vee,
        };
        let (crank, odd_off) = match mode {
            EngineMode::DucatiLTwin => (CustomCrankSchedule::OddFire, 90.0),
            EngineMode::OddFire90 => (CustomCrankSchedule::OddFire, 30.0),
            // Detroit 8V71: 360°/8 = 45° base separation -> ±18.5° yields exact 26.5° / 63.5°!
            EngineMode::Detroit8v71 => (CustomCrankSchedule::OddFire, 18.5),
            EngineMode::CrossPlaneV8
            | EngineMode::BmwS65V8
            | EngineMode::AmgM177V8
            | EngineMode::ScaniaDc16V8 => (CustomCrankSchedule::CrossPlane, 0.0),
            EngineMode::FlatPlaneV8 => (CustomCrankSchedule::FlatPlane, 0.0),
            _ => (CustomCrankSchedule::EvenFire, 0.0),
        };
        let cam_profile = match spec.fuel_cycle {
            FuelCycle::Diesel | FuelCycle::TwoStrokeDiesel => 0.22,
            FuelCycle::Rotary | FuelCycle::TwoStroke => 0.85,
            FuelCycle::Petrol => ((spec.redline_rpm - 5_500.0) / 4_000.0).clamp(0.25, 0.92),
        };
        // Custom Wankel displacement uses 80×80 mm = 654 cc/rotor; keep cloned 13B at exact 1308 cc
        let (bore_mm, stroke_mm) = if spec.fuel_cycle == FuelCycle::Rotary {
            (80.0, 80.0)
        } else {
            (spec.bore_mm, spec.stroke_mm)
        };
        Self {
            layout,
            fuel_cycle: spec.fuel_cycle,
            crank,
            num_cylinders: spec.num_cylinders as u8,
            odd_fire_offset_deg: odd_off,
            bore_mm,
            stroke_mm,
            compression_ratio: spec.compression_ratio,
            idle_rpm: spec.idle_rpm,
            redline_rpm: spec.redline_rpm,
            cam_profile,
            flywheel_scale: 1.0,
            vtec_enabled: spec.vtec_rpm.is_some(),
            vtec_rpm: spec
                .vtec_rpm
                .unwrap_or((spec.redline_rpm * 0.67).clamp(3500.0, 11000.0)),
            single_midpipe: spec.single_midpipe,
            curb_mass_kg: spec.curb_mass_kg as f32,
        }
        .sanitized()
    }

    /// Clamps all dimensions and snaps cylinder/rotor counts to physically valid bounds.
    /// Non-finite (`NaN`/`Inf`) fields safely fall back to nominal defaults.
    pub fn sanitized(mut self) -> Self {
        let fin = |v: f32, def: f32| if v.is_finite() { v } else { def };
        if self.layout == CustomLayout::WankelRotary {
            self.fuel_cycle = FuelCycle::Rotary;
        } else if self.fuel_cycle == FuelCycle::Rotary {
            self.layout = CustomLayout::WankelRotary;
        }
        self.num_cylinders = self.layout.snap_count(self.num_cylinders);
        self.odd_fire_offset_deg = fin(self.odd_fire_offset_deg, 0.0).clamp(0.0, 90.0);
        self.bore_mm = fin(self.bore_mm, 84.0).clamp(48.0, 145.0);
        self.stroke_mm = fin(self.stroke_mm, 82.0).clamp(36.0, 160.0);
        self.compression_ratio = if self.fuel_cycle.is_diesel() {
            fin(self.compression_ratio, 17.0).clamp(14.5, 21.5)
        } else {
            fin(self.compression_ratio, 10.5).clamp(7.5, 15.0)
        };
        self.idle_rpm = fin(self.idle_rpm, 900.0).clamp(480.0, 3200.0);
        self.redline_rpm =
            fin(self.redline_rpm, 7500.0).clamp((self.idle_rpm + 900.0).max(2000.0), 19000.0);
        self.cam_profile = fin(self.cam_profile, 0.5).clamp(0.0, 1.0);
        self.flywheel_scale = fin(self.flywheel_scale, 1.0).clamp(0.35, 2.50);
        self.vtec_rpm = fin(self.vtec_rpm, 6000.0).clamp(
            self.idle_rpm + 600.0,
            (self.redline_rpm - 600.0).max(self.idle_rpm + 600.0),
        );
        self.curb_mass_kg = fin(self.curb_mass_kg, 1400.0).clamp(150.0, 30000.0);
        self
    }

    /// Exact total swept displacement in cubic centimeters (`cc`).
    pub fn displacement_cc(&self) -> u32 {
        let c = self.sanitized();
        let n = c.num_cylinders as f64;
        if c.fuel_cycle == FuelCycle::Rotary {
            // Mazda 13B baseline: 654 cc per rotor @ 80x80 mm equivalent chamber
            let scale = ((c.bore_mm / 80.0).powi(2) * (c.stroke_mm / 80.0)) as f64;
            (n * 654.0 * scale).round().clamp(300.0, 24000.0) as u32
        } else {
            let v_cyl_mm3 = std::f64::consts::FRAC_PI_4
                * (c.bore_mm as f64)
                * (c.bore_mm as f64)
                * (c.stroke_mm as f64);
            (n * v_cyl_mm3 / 1000.0).round().clamp(125.0, 30000.0) as u32
        }
    }

    /// Mean piston speed at redline (`m/s`), a classic motorsport engineering limit (~25 m/s F1).
    pub fn mean_piston_speed_mps(&self) -> f32 {
        2.0 * (self.stroke_mm / 1000.0) * (self.redline_rpm / 60.0)
    }

    /// Concise dynamic description string for the UI telemetry header & builder summary.
    pub fn description_line(&self) -> String {
        let c = self.sanitized();
        let disp = c.displacement_cc();
        let unit = if c.fuel_cycle == FuelCycle::Rotary {
            format!("{}-Rotor", c.num_cylinders)
        } else {
            format!("{}-Cyl {}", c.num_cylinders, c.layout.short_label())
        };
        let cyc = match c.fuel_cycle {
            FuelCycle::Petrol => "Petrol",
            FuelCycle::Diesel => "Diesel",
            FuelCycle::TwoStroke => "2-Stroke",
            FuelCycle::TwoStrokeDiesel => "2T Diesel",
            FuelCycle::Rotary => "Wankel",
        };
        format!(
            "Custom {disp}cc {unit} ({cyc} · {}) | {:.1}:1 | {:.0} RPM",
            c.crank.short_label(),
            c.compression_ratio,
            c.redline_rpm,
        )
    }

    /// Synthesizes a 100% physically-consistent `EngineSpec` directly from the custom geometry.
    pub fn build_spec(&self) -> EngineSpec {
        let c = self.sanitized();
        let n = c.num_cylinders as usize;
        let disp_cc = c.displacement_cc();
        let disp_l = (disp_cc as f64) / 1000.0;
        let v_cyl_cc = (disp_cc as f32) / (n.max(1) as f32);

        let per_bank = match c.layout {
            CustomLayout::Vee | CustomLayout::FlatBoxer => (n / 2).max(1),
            CustomLayout::WankelRotary => {
                // 3-rotor (20B) & 4-rotor (R26B 787B) use true inline 3-into-1 / 4-into-1 collectors!
                if n >= 3 {
                    n
                } else {
                    (n / 2).max(1)
                }
            }
            CustomLayout::Inline => {
                if n == 4 || n == 6 {
                    n / 2
                } else {
                    n
                }
            }
        };

        let rod_ratio_lambda = ((c.stroke_mm / (c.bore_mm * 3.6 + 10.0)) as f64).clamp(0.20, 0.34);
        let disp_scale = (v_cyl_cc / 488.8).powf(0.35).clamp(0.68, 1.55);

        // `spec.inertia_factor` is INVERSE rotational inertia (`1 / I`: smaller = heavier flywheel,
        // matches factory 7.2 on 16.4L Scania, 18.5 on 3.0L M57, 28 on Cosworth V6, 45 on LFA V10, 64 on GP250!).
        let cycle_mass_mult = match c.fuel_cycle {
            FuelCycle::Diesel | FuelCycle::TwoStrokeDiesel => 1.38, // heavy forged crank, iron pistons & dual-mass flywheel
            FuelCycle::Petrol => 1.00,
            FuelCycle::Rotary => 0.72, // low eccentric-shaft & triangular rotor inertia
            FuelCycle::TwoStroke => 0.66, // featherweight 2-stroke crank
        };
        let rpm_lightness = ((c.redline_rpm as f64) / 7500.0)
            .powf(0.45)
            .clamp(0.55, 1.45);
        let base_inv_inertia =
            48.0 * rpm_lightness / (disp_l.powf(0.40).max(0.45) * cycle_mass_mult);
        let inertia_factor = (base_inv_inertia / (c.flywheel_scale as f64)).clamp(5.0, 72.0);

        // Pipe diameters scaled from per-cylinder swept volume, bank collector count & RPM breathing demand
        let rpm_flow = (c.redline_rpm / 7500.0).powf(0.22).clamp(0.82, 1.24);
        let primary_dia_mm =
            (31.0 + (v_cyl_cc / 500.0).powf(0.45) * 12.5 * rpm_flow).clamp(32.0, 74.0);
        let collector_min_dia = primary_dia_mm * (per_bank as f32).powf(0.32);
        let main_pipe_dia_mm = (44.0 + (disp_l as f32 / 3.0).powf(0.40) * 18.0 * rpm_flow)
            .max(collector_min_dia)
            .clamp(46.0, 115.0);
        let tip_dia_mm = if c.fuel_cycle == FuelCycle::TwoStroke {
            (22.0 + (v_cyl_cc / 125.0).powf(0.35) * 6.0).clamp(22.0, 40.0)
        } else {
            (main_pipe_dia_mm * 1.12).clamp(52.0, 120.0)
        };

        // Cam / port timing in 720° 4-stroke cycle degrees driven cleanly by `cam_profile`
        let cam = c.cam_profile as f64;
        let (evo_deg, evc_deg, ivo_deg, ivc_deg) = match c.fuel_cycle {
            FuelCycle::TwoStroke => (
                114.0 - 6.0 * cam,
                374.0 + 8.0 * cam,
                330.0 - 6.0 * cam,
                562.0 + 10.0 * cam,
            ),
            FuelCycle::TwoStrokeDiesel => (
                118.0 - 4.0 * cam,
                374.0 + 6.0 * cam,
                318.0 - 4.0 * cam,
                540.0 + 8.0 * cam,
            ),
            FuelCycle::Rotary => (
                108.0 - 7.0 * cam,
                404.0 + 14.0 * cam,
                326.0 - 12.0 * cam,
                590.0 + 10.0 * cam,
            ),
            FuelCycle::Diesel => (
                134.0 - 4.0 * cam,
                366.0 + 4.0 * cam,
                356.0 - 4.0 * cam,
                566.0 + 10.0 * cam,
            ),
            FuelCycle::Petrol => (
                138.0 - 22.0 * cam,
                368.0 + 26.0 * cam,
                356.0 - 26.0 * cam,
                576.0 + 34.0 * cam,
            ),
        };

        let plenum_vol_norm = (2.6 + (n as f32) * 0.62).clamp(3.2, 11.5);
        let intake_snorkel_len_m =
            (0.50 - 0.26 * ((c.redline_rpm - 4000.0) / 15000.0).clamp(0.0, 1.0)).clamp(0.20, 0.56);
        let intake_plenum_hz = (155.0
            + 185.0 * ((c.redline_rpm - 3000.0) / 16000.0).clamp(0.0, 1.0))
        .clamp(130.0, 360.0);
        let intake_gain_scale = (1.12 + 0.34 * c.cam_profile).clamp(1.05, 1.52);

        let rear_engine_pipe_scale =
            if c.curb_mass_kg < 350.0 || c.fuel_cycle == FuelCycle::TwoStroke {
                0.46
            } else if c.curb_mass_kg < 900.0 {
                0.54
            } else {
                0.94
            };

        let limiter_hz =
            (13.0 + ((c.redline_rpm - 4000.0) / 15000.0).clamp(0.0, 1.0) * 13.0).clamp(12.0, 26.0);

        // Physics-derived BMEP -> realistic peak crank torque (Nm) & road speed envelope
        // Note: 2-strokes & Wankel rotaries fire once per 360° crank rev (2× the firing frequency
        // of a 4-stroke of the same nominal chamber displacement), yielding ~2× Nm/L!
        let bmep_nm_per_l = match c.fuel_cycle {
            FuelCycle::Diesel => 185.0,
            FuelCycle::TwoStrokeDiesel => 145.0,
            FuelCycle::TwoStroke => 195.0 + 48.0 * cam,
            FuelCycle::Rotary => 170.0 + 68.0 * cam,
            FuelCycle::Petrol => {
                102.0 + 12.0 * cam + 2.0 * ((c.compression_ratio - 9.5) as f64).max(0.0)
            }
        };
        let peak_torque_nm = (disp_l * bmep_nm_per_l).clamp(40.0, 3200.0);
        let aero_cda = if c.curb_mass_kg > 5000.0 {
            4.5
        } else if c.curb_mass_kg < 350.0 {
            0.34
        } else {
            0.66
        };
        let est_hp = peak_torque_nm * (c.redline_rpm as f64 * 0.85) / 7127.0;
        let v_top_mps = if c.curb_mass_kg > 5000.0 {
            34.0
        } else {
            (46.0 + (est_hp / (aero_cda * 22.0)).cbrt() * 14.5).clamp(52.0, 108.0)
        };

        EngineSpec {
            fuel_cycle: c.fuel_cycle,
            num_cylinders: n,
            per_bank,
            single_midpipe: c.single_midpipe,
            displacement_cc: disp_cc,
            bore_mm: c.bore_mm,
            stroke_mm: c.stroke_mm,
            rod_ratio_lambda,
            compression_ratio: c.compression_ratio,
            idle_rpm: c.idle_rpm,
            redline_rpm: c.redline_rpm,
            inertia_factor,
            displacement_scale: disp_scale,
            rear_engine_pipe_scale,
            primary_dia_mm,
            main_pipe_dia_mm,
            tip_dia_mm,
            evo_deg,
            evc_deg,
            ivo_deg,
            ivc_deg,
            plenum_vol_norm,
            intake_snorkel_len_m,
            intake_plenum_hz,
            intake_gain_scale,
            vtec_rpm: if c.vtec_enabled && c.fuel_cycle == FuelCycle::Petrol {
                Some(c.vtec_rpm)
            } else {
                None
            },
            limiter_hz,
            curb_mass_kg: c.curb_mass_kg as f64,
            peak_torque_nm,
            aero_cda,
            v_top_mps,
        }
    }

    /// Generates exact physical bank-slot firing angles `[Bank 0: 0..6 | Bank 1: 6..12]`.
    pub fn bank_cylinder_slots(&self) -> [Option<(usize, f64)>; MAX_CYLINDERS] {
        let c = self.sanitized();
        let n = c.num_cylinders as usize;
        let cycle_deg = if c.fuel_cycle.is_360_cycle() {
            360.0
        } else {
            720.0
        };
        let mut slots = [None; MAX_CYLINDERS];

        match c.layout {
            CustomLayout::WankelRotary => {
                // 2, 3, or 4 rotors spaced across the 360° e-shaft cycle (13B / 20B / R26B 4-Rotor):
                // 3-rotor & 4-rotor merge via true inline 3-into-1 / 4-into-1 collector on Bank 0
                // so 3x/6x/9x (20B) and 4x/8x/12x/16x (787B) add constructively with zero 2-bank comb notches!
                let step = 360.0 / (n as f64);
                let odd = if c.crank == CustomCrankSchedule::OddFire {
                    (c.odd_fire_offset_deg as f64).min(step * 0.45)
                } else {
                    0.0
                };
                if n >= 3 {
                    for (i, slot) in slots.iter_mut().enumerate().take(n) {
                        let shift = if i % 2 == 1 { -odd } else { 0.0 };
                        let ang = (i as f64) * step + shift;
                        *slot = Some((i + 1, ang.rem_euclid(360.0)));
                    }
                } else {
                    let half = n / 2;
                    for i in 0..half {
                        let b0_ang = (i as f64) * (360.0 / half as f64);
                        let b1_ang = (b0_ang + step - odd).rem_euclid(360.0);
                        slots[i] = Some((2 * i + 1, b0_ang));
                        slots[BANK_SLOTS + i] = Some((2 * i + 2, b1_ang));
                    }
                }
            }
            CustomLayout::Inline => {
                let step = cycle_deg / (n as f64);
                let mut angles = [0.0f64; MAX_CYLINDERS];
                match c.crank {
                    CustomCrankSchedule::BigBang if n == 4 && cycle_deg > 500.0 => {
                        // Authentic Yamaha R1 / MotoGP crossplane I4: 270° - 180° - 90° - 180°!
                        angles[0] = 0.0;
                        angles[1] = 270.0;
                        angles[2] = 450.0;
                        angles[3] = 540.0;
                    }
                    CustomCrankSchedule::BigBang if n == 2 && cycle_deg > 500.0 => {
                        // Authentic 270°/450° CP2 parallel twin!
                        angles[0] = 0.0;
                        angles[1] = 270.0;
                    }
                    CustomCrankSchedule::BigBang => {
                        let pairs = n.div_ceil(2).max(1) as f64;
                        for (i, ang) in angles.iter_mut().enumerate().take(n) {
                            let pair = i / 2;
                            let in_pair = i % 2;
                            let base = (pair as f64) * (cycle_deg / pairs);
                            *ang = (base + (in_pair as f64) * (step * 0.45)).rem_euclid(cycle_deg);
                        }
                    }
                    CustomCrankSchedule::OddFire => {
                        let off = (c.odd_fire_offset_deg as f64).min(step * 0.45);
                        for (i, ang) in angles.iter_mut().enumerate().take(n) {
                            let shift = if i % 2 == 1 { -off } else { 0.0 };
                            *ang = ((i as f64) * step + shift).rem_euclid(cycle_deg);
                        }
                    }
                    _ => {
                        for (i, ang) in angles.iter_mut().enumerate().take(n) {
                            *ang = ((i as f64) * step).rem_euclid(cycle_deg);
                        }
                    }
                }
                if n == 4 || n == 6 {
                    // 4-2-1 Tri-Y (I4) or 3+3 divided twin-scroll (I6)
                    let half = n / 2;
                    for i in 0..half {
                        slots[i] = Some((2 * i + 1, angles[2 * i]));
                        slots[BANK_SLOTS + i] = Some((2 * i + 2, angles[2 * i + 1]));
                    }
                } else {
                    // 2, 3, 5 cylinder inline -> single collector on Bank 0
                    for i in 0..n {
                        slots[i] = Some((i + 1, angles[i]));
                    }
                }
            }
            CustomLayout::FlatBoxer => {
                let half = (n / 2).max(1);
                let bank_step = cycle_deg / (half as f64);
                let base_sep = cycle_deg / (n as f64);
                let odd = if c.crank == CustomCrankSchedule::OddFire {
                    (c.odd_fire_offset_deg as f64).min(base_sep * 0.55)
                } else {
                    0.0
                };
                if n == 4 && cycle_deg > 500.0 && c.crank != CustomCrankSchedule::FlatPlane {
                    // Authentic Subaru 1-3-2-4 Boxer-4 bank grouping (works with UEL Rumble!)
                    slots[0] = Some((1, 0.0));
                    slots[1] = Some((3, 180.0));
                    slots[BANK_SLOTS] = Some((2, (360.0 - odd).rem_euclid(720.0)));
                    slots[BANK_SLOTS + 1] = Some((4, (540.0 - odd).rem_euclid(720.0)));
                } else {
                    for i in 0..half {
                        let b0 = (i as f64) * bank_step;
                        let b1 = (b0 + base_sep - odd).rem_euclid(cycle_deg);
                        slots[i] = Some((i + 1, b0));
                        slots[BANK_SLOTS + i] = Some((half + i + 1, b1));
                    }
                }
            }
            CustomLayout::Vee => {
                let half = (n / 2).max(1);
                let bank_step = cycle_deg / (half as f64);
                let base_sep = cycle_deg / (n as f64);
                match c.crank {
                    CustomCrankSchedule::CrossPlane if n == 8 && cycle_deg > 500.0 => {
                        // Authentic 90° cross-plane V8 asymmetric bank pairs (LS3 / S65 burble!)
                        slots[0] = Some((1, 0.0));
                        slots[1] = Some((4, 180.0));
                        slots[2] = Some((2, 450.0));
                        slots[3] = Some((3, 630.0));
                        slots[BANK_SLOTS] = Some((5, 90.0));
                        slots[BANK_SLOTS + 1] = Some((8, 270.0));
                        slots[BANK_SLOTS + 2] = Some((7, 360.0));
                        slots[BANK_SLOTS + 3] = Some((6, 540.0));
                    }
                    CustomCrankSchedule::CrossPlane if n == 4 && cycle_deg > 500.0 => {
                        // Asymmetric MotoGP / Aprilia RSV4-style 65°/90° V4!
                        slots[0] = Some((1, 0.0));
                        slots[1] = Some((3, 180.0));
                        slots[BANK_SLOTS] = Some((2, 90.0));
                        slots[BANK_SLOTS + 1] = Some((4, 450.0));
                    }
                    CustomCrankSchedule::CrossPlane => {
                        // General cross-plane bank-phase asymmetry for non-V4/V8 Vee counts
                        let off = base_sep * 0.35;
                        for i in 0..half {
                            let b0 = (i as f64) * bank_step;
                            let b1 = (b0 + base_sep + if i % 2 == 0 { off } else { -off })
                                .rem_euclid(cycle_deg);
                            slots[i] = Some((i + 1, b0));
                            slots[BANK_SLOTS + i] = Some((half + i + 1, b1));
                        }
                    }
                    CustomCrankSchedule::OddFire => {
                        let off = (c.odd_fire_offset_deg as f64).min(base_sep * 0.72);
                        for i in 0..half {
                            let b0 = (i as f64) * bank_step;
                            let b1 = (b0 + base_sep - off).rem_euclid(cycle_deg);
                            slots[i] = Some((i + 1, b0));
                            slots[BANK_SLOTS + i] = Some((half + i + 1, b1));
                        }
                    }
                    CustomCrankSchedule::BigBang => {
                        // Tight twin-bank clusters (35% of even spacing) followed by long off-beat gap
                        let pair_gap = (base_sep * 0.35).clamp(25.0, 90.0);
                        for i in 0..half {
                            let b0 = (i as f64) * bank_step;
                            let b1 = (b0 + pair_gap).rem_euclid(cycle_deg);
                            slots[i] = Some((i + 1, b0));
                            slots[BANK_SLOTS + i] = Some((half + i + 1, b1));
                        }
                    }
                    CustomCrankSchedule::FlatPlane | CustomCrankSchedule::EvenFire => {
                        for i in 0..half {
                            let b0 = (i as f64) * bank_step;
                            let b1 = (b0 + base_sep).rem_euclid(cycle_deg);
                            slots[i] = Some((i + 1, b0));
                            slots[BANK_SLOTS + i] = Some((half + i + 1, b1));
                        }
                    }
                }
            }
        }
        slots
    }
}
