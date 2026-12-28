//! 0D Thermodynamic Multi-Architecture Engine Model coupled TWO-WAY to a 1D acoustic waveguide.
//!
//! Submodules:
//! - [`types`]: Public engine enums, constants, RNG, and step-output/indicator telemetry.
//! - [`specs`]: Factory `EngineSpec` tables, firing schedules, and hardware defaults.
//! - [`custom`]: Phase 4 Custom Engine Builder geometry & blueprint synthesis.
//! - [`cylinder`]: 0D `ThermoCylinder`, 1D `IntakeRunnerPipe`, crank-slider kinematics & Wiebe burn.
//! - [`tuning`]: First-principles Blair/Winterbone acoustic tuning advisor.

mod custom;
mod cylinder;
mod specs;
mod tuning;
mod types;

pub use custom::{CustomBlueprint, CustomCrankSchedule, CustomEngineConfig, CustomLayout};
pub use specs::EngineSpec;
pub use tuning::{
    compute_acoustic_tuning_advice, default_intake_runner_len_m, AcousticTuningAdvice,
};
pub use types::{
    CylinderFault, DieselInjection, EngineMode, EngineStepOutput, ExhaustFlowState, FastRng,
    FuelCycle, GearboxType, IndicatorFrame, InductionType, IntakeType, LoadMode, ACOUSTIC_TO_BAR,
    BANK_SLOTS, BAR_TO_ACOUSTIC, INDICATOR_BINS, MAX_CYLINDERS, P_ATM,
};

use std::f64::consts::PI;

pub(crate) use cylinder::compress_jerk;

use cylinder::{
    crank_slider_volume, exhaust_cam_discharge, exhaust_port_flow, exhaust_port_wave,
    intake_cam_lift, jake_brake_valve_lift, rotary_port_discharge, wiebe_xb,
    wiebe_xb_diesel_premix, CollectorAfterfire, IntakeRunnerPipe, ThermoCylinder,
};
use types::{DynoPullPhase, ShiftState, StarterState, CYLINDER_VE_BIAS, GAMMA};

/// Real-time 0D Thermodynamic Multi-Architecture Engine coupled two-way to a 1D waveguide exhaust.
pub struct V6Engine {
    sample_rate: f64,
    dt_f32: f32,
    mode: EngineMode,
    custom_config: CustomEngineConfig,
    active_spec: EngineSpec,
    active_slots: [Option<(usize, f64)>; MAX_CYLINDERS],
    load_mode: LoadMode,
    gearbox: GearboxType,
    manual_shift_only: bool,
    induction: InductionType,
    intake_type: IntakeType,
    /// Steady-state DC exhaust restriction, crossover scavenging & header primary length.
    exhaust_flow: ExhaustFlowState,
    /// Per-cylinder 1D intake runner length (m) for emergent Blair/Winterbone ram-wave tuning.
    intake_runner_len_m: f32,
    /// User camshaft duration offset (`-16..=+36°` CA; `0.0` = factory cam profile).
    cam_duration_offset_deg: f32,
    /// User camshaft Lobe Separation Angle offset (`-8..=+8°` CA; negative = tighter LSA / more overlap).
    cam_lsa_offset_deg: f32,
    /// Live external telemetry targets when `load_mode == LoadMode::SimBridge` (e.g. BeamNG OutGauge).
    sim_rpm: f64,
    sim_gear: u8,
    sim_speed_kmh: f32,
    /// Analog throttle pedal position (`0.0..=1.0`, overrides idle when > 0.01).
    analog_throttle: f32,
    /// Jacobs compression-release engine brake toggle (Diesel engines).
    jake_brake_enabled: bool,
    jake_brake_active: bool,
    /// 2-Step Launch Control / Anti-Lag toggle (`[L]`).
    launch_control_enabled: bool,
    launch_active: bool,
    launch_phase: f32,
    launch_cut_now: bool,
    /// Per-cylinder diagnostic faults indexed by `(cylinder_number - 1)` (`0..12`).
    cyl_faults: [CylinderFault; MAX_CYLINDERS],
    /// Master ignition key / Start-Stop state (`true` = Ignition ON, `false` = Ignition OFF).
    ignition_on: bool,
    /// Continuous starter-button hold (enables manual dry-cranking while Ignition is OFF).
    hold_crank: bool,
    /// Cold-start starter cranking, shutoff spin-down & fast-idle flare state machine.
    starter_state: StarterState,
    gear_idx: usize,
    shift_state: ShiftState,
    shift_cooldown: f32,
    vehicle_speed_mps: f64,
    rpm: f64,
    rpm_rate: f64,
    throttle: f32,
    prev_throttle: f32,
    /// PI Idle Air Control Valve (IACV) integral trim for smooth, rock-steady factory idle.
    iacv_integral: f32,
    exhaust_heat: f32,
    bulk_flow_mps: f32,
    /// Forced-induction thermodynamic states (turbo shaft inertia, gauge boost, BOV & wastegate).
    turbo_speed_norm: f32,
    boost_bar: f32,
    bov_release_env: f32,
    wastegate_open: f32,
    /// Live Variable-Geometry Turbine (VGT) nozzle vane position (`0.0` closed → `1.0` wide open).
    vgt_vane_pos: f32,
    /// Fast-attack smoothed exhaust-pulse envelope driving realistic pulse-modulated turbine acoustics.
    turbo_pulse_env: f32,
    idle_wander: f64,
    total_crank_deg: f64,

    /// Lock-free Cylinder-1 thermodynamic `P–θ` / `P–V` indicator trace & per-cycle peak trackers.
    indicator: IndicatorFrame,
    ind_cycle_peak_p: f32,
    ind_cycle_peak_dp: f32,
    ind_prev_bin: usize,

    limiter_active: bool,
    limiter_phase: f32,
    limiter_cut_now: bool,

    collector_pops: [CollectorAfterfire; 2],
    pop_cooldown: f32,
    /// Physically tracked unburnt air-fuel mass (per bank) swept into the hot exhaust manifold
    /// from port wall-film evaporation on lift-off, ignition-cut ALS/DCT shifts, or dead coils.
    unburnt_fuel_mass: [f32; 2],
    /// Live thermal enthalpy spike from manifold afterfire / ALS combustion feeding turbine spool.
    als_enthalpy_boost: f32,
    /// Live Exhaust Gas Temperature at the exhaust port (°C) for telemetry & hot-wall auto-ignition.
    port_egt_c: f32,
    /// Automated WOT Dyno Pull sweep state & live calibrated flywheel Torque (Nm) / Power (hp).
    dyno_pull_phase: DynoPullPhase,
    dyno_pull_timer: f32,
    dyno_pull_stall_s: f32,
    dyno_pull_rpm_target: f64,
    brake_torque_nm: f32,
    brake_power_hp: f32,

    plenum_mass: f32,
    plenum_energy: f32,
    plenum_p_avg: f32,
    intake_flow_avg: f32,
    intake_snap_env: f32,

    cylinders: [ThermoCylinder; MAX_CYLINDERS],
    /// Per-cylinder 1D bidirectional acoustic intake runners (heap-allocated once in `new()`).
    intake_runners: Box<[IntakeRunnerPipe; MAX_CYLINDERS]>,
    mean_indicated_torque: f64,
    rng: FastRng,
}

impl V6Engine {
    pub fn new(sample_rate: f64) -> Self {
        let mode = EngineMode::EvenFire60;
        let spec = mode.spec();
        let slots = mode.bank_cylinder_slots();
        let mut rng = FastRng::new(0xC057_029B_0B60_0001);

        let cylinders = std::array::from_fn(|i| match slots[i] {
            Some((_, phase_deg)) => {
                let theta0 = (0.0 - phase_deg).rem_euclid(720.0);
                let mut c = ThermoCylinder::new(
                    true,
                    theta0,
                    spec.compression_ratio,
                    spec.rod_ratio_lambda,
                );
                c.timing_wander_deg = rng.next_f64_signed() * 2.2;
                c
            }
            None => ThermoCylinder::new(false, 0.0, spec.compression_ratio, spec.rod_ratio_lambda),
        });

        let custom_config = CustomEngineConfig::default();
        let v_plenum = spec.plenum_vol_norm;
        let p_plenum0 = 0.38f32;
        let init_runner_len = default_intake_runner_len_m(spec);
        let intake_runners = Box::new(std::array::from_fn(|_| {
            IntakeRunnerPipe::new(sample_rate as f32, init_runner_len)
        }));
        Self {
            sample_rate,
            dt_f32: (1.0 / sample_rate) as f32,
            mode,
            custom_config,
            active_spec: spec,
            active_slots: slots,
            load_mode: LoadMode::Neutral,
            gearbox: mode.default_gearbox(),
            manual_shift_only: false,
            induction: mode.default_induction(),
            intake_type: mode.default_intake(),
            exhaust_flow: ExhaustFlowState::default(),
            intake_runner_len_m: init_runner_len,
            cam_duration_offset_deg: 0.0,
            cam_lsa_offset_deg: 0.0,
            sim_rpm: spec.idle_rpm as f64,
            sim_gear: 0,
            sim_speed_kmh: 0.0,
            analog_throttle: 0.0,
            jake_brake_enabled: false,
            jake_brake_active: false,
            launch_control_enabled: false,
            launch_active: false,
            launch_phase: 0.0,
            launch_cut_now: false,
            cyl_faults: [CylinderFault::Healthy; MAX_CYLINDERS],
            ignition_on: true,
            hold_crank: false,
            starter_state: StarterState::Running,
            gear_idx: 0,
            shift_state: ShiftState::InGear,
            shift_cooldown: 0.0,
            vehicle_speed_mps: 0.0,
            rpm: spec.idle_rpm as f64,
            rpm_rate: 0.0,
            throttle: 0.05,
            prev_throttle: 0.05,
            iacv_integral: 0.035,
            exhaust_heat: 0.25,
            bulk_flow_mps: 14.0,
            turbo_speed_norm: 0.0,
            boost_bar: 0.0,
            bov_release_env: 0.0,
            wastegate_open: 0.0,
            vgt_vane_pos: 0.20,
            turbo_pulse_env: 0.0,
            idle_wander: 0.0,
            total_crank_deg: 0.0,
            indicator: IndicatorFrame::default(),
            ind_cycle_peak_p: 1.0,
            ind_cycle_peak_dp: 0.0,
            ind_prev_bin: 0,
            limiter_active: false,
            limiter_phase: 0.0,
            limiter_cut_now: false,
            collector_pops: [CollectorAfterfire::new(), CollectorAfterfire::new()],
            pop_cooldown: 0.0,
            unburnt_fuel_mass: [0.0; 2],
            als_enthalpy_boost: 0.0,
            port_egt_c: 420.0,
            dyno_pull_phase: DynoPullPhase::Idle,
            dyno_pull_timer: 0.0,
            dyno_pull_stall_s: 0.0,
            dyno_pull_rpm_target: spec.idle_rpm as f64,
            brake_torque_nm: 0.0,
            brake_power_hp: 0.0,
            plenum_mass: p_plenum0 * v_plenum,
            plenum_energy: (p_plenum0 * v_plenum) / (GAMMA - 1.0),
            plenum_p_avg: p_plenum0,
            intake_flow_avg: 0.0,
            intake_snap_env: 0.0,
            cylinders,
            intake_runners,
            mean_indicated_torque: 35.0,
            rng,
        }
    }

    #[inline]
    pub fn active_spec(&self) -> EngineSpec {
        self.active_spec
    }

    pub fn set_mode(&mut self, new_mode: EngineMode) {
        if self.mode == new_mode {
            return;
        }
        self.mode = new_mode;
        self.reconfigure_active_spec();
    }

    /// Safe starting RPM for automated `DynoPull` sweeps across all valid `[idle_rpm, redline_rpm]`
    /// ranges (never panics on `clamp` even for high-idle / low-redline custom configurations).
    #[inline]
    fn dyno_start_rpm_for(spec: EngineSpec) -> f64 {
        let idle = spec.idle_rpm as f64;
        let red = (spec.redline_rpm as f64).max(idle + 400.0);
        let lo = (idle + 120.0).min(red - 200.0);
        let hi = (red * 0.45).max(lo);
        (idle + 0.14 * (red - idle)).clamp(lo, hi)
    }

    #[inline]
    const fn is_heavy_truck_spec(spec: EngineSpec) -> bool {
        spec.displacement_cc > 8_500
    }

    /// Updates the Phase 4 Custom Engine Builder configuration live (zero heap allocations).
    pub fn set_custom_config(&mut self, cfg: CustomEngineConfig) {
        let clean = cfg.sanitized();
        if self.custom_config == clean {
            return;
        }
        self.custom_config = clean;
        if self.mode == EngineMode::Custom {
            self.reconfigure_active_spec();
        }
    }

    fn reconfigure_active_spec(&mut self) {
        let (spec, slots) = if self.mode == EngineMode::Custom {
            (
                self.custom_config.build_spec(),
                self.custom_config.bank_cylinder_slots(),
            )
        } else {
            (self.mode.spec(), self.mode.bank_cylinder_slots())
        };
        self.active_spec = spec;
        self.active_slots = slots;
        for r in self.intake_runners.iter_mut() {
            r.clear();
        }

        // Clear stale transient state from the previous engine architecture
        self.shift_state = ShiftState::InGear;
        self.shift_cooldown = 0.0;
        self.limiter_active = false;
        self.limiter_cut_now = false;
        self.unburnt_fuel_mass = [0.0; 2];
        self.als_enthalpy_boost = 0.0;
        for pop in &mut self.collector_pops {
            pop.clear();
        }
        self.dyno_pull_phase = DynoPullPhase::Idle;
        self.dyno_pull_timer = 0.0;
        self.dyno_pull_stall_s = 0.0;
        if matches!(self.starter_state, StarterState::Running) {
            self.rpm = self
                .rpm
                .clamp(spec.idle_rpm as f64, spec.redline_rpm as f64);
        }

        let v_plenum = spec.plenum_vol_norm;
        let p_pl = self.plenum_p_avg.clamp(0.32, 0.98);
        self.plenum_mass = p_pl * v_plenum;
        self.plenum_energy = (p_pl * v_plenum) / (GAMMA - 1.0);
        self.iacv_integral = 0.035;

        let is_360 = spec.fuel_cycle.is_360_cycle();
        for (cyl, slot) in self.cylinders.iter_mut().zip(slots.iter()) {
            match *slot {
                None => {
                    cyl.enabled = false;
                    cyl.burn_active = false;
                    cyl.pilot_burn_energy = 0.0;
                    cyl.diesel_premix_energy = 0.0;
                    cyl.late_burble_armed = false;
                    cyl.u_in_slug = 0.0;
                    cyl.u_ex_slug = 0.0;
                }
                Some((_, phase_deg)) => {
                    let theta = if is_360 {
                        ((self.total_crank_deg - phase_deg) * 2.0).rem_euclid(720.0)
                    } else {
                        (self.total_crank_deg - phase_deg).rem_euclid(720.0)
                    };
                    *cyl = ThermoCylinder::new(
                        true,
                        theta,
                        spec.compression_ratio,
                        spec.rod_ratio_lambda,
                    );
                }
            }
        }
    }

    #[inline]
    pub fn set_load_mode(&mut self, load_mode: LoadMode) {
        if self.load_mode != load_mode {
            self.load_mode = load_mode;
            self.gear_idx = 0;
            self.shift_state = ShiftState::InGear;
            self.shift_cooldown = 0.0;
            self.vehicle_speed_mps = 0.0;
        }
    }

    #[inline]
    pub fn set_gearbox(&mut self, gearbox: GearboxType) {
        if self.gearbox != gearbox {
            self.gearbox = gearbox;
            let max_idx = gearbox.num_gears().saturating_sub(1);
            self.gear_idx = self.gear_idx.min(max_idx);
            self.shift_state = ShiftState::InGear;
            self.shift_cooldown = 0.0;
        }
    }

    #[inline]
    pub fn gearbox(&self) -> GearboxType {
        self.gearbox
    }

    #[inline]
    pub fn set_manual_shift_only(&mut self, locked: bool) {
        self.manual_shift_only = locked;
    }

    #[inline]
    pub fn set_induction(&mut self, induction: InductionType) {
        if self.induction != induction {
            self.induction = induction;
            if induction == InductionType::NaturallyAspirated {
                self.turbo_speed_norm = 0.0;
                self.boost_bar = 0.0;
                self.bov_release_env = 0.0;
            }
        }
    }

    #[inline]
    pub fn set_intake_type(&mut self, intake: IntakeType) {
        self.intake_type = intake;
    }

    #[inline]
    pub fn set_exhaust_flow_state(&mut self, flow_state: ExhaustFlowState) {
        self.exhaust_flow = flow_state;
    }

    #[inline]
    pub fn set_intake_runner_length(&mut self, length_m: f32) {
        self.intake_runner_len_m = length_m.clamp(0.10, 0.65);
    }

    #[inline]
    pub fn set_cam_tuning(&mut self, duration_offset_deg: f32, lsa_offset_deg: f32) {
        self.cam_duration_offset_deg = duration_offset_deg.clamp(-16.0, 36.0);
        self.cam_lsa_offset_deg = lsa_offset_deg.clamp(-8.0, 8.0);
    }

    #[inline]
    pub fn set_sim_bridge_state(&mut self, rpm: f64, gear: u8, speed_kmh: f32) {
        self.sim_rpm = rpm.clamp(0.0, 22_000.0);
        self.sim_gear = gear;
        self.sim_speed_kmh = speed_kmh.max(0.0);
    }

    #[inline]
    pub fn boost_bar(&self) -> f32 {
        self.boost_bar
    }

    #[inline]
    pub fn set_analog_throttle(&mut self, pedal: f32) {
        self.analog_throttle = pedal.clamp(0.0, 1.0);
    }

    #[inline]
    pub fn set_jake_brake(&mut self, enabled: bool) {
        self.jake_brake_enabled = enabled;
    }

    #[inline]
    pub fn jake_brake_active(&self) -> bool {
        self.jake_brake_active
    }

    #[inline]
    pub fn set_launch_control(&mut self, enabled: bool) {
        self.launch_control_enabled = enabled;
        if !enabled {
            self.launch_active = false;
            self.launch_cut_now = false;
        }
    }

    #[inline]
    pub fn launch_active(&self) -> bool {
        self.launch_active
    }

    #[inline]
    pub fn wastegate_open(&self) -> f32 {
        self.wastegate_open
    }

    /// Instantly sets engine thermal state (`0.04` = freezing cold-soak ↔ `0.92` = hot track),
    /// directly governing live Arrhenius ignition delay, cold piston-slap clearance, and pipe `c(T)`.
    #[inline]
    pub fn set_exhaust_heat(&mut self, heat: f32) {
        self.exhaust_heat = heat.clamp(0.02, 0.98);
    }

    /// Returns a zero-allocation copy of Cylinder 1's live `P–θ` / `P–V` indicator diagram.
    #[inline]
    pub fn indicator_frame(&self) -> IndicatorFrame {
        self.indicator
    }

    #[inline]
    pub fn set_cylinder_faults(&mut self, faults: [CylinderFault; MAX_CYLINDERS]) {
        self.cyl_faults = faults;
    }

    #[inline]
    pub fn is_cranking(&self) -> bool {
        matches!(self.starter_state, StarterState::Cranking { .. })
    }

    #[inline]
    pub fn is_stopped(&self) -> bool {
        matches!(self.starter_state, StarterState::Stopped)
    }

    #[inline]
    pub fn is_stopping(&self) -> bool {
        matches!(self.starter_state, StarterState::Stopping { .. })
    }

    #[inline]
    pub fn ignition_on(&self) -> bool {
        self.ignition_on
    }

    /// Sets the master ignition key / Start-Stop state (`true` = ON, `false` = OFF).
    /// - Switching ON -> OFF cuts fuel/spark so the engine spins down physically against
    ///   0D compression to `0 RPM` (100% silent).
    /// - Switching OFF -> ON from rest automatically engages the electric starter motor
    ///   for a realistic crank -> staggered catch -> cold fast-idle flare!
    pub fn set_ignition_on(&mut self, on: bool) {
        if self.ignition_on == on {
            return;
        }
        self.ignition_on = on;
        if !on {
            self.limiter_active = false;
            self.limiter_cut_now = false;
            self.jake_brake_active = false;
            self.shift_state = ShiftState::InGear;
            match self.starter_state {
                StarterState::Stopped => {}
                StarterState::Cranking {
                    elapsed,
                    crank_duration,
                    flare_duration,
                    target_crank_rpm,
                    ..
                } => {
                    if self.hold_crank {
                        // Stay dry-cranking without firing while user holds starter button
                        self.starter_state = StarterState::Cranking {
                            elapsed,
                            crank_duration,
                            flare_duration,
                            target_crank_rpm,
                            allow_catch: false,
                        };
                    } else if self.rpm > 18.0 {
                        self.starter_state = StarterState::Stopping { elapsed: 0.0 };
                    } else {
                        self.starter_state = StarterState::Stopped;
                        self.rpm = 0.0;
                    }
                }
                StarterState::Running
                | StarterState::ColdFlare { .. }
                | StarterState::Stopping { .. } => {
                    if self.rpm > 18.0 {
                        self.starter_state = StarterState::Stopping { elapsed: 0.0 };
                    } else {
                        self.starter_state = StarterState::Stopped;
                        self.rpm = 0.0;
                    }
                }
            }
        } else {
            // Turning Ignition ON from OFF: if still spinning fast during shutoff, bump-start
            // straight back into Running instead of grinding the starter pinion at high RPM!
            match self.starter_state {
                StarterState::Stopped => {
                    self.begin_cranking(true, false);
                }
                StarterState::Stopping { .. } => {
                    if self.rpm > (self.active_spec.idle_rpm as f64) * 0.65 {
                        self.starter_state = StarterState::Running;
                    } else {
                        self.begin_cranking(true, false);
                    }
                }
                StarterState::Cranking {
                    elapsed,
                    crank_duration,
                    flare_duration,
                    target_crank_rpm,
                    ..
                } => {
                    // Already dry-cranking -> enable fuel/spark so it catches cleanly right away!
                    self.starter_state = StarterState::Cranking {
                        elapsed,
                        crank_duration: crank_duration.max(elapsed + 0.22),
                        flare_duration,
                        target_crank_rpm,
                        allow_catch: true,
                    };
                }
                StarterState::Running | StarterState::ColdFlare { .. } => {}
            }
        }
    }

    /// Engages or releases manual hold-to-crank starter actuation.
    /// When Ignition is OFF, holding Crank dry-cranks the engine continuously against live
    /// 0D compression without firing (flood-clear / compression test)!
    pub fn set_hold_crank(&mut self, held: bool) {
        if self.hold_crank == held {
            return;
        }
        self.hold_crank = held;
        if held {
            let can_engage = match self.starter_state {
                StarterState::Stopped => true,
                StarterState::Stopping { .. } => {
                    self.rpm <= (self.active_spec.idle_rpm as f64) * 0.65
                }
                _ => false,
            };
            if can_engage {
                self.begin_cranking(self.ignition_on, false);
            }
        } else if let StarterState::Cranking {
            allow_catch: false, ..
        } = self.starter_state
        {
            if self.rpm > 18.0 {
                self.starter_state = StarterState::Stopping { elapsed: 0.0 };
            } else {
                self.starter_state = StarterState::Stopped;
                self.rpm = 0.0;
            }
        }
    }

    fn begin_cranking(&mut self, allow_catch: bool, reset_from_stop: bool) {
        let spec = self.active_spec;
        let is_heavy_truck = spec.displacement_cc > 8_500;
        let is_diesel = spec.fuel_cycle.is_diesel();
        let is_rotary = spec.fuel_cycle == FuelCycle::Rotary;
        let (crank_duration, target_crank_rpm, flare_duration) = if is_heavy_truck {
            (1.25, 138.0, 2.5)
        } else if is_diesel {
            (1.02, 196.0, 2.2)
        } else if is_rotary {
            (1.02, 248.0, 2.3)
        } else if spec.redline_rpm >= 8400.0 {
            (1.02, 226.0, 2.2)
        } else {
            (1.02, 218.0, 2.2)
        };
        self.starter_state = StarterState::Cranking {
            elapsed: 0.0,
            crank_duration,
            flare_duration,
            target_crank_rpm,
            allow_catch,
        };
        if reset_from_stop {
            self.rpm = 18.0;
            self.rpm_rate = 0.0;
            self.exhaust_heat = 0.04;
        }
        self.boost_bar = 0.0;
        self.turbo_speed_norm = 0.0;
        self.bov_release_env = 0.0;
        self.wastegate_open = 0.0;
        self.unburnt_fuel_mass = [0.0; 2];
        self.als_enthalpy_boost = 0.0;
        for pop in &mut self.collector_pops {
            pop.clear();
        }
        self.launch_active = false;
        self.launch_cut_now = false;
        self.dyno_pull_phase = DynoPullPhase::Idle;
        self.dyno_pull_timer = 0.0;
        self.dyno_pull_stall_s = 0.0;
        self.limiter_active = false;
        self.limiter_cut_now = false;
        self.jake_brake_active = false;
        self.gear_idx = 0;
        self.shift_state = ShiftState::InGear;
        self.vehicle_speed_mps = 0.0;
        self.throttle = 0.05;
        self.prev_throttle = 0.05;
        self.iacv_integral = 0.05;
        self.mean_indicated_torque = 0.0;
        for cyl in &mut self.cylinders {
            cyl.burn_active = false;
            cyl.late_burble_armed = false;
        }
    }

    /// Initiates a physical cold-start ignition sequence: electric starter motor cranking
    /// against real 0D cylinder compression -> staggered first-fire catch -> cold-enrichment flare!
    pub fn trigger_cold_start(&mut self) {
        self.ignition_on = true;
        let reset_from_stop = !matches!(self.starter_state, StarterState::Stopped);
        self.begin_cranking(true, reset_from_stop);
    }

    /// Initiates a physical upshift for the active gearbox (`Manual`, `Dct`, or `Auto`).
    pub fn trigger_upshift(&mut self) -> bool {
        if self.load_mode != LoadMode::SixSpeedPull
            || !matches!(self.starter_state, StarterState::Running)
        {
            return false;
        }
        let max_idx = self.gearbox.num_gears().saturating_sub(1);
        if self.gear_idx >= max_idx {
            return false;
        }
        let spec = self.active_spec;
        let idle_rpm = spec.idle_rpm as f64;
        let is_heavy_truck = Self::is_heavy_truck_spec(spec);
        let next_gear = self.gear_idx + 1;
        let ratio_drop = self.gearbox.gear_ratio_for(next_gear, is_heavy_truck)
            / self.gearbox.gear_ratio_for(self.gear_idx, is_heavy_truck);
        let min_drop_margin = if is_heavy_truck { 250.0 } else { 350.0 };
        let target_drop_rpm = (self.rpm * ratio_drop)
            .max(idle_rpm + min_drop_margin)
            .min(self.rpm);
        let kind = self.gearbox;
        let duration = match kind {
            GearboxType::Dct => 0.078,
            GearboxType::Manual => {
                if is_heavy_truck {
                    0.420
                } else {
                    0.275
                }
            }
            GearboxType::Auto => {
                if is_heavy_truck {
                    0.460
                } else {
                    0.330
                }
            }
        };
        self.gear_idx = next_gear;
        self.shift_state = ShiftState::Upshift {
            elapsed: 0.0,
            duration,
            from_rpm: self.rpm,
            to_rpm: target_drop_rpm,
            kind,
        };
        self.shift_cooldown = match kind {
            GearboxType::Dct => 0.16,
            GearboxType::Manual => {
                if is_heavy_truck {
                    0.36
                } else {
                    0.24
                }
            }
            GearboxType::Auto => {
                if is_heavy_truck {
                    0.42
                } else {
                    0.30
                }
            }
        };
        if kind == GearboxType::Dct && !spec.fuel_cycle.is_diesel() {
            let bank = (self.rng.next_u64() as usize) & 1;
            self.collector_pops[bank].trigger(0.95 + 0.45 * self.rng.next_f32());
        }
        true
    }

    /// Initiates a physical rev-matched downshift (`Manual` heel-toe, `Dct` explosive
    /// ITB blip with overshoot & trailing crackle, or `Auto` smooth hydraulic kickdown).
    pub fn trigger_downshift(&mut self) -> bool {
        if self.load_mode != LoadMode::SixSpeedPull
            || self.gear_idx == 0
            || !matches!(self.starter_state, StarterState::Running)
        {
            return false;
        }
        let spec = self.active_spec;
        let redline_rpm = spec.redline_rpm as f64;
        let is_heavy_truck = Self::is_heavy_truck_spec(spec);
        let prev_gear = self.gear_idx - 1;
        let ratio_rise = self.gearbox.gear_ratio_for(prev_gear, is_heavy_truck)
            / self.gearbox.gear_ratio_for(self.gear_idx, is_heavy_truck);
        let redline_guard = if is_heavy_truck { 90.0 } else { 220.0 };
        let target_blip_rpm = (self.rpm * ratio_rise).min(redline_rpm - redline_guard);
        let kind = self.gearbox;
        let (duration, overshoot_rpm, cooldown): (f32, f64, f32) = match kind {
            GearboxType::Dct => (0.118, 220.0, 0.17),
            GearboxType::Manual => (
                if is_heavy_truck { 0.340 } else { 0.230 },
                if is_heavy_truck { 45.0 } else { 105.0 },
                0.28,
            ),
            GearboxType::Auto => (if is_heavy_truck { 0.380 } else { 0.290 }, 0.0, 0.34),
        };
        self.gear_idx = prev_gear;
        self.shift_state = ShiftState::Downshift {
            elapsed: 0.0,
            duration,
            from_rpm: self.rpm,
            to_rpm: target_blip_rpm,
            overshoot_rpm: overshoot_rpm.min((redline_rpm - target_blip_rpm).max(0.0)),
            crackle_fired: false,
            kind,
        };
        self.shift_cooldown = cooldown;
        true
    }

    #[inline]
    pub fn current_gear(&self) -> u8 {
        match self.load_mode {
            LoadMode::SixSpeedPull => (self.gear_idx + 1) as u8,
            LoadMode::SimBridge => self.sim_gear,
            _ => 0,
        }
    }

    #[inline]
    pub fn speed_kmh(&self) -> f32 {
        match self.load_mode {
            LoadMode::SixSpeedPull => (self.vehicle_speed_mps * 3.6) as f32,
            LoadMode::SimBridge => self.sim_speed_kmh,
            _ => 0.0,
        }
    }

    #[inline]
    pub fn mode(&self) -> EngineMode {
        self.mode
    }

    #[inline]
    pub fn rpm(&self) -> f32 {
        self.rpm as f32
    }

    #[inline]
    pub fn throttle(&self) -> f32 {
        self.throttle
    }

    #[inline]
    pub fn exhaust_heat(&self) -> f32 {
        self.exhaust_heat
    }

    #[inline]
    pub fn port_egt_c(&self) -> f32 {
        self.port_egt_c
    }

    #[inline]
    pub fn unburnt_fuel_total(&self) -> f32 {
        self.unburnt_fuel_mass[0] + self.unburnt_fuel_mass[1]
    }

    #[inline]
    pub fn brake_torque_nm(&self) -> f32 {
        self.brake_torque_nm
    }

    #[inline]
    pub fn brake_power_hp(&self) -> f32 {
        self.brake_power_hp
    }

    #[inline]
    pub fn dyno_pull_active(&self) -> bool {
        self.dyno_pull_phase != DynoPullPhase::Idle
    }

    /// Triggers an automated WOT chassis-dyno sweep from low RPM to redline.
    pub fn trigger_dyno_pull(&mut self) {
        let start_rpm = Self::dyno_start_rpm_for(self.active_spec);
        self.load_mode = LoadMode::DynoPull;
        self.ignition_on = true;
        self.starter_state = StarterState::Running;
        self.dyno_pull_phase = DynoPullPhase::Settling;
        self.dyno_pull_timer = 0.0;
        self.dyno_pull_stall_s = 0.0;
        self.dyno_pull_rpm_target = start_rpm;
        self.exhaust_heat = self.exhaust_heat.max(0.55);
    }

    #[inline]
    pub fn bulk_flow_mps(&self) -> f32 {
        self.bulk_flow_mps
    }

    pub fn set_rpm_immediate(&mut self, rpm: f64) {
        let spec = self.active_spec;
        let r = if rpm.is_finite() {
            rpm
        } else {
            spec.idle_rpm as f64
        };
        self.rpm = r.clamp(spec.idle_rpm as f64, spec.redline_rpm as f64);
    }

    /// Immediately places the engine in a completely shut-off (`0 RPM`, silent) state.
    pub fn stop_immediate(&mut self) {
        self.ignition_on = false;
        self.hold_crank = false;
        self.starter_state = StarterState::Stopped;
        self.rpm = 0.0;
        self.rpm_rate = 0.0;
        self.throttle = 0.0;
        self.prev_throttle = 0.0;
        self.bulk_flow_mps = 0.0;
        self.boost_bar = 0.0;
        self.turbo_speed_norm = 0.0;
        self.bov_release_env = 0.0;
        self.wastegate_open = 0.0;
        self.limiter_active = false;
        self.limiter_cut_now = false;
        self.shift_state = ShiftState::InGear;
        self.dyno_pull_phase = DynoPullPhase::Idle;
        self.dyno_pull_timer = 0.0;
        self.dyno_pull_stall_s = 0.0;
        self.unburnt_fuel_mass = [0.0; 2];
        self.als_enthalpy_boost = 0.0;
        for pop in &mut self.collector_pops {
            pop.clear();
        }
        self.brake_torque_nm = 0.0;
        self.brake_power_hp = 0.0;
        self.jake_brake_active = false;
        self.launch_active = false;
        self.launch_cut_now = false;
        self.vehicle_speed_mps = 0.0;
        self.mean_indicated_torque = 0.0;
    }

    /// Places the drivetrain directly into a rolling WOT gear state for roadside Fly-By passes.
    pub fn start_rolling_flyby(&mut self) {
        let spec = self.active_spec;
        let is_heavy_truck = Self::is_heavy_truck_spec(spec);
        let max_idx = self.gearbox.num_gears().saturating_sub(1);
        let start_gear = if is_heavy_truck { 2 } else { 1 }.min(max_idx);
        let start_rpm = (spec.idle_rpm as f64) + 0.52 * ((spec.redline_rpm - spec.idle_rpm) as f64);
        self.load_mode = LoadMode::SixSpeedPull;
        self.gear_idx = start_gear;
        self.shift_state = ShiftState::InGear;
        self.shift_cooldown = 0.0;
        self.ignition_on = true;
        self.starter_state = StarterState::Running;
        self.rpm = start_rpm.clamp(spec.idle_rpm as f64, spec.redline_rpm as f64);
        let ratio = self.gearbox.gear_ratio_for(start_gear, is_heavy_truck);
        let top_ratio = self.gearbox.top_gear_ratio_for(is_heavy_truck);
        let k_g = (spec.v_top_mps / (spec.redline_rpm as f64)) * (top_ratio / ratio);
        self.vehicle_speed_mps = (self.rpm * k_g).max(0.0);
        self.exhaust_heat = self.exhaust_heat.max(0.62);
    }

    #[inline]
    pub fn step(&mut self, target_rpm: f32, hold_to_rev: bool) -> EngineStepOutput {
        self.step_coupled(target_rpm, hold_to_rev, &[0.0; MAX_CYLINDERS])
    }

    #[inline]
    pub fn step_coupled(
        &mut self,
        target_rpm: f32,
        hold_to_rev: bool,
        primary_bwd_waves: &[f32; MAX_CYLINDERS],
    ) -> EngineStepOutput {
        let dt = 1.0 / self.sample_rate;
        let dt_f32 = self.dt_f32;
        let spec = self.active_spec;
        let idle_rpm = spec.idle_rpm as f64;
        let redline_rpm = spec.redline_rpm as f64;
        let target_rpm = if target_rpm.is_finite() {
            (target_rpm as f64).clamp(idle_rpm, redline_rpm)
        } else {
            idle_rpm
        };
        let cr = spec.compression_ratio;
        let lambda = spec.rod_ratio_lambda;
        let v_plenum = spec.plenum_vol_norm;
        let is_diesel = spec.fuel_cycle.is_diesel();
        let diesel_inj = self.mode.diesel_injection();
        let is_rotary = spec.fuel_cycle == FuelCycle::Rotary;
        let is_two_stroke = spec.fuel_cycle == FuelCycle::TwoStroke;
        let is_360_cycle = spec.fuel_cycle.is_360_cycle();
        let is_heavy_truck = Self::is_heavy_truck_spec(spec);
        let eff_cyl_count = if is_360_cycle {
            (spec.num_cylinders as f32) * 2.0
        } else {
            spec.num_cylinders as f32
        };

        // Automated Dyno Pull state machine (settle at low sweep RPM -> 5.2 s 100% WOT sweep -> lift off)
        if self.load_mode != LoadMode::DynoPull
            || !matches!(self.starter_state, StarterState::Running)
        {
            self.dyno_pull_phase = DynoPullPhase::Idle;
            self.dyno_pull_stall_s = 0.0;
        }
        let dyno_start_rpm = Self::dyno_start_rpm_for(spec);
        let mut dyno_auto_wot = false;
        match self.dyno_pull_phase {
            DynoPullPhase::Idle => {}
            DynoPullPhase::Settling => {
                self.dyno_pull_timer += dt_f32;
                self.dyno_pull_rpm_target = dyno_start_rpm;
                if self.dyno_pull_timer >= 0.45
                    || ((self.rpm - dyno_start_rpm).abs() < 120.0 && self.dyno_pull_timer >= 0.18)
                {
                    self.dyno_pull_phase = DynoPullPhase::Sweeping;
                    self.dyno_pull_timer = 0.0;
                    self.dyno_pull_stall_s = 0.0;
                    self.dyno_pull_rpm_target = self.rpm.max(dyno_start_rpm);
                }
            }
            DynoPullPhase::Sweeping => {
                dyno_auto_wot = true;
                let sweep_rate_rpm_s = ((redline_rpm - dyno_start_rpm) / 5.2).max(180.0);
                self.dyno_pull_rpm_target =
                    (self.dyno_pull_rpm_target + sweep_rate_rpm_s * dt).min(redline_rpm);
                let target_at_red = self.dyno_pull_rpm_target >= redline_rpm - 20.0;
                if target_at_red {
                    self.dyno_pull_stall_s += dt_f32;
                }
                // Finish once RPM hits redline — or cleanly exit after 1.2 s if dead cylinders
                // or heavy friction prevent reaching redline (never hangs at 100% WOT!).
                if (self.rpm >= redline_rpm - 35.0 && target_at_red)
                    || self.dyno_pull_stall_s >= 1.2
                {
                    self.dyno_pull_phase = DynoPullPhase::Idle;
                    self.dyno_pull_stall_s = 0.0;
                    dyno_auto_wot = false;
                }
            }
        }

        // Effective driver accelerator pedal (`0.0..=1.0`): Spacebar / Hold-to-Rev / Dyno Pull = 100% WOT,
        // otherwise continuous Analog Throttle Pedal slider!
        let driver_pedal: f32 = if hold_to_rev || dyno_auto_wot {
            1.0
        } else {
            self.analog_throttle.clamp(0.0, 1.0)
        };
        let pedal_active = driver_pedal > 0.01;

        // 0. Ignition ON/OFF, Shutoff Spin-Down, Electric Starter Cranking & Cold Flare
        if matches!(self.starter_state, StarterState::Stopped) {
            self.rpm = 0.0;
            self.rpm_rate = 0.0;
            self.throttle = 0.0;
            self.prev_throttle = 0.0;
            self.bulk_flow_mps = 0.0;
            self.boost_bar = 0.0;
            self.turbo_speed_norm = 0.0;
            self.bov_release_env = 0.0;
            self.wastegate_open = 0.0;
            self.vgt_vane_pos = 0.85;
            self.indicator.p_bar.fill(1.0);
            self.indicator.p_in_port_bar.fill(1.0);
            self.indicator.p_ex_port_bar.fill(1.0);
            self.indicator.in_lift.fill(0.0);
            self.indicator.ex_lift.fill(0.0);
            self.indicator.peak_p_bar = 1.0;
            self.indicator.peak_dp_per_ms = 0.0;
            self.indicator.backpressure_bar = 0.0;
            self.indicator.trapped_ve_pct = 0.0;
            self.jake_brake_active = false;
            self.launch_active = false;
            self.launch_cut_now = false;
            self.vehicle_speed_mps = 0.0;
            self.mean_indicated_torque = 0.0;
            self.brake_torque_nm = 0.0;
            self.brake_power_hp = 0.0;
            self.unburnt_fuel_mass = [0.0; 2];
            self.als_enthalpy_boost = 0.0;
            self.turbo_pulse_env = 0.0;
            self.intake_snap_env = 0.0;
            for pop in &mut self.collector_pops {
                pop.clear();
            }
            let cool_alpha = 1.0 - (-dt_f32 / 8.0).exp();
            self.exhaust_heat += (0.02 - self.exhaust_heat) * cool_alpha;
            self.port_egt_c += (22.0 - self.port_egt_c) * cool_alpha;

            // Passively damp any lingering primary waveguide echo smoothly to exact 0.0 (zero click)
            let mut primary_fwd_waves = [0.0f32; MAX_CYLINDERS];
            for i in 0..MAX_CYLINDERS {
                let raw = primary_bwd_waves[i];
                let w = if raw.is_finite() {
                    raw.clamp(-6.0, 6.0)
                } else {
                    0.0
                };
                primary_fwd_waves[i] = if w.abs() > 1e-6 { 0.72 * w } else { 0.0 };
            }
            return EngineStepOutput {
                primary_fwd_waves,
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
                crank_deg: (self.total_crank_deg % 3600.0) as f32,
                gear: self.current_gear(),
                gear_ratio_norm: 0.0,
                speed_kmh: 0.0,
                throttle: 0.0,
                exhaust_heat: self.exhaust_heat,
                bulk_flow_mps: 0.0,
                fuel_cycle: spec.fuel_cycle,
                diesel_injection: diesel_inj,
                induction: self.induction,
                intake_type: self.intake_type,
                boost_bar: 0.0,
                turbo_speed_norm: 0.0,
                turbo_pulse_env: 0.0,
                bov_release_env: 0.0,
                wastegate_open: 0.0,
                vgt_vane_pos: self.vgt_vane_pos,
                vtec_blend: 0.0,
                starter_motor_env: 0.0,
                starter_load: 0.0,
                jake_brake_active: false,
                launch_active: false,
            };
        }

        let mut starter_motor_env = 0.0f32;
        let mut starter_load = 0.0f32;
        let mut is_stopping = false;
        let mut crank_target_rpm_opt: Option<f64> = None;
        let mut crank_catch_window = false;
        let mut cold_flare_target_rpm: Option<f64> = None;
        let mut cold_catch_bark_thr: Option<f32> = None;
        let mut cold_spark_retard_deg: f64 = 0.0;

        match self.starter_state {
            StarterState::Stopped => unreachable!(),
            StarterState::Stopping { mut elapsed } => {
                is_stopping = true;
                elapsed += dt_f32;
                if self.rpm <= 18.0 || elapsed >= 4.5 {
                    self.starter_state = StarterState::Stopped;
                    self.rpm = 0.0;
                    self.rpm_rate = 0.0;
                } else {
                    self.starter_state = StarterState::Stopping { elapsed };
                }
            }
            StarterState::Running => {}
            StarterState::Cranking {
                mut elapsed,
                crank_duration,
                flare_duration,
                target_crank_rpm,
                allow_catch,
            } => {
                elapsed += dt_f32;
                starter_motor_env = (elapsed / 0.042).clamp(0.0, 1.0);
                crank_target_rpm_opt = Some(target_crank_rpm);
                let catch_start = (crank_duration - 0.14).max(0.12);
                crank_catch_window = allow_catch && elapsed >= catch_start;

                // Automatic Bendix overrunning-clutch disengage once combustion accelerates
                // crankshaft past starter no-load speed (or safety fallback timeout).
                let caught_by_combustion =
                    crank_catch_window && self.rpm >= target_crank_rpm * 1.45;
                let catch_timeout = allow_catch && elapsed >= crank_duration + 0.18;
                if caught_by_combustion || catch_timeout {
                    let peak_rpm = if is_diesel {
                        (idle_rpm * 1.42)
                            .max(idle_rpm + 180.0)
                            .min(redline_rpm * 0.85)
                    } else {
                        (idle_rpm * 1.85)
                            .max(idle_rpm + 450.0)
                            .min((idle_rpm + 1600.0).min(redline_rpm * 0.82))
                    };
                    self.starter_state = StarterState::ColdFlare {
                        elapsed: 0.0,
                        duration: flare_duration,
                        peak_rpm,
                    };
                    starter_motor_env = 0.0;
                    crank_target_rpm_opt = None;
                } else {
                    self.starter_state = StarterState::Cranking {
                        elapsed,
                        crank_duration,
                        flare_duration,
                        target_crank_rpm,
                        allow_catch,
                    };
                }
            }
            StarterState::ColdFlare {
                mut elapsed,
                duration,
                peak_rpm,
            } => {
                if pedal_active {
                    self.starter_state = StarterState::Running;
                } else {
                    elapsed += dt_f32;
                    if elapsed >= duration {
                        self.starter_state = StarterState::Running;
                    } else {
                        let u = (elapsed / duration).clamp(0.0, 1.0);
                        // Explosive cold-enrichment catch bark until reaching ~88% of flare peak,
                        // then smooth fast-idle decay down to warm factory idle!
                        if elapsed < 0.58 && self.rpm < peak_rpm * 0.88 {
                            cold_catch_bark_thr = Some(if is_diesel { 0.72 } else { 0.58 });
                            cold_flare_target_rpm = Some(peak_rpm);
                        } else {
                            let decay =
                                (-(elapsed - 0.32).max(0.0) / (duration * 0.36)).exp() as f64;
                            cold_flare_target_rpm = Some(idle_rpm + (peak_rpm - idle_rpm) * decay);
                        }
                        // Cold catalyst-heating ignition retard on petrol/rotary -> crisp cold bark!
                        if !is_diesel {
                            cold_spark_retard_deg = 6.5 * (1.0 - u as f64);
                        }
                        self.starter_state = StarterState::ColdFlare {
                            elapsed,
                            duration,
                            peak_rpm,
                        };
                    }
                }
            }
        }
        let is_cranking = crank_target_rpm_opt.is_some();

        // 1. Multi-Transmission Gearshift State Machine (Manual / DCT / Auto) & Rev Limiter
        if self.shift_cooldown > 0.0 {
            self.shift_cooldown = (self.shift_cooldown - dt_f32).max(0.0);
        }

        let mut shift_spark_cut = false;
        let mut shift_throttle_override: Option<f32> = None;
        let mut shift_fast_itb_blip = false;
        let mut shift_spark_retard_deg: f64 = 0.0;
        let mut shift_downshift_late_pop = false;
        let mut shift_override_rpm: Option<f64> = None;

        let launch_eligible = self.launch_control_enabled
            && !is_cranking
            && !is_stopping
            && matches!(self.starter_state, StarterState::Running)
            && driver_pedal > 0.50
            && (self.load_mode == LoadMode::Neutral
                || (self.load_mode == LoadMode::SixSpeedPull && self.gear_idx == 0));
        let launch_holding_clutch =
            launch_eligible && self.load_mode == LoadMode::SixSpeedPull && self.gear_idx == 0;

        if self.load_mode == LoadMode::SixSpeedPull
            && !is_cranking
            && !is_stopping
            && !launch_holding_clutch
        {
            let max_idx = self.gearbox.num_gears().saturating_sub(1);
            match self.shift_state {
                ShiftState::InGear => {
                    if !self.manual_shift_only {
                        let auto_downshift_frac = match self.gearbox {
                            // Aggressive M-DCT / F1-DCT downshifts higher in the rev band (~62%)
                            GearboxType::Dct => 0.62,
                            GearboxType::Manual => 0.54,
                            GearboxType::Auto => 0.48,
                        };
                        // Load-dependent upshift schedule: part-throttle shifts comfortably earlier,
                        // WOT (>88% pedal) pulls all the way to redline!
                        let upshift_rpm = if driver_pedal >= 0.88 {
                            redline_rpm - (if is_heavy_truck { 55.0 } else { 110.0 })
                        } else {
                            idle_rpm
                                + (redline_rpm - idle_rpm) * (0.44 + 0.54 * driver_pedal as f64)
                        };
                        if pedal_active
                            && self.gear_idx < max_idx
                            && self.rpm >= upshift_rpm
                            && self.shift_cooldown <= 0.0
                        {
                            self.trigger_upshift();
                            if self.gearbox == GearboxType::Dct && !is_diesel {
                                shift_spark_cut = true;
                            }
                        } else if !pedal_active
                            && self.gear_idx > 0
                            && self.rpm <= idle_rpm + (redline_rpm - idle_rpm) * auto_downshift_frac
                            && self.shift_cooldown <= 0.0
                        {
                            self.trigger_downshift();
                        }
                    }
                }
                ShiftState::Upshift {
                    mut elapsed,
                    duration,
                    from_rpm,
                    to_rpm,
                    kind,
                } => {
                    elapsed += dt_f32;
                    let u = (elapsed / duration).clamp(0.0, 1.0);
                    match kind {
                        GearboxType::Dct => {
                            // Lightning 78 ms DCT flat-shift: pinned throttle + crisp spark-cut torque swap
                            let s = u * u * (3.0 - 2.0 * u);
                            shift_override_rpm = Some(from_rpm + (to_rpm - from_rpm) * (s as f64));
                            shift_throttle_override = Some(1.0);
                            shift_spark_cut = !is_diesel && u < 0.68;
                            if !is_diesel && (0.68..0.88).contains(&u) {
                                shift_spark_retard_deg = 14.0;
                            }
                        }
                        GearboxType::Manual => {
                            // Authentic H-pattern 6MT: driver lifts throttle, clutch opens, natural drop, back on WOT
                            let s = u * u * (3.0 - 2.0 * u);
                            shift_override_rpm = Some(from_rpm + (to_rpm - from_rpm) * (s as f64));
                            shift_throttle_override = Some(if u < 0.82 { 0.0 } else { 1.0 });
                        }
                        GearboxType::Auto => {
                            // Smooth torque-converter clutch-to-clutch hydraulic overlap (zero bang/cut!)
                            let s = 0.5 - 0.5 * (std::f32::consts::PI * u).cos();
                            shift_override_rpm = Some(from_rpm + (to_rpm - from_rpm) * (s as f64));
                            shift_throttle_override = Some(if u < 0.75 { 0.72 } else { 1.0 });
                            if u < 0.75 {
                                shift_spark_retard_deg = 16.0;
                            }
                        }
                    }
                    if elapsed >= duration {
                        self.shift_state = ShiftState::InGear;
                    } else {
                        self.shift_state = ShiftState::Upshift {
                            elapsed,
                            duration,
                            from_rpm,
                            to_rpm,
                            kind,
                        };
                    }
                }
                ShiftState::Downshift {
                    mut elapsed,
                    duration,
                    from_rpm,
                    to_rpm,
                    overshoot_rpm,
                    mut crackle_fired,
                    kind,
                } => {
                    elapsed += dt_f32;
                    let u = (elapsed / duration).clamp(0.0, 1.0);
                    match kind {
                        GearboxType::Dct => {
                            // ICONIC E92 M3 M-DCT / GTS DOWNSHIFT:
                            // 1) Front-loaded clutch-open RPM whip (0..0.56) briefly overshooting by +220 RPM
                            // 2) Instant 8-ITB 100% throttle snap (0..0.48) -> explosive carbon-airbox "BWAAP!"
                            // 3) Trailing MSS60 spark-retard + hot collector crackle (0.48..0.88) -> "BRAP-POP!"
                            let peak_rpm = to_rpm + overshoot_rpm;
                            let rpm_now = if u < 0.56 {
                                let t = u / 0.56;
                                let whip = 1.0 - (1.0 - t).powf(2.35);
                                from_rpm + (peak_rpm - from_rpm) * (whip as f64)
                            } else {
                                let t = (u - 0.56) / 0.44;
                                let settle = t * t * (3.0 - 2.0 * t);
                                peak_rpm + (to_rpm - peak_rpm) * (settle as f64)
                            };
                            shift_override_rpm = Some(rpm_now);

                            if u < 0.48 {
                                shift_throttle_override = Some(1.0);
                                shift_fast_itb_blip = true;
                            } else {
                                shift_throttle_override = Some(0.0);
                                // Trailing-edge MSS60 retarded ignition right as ITBs snap shut (petrol/rotary only!)
                                if !is_diesel && u < 0.88 {
                                    shift_spark_retard_deg = 28.0;
                                    shift_downshift_late_pop = true;
                                }
                                if !is_diesel && !crackle_fired && u >= 0.54 {
                                    crackle_fired = true;
                                    let heat_scale =
                                        (0.45 + 0.55 * self.exhaust_heat).clamp(0.4, 1.0);
                                    let b0 = (self.rng.next_u64() as usize) & 1;
                                    self.collector_pops[b0]
                                        .trigger((0.92 + 0.42 * self.rng.next_f32()) * heat_scale);
                                    // Subtle second-bank harmonic crackle for rich dual-bank M-DCT bark
                                    if self.rng.next_f32() < 0.65 {
                                        self.collector_pops[1 - b0].trigger(
                                            (0.55 + 0.35 * self.rng.next_f32()) * heat_scale,
                                        );
                                    }
                                }
                            }
                        }
                        GearboxType::Manual => {
                            // Human heel-toe downshift: brief clutch-in pause -> 92% stab -> mild overshoot -> bite
                            let peak_rpm = to_rpm + overshoot_rpm;
                            let rpm_now = if u < 0.66 {
                                let t = u / 0.66;
                                let s = t * t * (3.0 - 2.0 * t);
                                from_rpm + (peak_rpm - from_rpm) * (s as f64)
                            } else {
                                let t = (u - 0.66) / 0.34;
                                let s = t * t * (3.0 - 2.0 * t);
                                peak_rpm + (to_rpm - peak_rpm) * (s as f64)
                            };
                            shift_override_rpm = Some(rpm_now);
                            shift_throttle_override =
                                Some(if (0.08..0.60).contains(&u) { 0.92 } else { 0.0 });
                            if !is_diesel && !crackle_fired && u >= 0.68 && self.exhaust_heat > 0.42
                            {
                                crackle_fired = true;
                                if self.rng.next_f32() < 0.50 {
                                    let b = (self.rng.next_u64() as usize) & 1;
                                    self.collector_pops[b]
                                        .trigger(0.45 + 0.30 * self.rng.next_f32());
                                }
                            }
                        }
                        GearboxType::Auto => {
                            // Smooth cushioned hydraulic downshift (no violent overshoot, no bang)
                            let s = 0.5 - 0.5 * (std::f32::consts::PI * u).cos();
                            shift_override_rpm = Some(from_rpm + (to_rpm - from_rpm) * (s as f64));
                            shift_throttle_override = Some(if u < 0.52 { 0.36 } else { 0.0 });
                        }
                    }

                    if elapsed >= duration {
                        self.shift_state = ShiftState::InGear;
                    } else {
                        self.shift_state = ShiftState::Downshift {
                            elapsed,
                            duration,
                            from_rpm,
                            to_rpm,
                            overshoot_rpm,
                            crackle_fired,
                            kind,
                        };
                    }
                }
            }
        } else {
            self.shift_state = ShiftState::InGear;
        }

        // Motorsport hard-cut ignition rev limiter (real rhythmic bounce, not a buzzer)
        if self.rpm >= redline_rpm - 20.0 && shift_override_rpm.is_none() {
            self.limiter_active = true;
        } else if self.rpm < redline_rpm - 140.0 {
            self.limiter_active = false;
            self.limiter_cut_now = false;
        }
        if self.limiter_active {
            let prev_cut = self.limiter_cut_now;
            self.limiter_phase = (self.limiter_phase + spec.limiter_hz * dt_f32).fract();
            self.limiter_cut_now = self.limiter_phase < 0.62;
            // Petrol hard spark-cut bangs unburned fuel in the hot collector; diesel governor cleanly cuts fuel!
            if !is_diesel
                && prev_cut
                && !self.limiter_cut_now
                && self.exhaust_heat > 0.35
                && self.rng.next_f32() < 0.55
            {
                let bank = (self.rng.next_u64() as usize) & 1;
                self.collector_pops[bank].trigger(0.85 + 0.45 * self.rng.next_f32());
            }
        }
        // 2-Step Launch Control / Anti-Lag (ALS):
        // Active at standstill (Neutral or 1st gear with clutch held) when armed & throttle > 50%!
        // Rapidly bounces spark-cut (~21 Hz) with -30° ignition retard -> rhythmic collector bangs
        // & live standstill turbo spool (+0.8–1.05 bar boost on the line!).
        let launch_target_rpm =
            idle_rpm + (if is_diesel { 0.44 } else { 0.47 }) * (redline_rpm - idle_rpm);
        let mut launch_spark_retard_deg: f64 = 0.0;
        if launch_eligible && self.rpm >= launch_target_rpm - 110.0 {
            self.launch_active = true;
            let als_hz = if is_diesel { 16.0 } else { 21.5 };
            self.launch_phase = (self.launch_phase + als_hz * dt_f32).fract();
            // Hard-clamp above launch_target_rpm + 65 so 2-Step locks tightly on target RPM
            // even under full +1.1 bar standstill boost in Neutral!
            self.launch_cut_now = self.rpm > launch_target_rpm + 65.0 || self.launch_phase < 0.66;
            if !is_diesel {
                launch_spark_retard_deg = 30.0;
            }
        } else {
            self.launch_active = launch_eligible && self.rpm >= launch_target_rpm - 320.0;
            self.launch_cut_now = false;
        }

        let ignition_cut = is_stopping
            || (is_cranking && !crank_catch_window)
            || self.limiter_cut_now
            || self.launch_cut_now
            || shift_spark_cut;

        // Diesel Jacobs Compression-Release Engine Brake ("Jake Brake"):
        // Engages on off-throttle overrun above idle + 150 RPM, opening exhaust valves near
        // Compression TDC to blast ~45-bar compressed air straight into the 1D exhaust waveguide!
        let jake_active = is_diesel
            && self.jake_brake_enabled
            && !is_cranking
            && !is_stopping
            && matches!(self.starter_state, StarterState::Running)
            && driver_pedal < 0.05
            && self.rpm > idle_rpm + 150.0;
        self.jake_brake_active = jake_active;

        // Subtle organic idle breath (±10 RPM)
        let wander_alpha = (dt / 0.65).min(0.05);
        self.idle_wander += (self.rng.next_f64_signed() * 10.0 - self.idle_wander) * wander_alpha;
        let idle_weight = (1.0 - ((self.rpm - idle_rpm) / 500.0).clamp(0.0, 1.0)).powi(2);

        // 2. Smooth PI Idle Air Control Valve (IACV) + Analog Throttle / ITB Actuator Control
        let dyno_settle_target = if self.dyno_pull_phase == DynoPullPhase::Settling {
            Some(self.dyno_pull_rpm_target)
        } else {
            None
        };
        let eff_target_rpm = cold_flare_target_rpm
            .or(dyno_settle_target)
            .unwrap_or(target_rpm);
        let cmd_throttle: f32 = if is_stopping {
            0.0
        } else if is_cranking {
            // Cold-start IACV opens wide during cranking so cylinders draw full air & real compression!
            if crank_catch_window {
                0.56
            } else {
                0.52
            }
        } else if let Some(ov) = shift_throttle_override {
            ov
        } else if let Some(bark_thr) = cold_catch_bark_thr {
            bark_thr
        } else if self.load_mode == LoadMode::SimBridge {
            // Live external sim (e.g. BeamNG OutGauge): obey real sim pedal directly so
            // high-RPM engine braking / overrun produces authentic 0% throttle pops & BOV flutter,
            // with minimal idle-air bypass only at idle speeds when the sim engine is running.
            if driver_pedal > 0.015 {
                driver_pedal
            } else if self.sim_rpm > 120.0 && self.rpm < idle_rpm + 120.0 {
                0.04
            } else {
                0.0
            }
        } else if pedal_active {
            driver_pedal
        } else if self.load_mode == LoadMode::SixSpeedPull && self.gear_idx > 0 {
            0.0
        } else {
            let eff_target = eff_target_rpm + self.idle_wander * idle_weight;
            let err = eff_target - self.rpm;
            if err < -260.0 {
                0.0
            } else {
                // Smooth PI IACV butterfly trim calibrated for tight factory idle lock across I4/V6/V8
                self.iacv_integral =
                    (self.iacv_integral + (err as f32) * 0.00022 * dt_f32).clamp(0.002, 0.45);
                let p_term = (err * 0.00012) as f32;
                (self.iacv_integral + p_term).clamp(0.0, 1.0)
            }
        };

        // Physical throttle-body actuation lag governed by active `IntakeType`:
        // - Open ITBs: 6.5 ms razor-sharp direct velocity-stack butterflies
        // - ITB + Carbon Plenum: 8.5 ms motorsport individual throttles
        // - Cone / Cold Air Intake: 20 ms single throttle body
        // - Stock Airbox: 24 ms damped factory single throttle
        let thr_tau = if shift_fast_itb_blip {
            0.0065
        } else {
            match self.intake_type {
                IntakeType::OpenItbs => 0.0065,
                IntakeType::ItbCarbonPlenum => 0.0085,
                IntakeType::ConeFilter | IntakeType::ColdAirIntake => 0.020,
                IntakeType::StockAirbox => 0.024,
            }
        };
        let alpha_thr = 1.0 - (-dt_f32 / thr_tau).exp();
        self.prev_throttle = self.throttle;
        self.throttle += (cmd_throttle - self.throttle) * alpha_thr;

        // 3. Advance crankshaft
        let deg_step = self.rpm * 6.0 * dt;
        self.total_crank_deg += deg_step;

        // 4. Shared Intake Plenum <-> Upstream Charge Air (`1.0 bar + boost_bar`) via Throttle / ITB
        //    - Real high-flow intake filter/duct pressure drop (`StockAirbox` vs `Cone`/`CAI`/`OpenItbs`)
        //    - Adiabatic intercooler charge-air temperature rise (`IAT`) under sustained boost
        //    - Petrol: butterfly throttle restricts intake airflow at idle/part-load (vacuum)
        //    - Diesel: UNTHROTTLED wide-open air induction (always >= 1.0 bar; torque controlled by fuel!)
        let flow_sq = (self.bulk_flow_mps / 82.0).clamp(0.0, 1.65).powi(2);
        let intake_drop_k = match self.intake_type {
            IntakeType::StockAirbox => 0.036,
            IntakeType::ConeFilter => 0.018,
            IntakeType::ColdAirIntake => 0.012,
            IntakeType::ItbCarbonPlenum => 0.006,
            IntakeType::OpenItbs => 0.002,
        };
        let p_upstream = (P_ATM + self.boost_bar - intake_drop_k * flow_sq).clamp(0.84, 3.25);
        let p_plenum = (((GAMMA - 1.0) * self.plenum_energy) / v_plenum).clamp(0.05, 3.25);
        let t_plenum =
            (((GAMMA - 1.0) * self.plenum_energy) / self.plenum_mass.max(0.02)).clamp(0.75, 1.75);

        let cyl_flow_scale = eff_cyl_count / 6.0;
        // Individual throttle bodies sit directly on each intake port -> equalize cylinder air
        // immediately on tip-in & DCT blips for explosive velocity-stack / carbon-airbox attack!
        let itb_blip_mult = if shift_fast_itb_blip {
            2.35
        } else {
            match self.intake_type {
                IntakeType::OpenItbs if self.throttle > 0.16 => 2.05,
                IntakeType::ItbCarbonPlenum if self.throttle > 0.20 => 1.75,
                _ => 1.0,
            }
        };
        let thr_area = if is_diesel {
            2.65
        } else {
            0.00012 + 2.45 * itb_blip_mult * self.throttle.powf(1.55)
        };
        let dp_thr = p_upstream - p_plenum;
        let cai_cool = if self.intake_type == IntakeType::ColdAirIntake {
            0.035
        } else {
            0.0
        };
        let iat_temp = (1.0 + 0.22 * self.boost_bar.max(0.0) * (0.65 + 0.35 * self.exhaust_heat)
            - cai_cool)
            .clamp(0.95, 1.95);
        let rho_thr = if dp_thr >= 0.0 {
            p_upstream / iat_temp
        } else {
            p_plenum / t_plenum
        };
        let dm_thr_raw = thr_area
            * (940.0 * cyl_flow_scale)
            * dp_thr.signum()
            * (dp_thr.abs() * rho_thr).sqrt()
            * dt_f32;
        let dm_thr_max = (dp_thr.abs() * v_plenum / (GAMMA * t_plenum)).max(1e-5) * 0.45;
        let dm_thr = dm_thr_raw.clamp(-dm_thr_max, dm_thr_max);
        let t_thr_up = if dm_thr >= 0.0 { iat_temp } else { t_plenum };
        self.plenum_mass = (self.plenum_mass + dm_thr).max(0.06);
        self.plenum_energy = (self.plenum_energy + GAMMA * t_thr_up * dm_thr).max(0.08);

        let target_plenum_e = (self.plenum_mass * 1.02) / (GAMMA - 1.0);
        self.plenum_energy += (target_plenum_e - self.plenum_energy) * (dt_f32 * 22.0).min(0.1);

        // 5. Step all active 0D thermodynamic cylinders
        let slots = self.active_slots;
        let rpm_norm =
            ((self.rpm - idle_rpm) / (redline_rpm - idle_rpm).max(1.0)).clamp(0.0, 1.0) as f32;
        // Pneumatic-valve race engines (MotoGP 14.5k / F1 V10 18.5k RPM): strictly `0.0` for all
        // factory engines `<= 9,500 RPM`! Models extreme `315°+` cam overlap, `48° BTDC` high-RPM
        // ignition advance, active telescoping trumpets, and >115% top-end resonant VE.
        let pneu_race_f = if !is_diesel && !is_rotary && !is_two_stroke {
            ((spec.redline_rpm - 9_500.0) / 8_500.0).clamp(0.0, 1.15)
        } else {
            0.0
        };
        let ign_advance_deg = if is_diesel {
            // Compression-ignition injection timing: real Bosch EDC / Cummins KSB advances injection
            // by ~4.5° when cold so the longer Arrhenius delay still ignites right near TDC!
            let cold_adv = 4.5 * (1.0 - self.exhaust_heat).clamp(0.0, 1.0);
            (3.5 + cold_adv + 9.0 * rpm_norm) as f64
        } else {
            let pneu_adv = 18.0 * pneu_race_f * rpm_norm;
            ((12.0 + 18.0 * rpm_norm + pneu_adv) as f64
                - shift_spark_retard_deg
                - cold_spark_retard_deg
                - launch_spark_retard_deg)
                .clamp(-24.0, 50.0)
        };
        let cyl_amp_scale = (6.0 / eff_cyl_count).sqrt() * spec.displacement_scale;

        let in_overrun = self.throttle < 0.06
            && self.rpm > 1750.0
            && self.rpm_rate < -260.0
            && self.exhaust_heat > 0.28;

        let mut primary_fwd_waves = [0.0f32; MAX_CYLINDERS];
        let mut total_indicated_torque = 0.0f64;
        let mut block_shock_sum = 0.0f32;
        let mut block_pressure_ac_sum = 0.0f32;
        let mut block_pressure_jerk_sum = 0.0f32;
        let mut piston_slap_sum = 0.0f32;
        let mut valve_seat_sum = 0.0f32;
        let mut draper_exc_sum = 0.0f32;
        let mut peak_burn_temp = 0.0f32;
        let mut injector_impulse_sum = 0.0f32;
        let mut exhaust_mass_flow_sum = 0.0f32;
        let mut intake_mass_flow_sum = 0.0f32;
        let mut intake_ram_pulse_sum = 0.0f32;

        // Physical structural scaling constants derived directly from engine geometry:
        // - Piston crown area `A_p ∝ B²` converts in-cylinder pressure (bar) into axial gas force!
        // - Band-limited 3.4 kHz derivative smoothing gives sample-rate-independent `d²P/dt²`!
        let bore_area_norm = (spec.bore_mm / 84.0).powi(2).clamp(0.45, 2.6);
        let dp_smooth_alpha =
            (1.0 - (-2.0 * std::f32::consts::PI * 3_400.0 * dt_f32).exp()).clamp(0.05, 0.9);
        let dtheta_cyl = (self.rpm * 6.0 * dt) * if is_360_cycle { 2.0 } else { 1.0 };
        let has_poppet_valves = spec.fuel_cycle.has_poppet_valves();
        let cold_clearance_mult = 1.0 + 0.35 * (1.0 - self.exhaust_heat).clamp(0.0, 1.0);

        // Physical high-cam VTEC switchover (Honda F20C @ 6000 RPM):
        // Crisp 140 RPM hydraulic pin engagement snaps onto the high-lift lobe -> unmistakable
        // intake & exhaust bark transition at 6000 RPM!
        let vtec_blend = match spec.vtec_rpm {
            Some(v_rpm) => ((self.rpm as f32 - (v_rpm - 50.0)) / 140.0).clamp(0.0, 1.0),
            None => 0.0,
        };
        let (eff_evo, eff_evc, eff_ivo, eff_ivc) = if has_poppet_valves {
            let cam_hd = 0.5 * (self.cam_duration_offset_deg as f64);
            let cam_lsa = self.cam_lsa_offset_deg as f64;
            (
                (spec.evo_deg - 11.0 * (vtec_blend as f64) - cam_hd - cam_lsa).clamp(70.0, 175.0),
                (spec.evc_deg + 11.0 * (vtec_blend as f64) + cam_hd - cam_lsa).clamp(350.0, 445.0),
                (spec.ivo_deg - 16.0 * (vtec_blend as f64) - cam_hd + cam_lsa).clamp(275.0, 370.0),
                (spec.ivc_deg + 22.0 * (vtec_blend as f64) + cam_hd + cam_lsa).clamp(545.0, 665.0),
            )
        } else {
            (
                spec.evo_deg - 11.0 * (vtec_blend as f64),
                spec.evc_deg + 11.0 * (vtec_blend as f64),
                spec.ivo_deg - 16.0 * (vtec_blend as f64),
                spec.ivc_deg + 22.0 * (vtec_blend as f64),
            )
        };
        let cam_lift_scale = if spec.vtec_rpm.is_some() {
            0.85 + 0.40 * vtec_blend
        } else if self.mode == EngineMode::NissanVq37Vhr {
            // Nissan VVEL continuously variable intake valve lift & timing
            0.84 + 0.30 * rpm_norm * (0.35 + 0.65 * self.throttle)
        } else {
            1.0
        } * (1.0 + 0.0035 * self.cam_duration_offset_deg).clamp(0.92, 1.14);
        // Exhaust port opening ramp:
        // - 2-Stroke (`GP250`): razor-sharp piston-uncovered exhaust port (`open_tau ≈ 3.6°`) -> metallic ping/brap!
        // - Wankel Rotary (`13B-REW`): apex seal uncovers peripheral port in ~4.2° -> authentic sharp rotary brap!
        // - BMW M3 S65B40 (Double-VANOS 8-ITB): high-acceleration motorsport exhaust cam -> ripping metallic V8 bark!
        // - Nissan VVEL (`VQ37VHR`): aggressive high-RPM lift & blowdown steepening -> crisp brass harmonics!
        // - 4-stroke Piston (Petrol/Diesel): smooth DOHC poppet-valve cam flank (~10.5–17.5° CA).
        let cam_flank_shift = if has_poppet_valves {
            (self.cam_duration_offset_deg * 0.09).clamp(-1.5, 3.2)
        } else {
            0.0
        };
        let open_tau_deg = if is_two_stroke {
            (4.2 - 0.8 * self.throttle).clamp(3.3, 4.4)
        } else if is_rotary {
            // Sharp apex-seal peripheral exhaust port uncovering:
            // warm subsonic blowdown at closed-throttle idle (`~4.1°`), snapping to a razor-sharp
            // `1.65°` supersonic shockfront at WOT for blazing 8x/12x/16x/20x harmonics!
            (4.1 - 2.45 * self.throttle).clamp(1.65, 4.2)
        } else if self.mode == EngineMode::BmwS65V8 {
            (11.6 - 3.6 * self.throttle - 1.8 * rpm_norm - cam_flank_shift).clamp(6.2, 13.0)
        } else if self.mode == EngineMode::NissanVq37Vhr {
            (13.8 - 3.6 * self.throttle - 2.0 * rpm_norm - cam_flank_shift).clamp(7.0, 14.5)
        } else if self.mode == EngineMode::Custom {
            let cam = self.custom_config.cam_profile;
            (16.8 - 6.8 * cam - 3.2 * self.throttle - 2.0 * vtec_blend - cam_flank_shift)
                .clamp(6.2, 18.0)
        } else {
            (16.5 - 3.5 * self.throttle - 2.2 * vtec_blend - cam_flank_shift).clamp(7.5, 18.0)
        };

        // 2-Stroke Expansion-Chamber Powerband ("On The Pipe" @ ~7,800–12,000 RPM):
        // Divergent-convergent resonant wave supercharges cylinder charge & torque at high RPM!
        let two_stroke_pipe_band = if is_two_stroke {
            let u_pipe = ((self.rpm as f32 - 7_200.0) / 3_600.0).clamp(0.0, 1.0);
            u_pipe * u_pipe * (3.0 - 2.0 * u_pipe)
        } else {
            0.0
        };

        // Steady-state DC exhaust backpressure (`bar`) from active muffler, cat & header restriction,
        // plus live intake runner acoustic wave speed `c_in(T_IAT)` & bellmouth reflection strength:
        let p_backpressure_bar = (self.exhaust_flow.restriction_coeff * flow_sq).clamp(0.0, 0.48);
        let c_in_mps = 20.05 * (296.0 * iat_temp).clamp(280.0, 480.0).sqrt();
        // Viscous-thermal acoustic boundary-layer attenuation increases with runner length (`e^-αL`)
        let runner_len_damp = (1.0 - 0.38 * self.intake_runner_len_m).clamp(0.72, 0.96);
        let runner_open_refl = match self.intake_type {
            IntakeType::OpenItbs => 0.84,
            IntakeType::ItbCarbonPlenum => 0.74,
            IntakeType::ColdAirIntake => 0.66,
            IntakeType::ConeFilter => 0.58,
            IntakeType::StockAirbox => 0.46,
        } * runner_len_damp;
        let tau_in = (self.intake_runner_len_m / 420.0).clamp(0.00024, 0.0014);
        let a_in_slug = 1.0 - (-dt_f32 / tau_in).exp();
        let tau_ex = (self.exhaust_flow.primary_length_m / 460.0).clamp(0.0006, 0.0024);
        let a_ex_slug = 1.0 - (-dt_f32 / tau_ex).exp();
        let slug_close_decay = (-dt_f32 / 0.00010).exp();
        // Residual hot-EGR displacement & charge heating from steady DC exhaust backpressure;
        // intake ram-charging, late-IVC cam reversion, and collector rarefaction scavenging
        // emerge directly from the per-cylinder 1D `IntakeRunnerPipe`, unsteady valve gas-column
        // momentum (`u_in_slug` & `u_ex_slug`), and returning 1D `ExhaustWaveguide` waves!
        let hw_ve_mult = (1.0 - 0.05 * p_backpressure_bar).clamp(0.92, 1.02);

        const C_IN_VALVE: f32 = 960.0;
        const Z_PIPE: f32 = 0.45;
        const G_EX_MAX: f32 = 2.65;
        const EX_FLOW_TO_MASS_RATE: f32 = 420.0;

        for i in 0..MAX_CYLINDERS {
            let Some((cyl_num, phase_deg)) = slots[i] else {
                continue;
            };
            let cyl = &mut self.cylinders[i];
            if !cyl.enabled {
                continue;
            }
            let fault = self.cyl_faults[cyl_num.saturating_sub(1).min(MAX_CYLINDERS - 1)];

            // Rotary & 2-Stroke: each rotor/cylinder fires once per 360° crank rev (maps 360° -> 720° cycle).
            let theta = if is_360_cycle {
                ((self.total_crank_deg - phase_deg) * 2.0).rem_euclid(720.0)
            } else {
                (self.total_crank_deg - phase_deg).rem_euclid(720.0)
            };
            let (vol, dv_drad) = crank_slider_volume(theta, cr, lambda);

            // (a) Exact polytropic adiabatic PdV work (+ severe bent-valve/ring blow-by leak on LowCompression!)
            let vol_ratio = (cyl.prev_vol / vol).clamp(0.5, 2.0);
            cyl.energy *= vol_ratio.powf(GAMMA - 1.0);
            cyl.prev_vol = vol;
            if fault == CylinderFault::LowCompression {
                let leak_a = (dt_f32 * 420.0).min(0.45);
                let amb_mass = vol * P_ATM;
                let amb_energy = (P_ATM * vol) / (GAMMA - 1.0);
                cyl.mass += (amb_mass - cyl.mass) * leak_a;
                cyl.energy += (amb_energy - cyl.energy) * leak_a;
            }

            // Re-arm ignition & pilot-injection latches + refresh realistic cycle-to-cycle
            // turbulent flame-kernel timing scatter (Heywood Ch. 9: ±3–5° CA) during intake stroke.
            if (cyl.fired_this_cycle || cyl.pilot_fired_this_cycle)
                && (360.0..580.0).contains(&theta)
            {
                cyl.fired_this_cycle = false;
                cyl.pilot_fired_this_cycle = false;
                cyl.pilot_burn_energy = 0.0;
                cyl.pilot_burn_prev_xb = 0.0;
                cyl.pilot_preheat_k = 0.0;
                let wot_stability = 1.0 - 0.55 * (self.throttle as f64);
                cyl.timing_wander_deg = (0.45 * cyl.timing_wander_deg
                    + 0.75 * self.rng.next_f64_signed() * 4.2 * wot_stability)
                    .clamp(-5.5, 5.5);
            }
            // Re-arm piston-slap latch during compression stroke (reciprocating pistons only!)
            if !is_rotary && !cyl.piston_slap_armed && (580.0..700.0).contains(&theta) {
                cyl.piston_slap_armed = true;
            }

            // (b0) Bosch Common-Rail Diesel Pilot Injection (~13° before main at idle/light load):
            // Physically burns a small pre-charge inside the cylinder, raising both bulk T/P and
            // local spray-zone temperature by ~240 K so the Arrhenius ignition delay of the main
            // shot collapses naturally! Disabled on Unit-Injector PD & Mechanical DI.
            let spark_angle = (720.0 - ign_advance_deg + cyl.timing_wander_deg).rem_euclid(720.0);
            let cyl_fault_cut = fault != CylinderFault::Healthy;
            if is_diesel
                && diesel_inj == DieselInjection::CommonRailPilot
                && !ignition_cut
                && !cyl_fault_cut
                && !cyl.pilot_fired_this_cycle
            {
                let pilot_angle = (spark_angle - 13.0).rem_euclid(720.0);
                let crossed_pilot = if cyl.prev_theta_deg <= theta {
                    cyl.prev_theta_deg < pilot_angle && theta >= pilot_angle
                } else {
                    cyl.prev_theta_deg < pilot_angle || theta >= pilot_angle
                };
                if crossed_pilot {
                    cyl.pilot_fired_this_cycle = true;
                    let diesel_overrun_cut = !pedal_active
                        && cold_catch_bark_thr.is_none()
                        && self.throttle < 0.025
                        && self.rpm > idle_rpm + 150.0;
                    if !diesel_overrun_cut && self.throttle < 0.62 {
                        let pilot_fade = (1.0 - self.throttle / 0.62).clamp(0.15, 1.0);
                        let jit = 0.85 + 0.30 * self.rng.next_f32();
                        cyl.pilot_burn_energy = 0.14 * pilot_fade * CYLINDER_VE_BIAS[i];
                        cyl.pilot_burn_prev_xb = 0.0;
                        cyl.pilot_burn_start_deg = theta;
                        // Cold cylinder walls partially quench the tiny pilot flame -> longer
                        // Arrhenius delay & crisper cold-start diesel clatter that softens on warm-up!
                        cyl.pilot_preheat_k = (155.0 + 145.0 * self.exhaust_heat) * pilot_fade;
                        injector_impulse_sum += 0.22 * pilot_fade * jit * CYLINDER_VE_BIAS[i];
                    }
                }
            }
            // Step live Common-Rail pilot combustion heat release (gentle 16° CA pre-heating burn)
            if cyl.pilot_burn_energy > 0.0 {
                let el_p = (theta - cyl.pilot_burn_start_deg).rem_euclid(720.0);
                let up = (el_p / 16.0) as f32;
                let xbp = wiebe_xb(up);
                let dxbp = (xbp - cyl.pilot_burn_prev_xb).max(0.0);
                cyl.energy += cyl.pilot_burn_energy * dxbp;
                cyl.pilot_burn_prev_xb = xbp;
                if up >= 1.0 || el_p > 60.0 {
                    cyl.pilot_burn_energy = 0.0;
                }
            }

            // (b) Spark / Main Injection crossing (strictly once per 720° cycle via `fired_this_cycle`)
            let crossed_spark = !cyl.fired_this_cycle
                && if cyl.prev_theta_deg <= theta {
                    cyl.prev_theta_deg < spark_angle && theta >= spark_angle
                } else {
                    cyl.prev_theta_deg < spark_angle || theta >= spark_angle
                };

            if crossed_spark {
                cyl.fired_this_cycle = true;
                let w_amp = self.rng.next_f32_signed();
                cyl.amp_wander = (0.35 * cyl.amp_wander + 0.80 * w_amp).clamp(-1.0, 1.0);
                // Authentic load-dependent COV_IMEP (~14–15% organic turbulence at closed-throttle
                // idle tapering to realistic ~3.2% well-mixed cylinder stability at 100% WOT):
                // High-overlap motorsport cams (LFA V10, Ferrari V12/458, GT3) also exhibit higher
                // residual gas dilution at idle vacuum -> organic cammy exotic idle lope!
                let base_overlap_deg = (spec.evc_deg - spec.ivo_deg).max(0.0) as f32;
                let live_overlap_deg = (eff_evc - eff_ivo).max(0.0) as f32;
                let extra_overlap = (live_overlap_deg - base_overlap_deg).max(0.0);
                let cam_idle_lope = (((base_overlap_deg - 16.0) / 14.0).clamp(0.0, 1.0)
                    + (extra_overlap / 18.0).clamp(0.0, 1.4))
                    * (idle_weight as f32)
                    * (1.0 - self.throttle);
                let cov_scale = 0.032 + 0.115 * (1.0 - self.throttle) + 0.14 * cam_idle_lope;
                let energy_jitter = 1.0 + cyl.amp_wander * cov_scale;

                let dur_scatter = 1.0 - 0.55 * (self.throttle as f64);
                cyl.burn_duration_deg = if is_diesel {
                    (58.0 + self.rng.next_f64_signed() * 7.0 * dur_scatter).clamp(44.0, 74.0)
                } else if is_rotary {
                    // Rapid twin-spark Wankel burn finishing just before peripheral EPO so the
                    // full chamber pressure vents as a razor-sharp ~35° supersonic blowdown spike!
                    (54.0 + self.rng.next_f64_signed() * 6.0 * dur_scatter).clamp(42.0, 68.0)
                } else {
                    let squish_speedup = (10.0 * pneu_race_f * rpm_norm) as f64;
                    (50.0 - squish_speedup + self.rng.next_f64_signed() * 8.5 * dur_scatter)
                        .clamp(32.0, 68.0)
                };
                cyl.burn_start_deg = theta;
                cyl.burn_prev_xb = 0.0;
                cyl.diesel_delay_rem_deg = 0.0;
                cyl.diesel_premix_energy = 0.0;
                cyl.diesel_premix_prev_xb = 0.0;
                cyl.late_burble_armed = false;

                // Modular Wankel rotor housings have matched port/runner geometry (~±1.5% spread),
                // avoiding the ±12.5% Bank-0-vs-Bank-1 I4 piston bias that polluted 4-rotor with 2x!
                let ve_bias = if is_rotary {
                    0.985 + 0.010 * ((i % 4) as f32)
                } else {
                    CYLINDER_VE_BIAS[i]
                };

                if ignition_cut || cyl_fault_cut {
                    cyl.burn_active = false;
                    cyl.burn_energy_total = 0.0;
                    // Physically pump unburnt air-fuel charge into that bank's hot exhaust manifold
                    // during ALS/limiter/DCT spark-cut or dead `NoSpark` coil (zero on diesels & Stopping!).
                    if !is_diesel && !is_stopping && !is_cranking {
                        let bank = if i < BANK_SLOTS { 0 } else { 1 };
                        let fuel_deposit = if self.launch_cut_now {
                            cyl.fresh_air.clamp(0.15, 1.8) * 0.58
                        } else if shift_spark_cut {
                            cyl.fresh_air.clamp(0.12, 1.5) * 0.52
                        } else if self.limiter_cut_now {
                            cyl.fresh_air.clamp(0.10, 1.5) * 0.42
                        } else if fault == CylinderFault::NoSpark {
                            cyl.fresh_air.clamp(0.08, 1.2) * 0.34
                        } else {
                            0.0
                        };
                        self.unburnt_fuel_mass[bank] =
                            (self.unburnt_fuel_mass[bank] + fuel_deposit).min(3.2);
                    }
                } else if is_two_stroke
                    && self.throttle < 0.14
                    && self.rpm < 2_800.0
                    && self.rng.next_f32() < 0.32
                {
                    // Authentic 2-stroke idle "4-stroking" / rich double-stroking burble ("ring-ding-ding-da-ding")!
                    cyl.burn_active = false;
                    cyl.burn_energy_total = 0.0;
                } else if is_rotary && self.throttle < 0.14 && self.rpm < idle_rpm + 950.0 {
                    // Authentic Wankel peripheral-port overlap EGR dilution ("BRAP-BRAP-BRAP" idle!):
                    // High-overlap race peripheral ports (R26B 787B: overlap ~90°) dilute alternate
                    // idle charges with residual exhaust gas, causing rhythmic miss -> clean-scavenge
                    // -> crisp firing brap that vanishes the instant throttle opens!
                    let port_aggr = ((base_overlap_deg - 42.0) / 52.0).clamp(0.18, 1.0);
                    let idle_vac_gate = (1.0 - self.throttle / 0.14).clamp(0.0, 1.0);
                    cyl.rotary_egr = (cyl.rotary_egr + (0.34 + 0.56 * port_aggr) * idle_vac_gate)
                        .clamp(0.0, 1.5);
                    let miss_thresh = 0.72 + 0.24 * self.rng.next_f32();
                    if cyl.rotary_egr >= miss_thresh {
                        // Exhaust-diluted face skips/weak-burns and scavenges fresh air for next rev
                        cyl.rotary_egr = 0.0;
                        cyl.burn_energy_total = (cyl.fresh_air.clamp(0.0, 1.85) * 4.5).max(0.0);
                        cyl.burn_active = true;
                    } else {
                        // Cleanly scavenged face fires crisply -> signature peripheral-port "BRAP!"
                        let brap_punch = 1.0 + 0.32 * port_aggr * idle_vac_gate;
                        let q_fuel = 23.0 * ve_bias * energy_jitter * brap_punch;
                        let eff_charge = if cyl.fresh_air <= 1.4 {
                            cyl.fresh_air.max(0.0)
                        } else {
                            (1.4 + 0.36 * (cyl.fresh_air - 1.4)).min(3.2)
                        };
                        cyl.burn_energy_total = (eff_charge * q_fuel).max(0.0);
                        cyl.burn_active = true;
                    }
                } else if is_diesel {
                    // COMPRESSION-IGNITION DIESEL FUEL-RACK METERING:
                    // Unthrottled cylinder always has excess air; torque is controlled strictly by
                    // injected fuel dose! On overrun (closed pedal above idle), injectors cut to 0.
                    let diesel_overrun_cut = !pedal_active
                        && cold_catch_bark_thr.is_none()
                        && self.throttle < 0.025
                        && self.rpm > idle_rpm + 150.0;
                    if diesel_overrun_cut {
                        cyl.burn_active = false;
                        cyl.burn_energy_total = 0.0;
                    } else {
                        let air_avail = cyl.fresh_air.clamp(0.25, 2.8);
                        // Smooth idle-to-WOT diesel fuel rack + authentic high-RPM diffusion-burn
                        // smoke/injection-duration taper above peak-torque RPM (`rn > 0.36`) +
                        // boost-referenced smoke limiter (LDA) & backpressure sensitivity!
                        let taper_depth = if spec.fuel_cycle == FuelCycle::TwoStrokeDiesel {
                            0.18
                        } else if is_heavy_truck {
                            0.42
                        } else {
                            0.35
                        };
                        let diesel_rpm_taper = 1.0
                            - taper_depth * ((rpm_norm - 0.34) / 0.66).clamp(0.0, 1.0).powf(1.30);
                        let diesel_bp_eff = (1.0 - 0.14 * p_backpressure_bar).clamp(0.86, 1.04);
                        let fuel_cmd = (0.025 + 0.975 * self.throttle.powf(0.88))
                            * (1.0 + 0.36 * self.boost_bar.min(2.2))
                            * diesel_rpm_taper
                            * diesel_bp_eff;
                        let total_q = (18.5 * fuel_cmd * CYLINDER_VE_BIAS[i] * energy_jitter)
                            .min(air_avail * 19.0);
                        // Subtract energy already burned during Common-Rail pilot shot so idle torque stays balanced
                        let pilot_burned = if diesel_inj == DieselInjection::CommonRailPilot
                            && self.throttle < 0.62
                        {
                            0.13 * (1.0 - self.throttle / 0.62).clamp(0.15, 1.0)
                                * CYLINDER_VE_BIAS[i]
                        } else {
                            0.0
                        };
                        let main_q = (total_q - pilot_burned).max(total_q * 0.60);

                        // FIRST-PRINCIPLES ARRHENIUS IGNITION DELAY (Hardenberg & Hase / Wolfer):
                        //   tau_id [ms] = A * P_bar^(-1.02) * exp(E_a / (R * T_spray_K))
                        // - Pilot pre-heating (`pilot_preheat_k ≈ +285 K`) on Common-Rail slashes tau_id
                        //   from ~1.5 ms down to ~0.44 ms -> tiny premix charge -> silky d²P/dt²!
                        // - Cold engine (`exhaust_heat` low) cools T_cyl -> longer tau_id -> crisper cold knock!
                        // - Boosted WOT raises P_bar & T_cyl -> tau_id collapses (~0.22 ms) -> smooth roar!
                        let t_wall_scale = 0.78 + 0.22 * self.exhaust_heat;
                        let t_spray_k = (cyl.temperature() * 300.0 * t_wall_scale
                            + cyl.pilot_preheat_k)
                            .clamp(520.0, 2_200.0);
                        let p_tdc_bar = cyl.pressure(vol).clamp(8.0, 140.0);
                        let tau_id_ms = (3.5 * p_tdc_bar.powf(-1.02) * (2_100.0 / t_spray_k).exp())
                            .clamp(0.18, 2.8);

                        let (inj_rate_mult, dur_base, inj_click_scale) = match diesel_inj {
                            DieselInjection::CommonRailPilot => (0.68, 13.8, 0.22),
                            DieselInjection::UnitInjectorPd => (1.26, 9.2, 1.05),
                            DieselInjection::MechanicalDi => (1.08, 9.8, 0.72),
                        };
                        // Premixed fuel mass is physically proportional to fuel injected during `tau_id_ms`!
                        let premix_frac = ((tau_id_ms * 0.28 * inj_rate_mult)
                            - 0.14 * self.throttle)
                            .clamp(0.05, 0.72);
                        let premix_dur = (dur_base - 2.6 * tau_id_ms).clamp(3.2, 13.5) as f64;
                        cyl.diesel_delay_rem_deg =
                            (tau_id_ms * 0.006 * (self.rpm as f32)).clamp(1.0, 15.0) as f64;
                        cyl.diesel_premix_energy = main_q * premix_frac;
                        cyl.diesel_premix_dur_deg = if is_heavy_truck {
                            premix_dur * 0.95
                        } else {
                            premix_dur
                        };
                        cyl.burn_energy_total = (main_q * (1.0 - premix_frac)).max(0.0);
                        cyl.burn_active = true;

                        let rpm_inj_taper = (1.0 - 0.35 * rpm_norm).clamp(0.50, 1.0);
                        let cyl_char = CYLINDER_VE_BIAS[i] * (0.86 + 0.28 * self.rng.next_f32());
                        injector_impulse_sum +=
                            (0.55 + 0.45 * rpm_inj_taper) * cyl_char * inj_click_scale;
                    }
                } else if shift_downshift_late_pop && self.rng.next_f32() < 0.72 {
                    // Trailing-edge MSS60 DCT retarded ignition right before EVO -> tight "BRAP-pop!"
                    cyl.burn_active = false;
                    cyl.late_burble_armed = true;
                    cyl.late_burble_angle = 88.0 + (self.rng.next_f32() as f64) * 20.0;
                } else if in_overrun && self.rng.next_f32() < (0.34 * self.exhaust_heat) {
                    cyl.burn_active = false;
                    cyl.late_burble_armed = true;
                    cyl.late_burble_angle = 98.0 + (self.rng.next_f32() as f64) * 24.0;
                } else {
                    // Burn ONLY fresh air-fuel charge admitted through the intake valve.
                    // Boosted air charge scales cylinder mass up to ~1.85x; includes live hardware
                    // VE tuning (header length, crossover scavenging, intake restriction, late-IVC cam).
                    cyl.rotary_egr = 0.0;
                    // Pneumatic-valve race cam VE shift (`>9,500 RPM` MotoGP / F1 V10):
                    // wild 315°+ overlap drops low-RPM VE below half-redline, then comes strongly
                    // "on cam" with telescoping-trumpet ram supercharging up to peak power!
                    let pneu_cam_ve = if pneu_race_f > 0.01 {
                        let lo_rev_loss =
                            -0.18 * pneu_race_f * (1.0 - (rpm_norm / 0.58).clamp(0.0, 1.0)).powi(2);
                        let hi_ram_u = ((rpm_norm - 0.45) / 0.52).clamp(0.0, 1.0);
                        let hi_ram_gain =
                            0.26 * pneu_race_f * (hi_ram_u * hi_ram_u * (3.0 - 2.0 * hi_ram_u));
                        1.0 + lo_rev_loss + hi_ram_gain
                    } else {
                        1.0
                    };
                    // User Camshaft & 4-2-1 Tri-Y Collector VE shaping (strictly 1.0 at factory defaults):
                    // - Longer cam duration / tighter LSA trades low-RPM reversion for strong top-end breathing!
                    // - 4-2-1 Tri-Y paired collector broadens mid-range scavenging torque (35–75% RPM).
                    let user_cam_ve = if has_poppet_valves
                        && (self.cam_duration_offset_deg.abs() > 0.05
                            || self.cam_lsa_offset_deg.abs() > 0.05)
                    {
                        let dur_n = (self.cam_duration_offset_deg / 30.0).clamp(-0.6, 1.2);
                        let lsa_n = (-self.cam_lsa_offset_deg / 8.0).clamp(-1.0, 1.0); // +ve = tighter LSA / more overlap
                        let lo_w = (1.0 - (rpm_norm / 0.48).clamp(0.0, 1.0)).powi(2);
                        let hi_u = ((rpm_norm - 0.42) / 0.55).clamp(0.0, 1.0);
                        let hi_w = hi_u * hi_u * (3.0 - 2.0 * hi_u);
                        (1.0 - (0.09 * dur_n + 0.05 * lsa_n) * lo_w
                            + (0.11 * dur_n + 0.04 * lsa_n) * hi_w)
                            .clamp(0.80, 1.20)
                    } else {
                        1.0
                    };
                    let tri_y_ve = if self.exhaust_flow.is_tri_y {
                        let mid_bell = (-((rpm_norm - 0.54) / 0.24).powi(2)).exp();
                        let top_taper = ((rpm_norm - 0.84) / 0.16).clamp(0.0, 1.0);
                        1.0 + 0.042 * mid_bell - 0.016 * top_taper
                    } else {
                        1.0
                    };
                    let vtec_ve = (1.0 + 0.16 * vtec_blend + 0.56 * two_stroke_pipe_band)
                        * hw_ve_mult
                        * pneu_cam_ve
                        * user_cam_ve
                        * tri_y_ve;
                    let q_fuel = 22.0 * ve_bias * energy_jitter * vtec_ve;
                    let eff_charge = if cyl.fresh_air <= 1.4 {
                        cyl.fresh_air.max(0.0)
                    } else {
                        (1.4 + 0.36 * (cyl.fresh_air - 1.4)).min(3.2)
                    };
                    cyl.burn_energy_total = (eff_charge * q_fuel).max(0.0);
                    cyl.burn_active = true;
                }
                // Consume fresh charge at ignition
                cyl.fresh_air = 0.0;
            }

            if cyl.late_burble_armed
                && cyl.prev_theta_deg < cyl.late_burble_angle
                && theta >= cyl.late_burble_angle
            {
                cyl.late_burble_armed = false;
                cyl.burn_start_deg = theta;
                cyl.burn_duration_deg = 26.0 + (self.rng.next_f32() as f64) * 14.0;
                cyl.burn_prev_xb = 0.0;
                cyl.burn_energy_total = (0.85 + 1.30 * self.rng.next_f32()) * self.exhaust_heat;
                cyl.burn_active = true;
            }
            cyl.prev_theta_deg = theta;

            // (c) Wiebe heat release (single-stage SI petrol / Arrhenius-delayed dual-stage CI diesel)
            if cyl.burn_active {
                if cyl.diesel_delay_rem_deg > 0.0 {
                    cyl.diesel_delay_rem_deg -= dtheta_cyl;
                    if cyl.diesel_delay_rem_deg <= 0.0 {
                        cyl.diesel_delay_rem_deg = 0.0;
                        cyl.burn_start_deg = theta;
                    }
                } else {
                    let elapsed_deg = (theta - cyl.burn_start_deg).rem_euclid(720.0);
                    if cyl.diesel_premix_energy > 0.0 {
                        let u_pre = (elapsed_deg / cyl.diesel_premix_dur_deg) as f32;
                        let xb_pre = wiebe_xb_diesel_premix(u_pre);
                        let dxb_pre = (xb_pre - cyl.diesel_premix_prev_xb).max(0.0);
                        cyl.energy += cyl.diesel_premix_energy * dxb_pre;
                        cyl.diesel_premix_prev_xb = xb_pre;
                    }
                    let u = (elapsed_deg / cyl.burn_duration_deg) as f32;
                    let xb = wiebe_xb(u);
                    let dxb = (xb - cyl.burn_prev_xb).max(0.0);
                    cyl.energy += cyl.burn_energy_total * dxb;
                    cyl.burn_prev_xb = xb;
                    if u >= 1.0 || elapsed_deg > 180.0 {
                        cyl.burn_active = false;
                    }
                }
            }

            // (d) Gentle cylinder wall heat rejection
            let t_cyl_now = cyl.temperature();
            if t_cyl_now > 1.25 {
                let wall_cool = (t_cyl_now - 1.25) * 0.85 * dt_f32 * cyl.mass;
                cyl.energy = (cyl.energy - wall_cool).max(0.04);
            }

            // (e) Emergent 1D Intake Runner Wave + Unsteady Port Gas-Column Momentum (`u_in_slug`):
            //     - Suction stroke launches a negative wave up `intake_runners[i]`, which inverts
            //       at the open bellmouth/plenum (`R < 0`) and returns as a **positive ram wave**!
            //     - Unsteady slug momentum (`tau_in ∝ L_runner`) naturally produces BOTH low-RPM
            //       late-IVC cam reversion AND high-RPM ram-charging past BDC!
            // Active F1 telescoping velocity stacks shorten smoothly at high RPM when Open ITBs
            // are fitted on >14,000 RPM race engines so the 3rd-order ram wave tracks redline!
            let active_runner_m = if pneu_race_f > 0.45 && self.intake_type == IntakeType::OpenItbs
            {
                let slide = ((rpm_norm - 0.42) / 0.54).clamp(0.0, 1.0);
                (self.intake_runner_len_m * (1.0 - 0.32 * slide)).clamp(0.10, 0.65)
            } else {
                self.intake_runner_len_m
            };
            let runner = &mut self.intake_runners[i];
            runner.set_length(active_runner_m, self.sample_rate as f32, c_in_mps);
            let p_in_wave = runner.read_at_valve();
            let l_in = intake_cam_lift(theta, eff_ivo, eff_ivc) * cam_lift_scale;
            let wave_to_plenum = if l_in > 1e-4 {
                let p_c = cyl.pressure(vol);
                let p_pl = (((GAMMA - 1.0) * self.plenum_energy) / v_plenum).clamp(0.05, 3.25);
                // Real Darcy-Weisbach intake runner friction head loss (`ΔP_fric ∝ L * v_piston²`) + 1D ram wave:
                // long torque runners lose more head at high piston speeds while short ITB trumpets breathe freely!
                let v_in_sq = (self.throttle * rpm_norm).powi(2);
                let p_runner_fric =
                    (0.10 * (self.intake_runner_len_m - 0.16).max(0.0) * v_in_sq).clamp(0.0, 0.12);
                let p_port = (p_pl - p_runner_fric + 1.85 * p_in_wave).clamp(0.06, 3.60);
                let dp = p_port - p_c;
                let t_c = cyl.temperature();
                let t_pl = (((GAMMA - 1.0) * self.plenum_energy) / self.plenum_mass.max(0.02))
                    .clamp(0.75, 1.75);
                let rho_up = if dp >= 0.0 {
                    p_port / t_pl
                } else {
                    (p_c / t_c).min(2.2)
                };
                // Mild overlap reverse damping at idle prevents plenum chatter while allowing true
                // WOT late-IVC reversion when piston speed is low!
                let dir_scale = if dp >= 0.0 {
                    1.0
                } else {
                    0.35 + 0.50 * self.throttle
                };
                let in_conductance = if is_two_stroke {
                    // Crankcase-pressurised 360°-cycle transfer ports breathe at 2× cycle frequency
                    // and wake up sharply "on the pipe" in the expansion-chamber powerband!
                    C_IN_VALVE * (2.25 + 1.50 * two_stroke_pipe_band)
                } else if is_rotary {
                    // Peripheral-port Wankel intake breathes at 2× e-shaft frequency up to 9,500 RPM
                    C_IN_VALVE * (1.95 + 0.95 * rpm_norm)
                } else if !is_diesel && spec.redline_rpm >= 6_200.0 {
                    // High-revving oversquare 4-strokes (S2000, 458, LFA, MotoGP, F1 V10) have
                    // proportionally larger valve curtain area per litre to breathe cleanly to redline
                    let rev_design = ((spec.redline_rpm - 5_500.0) / 3_500.0).clamp(0.0, 4.2);
                    let pneu_blend = ((spec.redline_rpm - 9_200.0) / 2_800.0).clamp(0.0, 1.0);
                    let hi_rev_scale = 0.24 + 0.58 * pneu_blend;
                    C_IN_VALVE * (1.0 + hi_rev_scale * rev_design * rpm_norm)
                } else {
                    C_IN_VALVE
                };
                let u_qs = dir_scale * l_in * dp.signum() * (dp.abs() * rho_up).sqrt();
                cyl.u_in_slug += (u_qs - cyl.u_in_slug) * a_in_slug;
                let dm_raw = in_conductance * cyl.u_in_slug * dt_f32;
                let dm_cap = (0.35 * vol / (GAMMA * t_c.max(0.6))).max(0.04);
                let dm = dm_raw.clamp(-dm_cap, dm_cap);
                let t_up = if dm >= 0.0 { t_pl } else { t_c.min(2.2) };

                cyl.mass = (cyl.mass + dm).clamp(0.03, 6.0);
                if dm > 0.0 {
                    cyl.fresh_air = (cyl.fresh_air + dm).clamp(0.0, 5.5);
                } else {
                    let frac = (cyl.fresh_air / cyl.mass.max(0.05)).clamp(0.0, 1.0);
                    cyl.fresh_air = (cyl.fresh_air + dm * frac).max(0.0);
                }
                let dm_rate = dm / dt_f32;
                intake_mass_flow_sum += dm_rate;
                let bank_in_asym = if is_rotary || i < BANK_SLOTS {
                    1.0
                } else {
                    0.84
                };
                let in_ve_bias = if is_rotary {
                    0.985 + 0.010 * ((i % 4) as f32)
                } else {
                    CYLINDER_VE_BIAS[i]
                };
                let pos_in = dm_rate.max(0.0) / 140.0;
                intake_ram_pulse_sum +=
                    (pos_in + 0.42 * pos_in * pos_in) * bank_in_asym * in_ve_bias;
                cyl.energy = (cyl.energy + GAMMA * t_up * dm).max(0.03);
                self.plenum_mass = (self.plenum_mass - dm).clamp(0.06, 40.0);
                self.plenum_energy = (self.plenum_energy - GAMMA * t_up * dm).max(0.08);

                let runner_exc_gate = if is_diesel {
                    0.22 + 0.78 * self.throttle
                } else {
                    0.10 + 0.90 * self.throttle
                };
                (0.76 * p_in_wave - 0.34 * runner_exc_gate * cyl.u_in_slug).clamp(-0.48, 0.48)
            } else {
                // Smooth closed-valve water-hammer deceleration (`ΔP = ρ c Δu`, zero Dirac spike!)
                let prev_u = cyl.u_in_slug;
                cyl.u_in_slug *= slug_close_decay;
                let du_slam = (prev_u - cyl.u_in_slug).max(0.0);
                (0.88 * p_in_wave + 0.35 * du_slam).clamp(-0.45, 0.45)
            };
            runner.push_and_advance(wave_to_plenum, runner_open_refl);

            // (f) EXACT TWO-WAY EXHAUST VALVE ORIFICE + UNSTEADY SLUG MOMENTUM (`u_ex_slug`)
            //     COUPLED TO 1D WAVEGUIDE PRIMARY `i`
            let l_jake = if jake_active {
                jake_brake_valve_lift(theta)
            } else {
                0.0
            };
            let l_ex_raw = if is_rotary {
                rotary_port_discharge(theta, eff_evo, eff_evc, open_tau_deg)
            } else {
                exhaust_cam_discharge(theta, eff_evo, eff_evc, open_tau_deg)
            };
            let l_ex = (l_ex_raw * cam_lift_scale).max(l_jake);
            let raw_bwd = primary_bwd_waves[i];
            let p_bwd_ac = if raw_bwd.is_finite() {
                raw_bwd.clamp(-6.0, 6.0)
            } else {
                0.0
            };
            let p_bwd_bar = p_bwd_ac * ACOUSTIC_TO_BAR;

            let p_fwd_ac = if l_ex <= 1e-4 {
                cyl.u_ex_slug *= slug_close_decay;
                0.78 * p_bwd_ac
            } else {
                let p_c = cyl.pressure(vol);
                let t_c = cyl.temperature();
                // Real exhaust-port boundary: steady DC backpressure + returning 1D collector
                // rarefaction/compression wave (`p_bwd_bar`) + exiting gas-column inertia suction!
                let ex_wave_gain = 1.6 + 1.4 * self.throttle;
                let p_steady = P_ATM + p_backpressure_bar
                    - (0.08 + 0.10 * self.throttle) * cyl.u_ex_slug.max(0.0);
                let p_thevenin = (p_steady + ex_wave_gain * p_bwd_bar).clamp(0.18, 4.8);
                let dp_th = p_c - p_thevenin;
                let d_abs = dp_th.abs();

                let g_ex_eff = if is_rotary {
                    G_EX_MAX * 1.72
                } else if !is_diesel && spec.redline_rpm > 9_200.0 {
                    let pneu = ((spec.redline_rpm - 9_200.0) / 5_500.0).clamp(0.0, 1.9);
                    G_EX_MAX * (1.0 + 0.62 * pneu * rpm_norm)
                } else {
                    G_EX_MAX
                };
                let g_v = g_ex_eff * l_ex;
                let u_flow = exhaust_port_flow(dp_th, g_v, Z_PIPE);
                cyl.u_ex_slug += (u_flow - cyl.u_ex_slug) * a_ex_slug;
                let slug_blend = 0.14 + 0.20 * self.throttle;
                let u_thermo = (1.0 - slug_blend) * u_flow + slug_blend * cyl.u_ex_slug;

                let rho_up = if u_thermo >= 0.0 {
                    (p_c / t_c).clamp(0.15, 6.0)
                } else {
                    (p_thevenin / 2.2).clamp(0.15, 3.0)
                };
                let ex_mass_rate = if is_rotary {
                    EX_FLOW_TO_MASS_RATE * 3.15
                } else {
                    EX_FLOW_TO_MASS_RATE
                };
                let dm_raw = ex_mass_rate * u_thermo * rho_up.sqrt() * dt_f32;
                let dm_cap_frac = if is_rotary { 0.58 } else { 0.40 };
                let dm_cap = ((d_abs.max(0.25)) * vol / (GAMMA * t_c.max(0.6))) * dm_cap_frac;
                let dm_ex = dm_raw.clamp(-dm_cap, dm_cap);
                let t_up = if dm_ex >= 0.0 { t_c } else { 2.2 };

                cyl.mass = (cyl.mass - dm_ex).clamp(0.03, 2.5);
                cyl.energy = (cyl.energy - GAMMA * t_up * dm_ex).max(0.03);
                exhaust_mass_flow_sum += dm_ex.max(0.0) / dt_f32;
                // True 2-Stroke Expansion-Chamber Plugging Wave Stuffing:
                if is_two_stroke && p_bwd_bar > 0.02 && theta > eff_evc - 95.0 && theta < eff_evc {
                    let plug_stuff = (p_bwd_bar * l_ex * 16.0 * dt_f32).min(0.18);
                    cyl.fresh_air = (cyl.fresh_air + plug_stuff).clamp(0.0, 2.2);
                }

                // Passive valve-to-waveguide boundary: `ex_wave_gain` strengthens scavenging, but the
                // reflected wave can never be larger than the returning wave that caused it.
                let u_rest = exhaust_port_flow(p_c - p_steady, g_v, Z_PIPE);
                let p_wave_bar = exhaust_port_wave(u_flow, u_rest, p_bwd_bar, Z_PIPE);
                // Supersonic valve-curtain blowdown jet turbulence (Mach-1 shear noise ONLY
                // during supercritical blowdown pulses -> authentic fiery exhaust roar under load
                // & 45-bar TDC Jake Brake blasts, with zero blowing-gasket hiss at diesel idle!)
                let jet_thresh = if is_diesel { 0.88 } else { 0.18 };
                let sonic_jet = (dp_th - jet_thresh).clamp(0.0, 5.0);
                let diesel_load_gate = if !is_diesel || jake_active {
                    1.0
                } else {
                    0.04 + 0.96 * self.throttle.powf(1.25)
                };
                let curtain_turb = if sonic_jet > 0.01 && diesel_load_gate > 0.02 {
                    let jet_amp = 0.44
                        * diesel_load_gate
                        * (sonic_jet * l_ex).sqrt().min(2.4)
                        * cyl_amp_scale.min(1.2);
                    self.rng.next_f32_signed() * jet_amp
                } else {
                    0.0
                };
                (p_wave_bar * BAR_TO_ACOUSTIC + curtain_turb).clamp(-6.0, 6.0)
            };

            primary_fwd_waves[i] = p_fwd_ac;

            // (g) Real indicated torque, bipolar structural force `dP/dt` & `d²P/dt²`
            // (Austen-Priede law), Draper in-cylinder cavity excitation, TDC piston slap,
            // and IVC/EVC poppet valve-seating impacts!
            let p_now = cyl.pressure(vol);
            total_indicated_torque += ((p_now - P_ATM) * dv_drad) as f64;

            // Exact poppet valve-seating impacts at IVC & EVC closing ramps (4-stroke piston engines)
            if has_poppet_valves && self.rpm > 120.0 {
                let seat_vel = (0.48 + 0.52 * ((self.rpm as f32) / 3_200.0).min(1.6))
                    * (0.85 + 0.30 * self.rng.next_f32());
                if cyl.prev_l_in > 0.008 && l_in <= 0.008 {
                    valve_seat_sum += seat_vel * CYLINDER_VE_BIAS[i];
                }
                if cyl.prev_l_ex > 0.008 && l_ex <= 0.008 {
                    valve_seat_sum += seat_vel * 1.12 * CYLINDER_VE_BIAS[i];
                }
            }
            cyl.prev_l_in = l_in;
            cyl.prev_l_ex = l_ex;

            // Physical TDC thrust-reversal piston-skirt slap (~7–12° ATDC, 1.5–2.5 ms after ignition):
            // Lateral side-thrust F_side = A_p * (P - P_atm) * (r/L) * sin(theta) slams the piston
            // skirt across the oil film from anti-thrust to thrust wall!
            if cyl.piston_slap_armed && !is_rotary && (7.0..45.0).contains(&theta) {
                let slap_angle = 7.5 + 3.8 * (1.0 - self.throttle) + (i as f32) * 0.28;
                if theta >= slap_angle as f64 {
                    cyl.piston_slap_armed = false;
                    let sin_th = (theta.to_radians().sin() as f32).max(0.12);
                    let f_side = ((p_now - P_ATM).max(0.0) / 36.0)
                        * bore_area_norm
                        * ((lambda as f32) / 0.30)
                        * (sin_th / 0.16)
                        * cold_clearance_mult;
                    let jit = 0.86 + 0.28 * self.rng.next_f32();
                    piston_slap_sum += f_side.clamp(0.0, 2.4) * jit * CYLINDER_VE_BIAS[i];
                }
            }

            // Exact signed `dP/dt` (bar/ms) & band-limited bipolar structural acceleration `d²P/dt²` (bar/ms²)
            let dp_signed = (p_now - cyl.prev_pressure) / (dt_f32 * 1000.0);
            let dp_smooth = cyl.prev_dp_smooth + dp_smooth_alpha * (dp_signed - cyl.prev_dp_smooth);
            let d2p_jerk = (dp_smooth - cyl.prev_dp_smooth) / (dt_f32 * 1000.0);
            cyl.prev_dp_smooth = dp_smooth;

            // Subtle per-cylinder acoustic phase/path weight along the engine block (`±10%`),
            // plus cold-oil / cold-iron structural transmissibility lift on freezing diesels!
            let cyl_block_w = bore_area_norm * CYLINDER_VE_BIAS[i];
            let cold_iron_tx = if is_diesel {
                1.0 + 0.34 * (1.0 - self.exhaust_heat).clamp(0.0, 1.0)
            } else {
                1.0
            };
            block_pressure_ac_sum += dp_signed.clamp(-18.0, 24.0) * cyl_block_w;
            block_pressure_jerk_sum += compress_jerk(d2p_jerk, 10.0) * cyl_block_w * cold_iron_tx;

            // In-cylinder Draper (1,0) gas cavity excitation during rapid premixed combustion
            if cyl.burn_active && cyl.diesel_delay_rem_deg <= 0.0 {
                let t_c_now = cyl.temperature();
                if t_c_now > peak_burn_temp {
                    peak_burn_temp = t_c_now;
                }
                if is_diesel && cyl.diesel_premix_energy > 0.0 && d2p_jerk > 0.35 {
                    draper_exc_sum += (d2p_jerk - 0.35).min(18.0) * cyl_block_w;
                }
            }

            let dp_per_ms = dp_signed.max(0.0);
            if cyl_num == 1 {
                // Capture Cylinder 1's real-time 720° thermodynamic P-θ, P-V & Gas-Exchange traces
                let bin =
                    (((theta / 720.0) * (INDICATOR_BINS as f64)) as usize).min(INDICATOR_BINS - 1);
                let vc_min = 1.0 / (cr - 1.0).max(4.0);
                let v_norm = ((vol - vc_min) / 1.0).clamp(0.0, 1.0);
                let ex_wave_gain_vis = 1.6 + 1.4 * self.throttle;
                let p_pl_vis = (((GAMMA - 1.0) * self.plenum_energy) / v_plenum).clamp(0.05, 3.25);
                let p_in_port_vis = (p_pl_vis + 1.85 * p_in_wave).clamp(0.06, 4.2);
                let p_ex_port_vis = (P_ATM + p_backpressure_bar + ex_wave_gain_vis * p_bwd_bar
                    - (0.08 + 0.10 * self.throttle) * cyl.u_ex_slug.max(0.0))
                .clamp(0.18, 4.8);
                self.indicator.p_bar[bin] = p_now;
                self.indicator.v_norm[bin] = v_norm;
                self.indicator.p_in_port_bar[bin] = p_in_port_vis;
                self.indicator.p_ex_port_bar[bin] = p_ex_port_vis;
                self.indicator.in_lift[bin] = l_in;
                self.indicator.ex_lift[bin] = l_ex;
                self.indicator.backpressure_bar = p_backpressure_bar;
                if cyl.fresh_air > 0.01 {
                    self.indicator.trapped_ve_pct = (cyl.fresh_air * 100.0).clamp(0.0, 260.0);
                }
                self.indicator.crank_deg = theta as f32;
                self.indicator.evo_deg = eff_evo as f32;
                self.indicator.evc_deg = eff_evc as f32;
                self.indicator.ivo_deg = eff_ivo as f32;
                self.indicator.ivc_deg = eff_ivc as f32;
                self.indicator.is_360_cycle = is_360_cycle;
                self.ind_cycle_peak_p = self.ind_cycle_peak_p.max(p_now);
                self.ind_cycle_peak_dp = self.ind_cycle_peak_dp.max(dp_per_ms);
                if bin < self.ind_prev_bin {
                    // Completed full cycle -> latch smoothed peaks & reset cycle accumulator
                    self.indicator.peak_p_bar = self.ind_cycle_peak_p;
                    self.indicator.peak_dp_per_ms = self.ind_cycle_peak_dp;
                    self.ind_cycle_peak_p = p_now;
                    self.ind_cycle_peak_dp = dp_per_ms;
                }
                self.ind_prev_bin = bin;
            }
            if is_cranking && !crank_catch_window {
                // During cranking (~140–240 RPM), slow piston compression still pushes a subtle
                // mechanical crankcase compression pulse into the engine block!
                if dp_per_ms > 0.015 {
                    block_shock_sum += (dp_per_ms * 0.14).min(0.18);
                }
            } else if dp_per_ms > 0.08 {
                if is_diesel {
                    let premix_boost = if cyl.diesel_premix_energy > 0.0 && cyl.burn_active {
                        1.0 + 1.8 * (1.0 - cyl.diesel_premix_prev_xb)
                    } else {
                        0.45
                    };
                    block_shock_sum += (dp_per_ms * 0.095 * premix_boost).min(1.6);
                } else {
                    block_shock_sum += (dp_per_ms * 0.040).min(0.85);
                }
            }
            cyl.prev_pressure = p_now;
        }

        // 6. Flywheel, Cold-Start Cranking & Exact Newtonian Longitudinal Gear Pull Dynamics
        let engine_size_scale = (eff_cyl_count as f64 / 6.0) * (spec.displacement_scale as f64);
        let rotary_torque_mult = if is_360_cycle { 2.0 } else { 1.0 };
        let ind_torque_nm =
            total_indicated_torque * 38.0 * rotary_torque_mult * (spec.displacement_scale as f64);
        let smooth_t_alpha = 1.0 - (-dt / 0.065).exp();
        self.mean_indicated_torque += (ind_torque_nm - self.mean_indicated_torque) * smooth_t_alpha;

        // Real flywheel mass smooths discrete stroke torque (92% mean + 8% instant impulse)
        let effective_drive_nm = 0.92 * self.mean_indicated_torque + 0.08 * ind_torque_nm;
        let pumping_brake =
            engine_size_scale * (1.0 - self.throttle as f64) * (72.0 + 0.018 * self.rpm);

        // Progressive mechanical friction, oil windage & high-RPM reciprocating pumping resistance
        // scaled by real mean piston speed (`stroke_mm / 82.0`) so ultra-short-stroke 12,500 RPM
        // 2-strokes & 10,750 RPM L-Twins spin freely to factory redline!
        let rn = rpm_norm as f64;
        let stroke_scale = (spec.stroke_mm as f64 / 82.0).clamp(0.55, 1.15);
        let eff_rpm_fric = self.rpm * stroke_scale;
        let progressive_windage = engine_size_scale * (18.0 * rn * rn + 52.0 * rn * rn * rn);
        let mech_friction = engine_size_scale
            * (21.0 + 0.0068 * eff_rpm_fric + 0.00000095 * eff_rpm_fric * eff_rpm_fric)
            + progressive_windage;

        let pedal_f64 = driver_pedal as f64;
        let rev_assist = if pedal_active && !ignition_cut {
            let base_assist = if is_heavy_truck {
                92.0
            } else if is_diesel {
                76.0
            } else {
                72.0
            };
            engine_size_scale
                * pedal_f64
                * (base_assist * (1.0 - 0.52 * rn * rn) + 18.0 * (vtec_blend as f64))
        } else {
            0.0
        };

        if is_stopping {
            // Physical Ignition-OFF compression spin-down: zero fuel/spark, real 0D compression
            // pulses progressively rock the slowing flywheel until it halts cleanly at 0 RPM!
            let low_rpm_w = 1.0 - (self.rpm / 460.0).clamp(0.0, 1.0);
            let inst_w = 0.10 + 0.50 * low_rpm_w;
            let stop_comp_nm = (1.0 - inst_w) * self.mean_indicated_torque + inst_w * ind_torque_nm;
            let comp_drag_bias = engine_size_scale * if is_diesel { 28.0 } else { 14.0 };
            let stop_drag = pumping_brake * 0.36 + mech_friction * 0.95 + comp_drag_bias;
            let net_stop_nm = stop_comp_nm - stop_drag;
            let accel_rpm_s = net_stop_nm * spec.inertia_factor * 0.44;
            self.rpm_rate = accel_rpm_s;
            self.rpm = (self.rpm + accel_rpm_s * dt).clamp(0.0, redline_rpm + 50.0);
        } else if let Some(target_crank_rpm) = crank_target_rpm_opt {
            // Pure-physics series-wound DC starter motor fighting REAL instantaneous 0D cylinder
            // compression (`ind_torque_nm`) — ZERO artificial LFO!
            // Real compression sag emerges naturally from each engine's exact cylinder count,
            // firing order, and compression ratio (tight ~11–16% rhythmic tug on 4-cyl & diesels,
            // silkier on V10/V12 & 13B rotary!).
            let rpm_noload = target_crank_rpm * 1.32;
            let stall_torque_nm = engine_size_scale
                * if is_heavy_truck {
                    255.0
                } else if is_diesel {
                    240.0
                } else {
                    185.0
                };
            let motor_curve = (1.0 - self.rpm / rpm_noload).clamp(0.0, 1.0);
            let starter_drive_nm = stall_torque_nm * motor_curve * (starter_motor_env as f64);

            // Cold oil viscous cranking drag + mechanical bearing friction
            let cold_drag_nm = mech_friction * 0.65
                + engine_size_scale
                    * (if is_diesel { 44.0 } else { 38.0 })
                    * (self.rpm / target_crank_rpm).clamp(0.0, 1.5);
            // Full real 0D indicated torque (compression dips negative before TDC; first-fire
            // combustion spikes strongly positive to catch & overrun the Bendix clutch!)
            let comp_weight = if crank_catch_window { 1.0 } else { 0.36 };
            let crank_net = starter_drive_nm + ind_torque_nm * comp_weight - cold_drag_nm;
            let accel_rpm_s = crank_net * spec.inertia_factor * 0.24;
            self.rpm_rate = accel_rpm_s;
            let min_crank = if starter_motor_env > 0.5 { 24.0 } else { 0.0 };
            self.rpm = (self.rpm + accel_rpm_s * dt).clamp(min_crank, redline_rpm);

            // Live DC armature current / pinion-tooth contact load (`0..1`) driven by real
            // motor back-EMF curve + instantaneous cylinder compression resistance!
            let comp_load_surge =
                (-ind_torque_nm / (210.0 * engine_size_scale.max(0.4))).clamp(-0.35, 0.60);
            starter_load = ((motor_curve * 0.55 + 0.36 + comp_load_surge) as f32).clamp(0.08, 1.0);
        } else if let Some(forced_rpm) = shift_override_rpm {
            self.rpm_rate = (forced_rpm - self.rpm) / dt;
            self.rpm = forced_rpm.clamp(idle_rpm * 0.85, redline_rpm + 50.0);
        } else if self.load_mode == LoadMode::SimBridge {
            // External Sim Telemetry Bridge (BeamNG OutGauge / UDP):
            // Track external driveline RPM smoothly (~18 ms time constant) while letting
            // real 0D cylinder thermodynamics, throttle load, boost & overrun react organically!
            let target = self.sim_rpm.clamp(0.0, redline_rpm + 350.0);
            let alpha = 1.0 - (-dt / 0.018).exp();
            let prev_rpm = self.rpm;
            self.rpm = (self.rpm + (target - self.rpm) * alpha).clamp(0.0, redline_rpm + 350.0);
            self.rpm_rate = (self.rpm - prev_rpm) / dt;
        } else if self.load_mode == LoadMode::SixSpeedPull && !launch_holding_clutch {
            // EXACT NEWTONIAN LONGITUDINAL VEHICLE DYNAMICS:
            //   d(RPM)/dt = (tau_crank * c_w - (F_aero + F_roll) * K_g) / (m_veh * K_g^2 + I_fly * c_w^2)
            // Uses real vehicle curb mass, frontal CdA, top-gear road speed, and per-engine peak torque!
            const C_W: f64 = 2.0 * PI / 60.0;
            let ratio = self.gearbox.gear_ratio_for(self.gear_idx, is_heavy_truck);
            let top_ratio = self.gearbox.top_gear_ratio_for(is_heavy_truck);
            let k_g = (spec.v_top_mps / redline_rpm) * (top_ratio / ratio);
            let v = (self.rpm * k_g).max(0.0);

            // Calibrate normalized 0D indicated torque so net brake flywheel output (after internal
            // friction & pumping) matches exact real-world `spec.peak_torque_nm`!
            let nm_per_unit = spec.peak_torque_nm / (465.0 * engine_size_scale.max(0.25));
            let crank_drive_nm = effective_drive_nm * nm_per_unit;

            // Realistic clutch-slip / torque-converter launch multiplication off idle in 1st gear
            let launch_rpm = idle_rpm + 0.22 * (redline_rpm - idle_rpm);
            let launch_assist_nm =
                if self.gear_idx == 0 && pedal_active && !ignition_cut && self.rpm < launch_rpm {
                    let slip = 1.0
                        - ((self.rpm - idle_rpm) / (launch_rpm - idle_rpm).max(1.0))
                            .clamp(0.0, 1.0);
                    let conv_mult = if self.gearbox == GearboxType::Auto {
                        0.60
                    } else {
                        0.38
                    };
                    spec.peak_torque_nm * pedal_f64 * conv_mult * slip
                } else {
                    0.0
                };
            let vtec_torque_nm = spec.peak_torque_nm * 0.14 * (vtec_blend as f64) * pedal_f64;

            let real_pumping_nm =
                (1.0 - self.throttle as f64) * spec.peak_torque_nm * (0.16 + 0.14 * rn);
            let real_friction_nm = spec.peak_torque_nm * (0.042 + 0.055 * rn + 0.068 * rn * rn);
            let jake_retard_nm = if jake_active {
                spec.peak_torque_nm * 0.44 * (0.35 + 0.65 * rn)
            } else {
                0.0
            };

            let in_idle_window =
                !pedal_active && self.gear_idx == 0 && (self.rpm - eff_target_rpm).abs() < 260.0;
            let ecu_stab_nm = if in_idle_window {
                let eff_t = eff_target_rpm + self.idle_wander * idle_weight;
                let e = (eff_t - self.rpm).clamp(-200.0, 200.0);
                (e * 0.95 * engine_size_scale * nm_per_unit)
                    .clamp(-0.35 * spec.peak_torque_nm, 0.35 * spec.peak_torque_nm)
            } else {
                0.0
            };

            let clutch_engage = if self.gear_idx == 0 && !pedal_active {
                ((self.rpm - idle_rpm) / 160.0).clamp(0.0, 1.0)
            } else {
                1.0
            };
            let f_aero = 0.5 * 1.225 * spec.aero_cda * v * v;
            let c_rr = if is_heavy_truck { 0.0075 } else { 0.0115 };
            let f_roll = c_rr * spec.curb_mass_kg * 9.81;
            // Gentle engine-off-pedal trail-deceleration in gears 2+ so releasing the pedal
            // in 5th/6th smoothly cascades down through the gears without coasting forever
            // (analog part-throttle > 1% cruises freely with zero trail brake!).
            let trail_decel_n = if !pedal_active && self.gear_idx > 0 {
                spec.curb_mass_kg * (if is_heavy_truck { 0.85 } else { 4.2 })
            } else {
                0.0
            };
            let road_drag_term = (f_aero + f_roll + trail_decel_n) * k_g * clutch_engage;

            let crank_net_nm = crank_drive_nm + launch_assist_nm + vtec_torque_nm + ecu_stab_nm
                - real_pumping_nm
                - real_friction_nm
                - jake_retard_nm;

            let i_fly =
                (4.5 / spec.inertia_factor.max(4.0)) * (spec.curb_mass_kg / 1500.0).powf(0.35);
            let denom = spec.curb_mass_kg * k_g * k_g + i_fly * C_W * C_W;
            let mut accel_rpm_s = (crank_net_nm * C_W - road_drag_term) / denom.max(1e-5);

            if self.rpm < idle_rpm + 25.0 && !pedal_active {
                let idle_err = (idle_rpm - self.rpm).max(0.0);
                accel_rpm_s += idle_err * 22.0;
            }
            self.rpm_rate = accel_rpm_s;
            let min_rpm_floor = if matches!(self.starter_state, StarterState::ColdFlare { .. }) {
                160.0
            } else {
                idle_rpm * 0.85
            };
            self.rpm = (self.rpm + accel_rpm_s * dt).clamp(min_rpm_floor, redline_rpm + 50.0);
        } else {
            // Neutral free-revving, 2-Step Launch clutch-held standstill, or Eddy-Current Dyno Hold
            let (inertia_scale, external_load_nm) = match self.load_mode {
                LoadMode::Neutral | LoadMode::SixSpeedPull => {
                    let neutral_prog = 1.0 / (1.0 + 0.65 * rn * rn);
                    let jake_drag = if jake_active {
                        engine_size_scale * 145.0 * (0.4 + 0.6 * rn)
                    } else {
                        0.0
                    };
                    (neutral_prog, jake_drag)
                }
                LoadMode::DynoHold => {
                    let over_target = (self.rpm - target_rpm).max(0.0);
                    let dyno_brake = over_target * 2.85 * engine_size_scale;
                    (0.42, dyno_brake)
                }
                LoadMode::DynoPull | LoadMode::SimBridge => {
                    if self.dyno_pull_phase == DynoPullPhase::Sweeping {
                        // Eddy-current chassis-dyno sweep brake: pins RPM cleanly along the controlled
                        // ramp so boost spools fully and the live 0D torque/power curve traces smoothly!
                        let over_sweep = (self.rpm - self.dyno_pull_rpm_target).max(-80.0);
                        let dyno_brake = (over_sweep * 3.4 + 45.0).max(0.0) * engine_size_scale;
                        (0.38, dyno_brake)
                    } else if self.dyno_pull_phase == DynoPullPhase::Settling {
                        let over_start = (self.rpm - self.dyno_pull_rpm_target).max(0.0);
                        (0.55, over_start * 2.6 * engine_size_scale)
                    } else {
                        (0.75, 0.0)
                    }
                }
            };

            let in_idle_window = !pedal_active
                && cold_catch_bark_thr.is_none()
                && (self.rpm - eff_target_rpm).abs() < 260.0;
            let ecu_spark_stab_nm = if in_idle_window {
                let eff_t = eff_target_rpm + self.idle_wander * idle_weight;
                let e = (eff_t - self.rpm).clamp(-200.0, 200.0);
                (e * 0.95 * engine_size_scale)
                    .clamp(-95.0 * engine_size_scale, 95.0 * engine_size_scale)
            } else {
                0.0
            };

            let net_torque = effective_drive_nm + rev_assist + ecu_spark_stab_nm
                - pumping_brake
                - mech_friction
                - external_load_nm;
            let mut accel_rpm_s = net_torque * spec.inertia_factor * inertia_scale;

            if self.rpm < idle_rpm + 25.0 && !pedal_active && cold_catch_bark_thr.is_none() {
                let idle_err = (idle_rpm - self.rpm).max(0.0);
                accel_rpm_s += idle_err * 22.0;
            }

            self.rpm_rate = accel_rpm_s;
            let min_rpm_floor = if matches!(self.starter_state, StarterState::ColdFlare { .. }) {
                160.0
            } else {
                idle_rpm * 0.85
            };
            self.rpm = (self.rpm + accel_rpm_s * dt).clamp(min_rpm_floor, redline_rpm + 50.0);
        }

        if self.load_mode == LoadMode::SixSpeedPull
            && !is_cranking
            && !is_stopping
            && !launch_holding_clutch
        {
            if matches!(self.shift_state, ShiftState::InGear) {
                let ratio = self.gearbox.gear_ratio_for(self.gear_idx, is_heavy_truck);
                let top_ratio = self.gearbox.top_gear_ratio_for(is_heavy_truck);
                let k_g = (spec.v_top_mps / redline_rpm) * (top_ratio / ratio);
                let standstill_fade = if self.gear_idx == 0 && !pedal_active {
                    ((self.rpm - idle_rpm - 35.0) / 140.0).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                self.vehicle_speed_mps = (self.rpm * k_g * standstill_fade).max(0.0);
            }
        } else {
            self.vehicle_speed_mps = 0.0;
        }

        // 6b. Live Calibrated Flywheel Brake Torque (Nm) & Power (hp) from 0D Cylinder IMEP:
        // Calibrated against each engine's factory stock baseline (`default_induction`, `fuel_cycle`,
        // and friction loss) so stock factory pulls match real-world Nm & hp specs, while live
        // induction swaps (NA -> Turbo/SC), VTEC, 2-stroke plugging, and cylinder faults shift the
        // dyno curve organically from real 0D cylinder pressure!
        let factory_ind_ref = match spec.fuel_cycle {
            FuelCycle::TwoStrokeDiesel => 214.0,
            FuelCycle::Diesel => {
                if is_heavy_truck {
                    244.0
                } else {
                    236.0
                }
            }
            FuelCycle::Rotary => {
                if self.mode != EngineMode::Custom
                    && self.mode.default_induction() != InductionType::NaturallyAspirated
                {
                    440.0
                } else {
                    346.0
                }
            }
            FuelCycle::TwoStroke => 385.0,
            FuelCycle::Petrol => {
                if spec.vtec_rpm.is_some() {
                    468.0
                } else if self.mode != EngineMode::Custom
                    && self.mode.default_induction() != InductionType::NaturallyAspirated
                {
                    518.0
                } else {
                    358.0
                }
            }
        };
        let nm_per_unit_live =
            spec.peak_torque_nm / (factory_ind_ref * engine_size_scale.max(0.25));
        let vtec_tq_live =
            spec.peak_torque_nm * 0.14 * (vtec_blend as f64) * (self.throttle as f64);
        let pump_tq_live = (1.0 - self.throttle as f64) * spec.peak_torque_nm * (0.16 + 0.14 * rn);
        // Cold-soak oil viscosity drag (`14°C` thick oil loses ~5–7% friction power vs warm `92°C`!)
        let cold_oil_mult = 1.0 + 0.56 * (1.0 - self.exhaust_heat as f64).clamp(0.0, 1.0).powf(1.2);
        // Supercharger parasitic mechanical blower drive drag (Roots/twin-screw consumes ~10–16%
        // crank power under boost; Detroit 8V71's factory blower is already baked into `factory_ind_ref`)
        let sc_parasitic_nm = if self.induction == InductionType::Supercharger
            && spec.fuel_cycle != FuelCycle::TwoStrokeDiesel
        {
            spec.peak_torque_nm
                * (0.04 + 0.13 * (self.boost_bar.max(0.0) as f64) * (0.45 + 0.55 * rn))
        } else {
            0.0
        };
        // Realistic mechanical friction & high-RPM windage/valvetrain drag: keeps peak torque at
        // mid-RPM and naturally tapers high-RPM torque into accurate real-world peak horsepower!
        let fric_tq_live = if is_diesel {
            let d_quad = if spec.fuel_cycle == FuelCycle::TwoStrokeDiesel {
                0.060
            } else {
                0.095
            };
            spec.peak_torque_nm * (0.038 + 0.054 * rn + d_quad * rn * rn) * cold_oil_mult
        } else {
            let high_rev_f = ((spec.redline_rpm as f64 - 6_500.0) / 2_500.0).clamp(0.0, 1.0);
            let ultra_rev_f = ((spec.redline_rpm as f64 - 9_500.0) / 5_000.0).clamp(0.0, 1.0);
            let quad_drag = 0.048 - 0.028 * high_rev_f - 0.014 * ultra_rev_f;
            spec.peak_torque_nm
                * (0.036 + (0.038 - 0.016 * ultra_rev_f) * rn + quad_drag * rn * rn)
                * cold_oil_mult
        };
        let inst_brake_nm = if is_stopping || is_cranking || self.rpm < 80.0 {
            0.0
        } else {
            ((self.mean_indicated_torque * nm_per_unit_live + vtec_tq_live
                - pump_tq_live
                - fric_tq_live
                - sc_parasitic_nm) as f32)
                .clamp(
                    -0.5 * spec.peak_torque_nm as f32,
                    spec.peak_torque_nm as f32 * 2.4,
                )
        };
        // Fast 32 ms tracking during active Dyno Pull sweeps minimizes RPM phase lag on the chart
        let tq_tau = if self.dyno_pull_phase == DynoPullPhase::Sweeping {
            0.032
        } else {
            0.085
        };
        let tq_alpha = 1.0 - (-dt_f32 / tq_tau).exp();
        self.brake_torque_nm += (inst_brake_nm - self.brake_torque_nm) * tq_alpha;
        self.brake_power_hp = (self.brake_torque_nm.max(0.0) * (self.rpm as f32)) / 7127.0;

        // 7. Exhaust thermal state & bulk gas velocity
        let load_heat_bonus = if matches!(
            self.load_mode,
            LoadMode::SixSpeedPull | LoadMode::DynoHold | LoadMode::DynoPull | LoadMode::SimBridge
        ) && self.throttle > 0.7
        {
            0.14
        } else {
            0.0
        };
        let heat_target =
            (0.18 + 0.52 * self.throttle + 0.28 * rpm_norm + load_heat_bonus).clamp(0.0, 1.0);
        // Realistic engine block thermal inertia: warms briskly under WOT load (`~2.2 s`),
        // warms gradually at idle (`~12 s`) and cools slowly (`~18 s`) so Cold Soak / Hot A/B
        // holds its thermal state cleanly while drifting organically with driving load!
        let heat_tau = if heat_target > self.exhaust_heat {
            16.0 - 8.0 * self.throttle.clamp(0.0, 1.0)
        } else {
            20.0
        };
        self.exhaust_heat += (heat_target - self.exhaust_heat) * (1.0 - (-dt_f32 / heat_tau).exp());

        // Single-midpipe Inline-4 & Twin-Scroll B58 I6 funnel all gas through ONE main downpipe!
        // Unthrottled diesels draw full ambient air even at idle, so scale their exhaust gas
        // velocity by real thermal expansion & RPM/load (~7–10 m/s at idle, ~90 m/s at full boost!)
        // to eliminate spurious idle jet/junction blowing noise.
        let single_pipe_boost = if spec.single_midpipe { 1.45 } else { 1.0 };
        let flow_from_thermo = if is_diesel {
            (exhaust_mass_flow_sum
                * (0.11 / cyl_flow_scale)
                * single_pipe_boost
                * (0.38 + 0.62 * self.throttle + 0.65 * rpm_norm))
                .clamp(6.0, 128.0)
        } else {
            (exhaust_mass_flow_sum * (0.28 / cyl_flow_scale) * single_pipe_boost).clamp(6.0, 132.0)
        };
        let flow_alpha = 1.0 - (-dt_f32 / 0.055).exp();
        self.bulk_flow_mps += (flow_from_thermo - self.bulk_flow_mps) * flow_alpha;
        // Fast ~4 ms rectified exhaust-pulse envelope for natural firing-modulated turbine acoustics
        let inst_pulse =
            (exhaust_mass_flow_sum / (240.0 * cyl_flow_scale.max(0.4))).clamp(0.0, 1.6);
        let pulse_alpha = 1.0 - (-dt_f32 / 0.0045).exp();
        self.turbo_pulse_env += (inst_pulse - self.turbo_pulse_env) * pulse_alpha;

        // 7b. Physical Forced Induction Spool, Boost Pressure, External Wastegate & BOV Dynamics
        match self.induction {
            InductionType::NaturallyAspirated => {
                self.turbo_speed_norm = 0.0;
                self.boost_bar = 0.0;
                self.bov_release_env = 0.0;
                self.wastegate_open = 0.0;
            }
            InductionType::SingleTurbo | InductionType::TwinTurbo => {
                let is_twin = self.induction == InductionType::TwinTurbo;
                // Exhaust enthalpy & mass flow physically drive the turbine wheel up to wastegate/VGT clamp:
                // Petrol hits ~1.15–1.25 bar; M57 VGT diesel hits ~1.55 bar; 16.4L Scania DC16 VGT hits ~2.10 bar!
                // Active 2-Step Anti-Lag & manifold afterfire physically inject real enthalpy into the turbine!
                let als_spool_boost =
                    (if self.launch_active { 0.68 } else { 0.0 }) + self.als_enthalpy_boost * 0.55;
                let is_divided_twin_scroll = !is_twin
                    && spec.single_midpipe
                    && spec.per_bank >= 2
                    && spec.num_cylinders >= 4
                    && !matches!(self.mode, EngineMode::ScaniaDc16V8 | EngineMode::VwTdiPdI4);
                let twin_scroll_pulse_bonus = if is_divided_twin_scroll { 1.12 } else { 1.0 };
                // Lower downstream exhaust backpressure increases turbine expansion ratio -> faster spool!
                let free_flow_spool =
                    (1.06 - 0.24 * self.exhaust_flow.restriction_coeff).clamp(0.88, 1.06);
                let flow_term = if is_diesel {
                    (((self.bulk_flow_mps - 11.0) / 30.0)
                        * twin_scroll_pulse_bonus
                        * free_flow_spool
                        + 0.95 * rpm_norm * (0.20 + 0.80 * self.throttle)
                        + als_spool_boost * 0.6)
                        .clamp(0.0, 1.55)
                } else {
                    (((self.bulk_flow_mps - 14.0) / 48.0)
                        * twin_scroll_pulse_bonus
                        * free_flow_spool
                        + als_spool_boost)
                        .clamp(0.0, 1.48)
                };
                // Real turbo shafts freewheel at ~10–16% max speed at idle from baseline exhaust flow,
                // and coast down gradually over ~0.85–1.35 s after throttle lift (audible spool-down!)
                let running_gate = ((self.rpm as f32 - 180.0) / 300.0).clamp(0.0, 1.0);
                let idle_freewheel = if is_diesel {
                    (0.11 + 0.06 * (1.0 - self.vgt_vane_pos)) * running_gate
                } else {
                    0.09 * running_gate
                };
                let exhaust_energy =
                    flow_term * (0.58 + 0.42 * self.exhaust_heat) * (0.14 + 0.86 * self.throttle);
                let target_spool = exhaust_energy
                    .powf(0.75)
                    .max(idle_freewheel)
                    .clamp(0.0, 1.0);
                let spool_tau = if target_spool > self.turbo_speed_norm {
                    let base_up = if is_heavy_truck {
                        0.50
                    } else if is_twin {
                        0.21
                    } else {
                        0.34
                    };
                    if is_divided_twin_scroll {
                        base_up * 0.84
                    } else {
                        base_up
                    }
                } else if is_heavy_truck {
                    1.35
                } else if is_twin {
                    0.78
                } else {
                    1.05
                };
                self.turbo_speed_norm +=
                    (target_spool - self.turbo_speed_norm) * (1.0 - (-dt_f32 / spool_tau).exp());

                let max_boost = if is_heavy_truck {
                    2.10
                } else if is_diesel {
                    1.55
                } else if is_twin {
                    1.25
                } else {
                    1.15
                };
                let target_boost =
                    (self.turbo_speed_norm * self.turbo_speed_norm * max_boost * self.throttle)
                        .clamp(0.0, max_boost);

                // Spring-loaded external wastegate cracks open once boost approaches spring target
                // (~70% of max_boost under load, or during active 2-step anti-lag!) -> Screamer Pipe!
                let wg_ratio = self.boost_bar / max_boost.max(0.5);
                let wg_target = if self.throttle > 0.35 && wg_ratio > 0.68 {
                    ((wg_ratio - 0.68) / 0.28).clamp(0.0, 1.0)
                } else if self.launch_active && self.boost_bar > 0.35 {
                    0.55
                } else {
                    0.0
                };
                let wg_tau = if wg_target > self.wastegate_open {
                    0.025
                } else {
                    0.045
                };
                self.wastegate_open +=
                    (wg_target - self.wastegate_open) * (1.0 - (-dt_f32 / wg_tau).exp());

                // Variable-Geometry Turbine (VGT) vane actuator dynamics (M57, 1.9 TDI, Scania DC16):
                // Vanes close tight (`~0.16`) at idle & low-RPM spool for instant boost, open progressively
                // with boost/RPM (`~0.55`), and SNAP WIDE OPEN (`0.96`) on lift-off -> iconic "turbo owl"!
                let vgt_target = if self.throttle < 0.08 && self.rpm > idle_rpm + 220.0 {
                    0.96
                } else if self.throttle < 0.10 {
                    0.18
                } else {
                    (0.14 + 0.42 * wg_ratio + 0.24 * rpm_norm).clamp(0.14, 0.88)
                };
                let vgt_tau = if vgt_target > self.vgt_vane_pos {
                    0.032
                } else {
                    0.075
                };
                self.vgt_vane_pos +=
                    (vgt_target - self.vgt_vane_pos) * (1.0 - (-dt_f32 / vgt_tau).exp());

                // Detect sudden throttle lift while under boost (sample-rate independent rate in 1/s)
                // Petrol: butterfly slams shut -> BOV / compressor flutter; Diesel (no butterfly): subtler VGT/turbo bark!
                let thr_drop_rate = (self.prev_throttle - self.throttle) / dt_f32;
                let trapped_charge =
                    (self.turbo_speed_norm * self.turbo_speed_norm * max_boost).max(self.boost_bar);
                if trapped_charge > 0.18 && self.throttle < 0.38 && thr_drop_rate > 2.8 {
                    let bov_scale = if is_diesel { 0.48 } else { 1.0 };
                    let target_bov = ((trapped_charge / max_boost) * bov_scale).clamp(0.22, 1.0);
                    if target_bov > self.bov_release_env {
                        self.bov_release_env = target_bov;
                    }
                }
                let bov_decay_tau = if is_heavy_truck {
                    0.44
                } else if is_twin {
                    0.22
                } else {
                    0.46
                };
                self.bov_release_env *= (-dt_f32 / bov_decay_tau).exp();
                if self.bov_release_env < 1e-4 {
                    self.bov_release_env = 0.0;
                }

                let boost_tau = if target_boost > self.boost_bar {
                    0.055
                } else {
                    0.045
                };
                self.boost_bar +=
                    (target_boost - self.boost_bar) * (1.0 - (-dt_f32 / boost_tau).exp());
            }
            InductionType::Supercharger => {
                // Positive-displacement Roots / Twin-Screw: zero lag, linear with RPM × throttle!
                // Gated smoothly by cranking/stopping speed so a shut-off blower doesn't boost at 20 RPM.
                let sc_run_gate = if is_stopping || is_cranking {
                    ((self.rpm / (idle_rpm * 0.70).max(200.0)) as f32).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                // On uniflow 2-stroke diesels (Detroit 8V71), the gear-driven Roots scavenging blower
                // pumps positive airbox pressure continuously from idle to redline (no bypass!).
                if spec.fuel_cycle == FuelCycle::TwoStrokeDiesel {
                    self.turbo_speed_norm =
                        ((0.34 + 0.66 * rpm_norm) * sc_run_gate).clamp(0.0, 1.0);
                    let target_boost = ((0.18 + 0.64 * rpm_norm + 0.14 * self.throttle)
                        * sc_run_gate)
                        .clamp(0.0, 0.98);
                    self.boost_bar +=
                        (target_boost - self.boost_bar) * (1.0 - (-dt_f32 / 0.030).exp());
                } else {
                    self.turbo_speed_norm =
                        ((0.18 + 0.82 * rpm_norm) * (0.20 + 0.80 * self.throttle) * sc_run_gate)
                            .clamp(0.0, 1.0);
                    let target_boost =
                        (0.88 * self.throttle * (0.38 + 0.62 * rpm_norm) * sc_run_gate)
                            .clamp(0.0, 0.92);
                    self.boost_bar +=
                        (target_boost - self.boost_bar) * (1.0 - (-dt_f32 / 0.025).exp());
                }
                self.bov_release_env = 0.0;
                self.wastegate_open = 0.0;
            }
        }

        // 8. Live AC intake plenum & individual velocity-stack ram-wave excitation:
        //    Fast 10 ms mean-pressure tracker prevents the DC vacuum->ambient manifold-filling step
        //    from creating a fake hollow "BLOOP!" on abrupt ITB throttle snaps, while per-cylinder
        //    velocity-stack ram-wave pulses deliver rich, harmonic carbon-plenum induction roar!
        let p_plenum_now = (((GAMMA - 1.0) * self.plenum_energy) / v_plenum).clamp(0.05, 3.25);
        let plenum_dc_alpha = 1.0 - (-dt_f32 / 0.010).exp();
        self.plenum_p_avg += (p_plenum_now - self.plenum_p_avg) * plenum_dc_alpha;
        let p_ripple = ((p_plenum_now - self.plenum_p_avg) * 6.5).clamp(-1.4, 1.4);

        let flow_dc_alpha = 1.0 - (-dt_f32 / 0.008).exp();
        let norm_in_flow = 0.45 * (intake_mass_flow_sum / (140.0 * cyl_flow_scale.max(0.5)))
            + 0.85 * (intake_ram_pulse_sum / cyl_flow_scale.max(0.5));
        self.intake_flow_avg += (norm_in_flow - self.intake_flow_avg) * flow_dc_alpha;
        let flow_ripple = (norm_in_flow - self.intake_flow_avg) * 1.15;

        // Crisp velocity-stack tip-in inrush + physical sonic manifold vacuum-release gulp:
        // When stabbing the throttle from idle vacuum (`P_plenum < 0.6 bar`), atmospheric air slams
        // past the opening butterfly into the evacuated manifold for ~28 ms -> iconic "CHUH-BWAAAP!"
        let thr_rise_rate = ((self.throttle - self.prev_throttle) / dt_f32).clamp(0.0, 28.0);
        let vac_delta = if is_diesel {
            0.0
        } else {
            (P_ATM - p_plenum_now).clamp(0.0, 0.85)
        };
        let snap_drive = (vac_delta * (thr_rise_rate / 14.0)).clamp(0.0, 1.25);
        if snap_drive > self.intake_snap_env {
            self.intake_snap_env +=
                (snap_drive - self.intake_snap_env) * (1.0 - (-dt_f32 / 0.004).exp());
        } else {
            self.intake_snap_env *= (-dt_f32 / 0.026).exp();
        }
        let tip_in_bark = match self.intake_type {
            IntakeType::OpenItbs => 1.0 + (thr_rise_rate * 0.026).min(0.55),
            IntakeType::ItbCarbonPlenum => 1.0 + (thr_rise_rate * 0.018).min(0.38),
            IntakeType::ConeFilter | IntakeType::ColdAirIntake => {
                1.0 + (thr_rise_rate * 0.012).min(0.24)
            }
            IntakeType::StockAirbox => 1.0,
        };
        let blip_inrush = if shift_fast_itb_blip {
            1.32
        } else {
            tip_in_bark
        };
        let (p_mix, f_mix, intake_arch_gain) = match self.intake_type {
            IntakeType::StockAirbox => (0.55, 0.72, 0.80),
            IntakeType::ConeFilter => (0.45, 1.00, 1.08),
            IntakeType::ColdAirIntake => (0.62, 0.96, 1.14),
            IntakeType::ItbCarbonPlenum => (0.42, 1.05, 1.12),
            // Raw Open ITBs have NO shared plenum -> pure per-port individual suction pulses!
            IntakeType::OpenItbs => (0.14, 1.22, 1.06),
        };
        let itb_vtec_scale =
            spec.intake_gain_scale * intake_arch_gain * (1.0 + 0.45 * vtec_blend) * blip_inrush;
        let flow_weight = if is_diesel {
            0.22 + 0.78 * self.throttle
        } else if self.intake_type == IntakeType::OpenItbs {
            // Closed individual throttle blades block the stacks at idle/lift -> dramatic BWAAAH on tip-in!
            0.12 + 0.88 * self.throttle
        } else {
            0.22 + 0.78 * self.throttle
        };
        let intake_plenum_ac = ((p_mix * p_ripple + f_mix * flow_ripple * flow_weight)
            * itb_vtec_scale)
            .clamp(-2.5, 2.5);

        // 9. Physically Modelled Manifold Unburnt-Fuel Mass & Hot-Wall Overrun / ALS Ignition:
        //    Tracks real unburnt air-fuel pockets entering each bank's hot exhaust collector from:
        //    - Lift-off intake-port wall-film evaporation & rich decel pockets (`in_overrun`)
        //    - 2-Step Launch Control / Anti-Lag spark-cut & retarded combustion enthalpy
        //    - Flat-shift DCT ignition-cut & dead `NoSpark` coil packs
        //    Diesels inject zero fuel on overrun -> completely crackle-free decel!
        let target_egt_c = if is_diesel {
            190.0 + 490.0 * self.exhaust_heat
        } else if is_rotary {
            350.0 + 610.0 * self.exhaust_heat + 140.0 * self.als_enthalpy_boost
        } else {
            290.0 + 585.0 * self.exhaust_heat + 135.0 * self.als_enthalpy_boost
        };
        let egt_alpha = 1.0 - (-dt_f32 / 0.35).exp();
        self.port_egt_c += (target_egt_c - self.port_egt_c) * egt_alpha;
        self.als_enthalpy_boost *= (-dt_f32 / 0.28).exp();

        if self.pop_cooldown > 0.0 {
            self.pop_cooldown = (self.pop_cooldown - dt_f32).max(0.0);
        }

        let sweep_decay = (-dt_f32 * (1.2 + 0.032 * self.bulk_flow_mps)).exp();
        if is_diesel {
            self.unburnt_fuel_mass = [0.0; 2];
        } else {
            // Port wall-film evaporation & rich decel pocket feed during hot lift-off overrun
            if in_overrun && self.rpm > 1650.0 {
                let decel_factor = ((-self.rpm_rate as f32 - 180.0) / 1400.0).clamp(0.20, 1.35);
                let rpm_factor = ((self.rpm as f32 - 1650.0) / 3200.0).clamp(0.0, 1.1);
                let rotary_rich = if is_rotary { 1.45 } else { 1.0 };
                let film_rate = 2.6 * decel_factor * rpm_factor * self.exhaust_heat * rotary_rich;
                self.unburnt_fuel_mass[0] =
                    (self.unburnt_fuel_mass[0] + film_rate * dt_f32).min(3.2);
                self.unburnt_fuel_mass[1] =
                    (self.unburnt_fuel_mass[1] + film_rate * dt_f32).min(3.2);
            }

            let egt_hot_enough = self.port_egt_c > 475.0 || self.launch_active;
            let ign_thresh = if self.launch_active {
                0.22
            } else if is_rotary {
                0.28
            } else {
                0.38
            };
            let bank_start = (self.rng.next_u64() as usize) & 1;
            for step_b in 0..2 {
                let bank = (bank_start + step_b) & 1;
                self.unburnt_fuel_mass[bank] *= sweep_decay;
                let fuel_mass = self.unburnt_fuel_mass[bank];
                if egt_hot_enough && fuel_mass >= ign_thresh && self.pop_cooldown <= 0.0 {
                    let hot_prob = (((self.port_egt_c - 440.0) / 320.0).clamp(0.18, 1.0)
                        * if self.launch_active { 1.8 } else { 1.0 })
                        * 22.0
                        * dt_f32;
                    if self.rng.next_f32() < hot_prob {
                        let burn_frac = 0.62 + 0.24 * self.rng.next_f32();
                        let burned = fuel_mass * burn_frac;
                        self.unburnt_fuel_mass[bank] = (fuel_mass - burned).max(0.0);
                        let egt_energy = ((self.port_egt_c - 420.0) / 420.0).clamp(0.35, 1.35);
                        let pop_amp = (0.48 + 0.95 * burned.sqrt()) * egt_energy;
                        let clamped_amp = if self.launch_active {
                            pop_amp.clamp(0.85, 1.65)
                        } else {
                            pop_amp.clamp(0.38, 1.25)
                        };
                        self.collector_pops[bank].trigger(clamped_amp);
                        self.als_enthalpy_boost =
                            (self.als_enthalpy_boost + burned * 0.72).min(1.6);
                        self.pop_cooldown = if self.launch_active {
                            0.028 + 0.024 * self.rng.next_f32()
                        } else {
                            0.055 + 0.115 * self.rng.next_f32()
                        };
                    }
                }
            }
        }

        let coll_pop_waves = [
            self.collector_pops[0].step(dt_f32, &mut self.rng),
            self.collector_pops[1].step(dt_f32, &mut self.rng),
        ];

        let gear_ratio_norm = if self.load_mode == LoadMode::SixSpeedPull && !launch_holding_clutch
        {
            let r = self.gearbox.gear_ratio_for(self.gear_idx, is_heavy_truck);
            let r_top = self.gearbox.top_gear_ratio_for(is_heavy_truck);
            (r / r_top.max(0.2)).clamp(0.5, 16.0) as f32
        } else {
            0.0
        };

        // Normalize per-cylinder structural & mechanical signals across 2–12 cylinder architectures
        let cyl_mech_norm = (6.0 / eff_cyl_count).sqrt();
        let multi_cyl_diesel_smooth = (6.0 / eff_cyl_count).powf(0.45).clamp(0.55, 1.15);

        // Live Draper (1938) transverse (1,0) combustion-chamber standing-wave frequency:
        //   f_{1,0} = 1.841 * c_gas / (pi * bore),  c_gas = 20.05 * sqrt(T_K)
        let t_cav_k = ((if peak_burn_temp > 0.5 {
            peak_burn_temp
        } else {
            4.2
        }) * 300.0)
            .clamp(700.0, 2_600.0);
        let c_gas_mps = 20.05 * t_cav_k.sqrt();
        let bore_m = (spec.bore_mm * 0.001).max(0.04);
        let draper_cavity_hz =
            (1.841 * c_gas_mps / (std::f32::consts::PI * bore_m)).clamp(1_600.0, 7_500.0);

        EngineStepOutput {
            primary_fwd_waves,
            collector_pops: coll_pop_waves,
            intake_plenum_ac,
            intake_snap: self.intake_snap_env.clamp(0.0, 1.0),
            block_impulse: block_shock_sum * cyl_mech_norm,
            block_pressure_ac: block_pressure_ac_sum * cyl_mech_norm,
            block_pressure_jerk: block_pressure_jerk_sum * cyl_mech_norm * multi_cyl_diesel_smooth,
            piston_slap_impulse: piston_slap_sum * cyl_mech_norm * multi_cyl_diesel_smooth,
            valve_seat_impulse: valve_seat_sum * cyl_mech_norm,
            draper_cavity_hz,
            draper_exc: draper_exc_sum * cyl_mech_norm * multi_cyl_diesel_smooth,
            injector_impulse: injector_impulse_sum * cyl_mech_norm * multi_cyl_diesel_smooth,
            rpm: self.rpm as f32,
            rpm_rate: self.rpm_rate as f32,
            crank_deg: (self.total_crank_deg % 3600.0) as f32,
            gear: self.current_gear(),
            gear_ratio_norm,
            speed_kmh: self.speed_kmh(),
            throttle: self.throttle,
            exhaust_heat: self.exhaust_heat,
            bulk_flow_mps: self.bulk_flow_mps,
            fuel_cycle: spec.fuel_cycle,
            diesel_injection: diesel_inj,
            induction: self.induction,
            intake_type: self.intake_type,
            boost_bar: self.boost_bar,
            turbo_speed_norm: self.turbo_speed_norm,
            turbo_pulse_env: self.turbo_pulse_env,
            bov_release_env: self.bov_release_env,
            wastegate_open: self.wastegate_open,
            vgt_vane_pos: self.vgt_vane_pos,
            vtec_blend,
            starter_motor_env,
            starter_load,
            jake_brake_active: jake_active,
            launch_active: self.launch_active,
        }
    }
}

#[cfg(test)]
mod tests;
