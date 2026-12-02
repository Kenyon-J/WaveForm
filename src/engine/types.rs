//! Core enums, constants, RNG, and telemetry/output types for the 0D engine model.

/// Maximum number of cylinders supported (2 banks × 6 primaries/bank, up to V12).
pub const MAX_CYLINDERS: usize = 12;
/// Number of primary slots per bank (`0..6` = Bank 0, `6..12` = Bank 1).
pub const BANK_SLOTS: usize = 6;

/// Ambient atmospheric pressure (normalized bar: 1.0 = 101.325 kPa).
pub const P_ATM: f32 = 1.0;

/// Ratio of specific heats for hot engine gas mixture.
pub(super) const GAMMA: f32 = 1.35;

/// Conversion factor from 1D waveguide acoustic pressure units to bar at the exhaust port.
pub const ACOUSTIC_TO_BAR: f32 = 0.38;
pub const BAR_TO_ACOUSTIC: f32 = 1.0 / ACOUSTIC_TO_BAR;

/// Per-cylinder volumetric efficiency & runner impedance spread (~±7.5% real-world
/// intake/exhaust port dispersion) — physically populates rich 0.5x/1x/2x/3x engine orders
/// (including real Inline-4 end-vs-center runner asymmetry on slots 0,1 vs 6,7)
/// so even-fire piston engines sound unmistakably reciprocating rather than a rotary/buzzer.
pub(super) const CYLINDER_VE_BIAS: [f32; MAX_CYLINDERS] = [
    1.075, 1.045, 1.035, 0.965, 1.020, 0.975, 0.930, 0.955, 0.970, 1.030, 0.980, 1.025,
];

/// Close-ratio 6-speed Manual / Auto passenger & sports gear ratios (`1st` through `6th`).
pub(super) const GEAR_RATIOS_6: [f64; 6] = [3.28, 2.13, 1.54, 1.18, 0.94, 0.77];

/// Close-ratio 7-speed Motorsport DCT gear ratios (BMW M-DCT / Ferrari F1-DCT / LFA).
pub(super) const GEAR_RATIOS_7: [f64; 7] = [3.52, 2.38, 1.75, 1.35, 1.07, 0.87, 0.72];

/// Heavy-duty commercial truck Opticruise pulling gear ratios (Scania DC16 V8).
pub(super) const TRUCK_RATIOS_6: [f64; 6] = [5.40, 3.65, 2.50, 1.75, 1.24, 0.88];
pub(super) const TRUCK_RATIOS_7: [f64; 7] = [5.40, 3.85, 2.78, 2.02, 1.48, 1.10, 0.84];

/// Transmission architecture governing shift timing, throttle/ITB blip dynamics,
/// ignition torque-intervention crackle, and clutch/converter coupling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GearboxType {
    /// 6-Speed H-Pattern Manual: lift-throttle clutch shifts (~275 ms) & heel-toe blips.
    Manual,
    /// 7-Speed Motorsport Dual-Clutch (M-DCT / F1-DCT): 78 ms flat-shifts + explosive
    /// ITB downshift blips with overshoot & trailing retarded-spark crackle.
    Dct,
    /// 6-Speed Torque-Converter Automatic: smooth hydraulic overlap shifts & converter slip.
    Auto,
}

impl GearboxType {
    #[inline]
    pub const fn num_gears(self) -> usize {
        match self {
            GearboxType::Dct => 7,
            GearboxType::Manual | GearboxType::Auto => 6,
        }
    }

    #[inline]
    pub const fn gear_ratio_for(self, idx: usize, is_heavy_truck: bool) -> f64 {
        match self {
            GearboxType::Dct => {
                let i = if idx < 7 { idx } else { 6 };
                if is_heavy_truck {
                    TRUCK_RATIOS_7[i]
                } else {
                    GEAR_RATIOS_7[i]
                }
            }
            GearboxType::Manual | GearboxType::Auto => {
                let i = if idx < 6 { idx } else { 5 };
                if is_heavy_truck {
                    TRUCK_RATIOS_6[i]
                } else {
                    GEAR_RATIOS_6[i]
                }
            }
        }
    }

    #[inline]
    pub const fn top_gear_ratio_for(self, is_heavy_truck: bool) -> f64 {
        let last = self.num_gears() - 1;
        self.gear_ratio_for(last, is_heavy_truck)
    }
}

/// Engine load / dynamometer simulation mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoadMode {
    /// Free-revving in neutral (light flywheel inertia, crisp blip to redline).
    Neutral,
    /// Full gear pull (Manual 6MT / DCT 7-spd / Auto 6AT) with auto & manual paddle shifts.
    SixSpeedPull,
    /// Eddy-current dyno brake holds RPM near the Target RPM slider at 100% WOT.
    DynoHold,
    /// Automated WOT Chassis Dyno Pull sweep from low RPM to redline, recording Torque & Power!
    DynoPull,
    /// External UDP Sim Telemetry Bridge (BeamNG.drive OutGauge / generic UDP):
    /// tracks live external RPM, throttle, gear & road speed in real time.
    SimBridge,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum DynoPullPhase {
    Idle,
    Settling,
    Sweeping,
}

#[derive(Debug, Clone, Copy)]
pub(super) enum ShiftState {
    InGear,
    Upshift {
        elapsed: f32,
        duration: f32,
        from_rpm: f64,
        to_rpm: f64,
        kind: GearboxType,
    },
    Downshift {
        elapsed: f32,
        duration: f32,
        from_rpm: f64,
        to_rpm: f64,
        overshoot_rpm: f64,
        crackle_fired: bool,
        kind: GearboxType,
    },
}

/// Cold-start ignition, ON/OFF key & electric starter cranking state machine.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum StarterState {
    /// Engine completely shut off (`0 RPM`, zero fuel/spark, 100% silent).
    Stopped,
    /// Ignition OFF spin-down: fuel & spark cut, rotating inertia slows down physically
    /// against live 0D cylinder compression & mechanical friction until resting at `0 RPM`.
    Stopping { elapsed: f32 },
    /// Engine running normally under driver throttle / IACV idle governor.
    Running,
    /// Starter pinion engaged: series-wound DC starter motor turns the crankshaft against
    /// REAL instantaneous 0D cylinder compression torque (`total_indicated_torque`).
    /// - When `allow_catch` is true (Ignition ON), fuel/spark enables shortly before release
    ///   for staggered first-fire catch & automatic Bendix overrunning-clutch disengage.
    /// - When `allow_catch` is false (holding Crank with Ignition OFF), engine dry-cranks
    ///   continuously against compression (flood-clear / compression test).
    Cranking {
        elapsed: f32,
        crank_duration: f32,
        flare_duration: f32,
        target_crank_rpm: f64,
        allow_catch: bool,
    },
    /// First-fire catch & cold-enrichment fast-idle bark, settling smoothly to warm idle.
    ColdFlare {
        elapsed: f32,
        duration: f32,
        peak_rpm: f64,
    },
}

/// Aspiration / forced-induction architecture physically coupled to both the 0D intake
/// plenum thermodynamics (boost pressure) and the 1D exhaust waveguide (turbine acoustic damping).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InductionType {
    /// Naturally aspirated (1.0 bar ambient intake, unmuffled header pulse clarity).
    NaturallyAspirated,
    /// Single / Twin-Scroll Turbocharger: exhaust-driven spool inertia, compressor whistle,
    /// exhaust-side turbine acoustic damping, and lift-off BOV / flutter release.
    SingleTurbo,
    /// Twin-Turbo / Hot-V Biturbo: faster dual-wheel spool, high boost, deep biturbo rumble,
    /// and crisp dual diverter-valve release.
    TwinTurbo,
    /// Positive-Displacement Supercharger (Roots / Twin-Screw): instant zero-lag boost
    /// proportional to RPM × throttle, raw unmuffled exhaust, and crank-locked rotor whine.
    Supercharger,
}

impl InductionType {
    #[inline]
    pub const fn short_label(self) -> &'static str {
        match self {
            InductionType::NaturallyAspirated => "NA",
            InductionType::SingleTurbo => "Single Turbo",
            InductionType::TwinTurbo => "Twin-Turbo",
            InductionType::Supercharger => "Supercharger",
        }
    }
}

/// Swappable intake & throttle architecture physically coupled to both the 0D throttle/port
/// gas-dynamics (butterfly response time, port equalization, ram-wave pulse strength) and
/// the 1D intake snorkel / airbox / velocity-stack waveguide!
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntakeType {
    /// Factory sealed paper-filter airbox & long muffled resonator snorkel (civilized OEM quiet).
    StockAirbox,
    /// Open high-flow Cone Filter / Short-Ram Intake (short direct pipe + vivid suction whoosh).
    ConeFilter,
    /// Long-runner fenderwell Cold Air Intake (deep resonant low-mid tubular Helmholtz growl).
    ColdAirIntake,
    /// Individual Throttle Bodies inside a hollow Carbon-Fiber Plenum (BMW CSL / E92 M3 / LFA).
    ItbCarbonPlenum,
    /// Raw unfiltered Open Aluminum Velocity Stacks / Trumpets (Jenvey / DTM / Group A — zero airbox!).
    OpenItbs,
}

impl IntakeType {
    #[inline]
    pub const fn short_label(self) -> &'static str {
        match self {
            IntakeType::StockAirbox => "Stock Airbox",
            IntakeType::ConeFilter => "Cone / SRI",
            IntakeType::ColdAirIntake => "Cold Air Box",
            IntakeType::ItbCarbonPlenum => "ITB + Carbon",
            IntakeType::OpenItbs => "Open ITBs",
        }
    }
}

/// Combustion & thermodynamic cycle type (SI Petrol, CI Diesel, Wankel Rotary, or 2-Stroke).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FuelCycle {
    /// Spark-Ignition (SI) Petrol: butterfly-throttled air induction, smooth premixed
    /// Wiebe flame propagation, hot exhaust gas (~500–550 m/s), overrun spark pops.
    Petrol,
    /// Compression-Ignition (CI) Diesel: unthrottled full-air induction (torque controlled
    /// strictly by injected fuel quantity), high CR (16–18:1), dual-stage auto-ignition
    /// (rapid premixed `dP/dt` knock spike + long diffusion burn tail), cooler exhaust gas
    /// (~395–460 m/s), clean fuel-cut governor (zero overrun spark pops).
    Diesel,
    /// Wankel Rotary (2-Rotor 13B-REW): 1 firing per 360° eccentric-shaft revolution per rotor,
    /// sharp peripheral-port exhaust uncovering (`open_tau ≈ 4.2°`), wide port overlap ("brap!"),
    /// hot fiery exhaust, zero poppet valvetrain.
    Rotary,
    /// High-Revving 2-Stroke Expansion-Chamber Engine (GP 250cc V-Twin):
    /// fires once every 360° crank rev per cylinder, ultra-sharp piston-port exhaust uncovering,
    /// irregular idle 4-stroking burble ("ring-ding-ding-da-ding"), and divergent-convergent
    /// expansion-chamber powerband scavenging/plugging surge!
    TwoStroke,
    /// Uniflow-Scavenged 2-Stroke Compression-Ignition Diesel (Detroit Diesel 8V71):
    /// fires once every 360° crank rev per cylinder (8x firing order on V8!), Roots-blown
    /// intake port scavenging, 4 poppet exhaust valves per cylinder (supports Jake Brake!),
    /// and cam-driven mechanical unit injectors!
    TwoStrokeDiesel,
}

impl FuelCycle {
    #[inline]
    pub const fn is_diesel(self) -> bool {
        matches!(self, FuelCycle::Diesel | FuelCycle::TwoStrokeDiesel)
    }

    #[inline]
    pub const fn is_360_cycle(self) -> bool {
        matches!(
            self,
            FuelCycle::Rotary | FuelCycle::TwoStroke | FuelCycle::TwoStrokeDiesel
        )
    }

    #[inline]
    pub const fn has_poppet_valves(self) -> bool {
        matches!(
            self,
            FuelCycle::Petrol | FuelCycle::Diesel | FuelCycle::TwoStrokeDiesel
        )
    }
}

/// Physical diesel fuel-injection architecture governing ignition delay, premixed auto-ignition
/// pressure rise (`dP/dt`), and under-bonnet mechanical clatter character:
/// - `CommonRailPilot`: Bosch common-rail with pilot pre-injection (`~13°` before TDC) -> short
///   ignition delay, silky deep inline-6/V12 thrum (`~70% <200 Hz`), subtle warm `500–1000 Hz` purr.
/// - `UnitInjectorPd`: 2,050-bar cam-driven Pumpe-Düse / Unit Injector (NO pilot!) -> long delay,
///   sharp metallic `500–3,000 Hz` clatter (iconic 4-cyl VW 1.9 TDI PD & Scania V8 PDE/XPI).
/// - `MechanicalDi`: Heavy-duty Bosch P7100 mechanical inline pump (NO pilot!) -> deep big-bore
///   `80–200 Hz` iron growl + crisp punchy `600–2,400 Hz` 12-valve clatter (Cummins 6BT 5.9L).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DieselInjection {
    CommonRailPilot,
    UnitInjectorPd,
    MechanicalDi,
}

/// Real-world engine presets built from exact factory mechanical specifications (23 factory + Custom).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EngineMode {
    /// Aprilia RS250 / GP 250cc 90° V-Twin 2-Stroke Expansion-Chamber (249 cc, 12,500 RPM).
    Gp250TwoStroke,
    /// Ducati 1199 Superquadro 1.2L 90° Odd-Fire L-Twin (1198 cc, 270°/450°, 10,750 RPM).
    DucatiLTwin,
    /// Mazda RX-7 FD 13B-REW 1.3L Twin-Turbo 2-Rotor Wankel (1308 cc, 8500 RPM).
    Mazda13bRotary,
    /// Toyota GR Yaris G16E-GTS 1.6L Inline-3 Turbo (1618 cc, 1-2-3, 7200 RPM).
    ToyotaGrYarisI3,
    /// Honda S2000 AP1 F20C 2.0L Inline-4 (1997 cc, 9000 RPM, VTEC @ 6000 RPM).
    Inline4S2000,
    /// Volkswagen ARL 1.9L TDI Pumpe-Düse Inline-4 Turbodiesel (1896 cc, 19.0:1, 1-3-4-2, 4600 RPM).
    VwTdiPdI4,
    /// Subaru WRX STI EJ257 2.5L Boxer-4 Turbo (2457 cc, UEL 1-3-2-4, 7000 RPM).
    SubaruEj257,
    /// Audi RS3 / TT RS EA855 2.5L TFSI Inline-5 Turbo (2480 cc, 1-2-4-5-3, 7000 RPM).
    AudiInline5,
    /// Ford Cologne 2.9i 24v Cosworth BOB (60° Even-Fire V6, 2933 cc).
    EvenFire60,
    /// Buick 231 3.8L Odd-Fire 90° V6 (3785 cc, 90° / 150° firing).
    OddFire90,
    /// Nissan 370Z VQ37VHR 3.7L 60° V6 (3696 cc, 1-2-3-4-5-6, Y-Pipe trombone, 7500 RPM).
    NissanVq37Vhr,
    /// BMW B58B30 3.0L Inline-6 Twin-Scroll Turbo (2998 cc, 1-5-3-6-2-4, 7000 RPM).
    Inline6B58,
    /// BMW M57D30 3.0L Inline-6 Common-Rail Turbodiesel (2993 cc, 17.0:1, 1-5-3-6-2-4, 4800 RPM).
    BmwM57I6,
    /// Cummins 6BT 5.9L 12-Valve Mechanical DI Inline-6 Turbodiesel (5883 cc, 17.5:1, 1-5-3-6-2-4, 3200 RPM).
    Cummins6btI6,
    /// Porsche 997.1 GT3 3.6L Mezger Flat-6 (3600 cc, 8400 RPM).
    Boxer6,
    /// Chevrolet LS3 6.2L Cross-Plane V8 (6162 cc, 1-8-7-2-6-5-4-3).
    CrossPlaneV8,
    /// BMW E92 M3 S65B40 4.0L Cross-Plane 8-ITB V8 (3999 cc, 1-5-4-8-7-2-6-3, 8400 RPM).
    BmwS65V8,
    /// Mercedes-AMG M177 4.0L Hot-V Biturbo V8 (3982 cc, 1-5-4-2-6-3-7-8, 7000 RPM).
    AmgM177V8,
    /// Ferrari 458 F136 4.5L Flat-Plane V8 (4497 cc, 1-5-3-7-4-8-2-6, 9000 RPM).
    FlatPlaneV8,
    /// Scania DC16 16.4L 90° Cross-Plane Heavy-Duty Turbodiesel V8 (16353 cc, 130×154 mm, 16.7:1, 2300 RPM).
    ScaniaDc16V8,
    /// Detroit Diesel 8V71 9.3L 63.5° Roots-Blown 2-Stroke V8 Diesel (9308 cc, 108×127 mm, 18.7:1, 2300 RPM).
    Detroit8v71,
    /// Lexus LFA 1LR-GUE 4.8L 72° V10 (4805 cc, 1-6-5-10-2-7-3-8-4-9, 9000 RPM).
    LexusLfaV10,
    /// Ferrari 812 / F12 F140 6.5L 65° V12 (6496 cc, 1-7-5-11-3-9-6-12-2-8-4-10, 8900 RPM).
    FerrariV12,
    /// Phase 4 Custom `EngineSpec` Sandbox (user-defined layout, geometry, crank, cams, and cycle).
    Custom,
}

/// Zero-allocation fast PRNG (xorshift64*) safe for real-time audio threads.
#[derive(Debug, Clone)]
pub struct FastRng {
    state: u64,
}

impl FastRng {
    pub fn new(seed: u64) -> Self {
        Self {
            state: if seed == 0 {
                0x9E37_79B9_7F4A_7C15
            } else {
                seed
            },
        }
    }

    #[inline]
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    #[inline]
    pub fn next_f32(&mut self) -> f32 {
        ((self.next_u64() >> 40) as f32) * (1.0 / ((1u32 << 24) as f32))
    }

    #[inline]
    pub fn next_f32_signed(&mut self) -> f32 {
        self.next_f32() * 2.0 - 1.0
    }

    #[inline]
    pub fn next_f64_signed(&mut self) -> f64 {
        let u = ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64));
        u * 2.0 - 1.0
    }
}

/// Per-cylinder diagnostic fault state ("Pull a Coil Pack" / Relative Compression Test).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CylinderFault {
    /// Normal healthy spark/fuel and full geometric compression.
    Healthy,
    /// Dead ignition coil / unplugged injector: full compression, zero combustion!
    NoSpark,
    /// Dead / bent valve or blown ring: low compression (~2.4:1 + continuous blow-by leak) & zero combustion!
    LowCompression,
}

impl CylinderFault {
    #[inline]
    pub const fn cycle_next(self) -> Self {
        match self {
            CylinderFault::Healthy => CylinderFault::NoSpark,
            CylinderFault::NoSpark => CylinderFault::LowCompression,
            CylinderFault::LowCompression => CylinderFault::Healthy,
        }
    }
}

/// Fixed angular resolution (`4°` per bin across a full `720°` cycle) for the live
/// zero-allocation in-cylinder `P–θ` / `P–V` indicator diagram.
pub const INDICATOR_BINS: usize = 180;

/// Zero-allocation snapshot of Cylinder 1's live thermodynamic & gas-exchange cycle
/// (`P–θ`, `P–V`, and 0°–720° Intake/Exhaust Port Waves & Valve Lift), streamed lock-free
/// from the audio thread to the Analyser View.
#[derive(Debug, Clone, Copy)]
pub struct IndicatorFrame {
    /// Cylinder 1 pressure (bar) indexed by `0..180` (`bin * 4°` across `0°..720°`).
    pub p_bar: [f32; INDICATOR_BINS],
    /// Normalized cylinder volume (`0.0` at TDC clearance → `1.0` at BDC) per angular bin.
    pub v_norm: [f32; INDICATOR_BINS],
    /// Live 1D intake port boundary pressure (bar) at Cylinder 1's intake valve (`0..180`).
    pub p_in_port_bar: [f32; INDICATOR_BINS],
    /// Live 1D exhaust port boundary pressure (bar) at Cylinder 1's exhaust valve (`0..180`).
    pub p_ex_port_bar: [f32; INDICATOR_BINS],
    /// Live normalized intake valve lift (`0.0..1.2`) across `0°..720°`.
    pub in_lift: [f32; INDICATOR_BINS],
    /// Live normalized exhaust valve lift (`0.0..1.2`, incl. Jake brake) across `0°..720°`.
    pub ex_lift: [f32; INDICATOR_BINS],
    /// Peak cylinder firing pressure (bar) on the most recent cycle.
    pub peak_p_bar: f32,
    /// Peak pressure rise rate `dP/dt` (bar/ms) on the most recent cycle.
    pub peak_dp_per_ms: f32,
    /// Steady-state DC exhaust backpressure (bar) upstream of silencer/cat.
    pub backpressure_bar: f32,
    /// Trapped Cylinder 1 fresh-air volumetric efficiency estimate (`%`, ~100% = full NA fill).
    pub trapped_ve_pct: f32,
    /// Current Cylinder 1 cycle angle (`0°..720°`).
    pub crank_deg: f32,
    /// Active valve timing markers (`0°..720°`) for overlay on `P–θ` and Gas-Exchange plots.
    pub evo_deg: f32,
    pub evc_deg: f32,
    pub ivo_deg: f32,
    pub ivc_deg: f32,
    pub is_360_cycle: bool,
}

impl Default for IndicatorFrame {
    fn default() -> Self {
        Self {
            p_bar: [1.0; INDICATOR_BINS],
            v_norm: [0.5; INDICATOR_BINS],
            p_in_port_bar: [1.0; INDICATOR_BINS],
            p_ex_port_bar: [1.0; INDICATOR_BINS],
            in_lift: [0.0; INDICATOR_BINS],
            ex_lift: [0.0; INDICATOR_BINS],
            peak_p_bar: 1.0,
            peak_dp_per_ms: 0.0,
            backpressure_bar: 0.0,
            trapped_ve_pct: 0.0,
            crank_deg: 0.0,
            evo_deg: 132.0,
            evc_deg: 374.0,
            ivo_deg: 344.0,
            ivc_deg: 584.0,
            is_360_cycle: false,
        }
    }
}

/// Steady-state DC exhaust flow restriction & header primary length coupled from the active
/// exhaust hardware into the 0D engine thermodynamics (avoids circular module dependencies).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ExhaustFlowState {
    /// Dimensionless DC flow restriction coefficient (`0.03` straight pipe -> `0.38` catted Touring).
    pub restriction_coeff: f32,
    /// Header primary length (m) governing exhaust-port slug inertance (`0.28..1.10 m`).
    pub primary_length_m: f32,
    /// True when using a 4-2-1 / paired Tri-Y collector (broadens mid-range scavenging torque).
    pub is_tri_y: bool,
}

impl Default for ExhaustFlowState {
    fn default() -> Self {
        Self {
            restriction_coeff: 0.14,
            primary_length_m: 0.62,
            is_tri_y: false,
        }
    }
}

/// Output from one coupled 96 kHz physics tick of the 0D thermodynamic engine.
#[derive(Debug, Clone, Copy)]
pub struct EngineStepOutput {
    pub primary_fwd_waves: [f32; MAX_CYLINDERS],
    pub collector_pops: [f32; 2],
    pub intake_plenum_ac: f32,
    /// Physical sonic manifold vacuum-release throttle-snap inrush (`0.0..1.0`).
    pub intake_snap: f32,
    pub block_impulse: f32,
    /// Signed sum of live cylinder gas-force rate `dP/dt` (weighted by bore area) for crankcase thrum.
    pub block_pressure_ac: f32,
    /// True bipolar cylinder pressure structural acceleration `d²P/dt²` (Austen-Priede combustion
    /// excitation derived directly from live 0D thermodynamics + Arrhenius ignition delay).
    pub block_pressure_jerk: f32,
    /// Physical TDC thrust-reversal piston-skirt slap impulse (~8–12° ATDC, scales with P_cyl & r/L).
    pub piston_slap_impulse: f32,
    /// Physical IVC/EVC poppet valve-seating micro-impacts (`2 × N_cyl` per 720° cycle).
    pub valve_seat_impulse: f32,
    /// Live in-cylinder Draper (1,0) transverse cavity resonance frequency `f = 1.841 c(T) / (π B)`.
    pub draper_cavity_hz: f32,
    /// Rapid in-cylinder premixed auto-ignition jerk exciting the Draper bore gas cavity.
    pub draper_exc: f32,
    /// Sharp common-rail / PD / mechanical diesel injector needle-seat impulse (pilot + main).
    pub injector_impulse: f32,
    pub rpm: f32,
    pub rpm_rate: f32,
    pub crank_deg: f32,
    pub gear: u8,
    /// Normalized active gear ratio (`0.0` in Neutral, higher in low gears, lower in top gear).
    pub gear_ratio_norm: f32,
    pub speed_kmh: f32,
    pub throttle: f32,
    pub exhaust_heat: f32,
    pub bulk_flow_mps: f32,
    pub fuel_cycle: FuelCycle,
    pub diesel_injection: DieselInjection,
    pub induction: InductionType,
    pub intake_type: IntakeType,
    /// Gauge boost pressure in bar above 1.0 bar atmosphere (`0.0` for NA, up to ~`2.1 bar`).
    pub boost_bar: f32,
    /// Normalized turbo shaft speed (`0.0..1.0`) for physical compressor spool whistle.
    pub turbo_speed_norm: f32,
    /// Instantaneous rectified exhaust blowdown pulse energy (`0.0..1.5`) driving turbine aeroacoustics.
    pub turbo_pulse_env: f32,
    /// Lift-off Blow-Off Valve / compressor-surge release envelope (`0.0..1.0`).
    pub bov_release_env: f32,
    /// External turbo wastegate opening (`0.0..1.0`) feeding optional unmuffled Screamer Pipe!
    pub wastegate_open: f32,
    /// Variable-Geometry Turbine (VGT) vane position (`0.0` closed/tight nozzle → `1.0` wide open on lift-off).
    pub vgt_vane_pos: f32,
    /// Active VTEC high-cam blend (`0.0..1.0`) for Honda F20C intake resonance shift.
    pub vtec_blend: f32,
    /// Active electric starter motor engagement envelope (`0.0..1.0`) during cranking.
    pub starter_motor_env: f32,
    /// Instantaneous DC starter armature current / compression torque load (`0.0..1.0`).
    pub starter_load: f32,
    /// True while Diesel compression-release Jake Brake is actively venting TDC pressure on overrun.
    pub jake_brake_active: bool,
    /// True while 2-Step Launch Control / Anti-Lag is actively banging & building standstill boost.
    pub launch_active: bool,
}
