//! First-principles Blair / Winterbone / Smith Organ-Pipe Acoustic Tuning Advisor.
//!
//! Computes exact target lengths for:
//! - **Intake Runner Length (`m`)** — 3rd-order reflective pressure-wave ram tuning (`6 L / c_in`)
//! - **Exhaust Header Primary Length (`m`)** — convective 3rd-order collector rarefaction arrival at Overlap TDC
//! - **X-Pipe / H-Pipe Crossover Position (`0.0..1.0`)** — 1st-order full-wave bank-merge scavenging node

use super::specs::EngineSpec;
use super::types::FuelCycle;

/// Complete acoustic tuning analysis comparing the user's current pipe geometry against
/// theoretical organ-pipe & reflective-wave targets at a chosen `target_rpm`.
#[derive(Debug, Clone, Copy)]
pub struct AcousticTuningAdvice {
    pub target_rpm: f32,
    pub c_in_mps: f32,
    pub c_prim_mps: f32,
    pub c_sec_mps: f32,
    /// Ideal intake runner length (m) for 3rd-order ram-wave arrival just before IVC.
    pub ideal_intake_runner_m: f32,
    /// Natural 3rd-order ram-tuning RPM of the currently configured intake runner length.
    pub current_intake_peak_rpm: f32,
    /// Ideal exhaust header primary length (m) for collector rarefaction arrival at Overlap TDC.
    pub ideal_primary_len_m: f32,
    /// Natural collector-scavenging RPM of the currently configured primary header length.
    pub current_primary_peak_rpm: f32,
    /// Ideal secondary-pipe length (m) from collector to X/H-pipe (or Y-merge).
    pub ideal_secondary_len_m: f32,
    /// Ideal underbody crossover slider position (`0.0` Forward ↔ `1.0` Rear).
    pub ideal_crossover_pos: f32,
    /// Natural crossover scavenging RPM of the currently configured `crossover_pos`.
    pub current_crossover_peak_rpm: f32,
    /// Human-readable crossover recommendation based on target RPM fraction & layout.
    pub crossover_tip: &'static str,
}

/// Computes the default factory intake runner length (m) for an `EngineSpec` from its
/// valve timing and design rev ceiling (matches real-world ~0.22 m F1/458 → ~0.46 m truck/V6).
#[inline]
pub fn default_intake_runner_len_m(spec: EngineSpec) -> f32 {
    let tune_rpm = (spec.redline_rpm * 0.72).clamp(spec.idle_rpm + 400.0, spec.redline_rpm);
    let dtheta_in = ((spec.ivc_deg - spec.ivo_deg) as f32).clamp(160.0, 310.0);
    let wave_deg = (dtheta_in - 72.0).clamp(85.0, 230.0);
    let cycle_scale = if spec.fuel_cycle.is_360_cycle() {
        0.5
    } else {
        1.0
    };
    let l = (343.0 * wave_deg * cycle_scale) / (36.0 * tune_rpm.max(800.0));
    l.clamp(0.11, 0.58)
}

/// Computes exact Blair/Winterbone acoustic tuning lengths & current natural resonance RPMs.
#[allow(clippy::too_many_arguments)]
pub fn compute_acoustic_tuning_advice(
    spec: EngineSpec,
    exhaust_heat: f32,
    bulk_flow_mps: f32,
    boost_bar: f32,
    material_c_scale: f32,
    current_intake_runner_m: f32,
    current_primary_len_m: f32,
    current_crossover_pos: f32,
    target_rpm: f32,
) -> AcousticTuningAdvice {
    let rpm_t = target_rpm.clamp(spec.idle_rpm.max(600.0), spec.redline_rpm);
    let heat = exhaust_heat.clamp(0.0, 1.0);
    let cycle_scale = if spec.fuel_cycle.is_360_cycle() {
        0.5
    } else {
        1.0
    };

    // 1. Live intake speed of sound `c_in = 20.05 * sqrt(T_in_K)` (warmer under boost IAT)
    let t_in_k =
        (296.0 * (1.0 + 0.22 * boost_bar.max(0.0) * (0.65 + 0.35 * heat))).clamp(285.0, 460.0);
    let c_in_mps = 20.05 * t_in_k.sqrt();

    // 2. Live hot exhaust primary & secondary speeds of sound matching `ExhaustWaveguide`
    let mid_c_base = match spec.fuel_cycle {
        FuelCycle::Petrol => 500.0 + 48.0 * heat,
        FuelCycle::Rotary => 530.0 + 60.0 * heat,
        FuelCycle::TwoStroke => 525.0 + 70.0 * heat,
        FuelCycle::Diesel | FuelCycle::TwoStrokeDiesel => 395.0 + 68.0 * heat,
    };
    let u_mid = bulk_flow_mps.clamp(12.0, 115.0);
    let flow_sweep = (u_mid / 88.0).clamp(0.08, 1.35);
    let t_mid_k = (mid_c_base / 20.05).powi(2).clamp(320.0, 1180.0);
    let dt_mid = (t_mid_k - 293.0).max(20.0);
    let cool_k = 0.24 / (0.38 + 0.62 * flow_sweep);
    let t_prim_k = (293.0 + dt_mid * (1.0 + 0.42 * cool_k.min(0.65))).clamp(340.0, 1240.0);
    let t_sec_k = (293.0 + dt_mid * (1.0 + 0.14 * cool_k.min(0.65))).clamp(325.0, 1180.0);
    let c_prim_mps = (20.05 * t_prim_k.sqrt() * material_c_scale).clamp(360.0, 695.0);
    let c_sec_mps = (20.05 * t_sec_k.sqrt() * material_c_scale).clamp(350.0, 675.0);

    // 3. Intake Runner 3rd-Order Reflective Ram Tuning (`6 L / c_in = dtheta_wave / (6 * RPM)`)
    let dtheta_in = ((spec.ivc_deg - spec.ivo_deg) as f32).clamp(160.0, 310.0);
    let wave_deg_in = (dtheta_in - 72.0).clamp(85.0, 230.0) * cycle_scale;
    let ideal_intake_runner_m = ((c_in_mps * wave_deg_in) / (36.0 * rpm_t)).clamp(0.10, 0.65);
    let current_intake_peak_rpm = ((c_in_mps * wave_deg_in)
        / (36.0 * current_intake_runner_m.clamp(0.10, 0.65)))
    .clamp(500.0, 22_000.0);

    // 4. Exhaust Header Primary 3rd-Order Collector Rarefaction Arrival at Overlap TDC:
    //    Convective round-trip velocity factor `c_eff = (c^2 - u^2) / c`
    let u_prim = (u_mid * 0.65).min(c_prim_mps * 0.30);
    let c_prim_eff = (c_prim_mps * c_prim_mps - u_prim * u_prim) / c_prim_mps;
    let overlap_center = 0.5 * (spec.ivo_deg + spec.evc_deg);
    let wave_deg_ex =
        ((overlap_center - (spec.evo_deg + 15.0)) as f32).clamp(130.0, 260.0) * cycle_scale;
    let ideal_primary_len_m = ((c_prim_eff * wave_deg_ex) / (36.0 * rpm_t)).clamp(0.28, 1.10);
    let current_primary_peak_rpm = ((c_prim_eff * wave_deg_ex)
        / (36.0 * current_primary_len_m.clamp(0.28, 1.10)))
    .clamp(500.0, 22_000.0);

    // 5. X-Pipe / H-Pipe Crossover Location (`sec_frac = 0.18 + 0.64 * crossover_pos`, `span = 1.14 * pkg`)
    let pkg = spec.rear_engine_pipe_scale.clamp(0.40, 1.45);
    let span = if spec.single_midpipe {
        0.94 * pkg
    } else {
        1.14 * pkg
    };
    let c_sec_eff = (c_sec_mps * c_sec_mps - (u_mid * 0.5).powi(2)) / c_sec_mps;
    // Ideal total exhaust length from exhaust valve to crossover pressure node (half-wave / 1st node)
    let l_total_node = (c_sec_eff * wave_deg_ex) / (18.0 * rpm_t);
    let ideal_sec_raw = (l_total_node - ideal_primary_len_m).max(0.16 * pkg);
    let min_sec = span * 0.18;
    let max_sec = span * 0.82;
    let ideal_secondary_len_m = ideal_sec_raw.clamp(min_sec, max_sec);
    let ideal_crossover_pos = (((ideal_secondary_len_m / span) - 0.18) / 0.64).clamp(0.0, 1.0);

    let cur_sec_len = span * (0.18 + 0.64 * current_crossover_pos.clamp(0.0, 1.0));
    let cur_total = (current_primary_len_m.clamp(0.28, 1.10) + cur_sec_len).max(0.32);
    let current_crossover_peak_rpm =
        ((c_sec_eff * wave_deg_ex) / (18.0 * cur_total)).clamp(500.0, 22_000.0);

    let rpm_frac =
        ((rpm_t - spec.idle_rpm) / (spec.redline_rpm - spec.idle_rpm).max(1.0)).clamp(0.0, 1.0);
    let crossover_tip = if spec.single_midpipe {
        if rpm_frac > 0.65 {
            "Forward Y-merge boosts top-end scavenging & crisp harmonics"
        } else {
            "Mid/rear Y-merge broadens midrange torque"
        }
    } else if rpm_frac > 0.62 {
        "Forward X-Pipe (high-RPM Venturi pull & clean exotic howl)"
    } else {
        "Mid/Rear H-Pipe (midrange pulse balance & deep rumble)"
    };

    AcousticTuningAdvice {
        target_rpm: rpm_t,
        c_in_mps,
        c_prim_mps,
        c_sec_mps,
        ideal_intake_runner_m,
        current_intake_peak_rpm,
        ideal_primary_len_m,
        current_primary_peak_rpm,
        ideal_secondary_len_m,
        ideal_crossover_pos,
        current_crossover_peak_rpm,
        crossover_tip,
    }
}
