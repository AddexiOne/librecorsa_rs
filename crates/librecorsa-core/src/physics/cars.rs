//! The cars. The LC26 Prototype is the web game's default car with every number from `src/lib/sim/lc26-data.ts`
//! (suspension, tyres per compound, the eleven aero elements, the turbo V6 and its 2026 MGU-K, gearbox, brakes).
//! The other three are built on the same model from the headline data of their web-game configurations
//! (`gt3/AmgGt3Config.ts`, `classic/BmwM1ProcarConfig.ts`, `road/SuzukiLianaConfig.ts`): mass and inertia, engine
//! curves, gearing, tyre grip and load sensitivity, aero balance and brakes. Where those files tune details this model
//! does not have (ride-height maps, rim heat paths, electronics), values are estimated and marked [est].

use super::spec::*;
use super::tyre::{load_curve, Compound, RainTraits, TyreSpec};
use crate::lut::Lut;
use crate::math::DEG2RAD;

/// Every car, in menu order
pub fn all() -> Vec<CarSpec> {
    vec![lc26(), gt3(), procar(), road()]
}

pub fn by_id(id: &str) -> Option<CarSpec> {
    all().into_iter().find(|c| c.id == id)
}

fn lut(p: &[(f64, f64)]) -> Lut {
    Lut::new(p)
}

fn box_inertia(m: f64, a: f64, b: f64) -> f64 {
    m / 12.0 * (a * a + b * b)
}

// ---------------------------------------------------------------------------------------------------------------
// LC26 Prototype (2026 rules)
// ---------------------------------------------------------------------------------------------------------------

/// The LC26's temperature curves per compound [mod]
fn lc26_tcurve(c: Compound) -> Lut {
    match c {
        Compound::Soft => lut(&[(0.0, 0.75), (20.0, 0.8), (40.0, 0.85), (60.0, 0.9), (90.0, 0.995), (95.0, 1.0), (110.0, 1.0), (115.0, 0.995), (140.0, 0.96), (180.0, 0.94), (240.0, 0.88), (300.0, 0.6)]),
        Compound::Hard => lut(&[(0.0, 0.75), (20.0, 0.8), (40.0, 0.85), (60.0, 0.95), (100.0, 0.99), (105.0, 1.0), (140.0, 1.0), (150.0, 0.99), (180.0, 0.97), (240.0, 0.9), (300.0, 0.75)]),
        Compound::Intermediate => lut(&[(0.0, 0.8), (20.0, 0.88), (40.0, 0.95), (55.0, 1.0), (85.0, 1.0), (110.0, 0.93), (150.0, 0.82), (220.0, 0.7)]),
        Compound::Wet => lut(&[(0.0, 0.82), (20.0, 0.9), (35.0, 0.97), (45.0, 1.0), (75.0, 1.0), (100.0, 0.9), (140.0, 0.78), (200.0, 0.65)]),
        Compound::Medium => lut(&[(0.0, 0.75), (20.0, 0.8), (40.0, 0.85), (60.0, 0.93), (95.0, 0.99), (100.0, 1.0), (125.0, 1.0), (140.0, 0.98), (180.0, 0.95), (240.0, 0.88), (300.0, 0.7)]),
    }
}

struct Lc26TyreCommon {
    width: f64,
    radius: f64,
    ls_exp_y: f64,
    ls_exp_x: f64,
    fz0: f64,
    angle: f64,
    dcamber0: f64,
    inertia: f64,
    relax: f64,
    ref_psi: f64,
    rate: f64,
    damp: f64,
}

const LC26_FRONT: Lc26TyreCommon = Lc26TyreCommon { width: 0.305, radius: 0.35975, ls_exp_y: 0.894284, ls_exp_x: 0.929284, fz0: 3930.0, angle: 6.71311, dcamber0: 1.2, inertia: 1.15, relax: 0.12, ref_psi: 23.5, rate: 345507.0, damp: 1421.76 };
const LC26_REAR: Lc26TyreCommon = Lc26TyreCommon { width: 0.405, radius: 0.3582, ls_exp_y: 0.9125, ls_exp_x: 0.9445, fz0: 4080.0, angle: 6.53704, dcamber0: 1.32, inertia: 1.45, relax: 0.14, ref_psi: 21.5, rate: 364491.0, damp: 1499.88 };

fn lc26_tyre(c: Compound, rear: bool) -> TyreSpec {
    let k = if rear { &LC26_REAR } else { &LC26_FRONT };
    // DY_REF / DX_REF, falloff and camber gain per compound [mod]; rain tyres on the medium's carcass [assumed]
    let (dy, dx, falloff, cg_soft) = match (c, rear) {
        (Compound::Soft, false) => (1.85569, 1.96326, 0.81, 0.136),
        (Compound::Soft, true) => (1.93114, 2.04199, 0.81, 0.159),
        (Compound::Medium, false) | (Compound::Intermediate, false) | (Compound::Wet, false) => (1.8115, 1.91707, 0.8, 0.136 * 1.8115 / 1.85569),
        (Compound::Medium, true) | (Compound::Intermediate, true) | (Compound::Wet, true) => (1.88516, 1.99395, 0.8, 0.159 * 1.88516 / 1.93114),
        (Compound::Hard, false) => (1.76732, 1.87087, 0.79, 0.136 * 1.76732 / 1.85569),
        (Compound::Hard, true) => (1.83918, 1.9459, 0.79, 0.159 * 1.83918 / 1.93114),
    };
    const WEAR_SOFT: f64 = 4.1e-8;
    let wear = match c {
        Compound::Soft => WEAR_SOFT,
        Compound::Hard => 0.45 * WEAR_SOFT,
        _ => 0.65 * WEAR_SOFT,
    };
    let (rain, angle_k, relax_k, falloff) = match c {
        Compound::Intermediate => (Some(RainTraits { dry_grip: 0.9, clears_mm: 1.6, dry_heat: 1.25 }), 1.06, 1.05, (falloff + 0.04f64).min(0.92)),
        Compound::Wet => (Some(RainTraits { dry_grip: 0.82, clears_mm: 4.0, dry_heat: 1.45 }), 1.12, 1.10, (falloff + 0.06f64).min(0.92)),
        _ => (None, 1.0, 1.0, falloff),
    };
    let rain_k = if c == Compound::Intermediate { 0.97 } else if c == Compound::Wet { 0.93 } else { 1.0 };
    TyreSpec {
        name: format!("{} {}", c.label(), if rear { "rear" } else { "front" }),
        width: k.width,
        radius: k.radius,
        rate: k.rate,
        damp: k.damp,
        fz0: k.fz0,
        dy_curve: load_curve(dy * rain_k, k.fz0, k.ls_exp_y),
        dx_curve: load_curve(dx * rain_k, k.fz0, k.ls_exp_x),
        friction_limit_angle_deg: k.angle * angle_k,
        peak_slip_ratio: 0.10051 * angle_k,
        falloff_level: falloff,
        dcamber0: k.dcamber0,
        dcamber1: -11.0,
        camber_gain: cg_soft,
        contact_camber_c1: 1.0,
        contact_camber_c2: 45.0,
        speed_sensitivity: 0.002,
        rolling_resistance: 0.011,
        angular_inertia: k.inertia,
        relaxation_length: k.relax * relax_k,
        pressure_ref_psi: k.ref_psi,
        thermal_curve: lc26_tcurve(c),
        wear_per_j: wear,
        brake_dx_mod: 0.05,
        rain,
    }
}

pub fn lc26() -> CarSpec {
    let mass = 768.0;
    let fuel = 40.0;
    let m = mass + fuel;
    // Equivalent uniform box 0.9 × 0.62 × 3.6 m for the principal moments [derived]
    let (bw, bh, bl) = (0.9, 0.62, 3.6);
    let front_hp = [
        [0.68522, 0.223332, -0.0138],
        [0.64544, 0.157367, -0.3252],
        [0.6874, 0.021199, 0.0715],
        [0.64544, -0.017681, -0.3252],
        [0.12506, 0.17361, -0.0138],
        [0.0725, -0.025136, 0.0185],
    ];
    let rear_hp = [
        [0.66332, 0.103062, 0.342009],
        [0.738479, 0.182562, 0.079167],
        [0.69821, 0.025027, 0.052143],
        [0.74228, -0.01693, -0.212241],
        [0.119245, 0.196534, 0.06647],
        [0.09259, 0.0129, 0.052143],
    ];
    let front = AxleSpec {
        spring_rate: 200_000.0,
        progressive_rate: 25_000.0,
        bump_stop_travel: 0.03831,
        bump_stop_rate: 250_000.0,
        droop_travel: 0.01031,
        damper: DamperSpec { bump_slow: 1100.0, bump_fast: 1460.0, rebound_slow: 3500.0, rebound_fast: 3850.0, bump_threshold: 0.05, rebound_threshold: 0.12 },
        heave_rate: 60_000.0,
        heave_progressive_rate: 15_000.0,
        heave_packer_travel: 0.035,
        heave_packer_rate: 600_000.0,
        heave_damping: 7000.0,
        arb_rate: 64_000.0,
        unsprung_kg: 13.0,
        static_camber_deg: -2.6,
        camber_gain_deg_per_m: 4.6,
        static_toe_deg: 0.1,
        static_ride_height: 0.044,
        track: 1.55,
        roll_centre_m: roll_centre_height(&front_hp, 1.55, LC26_FRONT.radius),
    };
    let rear = AxleSpec {
        spring_rate: 185_000.0,
        progressive_rate: 20_000.0,
        bump_stop_travel: 0.0466301,
        bump_stop_rate: 250_000.0,
        droop_travel: 0.02063,
        damper: DamperSpec { bump_slow: 1460.0, bump_fast: 2060.0, rebound_slow: 4990.0, rebound_fast: 5560.0, bump_threshold: 0.05, rebound_threshold: 0.12 },
        heave_rate: 50_000.0,
        heave_progressive_rate: 10_000.0,
        heave_packer_travel: 0.016,
        heave_packer_rate: 600_000.0,
        heave_damping: 8000.0,
        arb_rate: 20_000.0,
        unsprung_kg: 15.0,
        static_camber_deg: -1.0,
        camber_gain_deg_per_m: -12.7,
        static_toe_deg: 0.2,
        static_ride_height: 0.06,
        track: 1.476,
        roll_centre_m: roll_centre_height(&rear_hp, 1.476, LC26_REAR.radius),
    };

    // Aero elements [mod: data/aero, see lc26-data.ts for the derivation of each gain]
    let aoa_body_cl = lut(&[(-10.0, -0.2), (0.0, 0.0), (2.0, 0.0), (5.0, 0.0), (8.0, 0.0), (10.0, 0.2)]);
    let aoa_body_cd = lut(&[(-10.0, 1.0), (-2.0, 0.488), (2.0, 0.478), (3.0, 0.48), (4.0, 0.49), (5.0, 0.51), (8.0, 0.59), (10.0, 0.68), (12.0, 0.69), (14.0, 0.71), (16.0, 0.73), (20.0, 0.75), (24.0, 0.94), (26.0, 0.96), (30.0, 1.0)]);
    let aoa_front_cl = lut(&[(-10.0, 0.11), (-4.0, 0.53), (0.0, 0.68), (15.0, 0.9)]);
    let aoa_front_cd = lut(&[(-20.0, 0.06), (-15.0, 0.05), (0.0, 0.1), (15.0, 0.38)]);
    let aoa_rear_cl = lut(&[(-10.0, -0.7), (5.0, 0.19), (20.0, 1.4)]);
    let aoa_rear_cd = lut(&[(-20.0, 0.15), (0.0, 0.06), (30.0, 0.508)]);
    let aoa_rear2_cl = lut(&[(-10.0, -0.05), (0.0, 0.11), (15.0, 0.442)]);
    let aoa_rear2_cd = lut(&[(-10.0, 0.9), (0.0, 0.02), (15.0, 0.181), (16.0, 0.188), (17.0, 0.193), (18.0, 0.195), (20.0, 0.21), (25.0, 0.26), (28.0, 0.28), (33.0, 0.3)]);
    let aoa_diff_cl = lut(&[(0.0, 0.8), (3.0, 0.86), (3.5, 0.8), (4.115, 0.393333), (5.16353, 0.128333), (10.0, 0.0)]);
    let aoa_diff_cd = lut(&[(-10.0, 1.0), (0.0, 0.04), (2.0, 0.06), (3.0, 0.09), (3.5, 0.1), (4.0, 0.11), (5.0, 0.14), (10.0, 0.35)]);
    let gh_fw_cl = lut(&[(0.0, 0.4), (0.019, 0.438), (0.0537562, 0.468), (0.134525, 0.48), (0.16825, 0.486), (0.18887, 0.483)]);
    let gh_fw_cd = lut(&[(0.0, 0.97), (0.005, 0.99), (0.01, 0.994), (0.02, 0.998), (0.03, 1.0), (0.04, 1.002), (0.05, 1.004), (0.06, 1.006)]);
    let gh_floor_cl = lut(&[(0.0, 0.0), (0.016, 0.15), (0.02, 0.39), (0.033, 0.815), (0.0436075, 0.787), (0.05, 0.59), (0.08, 0.48), (0.1, 0.3)]);
    let gh_floor_cd = lut(&[(0.0, 0.97), (0.005, 0.99), (0.01, 0.994), (0.016, 0.9967), (0.02, 0.998), (0.03, 1.0), (0.033, 1.0006), (0.04, 1.002), (0.045, 1.003), (0.05, 1.004), (0.06, 1.006), (0.08, 1.0085), (0.1, 1.01)]);
    let gh_diff_cl = lut(&[(0.0, 0.63), (0.006, 0.79), (0.0124, 0.91), (0.02, 1.0), (0.035, 0.9929), (0.0479683, 0.972767), (0.0570862, 0.92495), (0.0717542, 0.7287), (0.0943508, 0.493), (0.12, 0.388), (0.14668, 0.327), (0.205, 0.274), (0.4, 0.14)]);
    let gh_diff_cd = lut(&[(0.0, 1.0), (0.012, 1.0), (0.0124, 1.0), (0.02, 0.7), (0.035, 0.6), (0.06, 0.6), (0.0688562, 0.53), (0.0737, 0.45), (0.08, 0.28), (0.0944, 0.18), (0.12, 0.09), (0.1467, 0.04), (0.205, 0.03), (0.4, 0.03)]);
    #[allow(clippy::too_many_arguments)]
    fn wing(name: &'static str, kind: WingKind, chord: f64, span: f64, up: f64, fwd: f64, cl: &Lut, cd: &Lut, gh: Option<(&Lut, &Lut)>, cl_gain: f64, cd_gain: f64, angle: f64, x_angle: f64, yaw: f64) -> WingSpec {
        WingSpec {
            name,
            kind,
            area: chord * span,
            fwd,
            up,
            aoa_cl: cl.clone(),
            aoa_cd: cd.clone(),
            gh_cl: gh.map(|g| g.0.clone()),
            gh_cd: gh.map(|g| g.1.clone()),
            cl_gain,
            cd_gain,
            angle_deg: angle,
            x_mode_angle_deg: x_angle,
            yaw_cl_gain: yaw,
        }
    }
    let wings = vec![
        wing("BODY", WingKind::Body, 1.0, 1.366, 0.15, -0.08, &aoa_body_cl, &aoa_body_cd, None, 0.9, 0.5, 3.5, 3.5, -0.2),
        wing("FRONT_L", WingKind::Front, 1.0, 0.42, -0.09, 2.9, &aoa_front_cl, &aoa_front_cd, Some((&gh_fw_cl, &gh_fw_cd)), 3.3, 1.25, 6.0, -2.0, -0.571),
        wing("FRONT_R", WingKind::Front, 1.0, 0.42, -0.09, 2.9, &aoa_front_cl, &aoa_front_cd, Some((&gh_fw_cl, &gh_fw_cd)), 3.3, 1.25, 6.0, -2.0, -0.571),
        wing("REAR", WingKind::Rear, 0.45, 2.0, 0.55, -1.7, &aoa_rear_cl, &aoa_rear_cd, None, 0.7, 1.5, 12.0, 12.0, -1.5),
        wing("DRS", WingKind::Flap, 1.0, 1.366, 0.59, -1.8, &aoa_rear2_cl, &aoa_rear2_cd, None, 0.98, 1.7, 17.0, 0.0, -1.0),
        wing("DIFFUSER_RL", WingKind::Diffuser, 1.0, 0.683, -0.226, -1.57, &aoa_diff_cl, &aoa_diff_cd, Some((&gh_diff_cl, &gh_diff_cd)), 0.54, 0.55, 3.5, 3.5, -1.0),
        wing("DIFFUSER_RR", WingKind::Diffuser, 1.0, 0.683, -0.226, -1.57, &aoa_diff_cl, &aoa_diff_cd, Some((&gh_diff_cl, &gh_diff_cd)), 0.54, 0.55, 3.5, 3.5, -1.0),
        wing("FLOOR_FL", WingKind::Floor, 2.5, 0.35, -0.233, 0.0, &aoa_diff_cl, &aoa_diff_cd, Some((&gh_floor_cl, &gh_floor_cd)), 1.54, 0.83, 3.5, 3.5, -0.07),
        wing("FLOOR_FLL", WingKind::Floor, 2.5, 0.35, -0.233, 0.0, &aoa_diff_cl, &aoa_diff_cd, Some((&gh_floor_cl, &gh_floor_cd)), 0.77, 0.83, 3.5, 3.5, -0.07),
        wing("FLOOR_FRR", WingKind::Floor, 2.5, 0.35, -0.233, 0.0, &aoa_diff_cl, &aoa_diff_cd, Some((&gh_floor_cl, &gh_floor_cd)), 0.77, 0.83, 3.5, 3.5, -0.07),
        wing("FLOOR_FR", WingKind::Floor, 2.5, 0.35, -0.233, 0.0, &aoa_diff_cl, &aoa_diff_cd, Some((&gh_floor_cl, &gh_floor_cd)), 1.54, 0.83, 3.5, 3.5, -0.07),
    ];

    let mode = |throttle: &[(f64, f64)], speed: &[(f64, f64)], gear: &[(f64, f64)], soc: &[(f64, f64)], coast: f64| ErsModeSpec {
        throttle: lut(throttle),
        speed: lut(speed),
        gear: lut(gear),
        soc: lut(soc),
        coast_harvest: coast,
    };
    let ers = ErsSpec {
        // The data's torque curve under the 2026 rules' 500 N·m (C5.2.11) [mod, regulation]
        kinetic_torque: lut(&[
            (500.0, 500.0), (6000.0, 500.0), (6500.0, 500.0), (7000.0, 500.0), (7500.0, 500.0), (8000.0, 494.0), (8500.0, 445.0), (9000.0, 448.0), (9500.0, 433.0),
            (10000.0, 390.0), (10500.0, 385.0), (11000.0, 370.0), (11500.0, 363.0), (12000.0, 360.0), (12500.0, 358.0), (13000.0, 348.0), (13500.0, 322.0),
            (14000.0, 300.0), (14500.0, 285.0), (15000.0, 272.0), (15500.0, 241.0), (16000.0, 0.0),
        ]),
        max_power_w: 350_000.0,
        battery_j: 4_000_000.0,
        harvest_efficiency: 0.9,
        coast_harvest_max_axle_nm: 900.0,
        harvest_per_lap_j: 8_500_000.0,
        rules_2026: true,
        race: mode(
            &[(0.02, 0.0), (0.2, 0.0), (1.0, 0.8)],
            &[(0.0, 0.0), (100.0, 0.0), (120.0, 0.75), (160.0, 1.0), (260.0, 1.0), (270.0, 1.0), (300.0, 0.75), (310.0, 0.2), (320.0, 0.0), (340.0, 0.0)],
            &[(0.0, 0.0), (1.0, 0.333), (2.0, 0.666), (3.0, 0.9), (4.0, 0.95), (5.0, 1.0), (6.0, 1.0), (7.0, 0.85), (8.0, 0.6)],
            &[(0.15, 0.0), (0.2, 0.5), (0.3, 1.0), (1.0, 1.0)],
            0.1,
        ),
        push: mode(
            &[(0.0, 0.0), (0.02, 0.0), (0.4, 1.0), (1.0, 1.0)],
            &[(0.0, 0.0), (100.0, 0.0), (120.0, 0.5), (160.0, 1.0), (290.0, 1.0), (310.0, 0.5), (320.0, 0.3), (330.0, 0.2), (340.0, 0.1)],
            &[(0.0, 0.0), (1.0, 0.333), (2.0, 0.666), (3.0, 0.9), (4.0, 1.0), (8.0, 1.0)],
            &[(0.4, 1.0), (1.0, 1.0)],
            1.0,
        ),
        charge: mode(
            &[(0.0, 0.0), (0.02, 0.0), (0.8, 0.0), (1.0, 0.0)],
            &[(0.0, 0.0), (100.0, 0.0), (120.0, 0.5), (160.0, 1.0), (250.0, 1.0), (260.0, 0.0), (340.0, 0.0)],
            &[(0.0, 0.0), (1.0, 0.333), (2.0, 0.666), (3.0, 0.9), (4.0, 1.0), (8.0, 1.0)],
            &[(0.75, 1.0), (1.0, 1.0)],
            1.0,
        ),
    };

    CarSpec {
        id: "lc26",
        name: "LC26 Prototype",
        short: "LC26",
        class: CarClass::OpenWheel,
        year: 2026,
        description: "2026 rules: 1.6 L V6 turbo + 350 kW MGU-K, Boost and Overtake Mode, Z/X-mode active aero.",
        mass_kg: mass,
        fuel_kg: fuel,
        fuel_tank_kg: 110.0,
        wheelbase: 3.4,
        front_weight: 0.454,
        cg_height: 0.5 * (LC26_FRONT.radius - 0.072 + LC26_REAR.radius - 0.074),
        inertia_yaw: box_inertia(m, bw, bl),
        inertia_pitch: box_inertia(m, bh, bl),
        inertia_roll: box_inertia(m, bw, bh),
        max_steer_rad: 270.0 / 14.0 * DEG2RAD,
        steer_ratio: 14.0,
        max_wheel_speed_deg_s: 900.0,
        front,
        rear,
        tyre_sets: Compound::ALL.iter().map(|&c| (c, lc26_tyre(c, false), lc26_tyre(c, true))).collect(),
        wings,
        side_cya: 1.6,
        engine: EngineSpec {
            torque_curve: lut(&[
                (0.0, 105.6), (1000.0, 105.6), (1500.0, 105.6), (2000.0, 105.6), (2743.31, 107.36), (3250.74, 109.12), (3742.32, 110.88), (4107.04, 110.88), (4500.0, 115.28),
                (4884.04, 120.56), (5296.33, 128.48), (5740.34, 129.36), (6358.77, 129.36), (6961.35, 132.0), (7452.92, 133.76), (8023.79, 134.64), (8499.5, 137.28),
                (9165.51, 139.04), (11528.2, 140.8), (11972.2, 139.92), (12500.0, 140.8), (13082.3, 136.4), (13558.0, 140.8), (14033.7, 127.6), (14500.0, 123.2),
                (15000.0, 105.6), (15500.0, 52.8), (16000.0, 0.0),
            ]),
            boost_curve: Some(lut(&[(0.0, 0.0), (4000.0, 0.0), (4500.0, 0.9), (5500.0, 1.6), (6000.0, 1.8), (7000.0, 2.2), (10500.0, 2.2), (12000.0, 2.0), (13000.0, 1.5), (17000.0, 1.0)])),
            spool_tau_s: 0.32,
            decay_tau_s: 0.18,
            coast_curve: lut(&[(0.0, 0.0), (3000.0, 0.539419), (15000.0, 30.0)]),
            idle_rpm: 4000.0,
            limiter_rpm: 12500.0,
            max_rpm: 15500.0,
            inertia: 0.05 + 0.01,
            fuel_flow_kg_s: 0.0194,
        },
        ers: Some(ers),
        drivetrain: DrivetrainSpec {
            gears: vec![2.9688, 2.3978, 2.0334, 1.7155, 1.48, 1.28, 1.1111, 0.9667],
            reverse: -4.5,
            final_drive: 4.75,
            upshift_s: 0.015,
            downshift_s: 0.02,
            auto_up_rpm: 12200.0,
            auto_down_rpm: 8000.0,
            efficiency: 0.95,
            clutch_max_nm: 1600.0,
            auto_clutch_start_rpm: 4000.0,
            auto_clutch_full_rpm: 5500.0,
            launch_rpm: 10500.0,
            launch_release_s: 1.0,
            diff_preload_nm: 45.0,
            diff_power_lock: 0.2,
            diff_coast_lock: 0.1,
            driven: Driven::Rear,
        },
        brakes: BrakeSpec { max_torque_nm: 6500.0, front_bias: 0.56, migration: 0.06, carbon: true },
        active_aero: ActiveAeroKind::XMode,
        aero_transition_s: 0.2,
        length: 5.6,
        width: 1.9,
        tc_default: 3,
        abs_default: 0,
        livery: [0xCCFF00, 0x08090D, 0xF5F7FA],
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Shared builders for the closed cars
// ---------------------------------------------------------------------------------------------------------------

struct SimpleTyre {
    width: f64,
    radius: f64,
    fz0: f64,
    dy: f64,
    dx: f64,
    ls_y: f64,
    ls_x: f64,
    angle: f64,
    peak_sr: f64,
    falloff: f64,
    ref_psi: f64,
    tcurve: &'static [(f64, f64)],
    wear: f64,
    rate: f64,
    inertia: f64,
    relax: f64,
}

fn simple_tyre(name: &str, t: &SimpleTyre) -> TyreSpec {
    TyreSpec {
        name: name.to_string(),
        width: t.width,
        radius: t.radius,
        rate: t.rate,
        damp: t.rate / 240.0,
        fz0: t.fz0,
        dy_curve: load_curve(t.dy, t.fz0, t.ls_y),
        dx_curve: load_curve(t.dx, t.fz0, t.ls_x),
        friction_limit_angle_deg: t.angle,
        peak_slip_ratio: t.peak_sr,
        falloff_level: t.falloff,
        dcamber0: 1.0,
        dcamber1: -9.0,
        camber_gain: 0.12,
        contact_camber_c1: 1.0,
        contact_camber_c2: 45.0,
        speed_sensitivity: 0.003,
        rolling_resistance: 0.012,
        angular_inertia: t.inertia,
        relaxation_length: t.relax,
        pressure_ref_psi: t.ref_psi,
        thermal_curve: Lut::new(t.tcurve),
        wear_per_j: t.wear,
        brake_dx_mod: 0.03,
        rain: None,
    }
}

fn rain_of(mut t: TyreSpec, wet: bool) -> TyreSpec {
    let k = if wet { 0.93 } else { 0.97 };
    t.dy_curve = t.dy_curve.scaled(k);
    t.dx_curve = t.dx_curve.scaled(k);
    t.friction_limit_angle_deg *= if wet { 1.12 } else { 1.06 };
    t.relaxation_length *= if wet { 1.1 } else { 1.05 };
    t.falloff_level = (t.falloff_level + 0.05).min(0.92);
    t.thermal_curve = Lut::new(&[(0.0, 0.82), (20.0, 0.9), (35.0, 0.97), (45.0, 1.0), (75.0, 1.0), (100.0, 0.9), (140.0, 0.78)]);
    t.rain = Some(RainTraits { dry_grip: if wet { 0.82 } else { 0.9 }, clears_mm: if wet { 3.5 } else { 1.4 }, dry_heat: if wet { 1.45 } else { 1.25 } });
    t.name = format!("{} {}", if wet { "Wet" } else { "Intermediate" }, t.name);
    t
}

fn plain_wing(name: &'static str, kind: WingKind, area: f64, up: f64, fwd: f64, cl: f64, cd: f64, gh: Option<(Lut, Lut)>, yaw: f64) -> WingSpec {
    WingSpec {
        name,
        kind,
        area,
        fwd,
        up,
        aoa_cl: Lut::new(&[(0.0, cl)]),
        aoa_cd: Lut::new(&[(0.0, cd)]),
        gh_cl: gh.as_ref().map(|g| g.0.clone()),
        gh_cd: gh.map(|g| g.1),
        cl_gain: 1.0,
        cd_gain: 1.0,
        angle_deg: 0.0,
        x_mode_angle_deg: 0.0,
        yaw_cl_gain: yaw,
    }
}

fn no_ers_axle(spring: f64, arb: f64, damp: f64, ride: f64, track: f64, unsprung: f64, camber: f64, rc: f64, travel: f64) -> AxleSpec {
    AxleSpec {
        spring_rate: spring,
        progressive_rate: spring * 0.1,
        bump_stop_travel: travel,
        bump_stop_rate: spring * 2.0,
        droop_travel: travel * 0.8,
        damper: DamperSpec { bump_slow: damp, bump_fast: damp * 0.45, rebound_slow: damp * 1.9, rebound_fast: damp * 0.8, bump_threshold: 0.08, rebound_threshold: 0.1 },
        heave_rate: 0.0,
        heave_progressive_rate: 0.0,
        heave_packer_travel: 1.0,
        heave_packer_rate: 0.0,
        heave_damping: 0.0,
        arb_rate: arb,
        unsprung_kg: unsprung,
        static_camber_deg: camber,
        camber_gain_deg_per_m: -8.0,
        static_toe_deg: 0.05,
        static_ride_height: ride,
        track,
        roll_centre_m: rc,
    }
}

/// Crank torque from a wheel-torque table (the closed cars' data quote it at the wheels through 92 % efficiency)
fn crank_torque(wheel: &[(f64, f64)], scale: f64) -> Lut {
    let pts: Vec<(f64, f64)> = wheel.iter().map(|&(r, nm)| (r, nm * scale / 0.92)).collect();
    Lut::new(&pts)
}

fn ers_none() -> Option<ErsSpec> {
    None
}

// ---------------------------------------------------------------------------------------------------------------
// GT3 Evo (Mercedes-AMG GT3 Evo data)
// ---------------------------------------------------------------------------------------------------------------

const GT3_TCURVE: &[(f64, f64)] = &[(0.0, 0.72), (20.0, 0.8), (40.0, 0.88), (60.0, 0.95), (75.0, 0.99), (85.0, 1.0), (100.0, 1.0), (115.0, 0.97), (140.0, 0.91), (200.0, 0.78)];

pub fn gt3() -> CarSpec {
    let mass = 1365.0;
    let front_t = SimpleTyre { width: 0.315, radius: 0.34, fz0: 3787.0, dy: 1.62, dx: 1.45, ls_y: 0.7917, ls_x: 0.84, angle: 6.7, peak_sr: 0.11, falloff: 0.78, ref_psi: 27.5, tcurve: GT3_TCURVE, wear: 1.6e-8, rate: 280_470.0, inertia: 1.6, relax: 0.16 };
    let rear_t = SimpleTyre { fz0: 3910.0, dy: 1.64, dx: 1.47, ls_y: 0.8044, angle: 6.0, radius: 0.3525, width: 0.325, rate: 282_710.0, inertia: 1.8, ..front_t };
    let sets = |soft: f64, wear: f64| (simple_tyre("GT3 slick front", &SimpleTyre { dy: front_t.dy * soft, dx: front_t.dx * soft, wear, ..front_t }), simple_tyre("GT3 slick rear", &SimpleTyre { dy: rear_t.dy * soft, dx: rear_t.dx * soft, wear, ..rear_t }));
    let (sf, sr) = sets(1.025, 2.2e-8);
    let (mf, mr) = sets(1.0, 1.6e-8);
    let (hf, hr) = sets(0.975, 1.1e-8);
    let gh_splitter = (Lut::new(&[(0.0, 0.7), (0.04, 1.15), (0.07, 1.05), (0.1, 0.95), (0.15, 0.85)]), Lut::new(&[(0.0, 1.0)]));
    let gh_floor = (Lut::new(&[(0.0, 0.5), (0.05, 1.1), (0.08, 1.0), (0.12, 0.85), (0.2, 0.6)]), Lut::new(&[(0.0, 1.0)]));
    CarSpec {
        id: "gt3",
        name: "GT3 Evo",
        short: "GT3",
        class: CarClass::Gt3,
        year: 2020,
        description: "Front-engined 6.2 L V8 GT3 on the Mercedes-AMG GT3 Evo's data: 6-speed sequential, ABS and TC, a big rear wing.",
        mass_kg: mass,
        fuel_kg: 60.0,
        fuel_tank_kg: 120.0,
        wheelbase: 2.65,
        front_weight: 0.482,
        cg_height: 0.45,
        inertia_yaw: 2180.0,
        inertia_pitch: 1845.0,
        inertia_roll: 495.0,
        max_steer_rad: 24.0 * DEG2RAD,
        steer_ratio: 13.0,
        max_wheel_speed_deg_s: 900.0,
        front: no_ers_axle(150_000.0, 42_000.0, 5200.0, 0.065, 1.66, 45.0, -3.5, 0.06, 0.035),
        rear: no_ers_axle(160_000.0, 22_000.0, 6000.0, 0.085, 1.62, 50.0, -2.8, 0.09, 0.04),
        tyre_sets: vec![(Compound::Soft, sf, sr), (Compound::Medium, mf.clone(), mr.clone()), (Compound::Hard, hf, hr), (Compound::Intermediate, rain_of(mf.clone(), false), rain_of(mr.clone(), false)), (Compound::Wet, rain_of(mf, true), rain_of(mr, true))],
        wings: vec![
            plain_wing("BODY", WingKind::Body, 2.0, 0.2, 0.0, 0.0, 0.36, None, 0.0),
            plain_wing("SPLITTER", WingKind::Front, 1.0, -0.38, 2.0, 0.55, 0.06, Some(gh_splitter), -0.6),
            plain_wing("FLOOR", WingKind::Floor, 2.0, -0.38, 0.1, 0.24, 0.02, Some(gh_floor), -0.4),
            plain_wing("REAR", WingKind::Rear, 0.63, 0.75, -2.2, 1.55, 0.36, None, -1.2),
        ],
        side_cya: 2.2,
        engine: EngineSpec {
            torque_curve: crank_torque(&[(0.0, 100.0), (500.0, 250.0), (1000.0, 280.0), (1500.0, 330.0), (2000.0, 350.0), (2500.0, 410.0), (3000.0, 450.0), (3500.0, 470.0), (4000.0, 506.0), (4500.0, 517.0), (5000.0, 524.0), (5500.0, 534.0), (6000.0, 544.0), (6500.0, 520.0), (7000.0, 490.0), (7500.0, 450.0), (8000.0, 400.0), (8500.0, 350.0), (9000.0, 200.0), (9500.0, 0.0)], 0.985 * 0.92),
            boost_curve: None,
            spool_tau_s: 0.1,
            decay_tau_s: 0.1,
            coast_curve: Lut::new(&[(0.0, 0.0), (8000.0, 100.0), (9500.0, 118.75)]),
            idle_rpm: 2100.0,
            limiter_rpm: 7450.0,
            max_rpm: 8000.0,
            inertia: 0.148,
            fuel_flow_kg_s: 0.028,
        },
        ers: ers_none(),
        drivetrain: DrivetrainSpec {
            gears: vec![2.5, 1.951, 1.521, 1.2414, 1.0847, 0.96],
            reverse: -3.818,
            final_drive: 3.4285,
            upshift_s: 0.05,
            downshift_s: 0.1,
            auto_up_rpm: 7250.0,
            auto_down_rpm: 4600.0,
            efficiency: 0.92,
            clutch_max_nm: 820.0,
            auto_clutch_start_rpm: 2300.0,
            auto_clutch_full_rpm: 3200.0,
            launch_rpm: 5200.0,
            launch_release_s: 0.8,
            diff_preload_nm: 80.0,
            diff_power_lock: 0.35,
            diff_coast_lock: 0.2,
            driven: Driven::Rear,
        },
        brakes: BrakeSpec { max_torque_nm: 4850.0, front_bias: 0.58, migration: 0.0, carbon: false },
        active_aero: ActiveAeroKind::None,
        aero_transition_s: 0.0,
        length: 4.75,
        width: 2.04,
        tc_default: 4,
        abs_default: 4,
        livery: [0x00E5FF, 0x11131A, 0xF5F7FA],
    }
}

// ---------------------------------------------------------------------------------------------------------------
// M1 Procar (BMW M1 Procar data, 1979)
// ---------------------------------------------------------------------------------------------------------------

const PROCAR_TCURVE: &[(f64, f64)] = &[(0.0, 0.75), (20.0, 0.84), (40.0, 0.92), (60.0, 0.98), (75.0, 1.0), (95.0, 1.0), (110.0, 0.96), (140.0, 0.88), (200.0, 0.74)];

pub fn procar() -> CarSpec {
    let mass = 1095.0;
    let front_t = SimpleTyre { width: 0.235, radius: 0.315, fz0: 2962.0, dy: 1.42, dx: 1.46, ls_y: 0.7785, ls_x: 0.82, angle: 7.8, peak_sr: 0.12, falloff: 0.8, ref_psi: 26.0, tcurve: PROCAR_TCURVE, wear: 2.2e-8, rate: 230_000.0, inertia: 1.3, relax: 0.17 };
    let rear_t = SimpleTyre { width: 0.25, fz0: 4749.0, dy: 1.37, dx: 1.41, ls_y: 0.8076, angle: 6.7, inertia: 1.5, ..front_t };
    let f = simple_tyre("Slick front", &front_t);
    let r = simple_tyre("Slick rear", &rear_t);
    let gh_spoiler = (Lut::new(&[(0.0, 0.8), (0.06, 1.1), (0.1, 1.0), (0.2, 0.85)]), Lut::new(&[(0.0, 1.0)]));
    CarSpec {
        id: "procar",
        name: "M1 Procar",
        short: "Procar",
        class: CarClass::Classic,
        year: 1979,
        description: "1979 Procar on the BMW M1 Procar's data: mid-mounted 3.5 L straight six to 9200 rpm, five-speed, no aids.",
        mass_kg: mass,
        fuel_kg: 50.0,
        fuel_tank_kg: 116.0,
        wheelbase: 2.53,
        front_weight: 0.465,
        cg_height: 0.42,
        inertia_yaw: box_inertia(mass, 1.85, 4.25),
        inertia_pitch: box_inertia(mass, 1.0, 4.25),
        inertia_roll: box_inertia(mass, 1.85, 1.0),
        max_steer_rad: 26.0 * DEG2RAD,
        steer_ratio: 15.0,
        max_wheel_speed_deg_s: 800.0,
        front: no_ers_axle(95_000.0, 26_000.0, 3800.0, 0.1, 1.55, 38.0, -2.5, 0.05, 0.045),
        rear: no_ers_axle(110_000.0, 14_000.0, 4200.0, 0.11, 1.57, 45.0, -1.8, 0.1, 0.05),
        tyre_sets: vec![(Compound::Medium, f.clone(), r.clone()), (Compound::Wet, rain_of(f, true), rain_of(r, true))],
        wings: vec![
            plain_wing("BODY", WingKind::Body, 1.3, 0.25, 0.0, 0.0, 0.33, None, 0.0),
            plain_wing("SPOILER", WingKind::Front, 0.6, -0.3, 1.9, 0.3, 0.12, Some(gh_spoiler), -0.18),
            plain_wing("REAR", WingKind::Rear, 0.5, 0.55, -2.0, 0.42, 0.28, None, -0.5),
        ],
        side_cya: 1.9,
        engine: EngineSpec {
            torque_curve: crank_torque(&[(0.0, 0.0), (500.0, 50.0), (1000.0, 90.0), (1500.0, 130.0), (2000.0, 160.0), (2250.0, 180.0), (2500.0, 200.0), (2750.0, 215.0), (3000.0, 230.0), (3500.0, 245.0), (3750.0, 255.0), (4000.0, 273.0), (4250.0, 289.0), (4500.0, 310.0), (5000.0, 325.0), (5500.0, 330.0), (6000.0, 335.0), (6500.0, 340.0), (7000.0, 335.0), (7500.0, 330.0), (8000.0, 325.0), (8500.0, 321.0), (9000.0, 318.0), (9250.0, 314.0), (9800.0, 0.0)], 1.0),
            boost_curve: None,
            spool_tau_s: 0.1,
            decay_tau_s: 0.1,
            coast_curve: Lut::new(&[(0.0, 0.0), (1100.0, 0.0), (8900.0, 120.0), (9250.0, 125.4)]),
            idle_rpm: 1100.0,
            limiter_rpm: 9200.0,
            max_rpm: 9500.0,
            inertia: 0.195,
            fuel_flow_kg_s: 0.026,
        },
        ers: ers_none(),
        drivetrain: DrivetrainSpec {
            gears: vec![2.42, 1.61, 1.14, 0.846, 0.704],
            reverse: -3.2,
            final_drive: 4.95,
            upshift_s: 0.12,
            downshift_s: 0.15,
            auto_up_rpm: 9000.0,
            auto_down_rpm: 5600.0,
            efficiency: 0.92,
            clutch_max_nm: 550.0,
            auto_clutch_start_rpm: 1100.0,
            auto_clutch_full_rpm: 1500.0,
            launch_rpm: 6000.0,
            launch_release_s: 0.8,
            diff_preload_nm: 60.0,
            diff_power_lock: 0.4,
            diff_coast_lock: 0.3,
            driven: Driven::Rear,
        },
        brakes: BrakeSpec { max_torque_nm: 2700.0, front_bias: 0.6, migration: 0.0, carbon: false },
        active_aero: ActiveAeroKind::None,
        aero_transition_s: 0.0,
        length: 4.36,
        width: 1.85,
        tc_default: 0,
        abs_default: 0,
        livery: [0xF5F7FA, 0x4DA6FF, 0xFF2A3C],
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Liana 1.6 (Suzuki Liana 1.6 data, 2002 road car)
// ---------------------------------------------------------------------------------------------------------------

const ROAD_TCURVE: &[(f64, f64)] = &[(0.0, 0.88), (20.0, 0.95), (35.0, 0.99), (45.0, 1.0), (70.0, 1.0), (90.0, 0.96), (120.0, 0.88), (180.0, 0.75)];

pub fn road() -> CarSpec {
    let mass = 1250.0;
    let fz0f = mass * 9.81 * 0.64 / 2.0;
    let fz0r = mass * 9.81 * 0.36 / 2.0;
    // μ = 1.2557 − 0.05 per kN lateral, 1.1967 − 0.048 per kN longitudinal [spec, as linear load curves]
    let front_t = SimpleTyre { width: 0.185, radius: 0.288, fz0: fz0f, dy: 1.2557 - 0.05 * fz0f / 1000.0, dx: 1.1967 - 0.048 * fz0f / 1000.0, ls_y: 0.81, ls_x: 0.83, angle: 13.2, peak_sr: 0.14, falloff: 0.86, ref_psi: 33.0, tcurve: ROAD_TCURVE, wear: 6e-9, rate: 200_000.0, inertia: 0.9, relax: 0.3 };
    let rear_t = SimpleTyre { fz0: fz0r, dy: 1.2557 - 0.05 * fz0r / 1000.0, dx: 1.1967 - 0.048 * fz0r / 1000.0, ls_y: 0.9, ls_x: 0.91, ..front_t };
    let f = simple_tyre("Street front", &front_t);
    let r = simple_tyre("Street rear", &rear_t);
    CarSpec {
        id: "road",
        name: "Liana 1.6",
        short: "Liana",
        class: CarClass::Road,
        year: 2002,
        description: "2002 road car on the Suzuki Liana 1.6's data: front-wheel drive, five-speed manual, ABS and TC.",
        mass_kg: mass,
        fuel_kg: 30.0,
        fuel_tank_kg: 40.0,
        wheelbase: 2.46,
        front_weight: 0.64,
        cg_height: 0.55,
        inertia_yaw: box_inertia(mass, 1.69, 4.23),
        inertia_pitch: box_inertia(mass, 1.55, 4.23),
        inertia_roll: box_inertia(mass, 1.69, 1.55),
        max_steer_rad: 33.0 * DEG2RAD,
        steer_ratio: 16.0,
        max_wheel_speed_deg_s: 700.0,
        front: no_ers_axle(28_000.0, 12_000.0, 2400.0, 0.14, 1.47, 32.0, -0.5, 0.06, 0.07),
        rear: no_ers_axle(24_000.0, 6000.0, 2000.0, 0.15, 1.46, 30.0, -1.0, 0.1, 0.07),
        tyre_sets: vec![(Compound::Medium, f, r)],
        wings: vec![
            plain_wing("BODY", WingKind::Body, 2.0, 0.3, 0.0, 0.0, 0.36, None, 0.0),
            plain_wing("BOOT", WingKind::Rear, 2.0, 0.4, -1.47, -0.067, 0.036, None, 0.0),
        ],
        side_cya: 2.6,
        engine: EngineSpec {
            torque_curve: crank_torque(&[(0.0, 0.0), (1000.0, 60.0), (1500.0, 86.0), (2000.0, 104.0), (2500.0, 117.0), (3000.0, 130.0), (4000.0, 144.0), (4500.0, 143.0), (5000.0, 139.0), (5500.0, 132.0), (6000.0, 117.0), (6500.0, 100.0), (7000.0, 72.0), (7500.0, 0.0)], 1.0),
            boost_curve: None,
            spool_tau_s: 0.1,
            decay_tau_s: 0.1,
            coast_curve: Lut::new(&[(0.0, 0.0), (850.0, 0.0), (7000.0, 80.0), (7500.0, 86.5)]),
            idle_rpm: 850.0,
            limiter_rpm: 7000.0,
            max_rpm: 7500.0,
            inertia: 0.182,
            fuel_flow_kg_s: 0.0055,
        },
        ers: ers_none(),
        drivetrain: DrivetrainSpec {
            gears: vec![3.55, 1.9, 1.31, 0.97, 0.82],
            reverse: -3.4,
            final_drive: 4.11,
            upshift_s: 0.25,
            downshift_s: 0.3,
            auto_up_rpm: 6600.0,
            auto_down_rpm: 3000.0,
            efficiency: 0.92,
            clutch_max_nm: 300.0,
            auto_clutch_start_rpm: 1200.0,
            auto_clutch_full_rpm: 1800.0,
            launch_rpm: 3200.0,
            launch_release_s: 1.2,
            diff_preload_nm: 0.0,
            diff_power_lock: 0.0,
            diff_coast_lock: 0.0,
            driven: Driven::Front,
        },
        brakes: BrakeSpec { max_torque_nm: 1600.0, front_bias: 0.68, migration: 0.0, carbon: false },
        active_aero: ActiveAeroKind::None,
        aero_transition_s: 0.0,
        length: 4.23,
        width: 1.69,
        tc_default: 6,
        abs_default: 6,
        livery: [0xFFB300, 0x1B1F2B, 0xF5F7FA],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn lc26_power_and_roll_centres() {
        let c = lc26();
        // The data's torque × (1 + boost) peaks a little over 500 kW of ICE at the crank
        let p = c.peak_power_kw();
        assert!(p > 480.0 && p < 560.0, "LC26 peak ICE {p} kW");
        assert!(c.front.roll_centre_m > 0.0 && c.front.roll_centre_m < 0.2);
        assert!(c.rear.roll_centre_m > 0.0 && c.rear.roll_centre_m < 0.25);
        assert!((c.inertia_yaw - 927.0).abs() < 5.0);
    }
    #[test]
    fn closed_cars_power() {
        let g = gt3().peak_power_kw();
        assert!(g > 330.0 && g < 420.0, "GT3 {g}");
        let r = road().peak_power_kw();
        assert!(r > 70.0 && r < 90.0, "road {r}");
        let pr = procar().peak_power_kw();
        assert!(pr > 300.0 && pr < 345.0, "procar {pr}");
    }
}
