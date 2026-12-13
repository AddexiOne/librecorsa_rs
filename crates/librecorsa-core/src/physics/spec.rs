//! Car data types: the shape every car's configuration takes (`F12026CarConfig.ts`, `lc26-data.ts`).

use super::tyre::{Compound, TyreSpec};
use crate::lut::Lut;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum CarClass {
    OpenWheel,
    Gt3,
    Prototype,
    Classic,
    Road,
}

impl CarClass {
    pub fn label(self) -> &'static str {
        match self {
            CarClass::OpenWheel => "Open-wheel",
            CarClass::Gt3 => "GT3",
            CarClass::Prototype => "Prototype",
            CarClass::Classic => "Classic",
            CarClass::Road => "Road",
        }
    }
}

/// How the car sheds drag on a straight
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActiveAeroKind {
    None,
    /// 2025-style rear-wing flap, inside DRS zones within a second of the car ahead
    Drs,
    /// 2026 active aero: Z-mode (cornering) / X-mode (straight-line) on both wings, in every straight-mode zone
    XMode,
}

#[derive(Debug, Clone, Copy)]
pub enum Driven {
    Rear,
    Front,
}

#[derive(Debug, Clone, Copy)]
pub struct DamperSpec {
    pub bump_slow: f64,
    pub bump_fast: f64,
    pub rebound_slow: f64,
    pub rebound_fast: f64,
    pub bump_threshold: f64,
    pub rebound_threshold: f64,
}

impl DamperSpec {
    /// Damper force for compression velocity `v` (m/s, + bump)
    pub fn force(&self, v: f64) -> f64 {
        if v >= 0.0 {
            if v <= self.bump_threshold {
                self.bump_slow * v
            } else {
                self.bump_slow * self.bump_threshold + self.bump_fast * (v - self.bump_threshold)
            }
        } else {
            let a = -v;
            -(if a <= self.rebound_threshold {
                self.rebound_slow * a
            } else {
                self.rebound_slow * self.rebound_threshold + self.rebound_fast * (a - self.rebound_threshold)
            })
        }
    }
}

#[derive(Debug, Clone)]
pub struct AxleSpec {
    pub spring_rate: f64,
    pub progressive_rate: f64,
    pub bump_stop_travel: f64,
    pub bump_stop_rate: f64,
    pub droop_travel: f64,
    pub damper: DamperSpec,
    pub heave_rate: f64,
    pub heave_progressive_rate: f64,
    pub heave_packer_travel: f64,
    pub heave_packer_rate: f64,
    pub heave_damping: f64,
    pub arb_rate: f64,
    pub unsprung_kg: f64,
    pub static_camber_deg: f64,
    pub camber_gain_deg_per_m: f64,
    pub static_toe_deg: f64,
    pub static_ride_height: f64,
    pub track: f64,
    pub roll_centre_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WingKind {
    Body,
    Front,
    Rear,
    /// The rear wing's moving flap (DRS / X-mode)
    Flap,
    Diffuser,
    Floor,
}

#[derive(Debug, Clone)]
pub struct WingSpec {
    pub name: &'static str,
    pub kind: WingKind,
    pub area: f64,
    /// Position from the CG (m): forward, up
    pub fwd: f64,
    pub up: f64,
    pub aoa_cl: Lut,
    pub aoa_cd: Lut,
    /// Ground-height tables, read at the element's own height above the road (m)
    pub gh_cl: Option<Lut>,
    pub gh_cd: Option<Lut>,
    pub cl_gain: f64,
    pub cd_gain: f64,
    pub angle_deg: f64,
    /// The angle in X-mode / with the flap open
    pub x_mode_angle_deg: f64,
    /// CL change with yaw (per rad)
    pub yaw_cl_gain: f64,
}

#[derive(Debug, Clone)]
pub struct EngineSpec {
    /// Naturally aspirated torque (rpm → N·m), multiplied by (1 + boost) when turbocharged
    pub torque_curve: Lut,
    /// Boost target against rpm (bar), when turbocharged
    pub boost_curve: Option<Lut>,
    pub spool_tau_s: f64,
    pub decay_tau_s: f64,
    /// Closed-throttle engine braking (rpm → N·m, positive magnitude)
    pub coast_curve: Lut,
    pub idle_rpm: f64,
    pub limiter_rpm: f64,
    pub max_rpm: f64,
    /// Crank, flywheel and gearbox input inertia (kg·m²)
    pub inertia: f64,
    /// Fuel use at full throttle (kg/s)
    pub fuel_flow_kg_s: f64,
}

#[derive(Debug, Clone)]
pub struct ErsModeSpec {
    pub throttle: Lut,
    pub speed: Lut,
    pub gear: Lut,
    pub soc: Lut,
    pub coast_harvest: f64,
}

#[derive(Debug, Clone)]
pub struct ErsSpec {
    /// MGU-K deploy torque at the crank (rpm → N·m)
    pub kinetic_torque: Lut,
    pub max_power_w: f64,
    pub battery_j: f64,
    pub harvest_efficiency: f64,
    pub coast_harvest_max_axle_nm: f64,
    /// Harvest allowed per lap (J)
    pub harvest_per_lap_j: f64,
    /// Deploy limited by road speed as the 2026 rules (C5.2.8)
    pub rules_2026: bool,
    /// RAC, BAL(anced, unused by the modes below), PSH (hotlap / overtake), CHR (harvest)
    pub race: ErsModeSpec,
    pub push: ErsModeSpec,
    pub charge: ErsModeSpec,
}

#[derive(Debug, Clone)]
pub struct DrivetrainSpec {
    pub gears: Vec<f64>,
    pub reverse: f64,
    pub final_drive: f64,
    pub upshift_s: f64,
    pub downshift_s: f64,
    pub auto_up_rpm: f64,
    pub auto_down_rpm: f64,
    pub efficiency: f64,
    pub clutch_max_nm: f64,
    pub auto_clutch_start_rpm: f64,
    pub auto_clutch_full_rpm: f64,
    pub launch_rpm: f64,
    pub launch_release_s: f64,
    pub diff_preload_nm: f64,
    pub diff_power_lock: f64,
    pub diff_coast_lock: f64,
    pub driven: Driven,
}

#[derive(Debug, Clone, Copy)]
pub struct BrakeSpec {
    /// Brake torque per wheel at full pedal, scaled by its axle's share (N·m)
    pub max_torque_nm: f64,
    pub front_bias: f64,
    /// Front-share shift at full pedal
    pub migration: f64,
    pub carbon: bool,
}

#[derive(Debug, Clone)]
pub struct CarSpec {
    pub id: &'static str,
    pub name: &'static str,
    pub short: &'static str,
    pub class: CarClass,
    pub year: u16,
    pub description: &'static str,
    /// With driver, no fuel (kg)
    pub mass_kg: f64,
    pub fuel_kg: f64,
    pub fuel_tank_kg: f64,
    pub wheelbase: f64,
    pub front_weight: f64,
    pub cg_height: f64,
    pub inertia_yaw: f64,
    pub inertia_pitch: f64,
    pub inertia_roll: f64,
    /// Road-wheel angle at full lock (rad)
    pub max_steer_rad: f64,
    pub steer_ratio: f64,
    pub max_wheel_speed_deg_s: f64,
    pub front: AxleSpec,
    pub rear: AxleSpec,
    pub tyre_sets: Vec<(Compound, TyreSpec, TyreSpec)>,
    pub wings: Vec<WingSpec>,
    /// Side force coefficient × area (m²)
    pub side_cya: f64,
    pub engine: EngineSpec,
    pub ers: Option<ErsSpec>,
    pub drivetrain: DrivetrainSpec,
    pub brakes: BrakeSpec,
    pub active_aero: ActiveAeroKind,
    /// Seconds the 2026 aero takes to go from Z to X mode, each way
    pub aero_transition_s: f64,
    /// Body length and width for contact and drawing (m)
    pub length: f64,
    pub width: f64,
    pub tc_default: u8,
    pub abs_default: u8,
    /// Default livery: body, accent, detail (0xRRGGBB)
    pub livery: [u32; 3],
}

impl CarSpec {
    pub fn compounds(&self) -> Vec<Compound> {
        self.tyre_sets.iter().map(|t| t.0).collect()
    }
    /// The front and rear tyres of a compound (the first set if the car has no such compound)
    pub fn tyres(&self, c: Compound) -> (TyreSpec, TyreSpec) {
        let set = self.tyre_sets.iter().find(|t| t.0 == c).unwrap_or(&self.tyre_sets[0]);
        (set.1.clone(), set.2.clone())
    }
    pub fn default_compound(&self) -> Compound {
        if self.tyre_sets.iter().any(|t| t.0 == Compound::Medium) {
            Compound::Medium
        } else {
            self.tyre_sets[0].0
        }
    }
    pub fn top_gear(&self) -> i32 {
        self.drivetrain.gears.len() as i32
    }
    pub fn a_m(&self) -> f64 {
        self.wheelbase * (1.0 - self.front_weight)
    }
    pub fn b_m(&self) -> f64 {
        self.wheelbase * self.front_weight
    }
    pub fn peak_power_kw(&self) -> f64 {
        let mut best: f64 = 0.0;
        let mut rpm = 1000.0;
        while rpm <= self.engine.max_rpm {
            let boost = self.engine.boost_curve.as_ref().map(|b| b.eval(rpm)).unwrap_or(0.0);
            best = best.max(self.engine.torque_curve.eval(rpm) * (1.0 + boost) * rpm * crate::math::RPM2RADS / 1000.0);
            rpm += 100.0;
        }
        best
    }
}

/// Kinematic roll-centre height (m above ground) of a double-wishbone axle from its hardpoints (front-view
/// instant-centre construction, `computeRollCentreHeight`). Hardpoints: upper front, upper rear, lower front, lower
/// rear on the chassis, then upper and lower on the upright, as [lateral, vertical, longitudinal] from the hub
pub fn roll_centre_height(hp: &[[f64; 3]; 6], track: f64, tyre_radius: f64) -> f64 {
    let avg = |a: [f64; 3], b: [f64; 3]| [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
    let upper_car = avg(hp[0], hp[1]);
    let lower_car = avg(hp[2], hp[3]);
    let upper_tyre = [hp[4][0], hp[4][1]];
    let lower_tyre = [hp[5][0], hp[5][1]];
    let su = (upper_car[1] - upper_tyre[1]) / (upper_car[0] - upper_tyre[0]);
    let sl = (lower_car[1] - lower_tyre[1]) / (lower_car[0] - lower_tyre[0]);
    if (su - sl).abs() < 1e-6 {
        return (tyre_radius + lower_tyre[1] + sl * (track * 0.5 - lower_tyre[0])).max(0.0);
    }
    let ic_u = (lower_tyre[1] - sl * lower_tyre[0] - upper_tyre[1] + su * upper_tyre[0]) / (su - sl);
    let ic_v = upper_tyre[1] + su * (ic_u - upper_tyre[0]);
    let slope = (ic_v + tyre_radius) / ic_u;
    let v = -tyre_radius + slope * (track * 0.5);
    (v + tyre_radius).max(0.0)
}

/// The 2026 rules' ERS-K deploy limit against road speed (`ersKDeployLimitW`, FIA 2026 C5.2.8)
pub fn ers_2026_deploy_limit_w(speed_kmh: f64, overtake: bool) -> f64 {
    let v = speed_kmh.max(0.0);
    let kw = if overtake {
        if v >= 355.0 {
            0.0
        } else {
            7100.0 - 20.0 * v
        }
    } else if v >= 345.0 {
        0.0
    } else if v >= 340.0 {
        6900.0 - 20.0 * v
    } else {
        1800.0 - 5.0 * v
    };
    (kw * 1000.0).clamp(0.0, 350_000.0)
}
