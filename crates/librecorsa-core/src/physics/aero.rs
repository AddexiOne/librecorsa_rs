//! Aerodynamics (`updateAero`): every element's lift and drag from its angle of attack and its own height above the
//! road, the 2026 Z/X-mode wings, floor stall near the plank, yaw sensitivity and the slipstream / dirty-air wake.

use super::setup::{AeroPackage, CarSetup};
use super::spec::{CarSpec, WingKind};
use crate::math::{clamp, smoothstep};

pub const AIR_DENSITY: f64 = 1.2;
/// Floor suction left with the plank on the road
const FLOOR_STALL_MIN_FACTOR: f64 = 0.62;
const FLOOR_STALL_DRAG_RISE: f64 = 0.15;

/// The wake of the car ahead acting on this car (1.0 in clean air)
#[derive(Debug, Clone, Copy)]
pub struct Wake {
    pub drag_mult: f64,
    pub front_mult: f64,
    pub rear_mult: f64,
}

impl Default for Wake {
    fn default() -> Self {
        Wake { drag_mult: 1.0, front_mult: 1.0, rear_mult: 1.0 }
    }
}

impl Wake {
    /// The wake `gap_m` behind a car, `offset_m` to its side (`computeAeroWake`): a tow that cuts drag up to 25 %
    /// close behind, and dirty air that costs front downforce more than rear, both fading with gap and offset
    pub fn behind(gap_m: f64, offset_m: f64) -> Wake {
        if !(0.5..=80.0).contains(&gap_m) {
            return Wake::default();
        }
        let lateral = (-(offset_m / 1.6).powi(2)).exp();
        let tow = 0.25 * (-gap_m / 28.0).exp() * lateral;
        let dirty = 0.32 * (-gap_m / 18.0).exp() * lateral;
        Wake { drag_mult: 1.0 - tow, front_mult: 1.0 - dirty, rear_mult: 1.0 - 0.45 * dirty }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct AeroInput {
    /// Squared airspeed along the car (m²/s²) and the air's yaw angle (rad)
    pub airspeed_sq: f64,
    pub beta: f64,
    /// Body heave (m, + up) and pitch (rad, + nose up)
    pub heave: f64,
    pub pitch: f64,
    pub roll: f64,
    /// Road height under the front and rear axles (m)
    pub road_front: f64,
    pub road_rear: f64,
    /// The lowest corner's ride height (m)
    pub plank: f64,
    /// X-mode / DRS flap state 0 … 1 (linear actuator position)
    pub x_blend: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct AeroState {
    pub down: f64,
    pub front: f64,
    pub rear: f64,
    pub drag: f64,
    /// Nose-up moment about the CG (N·m)
    pub pitch_moment: f64,
    /// Front share of downforce (%)
    pub cop_front_pct: f64,
    /// Mean floor ground-effect multiplier
    pub ground_effect: f64,
    pub floor_stall: f64,
    /// ½ρ·Cy·A for the side force (N per (m/s)²)
    pub side_coef: f64,
}

pub fn wing_angle_deg(kind: WingKind, base: f64, x_mode: f64, package: AeroPackage, trim: f64, x_ease: f64) -> f64 {
    let (f, r, flap) = package.offsets();
    let set = match kind {
        WingKind::Front => base + f + trim,
        WingKind::Rear => base + r,
        WingKind::Flap => base + flap,
        _ => base,
    };
    match kind {
        WingKind::Front | WingKind::Flap => set + (x_mode - base) * x_ease,
        _ => set,
    }
}

pub fn floor_stall_factor(plank_m: f64) -> f64 {
    FLOOR_STALL_MIN_FACTOR + (1.0 - FLOOR_STALL_MIN_FACTOR) * smoothstep(plank_m, 0.002, 0.012)
}

/// Lift and drag of every element, summed (`updateAero`)
pub fn compute(car: &CarSpec, setup: &CarSetup, inp: &AeroInput, wake: Wake) -> AeroState {
    let q = 0.5 * AIR_DENSITY * inp.airspeed_sq;
    let beta = inp.beta.abs();
    let a = car.a_m();
    let b = car.b_m();
    let l = car.wheelbase;
    let stall = floor_stall_factor(inp.plank);
    let stall_loss = (1.0 - stall) / (1.0 - FLOOR_STALL_MIN_FACTOR);
    let xb = clamp(inp.x_blend, 0.0, 1.0);
    let x_ease = xb * xb * (3.0 - 2.0 * xb);
    let roll_mult = 1.0 - 0.08 * (inp.roll.abs() / 0.02).min(1.0);
    let dh_f = setup.ride_front_mm / 1000.0;
    let dh_r = setup.ride_rear_mm / 1000.0;

    let (mut down, mut front, mut drag, mut pitch, mut floor_gh, mut floors) = (0.0, 0.0, 0.0, 0.0, 0.0, 0);
    for w in &car.wings {
        let angle = wing_angle_deg(w.kind, w.angle_deg, w.x_mode_angle_deg, setup.aero, setup.front_wing_trim_deg, x_ease);
        let is_floor = w.kind == WingKind::Floor;
        let (mut gh_cl, mut gh_cd) = (1.0, 1.0);
        if w.gh_cl.is_some() || w.gh_cd.is_some() {
            let frac = clamp((a - w.fwd) / l, -0.3, 1.3);
            let road = inp.road_front + (inp.road_rear - inp.road_front) * frac;
            let dh = dh_f + (dh_r - dh_f) * frac;
            let body = inp.heave + w.fwd * inp.pitch + dh;
            let h = (car.cg_height + w.up + body - road).max(0.0);
            if let Some(t) = &w.gh_cl {
                gh_cl = t.eval(h);
            }
            if let Some(t) = &w.gh_cd {
                gh_cd = t.eval(h);
            }
            if is_floor {
                floor_gh += gh_cl;
                floors += 1;
            }
        }
        let stall_cl = if is_floor { stall * roll_mult } else { 1.0 };
        let stall_cd = if is_floor { 1.0 + FLOOR_STALL_DRAG_RISE * stall_loss } else { 1.0 };
        let yaw = (1.0 + w.yaw_cl_gain * beta).max(0.0);
        let cl = w.aoa_cl.eval(angle) * w.cl_gain * gh_cl * stall_cl * yaw;
        let cd = w.aoa_cd.eval(angle) * w.cd_gain * gh_cd * stall_cd;
        let f_down = q * w.area * cl;
        let f_drag = q * w.area * cd;
        down += f_down;
        front += f_down * clamp((w.fwd + b) / l, -0.5, 1.5);
        drag += f_drag;
        pitch += -f_down * w.fwd + f_drag * w.up;
    }
    let rear = down - front;
    let front_w = front * wake.front_mult;
    let rear_w = rear * wake.rear_mult;
    let down_w = front_w + rear_w;
    AeroState {
        down: down_w,
        front: front_w,
        rear: rear_w,
        drag: drag * wake.drag_mult,
        pitch_moment: pitch * if down.abs() > 1.0 { down_w / down } else { 1.0 },
        cop_front_pct: if down_w > 1.0 { 100.0 * front_w / down_w } else { 50.0 },
        ground_effect: if floors > 0 { floor_gh / floors as f64 } else { 1.0 },
        floor_stall: stall,
        side_coef: 0.5 * AIR_DENSITY * car.side_cya,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::cars;

    #[test]
    fn lc26_downforce_and_x_mode() {
        let car = cars::lc26();
        let setup = CarSetup::baseline(&car);
        let v: f64 = 300.0 / 3.6;
        let base = AeroInput { airspeed_sq: v * v, plank: 0.04, ..Default::default() };
        let z = compute(&car, &setup, &base, Wake::default());
        let x = compute(&car, &setup, &AeroInput { x_blend: 1.0, ..base }, Wake::default());
        let q = 0.5 * AIR_DENSITY * v * v;
        let (cla, cda) = (z.down / q, z.drag / q);
        assert!(cla > 3.5 && cla < 6.0, "ClA {cla}");
        assert!(cda > 1.1 && cda < 2.0, "CdA {cda}");
        assert!(x.drag < 0.8 * z.drag, "X-mode drag {} vs {}", x.drag, z.drag);
        assert!(z.cop_front_pct > 30.0 && z.cop_front_pct < 55.0, "balance {}", z.cop_front_pct);
    }
}
