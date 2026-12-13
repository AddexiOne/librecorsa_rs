//! From the simulation's state to what the renderer draws.

use crate::car::{CarLook, Style};
use crate::{CarPose, WheelPose};
use glam::Vec3;
use librecorsa_core::physics::{CarClass, CarSpec, Compound, Vehicle};
use librecorsa_core::track::Track;

/// The sidewall band of each compound (soft red, medium yellow, hard white, inter green, wet blue)
pub fn compound_color(c: Compound) -> u32 {
    match c {
        Compound::Soft => 0xff2a3c,
        Compound::Medium => 0xffc21a,
        Compound::Hard => 0xf5f7fa,
        Compound::Intermediate => 0x00d066,
        Compound::Wet => 0x1e90ff,
    }
}

/// How a car of `spec` looks, in `livery` (body, accent, detail)
pub fn look(spec: &CarSpec, compound: Compound, livery: [u32; 3], number: u32) -> CarLook {
    let (front, rear) = spec.tyres(compound);
    CarLook {
        style: match spec.class {
            CarClass::OpenWheel => Style::OpenWheel,
            CarClass::Gt3 => Style::Gt,
            CarClass::Prototype => Style::Prototype,
            CarClass::Classic => Style::Classic,
            CarClass::Road => Style::Road,
        },
        length: spec.length as f32,
        width: spec.width as f32,
        wheelbase: spec.wheelbase as f32,
        front_weight: spec.front_weight as f32,
        livery,
        number,
        front_radius: front.radius as f32,
        rear_radius: rear.radius as f32,
        front_tyre_width: front.width as f32,
        rear_tyre_width: rear.width as f32,
        compound: compound_color(compound),
    }
}

/// The road's height under a point `lateral` m across at `s`, banking included
pub fn road_height(track: &Track, s: f64, lateral: f64) -> f32 {
    let p = track.point_at(s);
    let (i, _, _) = track.locate(s);
    let bank = track.samples[i].bank_rad;
    (p.height + lateral * bank.sin()) as f32
}

/// A vehicle's pose: `spin` holds each wheel's rolling angle (kept by the caller), `steer_input` the -1..1 input
pub fn pose(v: &Vehicle, track: &Track, look: CarLook, spin: [f32; 4], steer_input: f32) -> CarPose {
    let h = road_height(track, v.s, v.lateral);
    let max_rpm = v.spec.engine.limiter_rpm.max(1.0);
    let mut wheels = [WheelPose::default(); 4];
    for (k, w) in v.wheels.iter().enumerate() {
        wheels[k] = WheelPose { px: w.px as f32, py: w.py as f32, steer: w.steer as f32, spin: spin[k], lift: 0.0 };
    }
    CarPose {
        look,
        pos: Vec3::new(v.pos.x as f32, h, v.pos.y as f32),
        heading: v.heading as f32,
        pitch: v.pitch as f32,
        roll: v.roll as f32,
        wheels,
        steer_input,
        brake: v.brake_applied as f32,
        rpm_frac: (v.rpm() / max_rpm) as f32,
        gear: v.gear,
        speed_kmh: v.speed_kmh() as f32,
        flap_open: v.x_blend as f32,
    }
}
