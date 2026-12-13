//! The car (`F1Physics2026`): a 500 Hz outer step with four 2 kHz sub-steps.
//!
//! Each outer step reads the road under every wheel, runs the driver aids, the gearbox, the power unit and the ERS,
//! the brakes and the aero; each sub-step then advances the four tyres, the wheel spins through the clutch and the
//! limited-slip differential, the planar body (surge, sway, yaw) and the vertical model (heave, pitch and roll of the
//! sprung body on four unsprung hubs that ride on the tyre springs, with progressive springs, two-stage dampers, bump
//! rubbers, droop straps, anti-roll bars, the third/heave elements with packers, plank contact and roll-centre
//! jacking). After the sub-steps come the tyre and brake temperatures, wear, fuel and the barriers.
//!
//! Frames: world `Vec2` (x, y) with heading 0 along +x and positive headings turning right (clockwise on screen).
//! Body frame: x forward, y right, yaw rate clockwise-positive. Wheels 0 FL, 1 FR, 2 RL, 3 RR.

use super::aero::{self, AeroInput, AeroState, Wake};
use super::brakes::BrakeDisc;
use super::setup::{CarSetup, ErsMode};
use super::spec::{ers_2026_deploy_limit_w, ActiveAeroKind, CarSpec, Driven};
use super::tyre::{Tyre, TyreInput, TyreOutput};
use crate::math::{clamp, move_toward, smoothstep, wrap_angle, Vec2, DEG2RAD, G, KMH, RADS2RPM, RPM2RADS};
use crate::track::{Surface, Track};

/// Outer step (s)
pub const DT: f64 = 1.0 / 500.0;
pub const SUBSTEPS: usize = 4;
const DROOP_STRAP_RATE: f64 = 1.2e6;
const BUMP_RUBBER_QUAD: f64 = 6e7;
const PLANK_RATE: f64 = 2.5e6;
const PLANK_FRICTION: f64 = 0.35;
const CLUTCH_STIFFNESS: f64 = 40.0;
const CLUTCH_LOCK_SLIP: f64 = 8.0;
const COAST_HARVEST_THRESHOLD: f64 = 0.02;

/// What the driver (or the AI) does this step
#[derive(Debug, Clone, Copy, Default)]
pub struct Inputs {
    pub throttle: f64,
    pub brake: f64,
    /// −1 full left … +1 full right
    pub steer: f64,
    /// Clutch pedal, 1 = pressed (disengaged)
    pub clutch: f64,
    /// Edge-triggered requests: true on the step the paddle is pulled
    pub shift_up: bool,
    pub shift_down: bool,
    /// Overtake Mode (2026) / DRS when the race allows it
    pub overtake: bool,
    pub pit_limiter: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Assists {
    pub auto_shift: bool,
    pub auto_clutch: bool,
}

impl Default for Assists {
    fn default() -> Self {
        Assists { auto_shift: true, auto_clutch: true }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Environment {
    pub ambient_c: f64,
    pub track_c: f64,
    /// Standing water on the racing surface (mm)
    pub water_mm: f64,
    /// Wind over the ground, world frame (m/s)
    pub wind: Vec2,
}

impl Default for Environment {
    fn default() -> Self {
        Environment { ambient_c: 24.0, track_c: 34.0, water_mm: 0.0, wind: Vec2::ZERO }
    }
}

impl Environment {
    pub fn wetness(&self) -> f64 {
        clamp(self.water_mm / 2.0, 0.0, 1.0)
    }
}

#[derive(Debug, Clone)]
pub struct Wheel {
    pub tyre: Tyre,
    pub disc: BrakeDisc,
    /// Position from the CG (m): forward, right
    pub px: f64,
    pub py: f64,
    pub front: bool,
    pub left: bool,
    pub omega: f64,
    pub steer: f64,
    pub fz: f64,
    pub out: TyreOutput,
    pub radius: f64,
    pub camber: f64,
    pub surface: Surface,
    pub surface_grip: f64,
    road: f64,
    road_prev: f64,
    /// Hub height from rest (m, + up) and its velocity
    hub_z: f64,
    hub_v: f64,
    /// Suspension compression from rest (m, + bump) and its velocity
    pub compression: f64,
    compression_v: f64,
    pub ride_height: f64,
    pub brake_torque: f64,
    pub abs_factor: f64,
    slip_power_acc: f64,
    static_spring: f64,
    static_tyre: f64,
    pub locked: bool,
}

#[derive(Debug, Clone)]
pub struct Vehicle {
    pub spec: CarSpec,
    pub setup: CarSetup,
    pub assists: Assists,
    pub env: Environment,
    pub substeps: usize,

    pub pos: Vec2,
    pub heading: f64,
    pub vx: f64,
    pub vy: f64,
    pub yaw_rate: f64,
    /// Body-frame acceleration (m/s²), smoothed for the HUD and the G-meter
    pub ax: f64,
    pub ay: f64,
    pub wheels: [Wheel; 4],

    pub heave: f64,
    heave_v: f64,
    pub pitch: f64,
    pitch_v: f64,
    pub roll: f64,
    roll_v: f64,

    // Power unit and gearbox
    pub gear: i32,
    pub shift_timer: f64,
    pending_gear: Option<i32>,
    auto_cooldown: f64,
    pub engine_omega: f64,
    pub boost: f64,
    pub clutch_locked: bool,
    clutch_capacity: f64,
    launch_timer: f64,
    pub limiter_cut: bool,
    pub engine_torque: f64,
    pub shift_refused: f64,

    // ERS
    pub ers_mode: ErsMode,
    pub ers_soc_j: f64,
    pub ers_power_w: f64,
    pub harvested_lap_j: f64,
    pub deployed_lap_j: f64,
    ers_torque: f64,
    pub overtake_active: bool,

    pub fuel_kg: f64,
    pub tc_cut: f64,
    pub tc_active: bool,
    pub abs_active: bool,
    pub steer_angle: f64,
    pub throttle_applied: f64,
    pub brake_applied: f64,
    pub x_blend: f64,
    pub aero: AeroState,
    pub wake: Wake,
    pub bottoming: f64,

    // Track relation
    pub s: f64,
    pub lateral: f64,
    pub track_heading: f64,
    grade: f64,
    pub wheels_off: u8,
    pub wall_impact: f64,
    pub damage: f64,
    pub odometer: f64,
    pub time: f64,

    /// Test ground: every wheel on clean road, no barriers (skidpad and straight-line tests)
    pub open_ground: bool,
    inputs: Inputs,
    prev_steer_target: f64,
}

fn total_ratio(spec: &CarSpec, gear: i32) -> f64 {
    let d = &spec.drivetrain;
    match gear {
        g if g >= 1 => d.gears[(g as usize - 1).min(d.gears.len() - 1)] * d.final_drive,
        -1 => d.reverse * d.final_drive,
        _ => 0.0,
    }
}

impl Vehicle {
    pub fn new(spec: CarSpec, mut setup: CarSetup, assists: Assists, env: Environment) -> Self {
        setup.clamp_to(&spec);
        let (front_tyre, rear_tyre) = spec.tyres(setup.compound);
        let mut wheels: Vec<Wheel> = Vec::with_capacity(4);
        let a = spec.a_m();
        let b = spec.b_m();
        let blanket_c = if spec.id == "road" { env.ambient_c } else { 70.0 };
        for i in 0..4 {
            let front = i < 2;
            let left = i % 2 == 0;
            let axle = if front { &spec.front } else { &spec.rear };
            let ts = if front { front_tyre.clone() } else { rear_tyre.clone() };
            let mut tyre = Tyre::new(ts, setup.compound, blanket_c);
            tyre.set_cold_pressure(tyre.cold_psi + setup.pressure_delta_psi);
            let radius = tyre.spec.radius;
            wheels.push(Wheel {
                tyre,
                disc: BrakeDisc::new(spec.brakes.carbon, env.ambient_c),
                px: if front { a } else { -b },
                py: if left { -0.5 * axle.track } else { 0.5 * axle.track },
                front,
                left,
                omega: 0.0,
                steer: 0.0,
                fz: 0.0,
                out: TyreOutput::default(),
                radius,
                camber: 0.0,
                surface: Surface::Road,
                surface_grip: 1.0,
                road: 0.0,
                road_prev: 0.0,
                hub_z: 0.0,
                hub_v: 0.0,
                compression: 0.0,
                compression_v: 0.0,
                ride_height: axle.static_ride_height,
                brake_torque: 0.0,
                abs_factor: 1.0,
                slip_power_acc: 0.0,
                static_spring: 0.0,
                static_tyre: 0.0,
                locked: false,
            });
        }
        let wheels: [Wheel; 4] = wheels.try_into().unwrap_or_else(|_| unreachable!());
        let soc = spec.ers.as_ref().map(|e| e.battery_j * 0.5).unwrap_or(0.0);
        let mut v = Vehicle {
            fuel_kg: setup.fuel_kg,
            ers_mode: setup.ers_mode,
            engine_omega: spec.engine.idle_rpm * RPM2RADS,
            spec,
            setup,
            assists,
            env,
            substeps: SUBSTEPS,
            pos: Vec2::ZERO,
            heading: 0.0,
            vx: 0.0,
            vy: 0.0,
            yaw_rate: 0.0,
            ax: 0.0,
            ay: 0.0,
            wheels,
            heave: 0.0,
            heave_v: 0.0,
            pitch: 0.0,
            pitch_v: 0.0,
            roll: 0.0,
            roll_v: 0.0,
            gear: 1,
            shift_timer: 0.0,
            pending_gear: None,
            auto_cooldown: 0.0,
            boost: 0.0,
            clutch_locked: false,
            clutch_capacity: 0.0,
            launch_timer: 0.0,
            limiter_cut: false,
            engine_torque: 0.0,
            shift_refused: 0.0,
            ers_soc_j: soc,
            ers_power_w: 0.0,
            harvested_lap_j: 0.0,
            deployed_lap_j: 0.0,
            ers_torque: 0.0,
            overtake_active: false,
            tc_cut: 0.0,
            tc_active: false,
            abs_active: false,
            steer_angle: 0.0,
            throttle_applied: 0.0,
            brake_applied: 0.0,
            x_blend: 0.0,
            aero: AeroState::default(),
            wake: Wake::default(),
            bottoming: 0.0,
            s: 0.0,
            lateral: 0.0,
            track_heading: 0.0,
            grade: 0.0,
            wheels_off: 0,
            wall_impact: 0.0,
            damage: 0.0,
            odometer: 0.0,
            time: 0.0,
            open_ground: false,
            inputs: Inputs::default(),
            prev_steer_target: 0.0,
        };
        v.settle_static();
        v
    }

    pub fn mass(&self) -> f64 {
        self.spec.mass_kg + self.fuel_kg
    }

    fn unsprung_total(&self) -> f64 {
        2.0 * (self.spec.front.unsprung_kg + self.spec.rear.unsprung_kg)
    }

    fn static_corner_load(&self, front: bool) -> f64 {
        0.5 * self.mass() * G * if front { self.spec.front_weight } else { 1.0 - self.spec.front_weight }
    }

    /// Static spring and tyre loads for the current mass; the body and hubs at rest
    fn settle_static(&mut self) {
        let (lf, lr) = (self.static_corner_load(true), self.static_corner_load(false));
        let (uf, ur) = (self.spec.front.unsprung_kg, self.spec.rear.unsprung_kg);
        for w in self.wheels.iter_mut() {
            let (load, mu) = if w.front { (lf, uf) } else { (lr, ur) };
            w.static_tyre = load;
            w.static_spring = load - mu * G;
            w.fz = load;
        }
    }

    /// Puts the car at rest on the track
    pub fn place(&mut self, track: &Track, s: f64, lateral: f64) {
        let p = track.point_at(s);
        self.pos = p.at_lateral(lateral);
        self.heading = p.heading();
        self.s = p.s;
        self.lateral = lateral;
        self.vx = 0.0;
        self.vy = 0.0;
        self.yaw_rate = 0.0;
        for w in self.wheels.iter_mut() {
            w.omega = 0.0;
            w.hub_z = 0.0;
            w.hub_v = 0.0;
        }
        self.heave = 0.0;
        self.pitch = 0.0;
        self.roll = 0.0;
        self.heave_v = 0.0;
        self.pitch_v = 0.0;
        self.roll_v = 0.0;
        self.gear = 1;
        self.engine_omega = self.spec.engine.idle_rpm * RPM2RADS;
        self.clutch_locked = false;
        self.launch_timer = 0.0;
    }

    /// Puts a stuck car back on the racing line a little behind where it left the road, at walking pace
    pub fn reset_to_track(&mut self, track: &Track, s: f64) {
        let back = s - 20.0;
        let lateral = track.point_at(back).racing_line;
        let gear = self.gear.max(1);
        self.place(track, back, lateral);
        self.gear = gear.min(2);
        self.vx = 8.0;
        for w in self.wheels.iter_mut() {
            w.omega = self.vx / w.radius;
        }
    }

    pub fn speed(&self) -> f64 {
        self.vx.hypot(self.vy)
    }
    pub fn speed_kmh(&self) -> f64 {
        self.vx * KMH
    }
    pub fn rpm(&self) -> f64 {
        self.engine_omega * RADS2RPM
    }
    pub fn forward(&self) -> Vec2 {
        Vec2::from_angle(self.heading)
    }
    pub fn velocity(&self) -> Vec2 {
        let f = self.forward();
        f * self.vx + f.right() * self.vy
    }
    pub fn ers_soc(&self) -> f64 {
        match &self.spec.ers {
            Some(e) => self.ers_soc_j / e.battery_j,
            None => 0.0,
        }
    }
    pub fn ratio(&self) -> f64 {
        total_ratio(&self.spec, self.gear)
    }
    /// Shift-light fraction 0 … 1 over the last 12 % below the shift point
    pub fn shift_light(&self) -> f64 {
        let up = self.spec.drivetrain.auto_up_rpm;
        smoothstep(self.rpm(), up * 0.88, up)
    }
    pub fn driven_axle(&self) -> usize {
        match self.spec.drivetrain.driven {
            Driven::Front => 0,
            Driven::Rear => 1,
        }
    }
    /// Body slip angle (rad)
    pub fn slip_angle(&self) -> f64 {
        if self.vx.abs() < 1.0 {
            0.0
        } else {
            self.vy.atan2(self.vx.abs())
        }
    }

    /// Body positions of the four corners of the car's footprint, for contact and drawing
    pub fn corners(&self) -> [Vec2; 4] {
        let f = self.forward();
        let r = f.right();
        let hl = 0.5 * self.spec.length;
        let hw = 0.5 * self.spec.width;
        let c = self.pos;
        [c + f * hl - r * hw, c + f * hl + r * hw, c - f * hl + r * hw, c - f * hl - r * hw]
    }

    /// Wheel position in the world
    pub fn wheel_pos(&self, i: usize) -> Vec2 {
        let f = self.forward();
        self.pos + f * self.wheels[i].px + f.right() * self.wheels[i].py
    }

    /// Starts a new lap of the ERS bookkeeping
    pub fn new_lap(&mut self) {
        self.harvested_lap_j = 0.0;
        self.deployed_lap_j = 0.0;
    }

    /// Fresh tyres and fuel at a pit stop
    pub fn service(&mut self, compound: super::tyre::Compound, fuel_kg: f64) {
        self.setup.compound = compound;
        self.setup.clamp_to(&self.spec);
        let (front, rear) = self.spec.tyres(self.setup.compound);
        for w in self.wheels.iter_mut() {
            let spec = if w.front { front.clone() } else { rear.clone() };
            let mut t = Tyre::new(spec, self.setup.compound, 70.0);
            t.set_cold_pressure(t.cold_psi + self.setup.pressure_delta_psi);
            w.tyre = t;
        }
        self.fuel_kg = clamp(fuel_kg.max(self.fuel_kg), 0.0, self.spec.fuel_tank_kg);
        self.settle_static();
    }

    // -------------------------------------------------------------------------------------------------------------
    // Outer step
    // -------------------------------------------------------------------------------------------------------------

    pub fn step(&mut self, inputs: &Inputs, track: &Track) {
        let dt = DT;
        self.time += dt;
        self.inputs = *inputs;
        self.sample_road(track);
        self.update_steering(inputs.steer, dt);
        self.update_aids(dt);
        self.update_gearbox(inputs, dt);

        let speed = self.speed();
        let mut throttle = clamp(inputs.throttle, 0.0, 1.0);
        if inputs.pit_limiter {
            let limit = track.pit.as_ref().map(|p| p.limit_kmh).unwrap_or(80.0) / KMH;
            throttle = throttle.min(clamp((limit - self.vx) / 1.5, 0.0, 1.0));
        }
        if self.fuel_kg <= 0.0 {
            throttle = 0.0;
        }
        throttle *= 1.0 - self.tc_cut;
        self.throttle_applied = throttle;
        let brake = clamp(inputs.brake, 0.0, 1.0);
        self.brake_applied = brake;

        self.update_power_unit(throttle, brake, dt);
        self.update_brakes(brake);
        self.update_active_aero(track, throttle, brake, dt);
        self.update_aero();

        let h = dt / self.substeps as f64;
        let mut ax_acc = 0.0;
        let mut ay_acc = 0.0;
        for w in self.wheels.iter_mut() {
            w.slip_power_acc = 0.0;
        }
        for k in 0..self.substeps {
            let frac = (k as f64 + 1.0) / self.substeps as f64;
            let (ax, ay) = self.sub_step(h, frac);
            ax_acc += ax;
            ay_acc += ay;
        }
        let n = self.substeps as f64;
        let a_alpha = 1.0 - (-dt * 25.0).exp();
        self.ax += (ax_acc / n - self.ax) * a_alpha;
        self.ay += (ay_acc / n - self.ay) * a_alpha;

        self.update_thermal(dt);
        self.fuel_kg = (self.fuel_kg - self.spec.engine.fuel_flow_kg_s * throttle * (self.rpm() / self.spec.engine.limiter_rpm).min(1.0) * dt).max(0.0);
        self.odometer += speed * dt;
        if !self.open_ground {
            self.collide_walls(track);
        }
        self.shift_refused = (self.shift_refused - dt).max(0.0);
        self.wall_impact = (self.wall_impact - dt * 4.0).max(0.0);
    }

    /// Track position, the surface and road height under each wheel
    fn sample_road(&mut self, track: &Track) {
        let proj = track.project(self.pos, Some(self.s));
        self.s = proj.s;
        self.lateral = proj.lateral;
        let tp = track.point_at(proj.s);
        self.track_heading = tp.heading();
        let ahead = track.point_at(proj.s + 4.0);
        let behind = track.point_at(proj.s - 4.0);
        let slope = (ahead.height - behind.height) / 8.0;
        self.grade = slope * (self.heading - self.track_heading).cos();
        let f = self.forward();
        let r = f.right();
        let mut off = 0u8;
        for w in self.wheels.iter_mut() {
            let d = f * w.px + r * w.py;
            let s_w = proj.s + d.dot(tp.tangent);
            let lat = proj.lateral + d.dot(tp.right);
            let surf = if self.open_ground { Surface::Road } else { track.surface_at(s_w, lat) };
            w.surface = surf;
            w.surface_grip = surf.grip(&track.surfaces) * tp.grip;
            // Road profile: kerb ripples, rough grass and gravel
            let bump = match surf {
                Surface::Kerb => 0.014 * (0.5 + 0.5 * (s_w * std::f64::consts::TAU / 1.8).sin()),
                Surface::Grass => 0.006 * (s_w * 3.1).sin() * (lat * 2.3).cos(),
                Surface::Gravel => 0.009 * (s_w * 5.7).sin() * (lat * 4.1).sin() - 0.02,
                _ => 0.0,
            };
            w.road_prev = w.road;
            w.road = bump;
            if surf.is_off_track() {
                off += 1;
            }
        }
        self.wheels_off = off;
    }

    fn update_steering(&mut self, steer: f64, dt: f64) {
        let target = clamp(steer, -1.0, 1.0) * self.spec.max_steer_rad;
        self.prev_steer_target = target;
        let rate = self.spec.max_wheel_speed_deg_s / self.spec.steer_ratio * DEG2RAD;
        self.steer_angle = move_toward(self.steer_angle, target, rate * dt);
        // Ackermann (the inside wheel turns more) and static toe-in
        let d = self.steer_angle;
        let ack = 0.09 * d.abs() / self.spec.max_steer_rad.max(1e-3);
        for w in self.wheels.iter_mut() {
            let axle = if w.front { &self.spec.front } else { &self.spec.rear };
            let toe = axle.static_toe_deg * DEG2RAD * if w.left { 1.0 } else { -1.0 };
            let inside = (d > 0.0) != w.left;
            w.steer = toe + if w.front { d * if inside { 1.0 + ack } else { 1.0 - ack } } else { 0.0 };
        }
    }

    /// Traction control (throttle cut from the driven wheels' slip) and ABS (per-wheel release), 12 levels each
    fn update_aids(&mut self, dt: f64) {
        let tc = self.setup.tc;
        let driven = self.driven_axle();
        let mut cut_target = 0.0;
        if tc > 0 {
            let base = 1.28 - tc as f64 * 0.045;
            for w in self.wheels.iter().filter(|w| (w.front as usize) == 1 - driven) {
                let ns = w.out.slip_ratio / w.tyre.spec.peak_slip_ratio;
                let lat = (w.out.slip_angle.abs() / w.tyre.tan_peak_angle.atan()).min(1.5);
                let target = base * (1.0 - 0.25 * lat.min(1.0));
                if self.vx > 1.0 {
                    cut_target = f64::max(cut_target, clamp((ns - target) / 0.45, 0.0, 1.0));
                }
            }
        }
        let rate = if cut_target > self.tc_cut { 130.0 } else { 12.0 };
        self.tc_cut += (cut_target - self.tc_cut) * (1.0 - (-rate * dt).exp());
        self.tc_active = self.tc_cut > 0.05;

        let abs = self.setup.abs;
        let mut any = false;
        let mut front_min: f64 = 1.0;
        for i in 0..4 {
            let w = &mut self.wheels[i];
            let mut target = 1.0;
            if abs > 0 && self.vx > 2.0 {
                let ns = -w.out.slip_ratio / w.tyre.spec.peak_slip_ratio;
                let lim = 1.32 - abs as f64 * 0.044;
                target = clamp(1.0 - (ns - lim) / 0.35, 0.15, 1.0);
            }
            let rate = if target < w.abs_factor { 150.0 } else { 18.0 };
            w.abs_factor += (target - w.abs_factor) * (1.0 - (-rate * dt).exp());
            if w.abs_factor < 0.95 {
                any = true;
            }
            if i < 2 {
                front_min = front_min.min(w.abs_factor);
            }
        }
        // Electronic brake-force distribution: the rears never keep more than the fronts
        if abs > 0 {
            for w in self.wheels[2..].iter_mut() {
                w.abs_factor = w.abs_factor.min(front_min.max(0.3));
            }
        }
        self.abs_active = any;
    }

    fn update_gearbox(&mut self, inp: &Inputs, dt: f64) {
        let top = self.spec.top_gear();
        self.auto_cooldown = (self.auto_cooldown - dt).max(0.0);
        if self.shift_timer > 0.0 {
            self.shift_timer -= dt;
            if self.shift_timer <= 0.0 {
                if let Some(g) = self.pending_gear.take() {
                    self.gear = g;
                    // Seamless shift with throttle blip / ignition cut: the engine meets the new gear's speed
                    let r = total_ratio(&self.spec, g);
                    if r != 0.0 && self.vx.abs() > 3.0 {
                        let target = (self.driven_wheel_omega() * r).abs();
                        let idle = self.spec.engine.idle_rpm * RPM2RADS;
                        if target > idle {
                            self.engine_omega = target.min(self.spec.engine.max_rpm * RPM2RADS);
                            self.clutch_locked = true;
                        }
                    }
                }
            }
            return;
        }
        let max_rpm = self.spec.engine.max_rpm;
        let wheel_omega = self.driven_wheel_omega();
        let mut request: Option<i32> = None;
        if inp.shift_up {
            request = Some(match self.gear {
                -1 => 0,
                0 => 1,
                g => (g + 1).min(top),
            });
        } else if inp.shift_down {
            request = Some(match self.gear {
                1 if self.vx.abs() < 1.5 => {
                    if self.assists.auto_shift {
                        -1
                    } else {
                        0
                    }
                }
                1 => 1,
                0 if self.vx.abs() < 1.5 => -1,
                0 => 0,
                -1 => -1,
                g => g - 1,
            });
        } else if self.assists.auto_shift && self.gear >= 1 && self.auto_cooldown <= 0.0 {
            let rpm = self.rpm();
            let d = &self.spec.drivetrain;
            if rpm > d.auto_up_rpm && self.gear < top && self.clutch_locked {
                request = Some(self.gear + 1);
            } else if self.gear > 1 && rpm < d.auto_down_rpm {
                let next_rpm = wheel_omega * total_ratio(&self.spec, self.gear - 1) * RADS2RPM;
                if next_rpm < d.auto_up_rpm - 600.0 {
                    request = Some(self.gear - 1);
                }
            }
        }
        if let Some(g) = request {
            if g == self.gear {
                return;
            }
            // Over-rev protection on downshifts
            if g >= 1 && g < self.gear && wheel_omega * total_ratio(&self.spec, g) * RADS2RPM > max_rpm {
                self.shift_refused = 0.4;
                return;
            }
            let up = g > self.gear;
            self.pending_gear = Some(g);
            self.shift_timer = if up { self.spec.drivetrain.upshift_s } else { self.spec.drivetrain.downshift_s };
            self.auto_cooldown = 0.12 + self.shift_timer;
            self.clutch_locked = false;
        }
    }

    fn driven_wheel_omega(&self) -> f64 {
        let i = self.driven_axle() * 2;
        0.5 * (self.wheels[i].omega + self.wheels[i + 1].omega)
    }

    /// Engine torque with the turbo, the limiter, idle control, the auto-clutch and the ERS
    fn update_power_unit(&mut self, throttle: f64, brake: f64, dt: f64) {
        let eng = &self.spec.engine;
        let rpm = self.rpm();
        // Limiter with 150 rpm of hysteresis
        if rpm > eng.limiter_rpm {
            self.limiter_cut = true;
        } else if rpm < eng.limiter_rpm - 150.0 {
            self.limiter_cut = false;
        }
        let mut thr = if self.limiter_cut || rpm > eng.max_rpm { 0.0 } else { throttle };
        // Idle control
        let idle_err = (eng.idle_rpm - rpm) / 400.0;
        if idle_err > 0.0 {
            thr = thr.max(clamp(idle_err, 0.0, 1.0) * 0.35);
        }
        if let Some(bc) = &eng.boost_curve {
            let target = bc.eval(rpm) * thr;
            let tau = if target > self.boost { eng.spool_tau_s } else { eng.decay_tau_s };
            self.boost += (target - self.boost) * (1.0 - (-dt / tau).exp());
        }
        let full = eng.torque_curve.eval(rpm) * (1.0 + self.boost);
        let coast = -eng.coast_curve.eval(rpm);
        let mut te = coast + (full - coast) * thr;
        if self.shift_timer > 0.0 && self.pending_gear.map(|g| g > self.gear).unwrap_or(false) {
            // Ignition cut through the upshift
            te = te.min(0.0);
        }

        // ERS
        self.ers_torque = 0.0;
        self.ers_power_w = 0.0;
        self.overtake_active = false;
        let ratio = self.ratio();
        if let Some(ers) = &self.spec.ers {
            let kmh = self.vx * KMH;
            let omega = self.engine_omega.max(100.0);
            let soc = self.ers_soc_j / ers.battery_j;
            let mode = match self.ers_mode {
                ErsMode::Race => Some(&ers.race),
                ErsMode::Push => Some(&ers.push),
                ErsMode::Charge => Some(&ers.charge),
                ErsMode::Off => None,
            };
            let overtake = self.inputs.overtake && self.ers_mode != ErsMode::Off;
            let in_gear = self.gear >= 1 && self.clutch_locked;
            if in_gear && brake < 0.05 && thr > 0.02 && self.ers_soc_j > 0.0 {
                let frac = if overtake {
                    ers.push.throttle.eval(thr) * ers.push.gear.eval(self.gear as f64)
                } else if let Some(m) = mode {
                    m.throttle.eval(thr) * m.speed.eval(kmh) * m.gear.eval(self.gear as f64) * m.soc.eval(soc)
                } else {
                    0.0
                };
                let cap = if ers.rules_2026 { ers.max_power_w.min(ers_2026_deploy_limit_w(kmh, overtake)) } else { ers.max_power_w };
                let t = (ers.kinetic_torque.eval(self.rpm()) * frac).min(cap / omega);
                if t > 0.0 {
                    self.ers_torque = t;
                    self.ers_power_w = t * omega;
                    self.overtake_active = overtake;
                }
            } else if in_gear && self.vx > 4.0 && self.harvested_lap_j < ers.harvest_per_lap_j && self.ers_soc_j < ers.battery_j {
                let frac = if brake > 0.02 {
                    (brake / 0.4).min(1.0)
                } else if thr < COAST_HARVEST_THRESHOLD {
                    mode.map(|m| m.coast_harvest).unwrap_or(0.0)
                } else {
                    0.0
                };
                if frac > 0.0 {
                    let mut t = (ers.kinetic_torque.eval(self.rpm()) * frac).min(ers.max_power_w / omega);
                    if brake <= 0.02 && ratio.abs() > 0.0 {
                        t = t.min(ers.coast_harvest_max_axle_nm / ratio.abs());
                    } else if ratio.abs() > 0.0 {
                        // Brake-by-wire: the harvest is part of the rear brake torque the pedal asks for, never more
                        let bk = &self.spec.brakes;
                        let rear_share = 1.0 - clamp(self.setup.brake_bias + bk.migration * brake - bk.migration * 0.5, 0.3, 0.85);
                        let abs = 0.5 * (self.wheels[2].abs_factor + self.wheels[3].abs_factor);
                        let rear_demand = 2.0 * brake * bk.max_torque_nm * self.setup.brake_pressure * rear_share * abs;
                        t = t.min(rear_demand / ratio.abs());
                    }
                    self.ers_torque = -t;
                    self.ers_power_w = -t * omega;
                }
            }
            // Store
            let p = self.ers_power_w;
            if p > 0.0 {
                self.ers_soc_j = (self.ers_soc_j - p / 0.97 * dt).max(0.0);
                self.deployed_lap_j += p * dt;
            } else if p < 0.0 {
                let e = -p * ers.harvest_efficiency * 0.97 * dt;
                self.ers_soc_j = (self.ers_soc_j + e).min(ers.battery_j);
                self.harvested_lap_j += -p * dt;
            }
        }
        self.engine_torque = te;

        // Clutch capacity: the pedal, the auto-clutch launch window and the shift interruption
        let d = &self.spec.drivetrain;
        let pedal = 1.0 - clamp(self.inputs.clutch, 0.0, 1.0);
        let mut cap = d.clutch_max_nm * pedal;
        if self.gear == 0 || self.shift_timer > 0.0 {
            cap = 0.0;
        } else if self.assists.auto_clutch || self.inputs.clutch < 0.05 {
            // Engine speed the car's road speed would give through the clutch
            let r_driven = self.wheels[self.driven_axle() * 2].radius;
            let ground_rpm = (self.vx / r_driven * ratio).abs() * RADS2RPM;
            if ground_rpm < d.auto_clutch_full_rpm {
                if self.inputs.throttle > 0.3 && self.gear.abs() == 1 {
                    // Launch: the clutch slips to hold the engine near the launch speed, then releases over launch_release_s
                    self.launch_timer += dt;
                    let hold = d.launch_rpm.min(eng.limiter_rpm - 300.0);
                    let need = (full * (1.0 + 2.5 * (rpm - hold) / hold)).max(0.0);
                    let release = clamp(self.launch_timer / d.launch_release_s, 0.0, 1.0);
                    let anti_stall = smoothstep(rpm, eng.idle_rpm * 0.9, d.auto_clutch_start_rpm);
                    // The release waits for the engine to recover toward the launch speed
                    let release = release * release * smoothstep(rpm, d.auto_clutch_start_rpm, hold);
                    // Launch control works the clutch with the traction control
                    cap = cap.min((need + (d.clutch_max_nm - need).max(0.0) * release) * anti_stall * (1.0 - self.tc_cut));
                } else {
                    self.launch_timer = 0.0;
                    let engage = smoothstep(rpm, d.auto_clutch_start_rpm, d.auto_clutch_full_rpm);
                    cap = cap.min(d.clutch_max_nm * engage);
                }
                // Anti-stall
                if rpm < eng.idle_rpm * 0.9 && self.clutch_locked {
                    self.clutch_locked = false;
                }
            } else {
                self.launch_timer = 0.0;
            }
        }
        self.clutch_capacity = cap;
        if self.clutch_locked && (cap < 1.0 || (te + self.ers_torque).abs() > cap * 1.05) {
            self.clutch_locked = false;
        }
    }

    fn update_brakes(&mut self, pedal: f64) {
        let bk = &self.spec.brakes;
        let bias = clamp(self.setup.brake_bias + bk.migration * pedal - bk.migration * 0.5, 0.3, 0.85);
        let demand = pedal * bk.max_torque_nm * self.setup.brake_pressure;
        // Brake-by-wire: the MGU-K's harvest torque replaces rear hydraulic torque
        let ers_axle = if self.ers_torque < 0.0 { -self.ers_torque * self.ratio().abs() } else { 0.0 };
        let driven = self.driven_axle();
        for (i, w) in self.wheels.iter_mut().enumerate() {
            let share = if w.front { bias } else { 1.0 - bias };
            let mut t = demand * share * w.abs_factor * w.disc.mu_factor();
            if (i / 2) == driven && pedal > 0.0 {
                t = (t - 0.5 * ers_axle * w.abs_factor).max(0.0);
            }
            w.brake_torque = t;
        }
    }

    /// 2026 X-mode: both wings flatten on the designated straights at full throttle, back to Z-mode on the brakes
    fn update_active_aero(&mut self, track: &Track, throttle: f64, brake: f64, dt: f64) {
        let tr = self.spec.aero_transition_s.max(0.05);
        let open = match self.spec.active_aero {
            ActiveAeroKind::None => false,
            ActiveAeroKind::XMode => track.is_drs(self.s) && throttle > 0.9 && brake < 0.02 && self.vx > 20.0,
            ActiveAeroKind::Drs => track.is_drs(self.s) && self.inputs.overtake && brake < 0.02,
        };
        if open {
            self.x_blend = (self.x_blend + dt / tr).min(1.0);
        } else {
            let rate = if brake > 0.02 { 2.0 } else { 1.0 };
            self.x_blend = (self.x_blend - rate * dt / tr).max(0.0);
        }
    }

    fn update_aero(&mut self) {
        let f = self.forward();
        let wind_body = Vec2::new(self.env.wind.dot(f), self.env.wind.dot(f.right()));
        let ux = self.vx - wind_body.x;
        let uy = self.vy - wind_body.y;
        let plank = self.wheels.iter().map(|w| w.ride_height).fold(f64::INFINITY, f64::min);
        let inp = AeroInput {
            airspeed_sq: ux * ux + uy * uy,
            beta: if ux.abs() > 1.0 { uy.atan2(ux.abs()) } else { 0.0 },
            heave: self.heave,
            pitch: self.pitch,
            roll: self.roll,
            road_front: 0.5 * (self.wheels[0].road + self.wheels[1].road),
            road_rear: 0.5 * (self.wheels[2].road + self.wheels[3].road),
            plank,
            x_blend: self.x_blend,
        };
        self.aero = aero::compute(&self.spec, &self.setup, &inp, self.wake);
    }

    // -------------------------------------------------------------------------------------------------------------
    // Sub-step
    // -------------------------------------------------------------------------------------------------------------

    fn sub_step(&mut self, h: f64, road_frac: f64) -> (f64, f64) {
        let m = self.mass();
        let r = self.yaw_rate;
        let mut sum_fx = 0.0;
        let mut sum_fy = 0.0;
        let mut sum_mz = 0.0;
        let mut fy_axle = [0.0f64; 2];
        let mut fx_wheel = [0.0f64; 4];
        let mut surface_drag = 0.0;
        let water = self.env.water_mm;

        // ---- Tyre forces ----
        for (i, w) in self.wheels.iter_mut().enumerate() {
            let axle = if w.front { &self.spec.front } else { &self.spec.rear };
            let vbx = self.vx - r * w.py;
            let vby = self.vy + r * w.px;
            let (sn, cs) = w.steer.sin_cos();
            let vxw = vbx * cs + vby * sn;
            let vyw = -vbx * sn + vby * cs;

            let road = w.road_prev + (w.road - w.road_prev) * road_frac;
            let road_v = clamp((w.road - w.road_prev) / DT, -2.0, 2.0);
            let rate = w.tyre.vertical_rate;
            let defl = road - w.hub_z + w.static_tyre / rate;
            let damp = w.tyre.spec.damp;
            w.fz = if defl > 0.0 { (rate * defl + damp * (road_v - w.hub_v)).max(0.0) } else { 0.0 };
            w.radius = w.tyre.rolling_radius(w.fz, w.omega);

            // Camber: static (negative leans the top inward), bump camber and body roll
            let inward = if w.left { 1.0 } else { -1.0 };
            let setup_camber = if w.front { self.setup.camber_front_deg } else { self.setup.camber_rear_deg };
            let static_c = (axle.static_camber_deg + setup_camber) * DEG2RAD;
            let bump_c = axle.camber_gain_deg_per_m * DEG2RAD * w.compression * 0.1;
            w.camber = -inward * (static_c + bump_c) + 0.65 * self.roll;
            let wetness_here = if w.surface == Surface::Road || w.surface == Surface::Kerb || w.surface == Surface::PitLane { water } else { water * 1.5 };

            let out = w.tyre.forces(&TyreInput {
                fz: w.fz,
                vx: vxw,
                vy: vyw,
                rim_speed: w.omega * w.radius,
                camber_right: w.camber,
                surface_grip: w.surface_grip,
                water_mm: wetness_here,
                inward_right: inward,
                dt: h,
            });
            let fxb = out.fx * cs - out.fy * sn;
            let fyb = out.fx * sn + out.fy * cs;
            sum_fx += fxb;
            sum_fy += fyb;
            sum_mz += w.px * fyb - w.py * fxb + out.mz;
            fy_axle[i / 2] += fyb;
            fx_wheel[i] = out.fx;
            surface_drag += w.surface.drag_per_n() * w.fz * clamp(vbx / 2.0, -1.0, 1.0);
            w.slip_power_acc += out.slip_power * h;
            w.out = out;
        }

        // ---- Wheel spin: clutch, differential, brakes ----
        self.spin_wheels(h, &fx_wheel);

        // ---- Planar body ----
        let speed = self.vx.hypot(self.vy);
        let drag_dir = if speed > 0.1 { self.vx / speed } else { 0.0 };
        let drag = self.aero.drag * drag_dir;
        let side = -self.aero.side_coef * self.vy * speed;
        let plank_drag = PLANK_FRICTION * self.bottoming * clamp(self.vx / 2.0, -1.0, 1.0);
        let fx = sum_fx - drag - surface_drag - plank_drag - m * G * self.grade;
        let fy = sum_fy + side;
        let mz = sum_mz - 0.45 * side;
        let ax = fx / m;
        let ay = fy / m;
        self.vx += (ax + r * self.vy) * h;
        self.vy += (ay - r * self.vx) * h;
        self.yaw_rate += mz / self.spec.inertia_yaw * h;
        // Parking: no creeping at a standstill
        if speed < 0.05 && self.throttle_applied < 0.01 {
            self.vy *= 0.5;
            self.yaw_rate *= 0.5;
        }
        self.heading = wrap_angle(self.heading + self.yaw_rate * h);
        let f = self.forward();
        self.pos = self.pos + (f * self.vx + f.right() * self.vy) * h;

        // ---- Vertical model ----
        self.vertical(h, sum_fx, fy_axle, ax, ay);
        (ax, ay)
    }

    fn spin_wheels(&mut self, h: f64, fx: &[f64; 4]) {
        let driven = self.driven_axle();
        let ratio = self.ratio();
        let d = &self.spec.drivetrain;
        let ie = self.spec.engine.inertia;
        let (il, ir) = (driven * 2, driven * 2 + 1);
        let iw = self.wheels[il].tyre.spec.angular_inertia;
        let road_t = |w: &Wheel, f: f64| f * w.radius + w.tyre.spec.rolling_resistance * w.fz * w.radius * clamp(w.omega, -1.0, 1.0);

        // Undriven wheels: road torque only
        for i in 0..4 {
            if i == il || i == ir {
                continue;
            }
            let w = &mut self.wheels[i];
            let t = road_t(w, fx[i]);
            w.omega -= t / w.tyre.spec.angular_inertia * h;
        }

        // Driven axle as carrier + difference
        let t_l = road_t(&self.wheels[il], fx[il]);
        let t_r = road_t(&self.wheels[ir], fx[ir]);
        let mut wc = 0.5 * (self.wheels[il].omega + self.wheels[ir].omega);
        let mut delta = self.wheels[il].omega - self.wheels[ir].omega;
        let te = self.engine_torque + self.ers_torque;
        let eff = if te * ratio >= 0.0 { d.efficiency } else { 1.0 };
        let t_in;
        if ratio != 0.0 && self.clutch_locked {
            let j = 2.0 * iw + ie * ratio * ratio;
            t_in = ratio * te * eff;
            wc += (t_in - t_l - t_r) / j * h;
            self.engine_omega = wc * ratio;
        } else {
            let slip = if ratio != 0.0 { self.engine_omega - wc * ratio } else { 0.0 };
            let tc = if ratio != 0.0 { clamp(slip * CLUTCH_STIFFNESS, -self.clutch_capacity, self.clutch_capacity) } else { 0.0 };
            self.engine_omega += (te - tc) / ie * h;
            self.engine_omega = self.engine_omega.max(0.0);
            t_in = ratio * tc * if tc * ratio >= 0.0 { d.efficiency } else { 1.0 };
            wc += (t_in - t_l - t_r) / (2.0 * iw) * h;
            let new_slip = self.engine_omega - wc * ratio;
            // Stick when the plates carry the torque without slipping (Coulomb), or the speeds have met
            let stick = self.clutch_capacity >= d.clutch_max_nm * 0.98 && (new_slip * CLUTCH_STIFFNESS).abs() < 0.9 * self.clutch_capacity && new_slip.abs() < 40.0;
            if ratio != 0.0 && self.clutch_capacity > 1.0 && (stick || new_slip.abs() < CLUTCH_LOCK_SLIP && self.clutch_capacity >= d.clutch_max_nm * 0.98) {
                self.clutch_locked = true;
                self.engine_omega = wc * ratio;
            }
        }
        // Limited-slip: the clutch pack resists the speed difference, capacity = preload + lock·|input|
        delta += -(t_l - t_r) / iw * h;
        let lock = if t_in >= 0.0 { self.setup.diff_power } else { self.setup.diff_coast };
        let capacity = d.diff_preload_nm + lock * t_in.abs();
        let max_change = 2.0 * capacity / iw * h;
        delta = if delta.abs() <= max_change { 0.0 } else { delta - max_change * delta.signum() };
        self.wheels[il].omega = wc + 0.5 * delta;
        self.wheels[ir].omega = wc - 0.5 * delta;

        // Brakes: Coulomb friction that stops a wheel but never turns it backwards
        let locked = self.clutch_locked && ratio != 0.0;
        for i in 0..4 {
            let w = &mut self.wheels[i];
            let mut inertia = w.tyre.spec.angular_inertia;
            if locked && (i == il || i == ir) {
                inertia += 0.5 * ie * ratio * ratio;
            }
            let dw = w.brake_torque / inertia * h;
            if w.omega.abs() <= dw {
                w.omega = 0.0;
            } else {
                w.omega -= dw * w.omega.signum();
            }
            w.locked = w.brake_torque > 10.0 && w.omega.abs() < 0.5 && self.vx.abs() > 3.0;
        }
        if locked {
            self.engine_omega = 0.5 * (self.wheels[il].omega + self.wheels[ir].omega) * ratio;
        }
    }

    /// Heave, pitch and roll of the sprung body and the four hubs
    fn vertical(&mut self, h: f64, fx_total: f64, fy_axle: [f64; 2], _ax: f64, _ay: f64) {
        let m = self.mass();
        let mu_total = self.unsprung_total();
        let ms = m - mu_total;
        let share = ms / m;
        let hcg = self.spec.cg_height;
        let rc = [self.spec.front.roll_centre_m, self.spec.rear.roll_centre_m];
        let tracks = [self.spec.front.track, self.spec.rear.track];

        // Body corner displacement and velocity (m, + up)
        let mut f_body = [0.0f64; 4];
        let mut comp = [0.0f64; 4];
        let mut comp_v = [0.0f64; 4];
        for (i, w) in self.wheels.iter().enumerate() {
            let zb = self.heave + w.px * self.pitch - w.py * self.roll;
            let vb = self.heave_v + w.px * self.pitch_v - w.py * self.roll_v;
            comp[i] = w.hub_z - zb;
            comp_v[i] = w.hub_v - vb;
        }
        for axle_i in 0..2 {
            let axle = if axle_i == 0 { &self.spec.front } else { &self.spec.rear };
            let (spring_k, arb_k) = if axle_i == 0 {
                (axle.spring_rate * self.setup.spring_front, axle.arb_rate * self.setup.arb_front)
            } else {
                (axle.spring_rate * self.setup.spring_rear, axle.arb_rate * self.setup.arb_rear)
            };
            let (l, r) = (axle_i * 2, axle_i * 2 + 1);
            for i in [l, r] {
                let c = comp[i];
                let f0 = self.wheels[i].static_spring;
                let x0 = f0 / spring_k;
                let xc = x0 + c;
                let mut f = f0 + spring_k * c + 0.5 * axle.progressive_rate * (xc * xc.abs() - x0 * x0);
                f = f.max(0.0);
                if c > axle.bump_stop_travel {
                    let pen = c - axle.bump_stop_travel;
                    f += axle.bump_stop_rate * pen + BUMP_RUBBER_QUAD * pen * pen;
                }
                if c < -axle.droop_travel {
                    f -= DROOP_STRAP_RATE * (-axle.droop_travel - c);
                }
                f += axle.damper.force(comp_v[i]);
                f_body[i] += f;
            }
            // Anti-roll bar
            let arb = arb_k * (comp[l] - comp[r]);
            f_body[l] += arb;
            f_body[r] -= arb;
            // Third (heave) element with its packer
            if axle.heave_rate > 0.0 {
                let ch = 0.5 * (comp[l] + comp[r]);
                let chv = 0.5 * (comp_v[l] + comp_v[r]);
                let mut fh = axle.heave_rate * ch + 0.5 * axle.heave_progressive_rate * ch * ch.abs() + axle.heave_damping * chv;
                if ch > axle.heave_packer_travel {
                    fh += axle.heave_packer_rate * (ch - axle.heave_packer_travel);
                }
                f_body[l] += 0.5 * fh;
                f_body[r] += 0.5 * fh;
            }
        }

        // Plank on the road
        let a = self.spec.a_m();
        let b = self.spec.b_m();
        let mut plank_f = [0.0f64; 2];
        let mut bottom = 0.0;
        for axle_i in 0..2 {
            let (l, r) = (axle_i * 2, axle_i * 2 + 1);
            let rh = self.wheels[l].ride_height.min(self.wheels[r].ride_height);
            if rh < 0.0 {
                let vb = self.heave_v + if axle_i == 0 { a } else { -b } * self.pitch_v;
                plank_f[axle_i] = (PLANK_RATE * -rh - 4000.0 * vb).max(0.0);
                bottom += plank_f[axle_i];
            }
        }
        self.bottoming = bottom;

        // Body: springs, aero, inertial pitch and roll moments
        let down = self.aero.down;
        let roll_moment = -(fy_axle[0] * (hcg - rc[0]) + fy_axle[1] * (hcg - rc[1])) * share;
        let pitch_moment = fx_total * hcg * share + self.aero.pitch_moment;
        let mut fz_body = -ms * G - down + plank_f[0] + plank_f[1];
        let mut m_pitch = pitch_moment + plank_f[0] * a - plank_f[1] * b;
        let mut m_roll = roll_moment;
        for (i, w) in self.wheels.iter().enumerate() {
            fz_body += f_body[i];
            m_pitch += f_body[i] * w.px;
            m_roll += -f_body[i] * w.py;
        }
        let ip = self.spec.inertia_pitch * share;
        let ir = self.spec.inertia_roll * share;
        self.heave_v += fz_body / ms * h;
        self.pitch_v += m_pitch / ip * h;
        self.roll_v += m_roll / ir * h;
        self.heave += self.heave_v * h;
        self.pitch += self.pitch_v * h;
        self.roll += self.roll_v * h;

        // Hubs on the tyre springs; geometric (roll-centre) load transfer goes straight through the links
        for (i, w) in self.wheels.iter_mut().enumerate() {
            let axle_i = i / 2;
            let mu = if w.front { self.spec.front.unsprung_kg } else { self.spec.rear.unsprung_kg };
            let geo = fy_axle[axle_i] * rc[axle_i] / tracks[axle_i] * if w.left { 1.0 } else { -1.0 } * share;
            let geo_long = 0.0;
            let f = w.fz - f_body[i] - mu * G + geo + geo_long;
            w.hub_v += f / mu * h;
            w.hub_z += w.hub_v * h;
            w.compression = comp[i];
            w.compression_v = comp_v[i];
            let axle = if w.front { &self.spec.front } else { &self.spec.rear };
            let setup_rh = if w.front { self.setup.ride_front_mm } else { self.setup.ride_rear_mm } / 1000.0;
            let zb = self.heave + w.px * self.pitch - w.py * self.roll;
            w.ride_height = axle.static_ride_height + setup_rh + zb - w.road;
        }
    }

    // -------------------------------------------------------------------------------------------------------------
    // After the sub-steps
    // -------------------------------------------------------------------------------------------------------------

    fn update_thermal(&mut self, dt: f64) {
        let env = self.env;
        let wet = env.wetness();
        let speed = self.speed();
        for w in self.wheels.iter_mut() {
            let slip_power = w.slip_power_acc / dt;
            let roll_speed = w.omega * w.radius;
            let dirty = matches!(w.surface, Surface::Grass | Surface::Gravel);
            let brake_c = w.disc.temp_c;
            w.tyre.update_thermal(slip_power, w.fz, roll_speed, env.ambient_c, env.track_c, brake_c.min(600.0) * 0.25 + env.ambient_c, wet, dirty, dt);
            w.tyre.add_lock_wear(slip_power, w.locked, dt);
            w.disc.update(w.brake_torque, w.omega, speed, env.ambient_c, wet, dt);
        }
    }

    /// Barriers: push the car back inside, bounce off with friction along the wall and a yaw kick
    fn collide_walls(&mut self, track: &Track) {
        let tp = track.point_at(self.s);
        let corners = self.corners();
        let mut worst = 0.0f64;
        let mut side = 0.0;
        for c in corners {
            let lat = (c - tp.pos).dot(tp.right);
            let wall = track.wall_at(self.s, lat);
            let pen = lat.abs() - wall;
            if pen > worst {
                worst = pen;
                side = lat.signum();
            }
        }
        if worst <= 0.0 {
            return;
        }
        let n = tp.right * side; // outward normal
        self.pos = self.pos - n * worst;
        let v = self.velocity();
        let vn = v.dot(n);
        if vn > 0.0 {
            let vt = v - n * vn;
            let friction = 1.0 - (0.35 * vn / (vt.length() + 1.0)).min(0.6);
            let v_new = vt * friction - n * (0.25 * vn);
            let f = self.forward();
            self.vx = v_new.dot(f);
            self.vy = v_new.dot(f.right());
            self.yaw_rate += -side * 0.08 * vn * (self.heading - self.track_heading).sin().signum();
            self.yaw_rate *= 0.6;
            self.wall_impact = self.wall_impact.max(vn);
            self.damage = (self.damage + vn * vn * 0.0008).min(1.0);
            // A hard hit unsettles the tyres
            for w in self.wheels.iter_mut() {
                w.omega = w.omega * 0.7 + 0.3 * self.vx / w.radius;
            }
        }
    }

    /// Lateral slip of the whole car, for the HUD: front and rear axle mean normalised slip
    pub fn axle_slip(&self) -> (f64, f64) {
        let f = 0.5 * (self.wheels[0].out.norm_slip + self.wheels[1].out.norm_slip);
        let r = 0.5 * (self.wheels[2].out.norm_slip + self.wheels[3].out.norm_slip);
        (f, r)
    }

    /// Peak grip the car could use at this speed (m/s²) — tyres' friction under static load plus downforce
    pub fn grip_estimate(&self) -> f64 {
        let m = self.mass();
        let mut f = 0.0;
        for w in &self.wheels {
            let load = w.static_tyre + if w.front { self.aero.front } else { self.aero.rear } * 0.5;
            f += w.tyre.peak_mu_y(load) * load * w.tyre.grip_state() * w.surface_grip;
        }
        f / m
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::cars;
    use crate::track::builder;

    fn straight_run(car: CarSpec, seconds: f64) -> (Vehicle, f64) {
        let track = builder::build("test_pad").unwrap();
        let setup = CarSetup::baseline(&car);
        let mut v = Vehicle::new(car, setup, Assists::default(), Environment::default());
        // Drive along a virtual straight: place on the pad and only measure speed
        v.place(&track, 0.0, 0.0);
        let mut t = 0.0;
        let mut t100 = f64::NAN;
        while t < seconds {
            let inp = Inputs { throttle: 1.0, ..Default::default() };
            v.step(&inp, &track);
            // Keep it on the straight: snap back to the centreline heading (the pad is short)
            v.pos = track.point_at(0.0).pos;
            v.heading = track.point_at(0.0).heading();
            v.s = 0.0;
            v.yaw_rate = 0.0;
            v.vy = 0.0;
            t += DT;
            if t100.is_nan() && v.speed_kmh() >= 100.0 {
                t100 = t;
            }
        }
        (v, t100)
    }

    #[test]
    fn rests_level() {
        let track = builder::build("test_pad").unwrap();
        let car = cars::lc26();
        let setup = CarSetup::baseline(&car);
        let mut v = Vehicle::new(car, setup, Assists::default(), Environment::default());
        v.place(&track, 10.0, 0.0);
        for _ in 0..1000 {
            v.step(&Inputs { brake: 0.2, ..Default::default() }, &track);
        }
        assert!(v.heave.abs() < 0.003, "heave {}", v.heave);
        assert!(v.speed() < 0.1, "creeping {}", v.speed());
        let total: f64 = v.wheels.iter().map(|w| w.fz).sum();
        assert!((total / (v.mass() * G) - 1.0).abs() < 0.02, "load {total}");
    }

    #[test]
    fn lc26_accelerates_and_tops_out() {
        let (v, t100) = straight_run(cars::lc26(), 40.0);
        assert!(t100 > 1.8 && t100 < 3.6, "0-100 in {t100}");
        let top = v.speed_kmh();
        assert!(top > 300.0 && top < 360.0, "top {top}");
    }

    #[test]
    fn road_car_is_slow() {
        let (v, t100) = straight_run(cars::road(), 50.0);
        assert!(t100 > 8.0 && t100 < 14.0, "0-100 in {t100}");
        let top = v.speed_kmh();
        assert!(top > 170.0 && top < 205.0, "top {top}");
    }

    #[test]
    fn gt3_numbers() {
        let (v, t100) = straight_run(cars::gt3(), 50.0);
        assert!(t100 > 2.8 && t100 < 4.8, "0-100 in {t100}");
        let top = v.speed_kmh();
        assert!(top > 245.0 && top < 300.0, "top {top}");
    }
}
