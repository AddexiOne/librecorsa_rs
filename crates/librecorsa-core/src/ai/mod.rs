//! AI drivers (`ai-drivers.ts`, `ai-car-control.ts`, `ai-racecraft.ts` in spirit).
//!
//! - **Speed profile**: from the racing line's curvature and the car's grip, downforce, drag and power, a
//!   forward-backward pass over the lap gives the fastest speed at each sample (`SpeedProfile`).
//! - **Control**: pure-pursuit steering on the racing line plus a lateral offset, with yaw-rate damping and slide
//!   catching; throttle and brake from the speed the car must reach at every point of the next stretch.
//! - **Racecraft**: a driver closes up in the tow, picks the side with room to pass, holds the inside when defending,
//!   brakes for a car it is about to hit, and keeps its pace/consistency temperament.

use crate::math::{clamp, Rng, Vec2, G, KMH};
use crate::physics::aero::{self, AeroInput, Wake};
use crate::physics::setup::CarSetup;
use crate::physics::spec::CarSpec;
use crate::physics::vehicle::{Inputs, Vehicle};
use crate::track::Track;

/// One AI driver's identity and temperament
#[derive(Debug, Clone)]
pub struct DriverDef {
    pub code: &'static str,
    pub name: &'static str,
    pub color: u32,
    /// Fraction of the car's limit at the default skill
    pub pace: f64,
    /// −1 waits for a clear gap … +1 late lunges and covers every inside
    pub aggression: f64,
    pub consistency_bias: f64,
}

/// The field in grid order, then the reserves (`AI_DRIVERS`, `AI_RESERVE_DRIVERS`)
pub const DRIVERS: [DriverDef; 11] = [
    DriverDef { code: "KIG", name: "Kigali", color: 0xFF8000, pace: 0.975, aggression: 0.2, consistency_bias: 0.05 },
    DriverDef { code: "MUS", name: "Musoni", color: 0xEE1A10, pace: 0.968, aggression: 0.5, consistency_bias: -0.05 },
    DriverDef { code: "NYA", name: "Nyambura", color: 0x27F4D2, pace: 0.961, aggression: -0.3, consistency_bias: 0.08 },
    DriverDef { code: "RUB", name: "Rubavu", color: 0x636AF4, pace: 0.954, aggression: 0.3, consistency_bias: -0.03 },
    DriverDef { code: "HUY", name: "Huye", color: 0xB6BABD, pace: 0.947, aggression: -0.5, consistency_bias: 0.0 },
    DriverDef { code: "GIS", name: "Gisenyi", color: 0x109E75, pace: 0.951, aggression: 0.6, consistency_bias: -0.06 },
    DriverDef { code: "KAR", name: "Karongi", color: 0xFF87BC, pace: 0.944, aggression: 0.1, consistency_bias: 0.04 },
    DriverDef { code: "NYU", name: "Nyungwe", color: 0x38A6FF, pace: 0.958, aggression: -0.1, consistency_bias: 0.02 },
    DriverDef { code: "BUT", name: "Butare", color: 0xE2BC42, pace: 0.94, aggression: 0.4, consistency_bias: -0.02 },
    DriverDef { code: "RUH", name: "Ruhengeri", color: 0xEEF2F6, pace: 0.936, aggression: -0.4, consistency_bias: 0.06 },
    DriverDef { code: "KIB", name: "Kibuye", color: 0xDC4468, pace: 0.947, aggression: 0.8, consistency_bias: -0.08 },
];

pub fn drivers_for(n: usize) -> Vec<DriverDef> {
    DRIVERS.iter().take(n.clamp(1, DRIVERS.len())).cloned().collect()
}

/// What the profile needs to know about a car
#[derive(Debug, Clone)]
pub struct CarEnvelope {
    pub mass: f64,
    /// Braking friction at a working load
    pub mu_long: f64,
    /// ½ρ·ClA / m and ½ρ·CdA / m (1/m)
    pub down_k: f64,
    pub drag_k: f64,
    pub power_w: f64,
    pub traction: f64,
    pub top_speed: f64,
    /// Deceleration the brakes give at full pedal, before the tyres limit it (m/s²)
    pub brake_cap: f64,
    /// Lateral acceleration the car holds against speed, every 5 m/s (m/s²): both axles' tyres with their load
    /// sensitivity under the lateral load transfer and the downforce at that speed
    lat_table: Vec<f64>,
}

const LAT_TABLE_STEP: f64 = 5.0;

impl CarEnvelope {
    pub fn of(car: &CarSpec, setup: &CarSetup) -> Self {
        let mass = car.mass_kg + setup.fuel_kg;
        let v = 60.0;
        let a = aero::compute(car, setup, &AeroInput { airspeed_sq: v * v, plank: 0.03, ..Default::default() }, Wake::default());
        let q = 0.5 * aero::AIR_DENSITY * v * v;
        let (f, r) = car.tyres(setup.compound);
        let lf = 0.5 * mass * G * car.front_weight;
        let lr = 0.5 * mass * G * (1.0 - car.front_weight);
        let (wf, wr) = (lf * 1.5, lr * 1.5);
        let mu_long = (f.dx_curve.eval(wf) * lf + r.dx_curve.eval(wr) * lr) / (lf + lr);
        let ers = car.ers.as_ref().map(|e| e.max_power_w * 0.6).unwrap_or(0.0);
        let power_w = car.peak_power_kw() * 1000.0 * car.drivetrain.efficiency + ers;
        let traction = match car.drivetrain.driven {
            crate::physics::spec::Driven::Rear => 1.0 - car.front_weight,
            crate::physics::spec::Driven::Front => car.front_weight,
        };
        let down_k = a.down / q * 0.5 * aero::AIR_DENSITY / mass;
        let drag_k = a.drag / q * 0.5 * aero::AIR_DENSITY / mass;
        let top_speed = (power_w / (mass * drag_k)).cbrt();

        // Lateral capacity: per axle, the outer and inner tyres' friction after the load transfer, which the axles
        // share by roll stiffness; the weaker axle (for the mass it has to turn) limits the car
        let front_share = a.front / a.down.max(1.0);
        let kf = car.front.spring_rate * setup.spring_front + car.front.arb_rate * setup.arb_front;
        let kr = car.rear.spring_rate * setup.spring_rear + car.rear.arb_rate * setup.arb_rear;
        let roll_f = kf / (kf + kr);
        let mut lat_table = Vec::new();
        let mut speed = 0.0;
        while speed <= top_speed + LAT_TABLE_STEP {
            let down = a.down / (v * v) * speed * speed;
            let axle = |static_n: f64, down_n: f64, track_m: f64, share: f64, tyre: &crate::physics::tyre::TyreSpec, ay: f64| {
                let fz = static_n + 0.5 * down_n;
                let d = (mass * ay * car.cg_height * share / track_m * 0.5).min(fz);
                let (o, i) = (fz + d, fz - d);
                tyre.dy_curve.eval(o) * o + if i > 1.0 { tyre.dy_curve.eval(i) * i } else { 0.0 }
            };
            let mut ay = 10.0;
            for _ in 0..12 {
                let cf = axle(lf, down * front_share, car.front.track, roll_f, &f, ay);
                let cr = axle(lr, down * (1.0 - front_share), car.rear.track, 1.0 - roll_f, &r, ay);
                let next = (cf / (mass * car.front_weight)).min(cr / (mass * (1.0 - car.front_weight)));
                ay = 0.5 * ay + 0.5 * next;
            }
            // Camber, slip-angle and temperature losses the static model does not see
            lat_table.push(ay * 0.94);
            speed += LAT_TABLE_STEP;
        }
        let r_avg = 0.5 * (f.radius + r.radius);
        let brake_cap = 2.0 * car.brakes.max_torque_nm * setup.brake_pressure / r_avg / mass;
        CarEnvelope { mass, mu_long, down_k, drag_k, power_w, traction, top_speed, brake_cap, lat_table }
    }

    /// Lateral acceleration the car can hold at speed v (m/s²)
    pub fn lateral(&self, v: f64, grip: f64) -> f64 {
        let x = (v / LAT_TABLE_STEP).max(0.0);
        let i = (x as usize).min(self.lat_table.len() - 2);
        let t = (x - i as f64).min(1.0);
        grip * (self.lat_table[i] + (self.lat_table[i + 1] - self.lat_table[i]) * t)
    }

    /// The fastest speed through curvature k with this much grip
    pub fn corner_speed(&self, k: f64, grip: f64) -> f64 {
        if k < 1e-5 {
            return self.top_speed;
        }
        let (mut lo, mut hi) = (1.0, self.top_speed);
        if self.lateral(hi, grip) >= hi * hi * k {
            return hi;
        }
        for _ in 0..30 {
            let mid = 0.5 * (lo + hi);
            if self.lateral(mid, grip) >= mid * mid * k {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }
}

/// The fastest speed at each track sample along the racing line
#[derive(Debug, Clone)]
pub struct SpeedProfile {
    pub v: Vec<f64>,
    pub spacing: f64,
    pub lap_time_estimate: f64,
}

impl SpeedProfile {
    pub fn build(track: &Track, env: &CarEnvelope, grip: f64) -> Self {
        Self::build_learned(track, env, grip, None)
    }

    /// With a learned per-sample grip multiplier (`ai-learning.ts`: corners where the driver ran wide get slower)
    pub fn build_learned(track: &Track, env: &CarEnvelope, grip: f64, learned: Option<&[f64]>) -> Self {
        let n = track.samples.len();
        let ds = track.spacing;
        let mut v = vec![env.top_speed; n];
        for (i, s) in track.samples.iter().enumerate() {
            let k = s.line_curvature.abs();
            let g = grip * s.grip * learned.map(|l| l[i]).unwrap_or(1.0);
            v[i] = env.corner_speed(k, g);
        }
        // Two laps of passes so the wrap-around settles
        for _ in 0..2 {
            // Backward: braking
            for j in (0..n).rev() {
                let next = v[(j + 1) % n];
                let a = (env.mu_long * grip * (G + env.down_k * next * next) * 0.9).min(env.brake_cap * 0.92) + env.drag_k * next * next;
                let lat = (next * next * track.samples[j].line_curvature.abs()) / env.lateral(next, grip).max(1e-3);
                let a = a * (1.0 - lat.min(0.95).powi(2)).sqrt();
                v[j] = v[j].min((next * next + 2.0 * a * ds).sqrt());
            }
            // Forward: traction and power
            for j in 0..n {
                let prev = v[(j + n - 1) % n];
                let grip_a = env.mu_long * grip * env.traction * (G + env.down_k * prev * prev);
                let power_a = env.power_w / (env.mass * prev.max(5.0));
                let a = grip_a.min(power_a) - env.drag_k * prev * prev;
                let i = j % n;
                v[i] = v[i].min((prev * prev + 2.0 * a.max(0.0) * ds).sqrt());
            }
        }
        let lap_time_estimate = v.iter().map(|x| ds / x.max(1.0)).sum();
        SpeedProfile { v, spacing: ds, lap_time_estimate }
    }

    pub fn at(&self, track: &Track, s: f64) -> f64 {
        let (i0, i1, t) = track.locate(s);
        self.v[i0] + (self.v[i1] - self.v[i0]) * t
    }
}

/// What the race tells a driver about the cars around it
#[derive(Debug, Clone, Copy)]
pub struct Neighbour {
    /// Track distance ahead (+) or behind (−) (m)
    pub ds: f64,
    pub lateral: f64,
    pub speed: f64,
    /// Lapping this car (blue flag) or being lapped
    pub lapped: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PitPhase {
    None,
    Requested,
    Entering,
    Stopped,
    Exiting,
}

#[derive(Debug, Clone)]
pub struct AiDriver {
    pub def: DriverDef,
    pub profile: SpeedProfile,
    /// 0 … 1 field skill from the settings, on top of the driver's own pace
    pub skill: f64,
    pub offset: f64,
    offset_target: f64,
    rng: Rng,
    noise: f64,
    noise_timer: f64,
    steer_prev: f64,
    shift_hold: f64,
    pub pit: PitPhase,
    pub pit_timer: f64,
    pub mistake_timer: f64,
    env: CarEnvelope,
    grip: f64,
    /// Learned grip per sample and where this lap went wrong
    pub learned: Vec<f64>,
    trouble: Vec<bool>,
    last_s: f64,
    travelled: f64,
    stuck_timer: f64,
    /// Set when the car has been stuck (beached, against a wall, facing the wrong way) long enough to be put back
    pub request_reset: bool,
}

impl AiDriver {
    pub fn new(def: DriverDef, track: &Track, car: &CarSpec, setup: &CarSetup, skill: f64, seed: u32) -> Self {
        let env = CarEnvelope::of(car, setup);
        let grip = Self::grip_factor(&def, skill);
        let n = track.samples.len();
        let learned = vec![0.97; n];
        let profile = SpeedProfile::build_learned(track, &env, grip, Some(&learned));
        AiDriver {
            def,
            profile,
            skill,
            offset: 0.0,
            offset_target: 0.0,
            rng: Rng::new(seed),
            noise: 0.0,
            noise_timer: 0.0,
            steer_prev: 0.0,
            shift_hold: 0.0,
            pit: PitPhase::None,
            pit_timer: 0.0,
            mistake_timer: 0.0,
            env,
            grip,
            learned,
            trouble: vec![false; n],
            last_s: 0.0,
            travelled: 0.0,
            stuck_timer: 0.0,
            request_reset: false,
        }
    }

    /// Marks trouble (running wide, sliding, off the road) at this point, and every 600 m folds what the driver learned
    /// into the profile: slower where it struggled, a little faster where it did not
    fn learn(&mut self, car: &Vehicle, track: &Track, line_error: f64) {
        let d = track.delta(self.last_s, car.s);
        self.last_s = car.s;
        if d > 0.0 && d < 20.0 {
            self.travelled += d;
        }
        let (front, rear) = car.axle_slip();
        let troubled = line_error.abs() > 1.6 || car.wheels_off >= 2 || front > 1.6 || rear > 1.5;
        if troubled && car.vx > 10.0 {
            let n = self.trouble.len();
            let (i, _, _) = track.locate(car.s);
            // The fault is usually made in the braking zone before
            for k in 0..14 {
                self.trouble[(i + n - k) % n] = true;
            }
        }
        if self.travelled > 600.0 {
            self.travelled = 0.0;
            let n = self.learned.len();
            let (here, _, _) = track.locate(car.s);
            let mut changed = false;
            for k in 0..(600.0 / track.spacing) as usize + 20 {
                let i = (here + n - k) % n;
                let old = self.learned[i];
                self.learned[i] = if self.trouble[i] { (old * 0.97).max(0.72) } else { (old + 0.004).min(1.0) };
                changed |= (old - self.learned[i]).abs() > 1e-9;
                self.trouble[i] = false;
            }
            if changed {
                self.profile = SpeedProfile::build_learned(track, &self.env, self.grip, Some(&self.learned));
            }
        }
    }

    /// The share of the car's grip this driver uses: the driver's pace scaled by the field skill
    pub fn grip_factor(def: &DriverDef, skill: f64) -> f64 {
        let s = clamp(skill, 0.0, 1.0);
        clamp(def.pace * (0.86 + 0.16 * s), 0.7, 1.0)
    }

    /// One control step (call at the vehicle's 500 Hz or at a divisor of it)
    pub fn drive(&mut self, car: &Vehicle, track: &Track, neighbours: &[Neighbour], dt: f64) -> Inputs {
        let v = car.vx.max(0.0);
        let s = car.s;

        // ---- Consistency: a slowly wandering pace error ----
        self.noise_timer -= dt;
        if self.noise_timer <= 0.0 {
            let spread = 0.012 * (1.0 - 0.6 * self.skill) * (1.0 - self.def.consistency_bias * 4.0).max(0.2);
            self.noise = self.rng.range(-spread, spread);
            self.noise_timer = self.rng.range(1.5, 4.0);
        }
        self.mistake_timer = (self.mistake_timer - dt).max(0.0);
        let wrong_way = (car.heading - car.track_heading).cos() < -0.2 && v.abs() > 1.0;
        if (car.speed() < 2.0 && self.pit != PitPhase::Stopped) || wrong_way || car.wheels_off == 4 && car.speed() < 8.0 {
            self.stuck_timer += dt;
        } else {
            self.stuck_timer = (self.stuck_timer - 2.0 * dt).max(0.0);
        }
        self.request_reset = self.stuck_timer > 3.5;
        if self.request_reset {
            self.stuck_timer = 0.0;
        }

        // ---- Racecraft: choose an offset from the racing line ----
        let p = track.point_at(s);
        let half = 0.5 * p.width;
        let line = p.racing_line;
        let mut target_off = 0.0;
        let mut follow_speed: Option<f64> = None;
        let aggression = self.def.aggression;
        for n in neighbours {
            if n.ds > 0.0 && n.ds < 45.0 {
                let my_lat = car.lateral;
                let overlap = (n.lateral - my_lat).abs() < 2.1;
                let closing = v - n.speed;
                if n.lapped {
                    continue;
                }
                if overlap && (closing > 0.5 || n.ds < 14.0) {
                    // Pass on the side with more room, the inside first when aggressive
                    let room_left = n.lateral + half;
                    let room_right = half - n.lateral;
                    let inside_right = p.line_curvature > 0.0;
                    let prefer_right = if aggression > 0.3 { inside_right } else { room_right > room_left };
                    let side = if prefer_right { 1.0 } else { -1.0 };
                    let lane = n.lateral + side * 2.6;
                    target_off = clamp(lane - line, -half - line + 1.2, half - line - 1.2);
                    if n.ds < 9.0 + v * 0.12 {
                        // Not enough room yet: sit in the tow, don't hit it
                        follow_speed = Some(n.speed - 0.5 + (n.ds - 6.0) * 0.4);
                    }
                }
            } else if n.ds < 0.0 && n.ds > -25.0 && n.lapped {
                // Being lapped: let the leader by on the outside
                target_off = clamp(-line.signum() * 2.5, -half + 1.0 - line, half - 1.0 - line);
            }
        }
        // Pit lane
        if let Some(pit) = &track.pit {
            match self.pit {
                PitPhase::Requested if crate::track::in_window(s, pit.entry_s - 150.0, pit.entry_s) => self.pit = PitPhase::Entering,
                PitPhase::Entering | PitPhase::Exiting => {
                    if crate::track::in_window(s, pit.entry_s, pit.exit_s) {
                        target_off = pit.offset_m - line;
                    }
                    if self.pit == PitPhase::Entering && track.delta(s, pit.box_s).abs() < 3.0 {
                        self.pit = PitPhase::Stopped;
                    }
                    if self.pit == PitPhase::Exiting && !crate::track::in_window(s, pit.entry_s - 5.0, pit.exit_s + 5.0) {
                        self.pit = PitPhase::None;
                    }
                }
                _ => {}
            }
        }
        let rate = if target_off.abs() > self.offset_target.abs() { 1.2 } else { 0.6 };
        self.offset_target += (target_off - self.offset_target) * (1.0 - (-rate * dt).exp());
        self.offset += (self.offset_target - self.offset) * (1.0 - (-2.5 * dt).exp());

        let line_error = car.lateral - clamp(line + self.offset, -half, half);
        if self.pit == PitPhase::None {
            self.learn(car, track, line_error);
        }

        // ---- Steering: pure pursuit on line + offset ----
        let look = 6.0 + v * 0.24;
        let tp = track.point_at(s + look);
        let target = tp.at_lateral(clamp(tp.racing_line + self.offset, -0.5 * tp.width + 0.6, 0.5 * tp.width - 0.6));
        let target = if matches!(self.pit, PitPhase::Entering | PitPhase::Exiting) {
            if let Some(pit) = &track.pit {
                if crate::track::in_window(s + look, pit.entry_s, pit.exit_s) {
                    tp.at_lateral(pit.offset_m)
                } else {
                    target
                }
            } else {
                target
            }
        } else {
            target
        };
        let rear_axle = car.pos - car.forward() * car.spec.b_m();
        let to = target - rear_axle;
        let f = car.forward();
        let alpha = to.dot(f.right()).atan2(to.dot(f));
        let ld = to.length().max(1.0);
        let kappa = 2.0 * alpha.sin() / ld;
        let mut delta = (kappa * car.spec.wheelbase).atan();
        // Yaw-rate feedback against the path's: adds lock when the car runs wide, takes it off (to opposite lock) when
        // the rear steps out
        let yaw_target = kappa * v;
        delta += 0.12 * (yaw_target - car.yaw_rate);
        let beta = car.slip_angle();
        if beta.abs() > 0.07 && car.yaw_rate * beta < 0.0 {
            delta += 0.8 * (beta - 0.07 * beta.signum());
        }
        let mut steer = clamp(delta / car.spec.max_steer_rad, -1.0, 1.0);
        // Past the front tyres' peak more lock only scrubs: hold it, and unwind as the slip grows
        let (front_slip, rear_slip) = car.axle_slip();
        if front_slip > 1.1 && steer.abs() > self.steer_prev.abs() && steer * self.steer_prev >= 0.0 {
            steer = self.steer_prev - self.steer_prev.signum() * (front_slip - 1.1) * 0.01;
        }
        let steer = self.steer_prev + (steer - self.steer_prev) * (1.0 - (-25.0 * dt).exp());
        self.steer_prev = steer;

        // ---- Speed: follow the profile, which already is the braking curve, with a feed-forward pedal ----
        let pace = 1.0 + self.noise;
        let mut throttle = 1.0;
        let mut brake = 0.0;
        let antic = (v * 0.12).max(2.0);
        let mut v_target = self.profile.at(track, s + antic) * pace;
        if let Some(fs) = follow_speed {
            v_target = v_target.min(fs.max(0.0));
        }
        if self.pit != PitPhase::None && self.pit != PitPhase::Requested {
            let lim = track.pit.as_ref().map(|p| p.limit_kmh).unwrap_or(80.0) / KMH - 1.0;
            v_target = v_target.min(lim);
        }
        // Deceleration the profile asks for over the next stretch, and what the brakes give at full pedal
        let ds = (v * 0.25).max(4.0);
        let v_next = self.profile.at(track, s + antic + ds) * pace;
        let a_profile = ((v_target * v_target - v_next * v_next) / (2.0 * ds)).max(0.0);
        let drag = self.env.drag_k * v * v;
        let a_brakes = self.env.brake_cap.max(5.0);
        let err = v_target - v;
        if err < -0.3 || (a_profile > drag + 1.0 && v > v_target - 1.5) {
            let ff = ((a_profile - drag).max(0.0) / a_brakes).min(1.0);
            let fb = (-err * 0.09).max(0.0);
            brake = clamp(ff + fb, 0.0, 1.0);
            throttle = if brake > 0.04 { 0.0 } else { clamp(0.4 + err * 0.3, 0.0, 1.0) };
        } else if err < 2.0 {
            throttle = clamp(0.45 + err * 0.28, 0.0, 1.0);
        }
        // Exit traction: feed the throttle in with the steering unwinding, and lift when the rear steps out
        throttle *= clamp(1.25 - steer.abs() * 0.6, 0.35, 1.0);
        throttle *= clamp(1.0 - (beta.abs() - 0.05) * 8.0, 0.0, 1.0) * clamp(1.0 - (rear_slip - 1.0) * 2.0, 0.2, 1.0);
        throttle *= clamp(1.0 - (front_slip - 1.05) * 1.5, 0.25, 1.0);
        if beta.abs() > 0.12 {
            brake = brake.min(0.3);
        }
        // Trail braking: past the friction circle the pedal comes off as the corner loads the tyres sideways
        let lat_use = (car.ay.abs() / self.env.lateral(v, self.grip)).min(1.5);
        brake *= clamp(1.0 - (lat_use - 0.7) * 2.0, 0.2, 1.0);
        if self.pit == PitPhase::Stopped {
            throttle = 0.0;
            brake = 1.0;
        }

        self.shift_hold = (self.shift_hold - dt).max(0.0);
        Inputs {
            throttle,
            brake,
            steer,
            clutch: 0.0,
            shift_up: false,
            shift_down: false,
            overtake: neighbours.iter().any(|n| n.ds > 0.0 && n.ds < 60.0 && !n.lapped),
            pit_limiter: matches!(self.pit, PitPhase::Entering | PitPhase::Exiting | PitPhase::Stopped) && track.pit.as_ref().map(|p| crate::track::in_window(s, p.entry_s, p.exit_s)).unwrap_or(false),
        }
    }

    pub fn target_point(&self, track: &Track, s: f64) -> Vec2 {
        let p = track.point_at(s);
        p.at_lateral(p.racing_line + self.offset)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::cars;
    use crate::physics::vehicle::{Assists, Environment};
    use crate::track::builder;

    fn lap(car_id: &str, track_id: &str) -> (f64, f64, f64) {
        let track = builder::build(track_id).unwrap();
        let car = cars::by_id(car_id).unwrap();
        let setup = CarSetup::baseline(&car);
        let mut ai = AiDriver::new(DRIVERS[0].clone(), &track, &car, &setup, 1.0, 7);
        let mut v = Vehicle::new(car, setup, Assists::default(), Environment::default());
        let start = track.samples.len() as f64 * 0.0;
        v.place(&track, start, track.point_at(start).racing_line);
        let mut t = 0.0;
        let mut dist = 0.0;
        let mut last_s = v.s;
        let mut max_off: f64 = 0.0;
        let mut max_kmh: f64 = 0.0;
        // Two laps: the first from a standing start, timing the second
        let mut lap_start = f64::NAN;
        while dist < 2.0 * track.length && t < 600.0 {
            let inp = ai.drive(&v, &track, &[], crate::physics::DT);
            v.step(&inp, &track);
            t += crate::physics::DT;
            dist += track.delta(last_s, v.s).max(-5.0);
            last_s = v.s;
            if lap_start.is_nan() && dist >= track.length {
                lap_start = t;
            }
            if !lap_start.is_nan() {
                let half = 0.5 * track.point_at(v.s).width;
                max_off = max_off.max(v.lateral.abs() - half);
                max_kmh = max_kmh.max(v.speed_kmh());
            }
        }
        (t - lap_start, max_off, max_kmh)
    }

    #[test]
    fn profile_is_sane() {
        let track = builder::build("volt_club").unwrap();
        let car = cars::lc26();
        let env = CarEnvelope::of(&car, &CarSetup::baseline(&car));
        let p = SpeedProfile::build(&track, &env, 1.0);
        let min = p.v.iter().cloned().fold(f64::INFINITY, f64::min) * KMH;
        let max = p.v.iter().cloned().fold(0.0, f64::max) * KMH;
        assert!(min > 60.0 && min < 180.0, "slowest corner {min} km/h");
        assert!(max > 260.0, "fastest {max} km/h");
    }

    #[test]
    fn ai_laps_volt_club_on_track() {
        let (lap_t, max_off, max_kmh) = lap("lc26", "volt_club");
        assert!(lap_t.is_finite() && lap_t > 40.0 && lap_t < 75.0, "lap {lap_t}");
        assert!(max_off < 1.5, "off track by {max_off} m");
        assert!(max_kmh > 230.0, "top {max_kmh}");
    }

    #[test]
    fn ai_laps_in_road_car() {
        let (lap_t, max_off, _) = lap("road", "test_pad");
        assert!(lap_t.is_finite() && lap_t < 120.0, "lap {lap_t}");
        assert!(max_off < 1.5, "off track by {max_off} m");
    }
}
