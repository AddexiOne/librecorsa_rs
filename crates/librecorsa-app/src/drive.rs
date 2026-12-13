//! A session on screen: keyboard driving with steering smoothing, the fixed-step simulation run from the frame
//! clock, the chase camera, skid marks, input traces, the autopilot, the pause menu and the replay viewer.

use crate::view::{Cam, CarDraw, MapDot, Scene, TrackGeo};
use gpui::{point, Pixels, Point};
use librecorsa_core::ai::{AiDriver, DRIVERS};
use librecorsa_core::math::{clamp, lerp, move_toward, wrap_angle, Vec2};
use librecorsa_core::physics::{spec::Driven, CarClass, Inputs, DT};
use librecorsa_core::race::{Phase, Session, SessionConfig};
use librecorsa_core::replay::CarFrame;
use librecorsa_core::settings::Settings;
use librecorsa_core::track::Track;
use librecorsa_render3d as r3d;
use std::collections::VecDeque;
use std::rc::Rc;
use std::sync::Arc;
use std::time::Instant;

/// Keys held down
#[derive(Default, Clone, Copy)]
pub struct Held {
    pub throttle: bool,
    pub brake: bool,
    pub left: bool,
    pub right: bool,
    pub clutch: bool,
    pub overtake: bool,
    pub half_throttle: bool,
    pub half_brake: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum CamMode {
    /// 3D, from the driver's seat
    Cockpit,
    /// 3D, on the roll hoop
    TCam,
    /// 3D, behind the car
    Chase3d,
    /// The map from above, turning with the car
    Chase,
    /// The map from above, north up
    Fixed,
    Wide,
}

impl CamMode {
    /// The next camera (V); the 3D ones only when the 3D view is on
    pub fn next(self, with_3d: bool) -> Self {
        let n = match self {
            CamMode::Cockpit => CamMode::TCam,
            CamMode::TCam => CamMode::Chase3d,
            CamMode::Chase3d => CamMode::Chase,
            CamMode::Chase => CamMode::Fixed,
            CamMode::Fixed => CamMode::Wide,
            CamMode::Wide => CamMode::Cockpit,
        };
        if !with_3d && n.is_3d() {
            CamMode::Chase
        } else {
            n
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            CamMode::Cockpit => "Cockpit",
            CamMode::TCam => "T-cam",
            CamMode::Chase3d => "Chase",
            CamMode::Chase => "Map, turning",
            CamMode::Fixed => "Map, north up",
            CamMode::Wide => "Map, wide",
        }
    }
    pub fn is_3d(self) -> bool {
        matches!(self, CamMode::Cockpit | CamMode::TCam | CamMode::Chase3d)
    }
}

pub const PAUSE_ITEMS: [&str; 5] = ["Resume", "Reset car", "Restart session", "Watch replay", "Quit to menu"];

/// The replay viewer's state
pub struct ReplayView {
    pub t: f64,
    pub playing: bool,
    pub speed: f64,
    pub follow: usize,
}

pub struct Drive {
    pub session: Session,
    pub geo: Rc<TrackGeo>,
    pub held: Held,
    pub steer: f64,
    pub throttle: f64,
    pub brake: f64,
    pending_up: bool,
    pending_down: bool,
    pub pit_limiter: bool,
    last: Option<Instant>,
    acc: f64,
    pub cam_mode: CamMode,
    cam_up: f64,
    cam_scale: f64,
    cam_center: Vec2,
    pub zoom: f64,
    pub skids: VecDeque<(Vec2, Vec2)>,
    skid_prev: Vec<[Option<Vec2>; 4]>,
    /// Throttle, brake, steer at 30 Hz for the input trace
    pub trace: VecDeque<(f32, f32, f32)>,
    trace_t: f64,
    pub pause: Option<usize>,
    pub hud: bool,
    pub board: bool,
    pub racing_line: bool,
    pub help: bool,
    pub autopilot: Option<AiDriver>,
    /// Attract mode behind the title screen: everyone is driven by the AI, no HUD
    pub demo: bool,
    pub fps: f64,
    pub sim_ms: f64,
    pub finished_for: f64,
    pub replay: Option<ReplayView>,
    pub settings: Settings,
    pub toast: Option<(String, f64)>,
    /// Each car's wheels' rolling angles, for the 3D view
    pub wheel_spin: Vec<[f32; 4]>,
    /// The 3D chase camera's lagged heading, and the head's sway in the cockpit
    pub chase_yaw: f64,
    pub head: [f64; 3],
    /// Where each car was along the lap, to find the road under it quickly
    s_hint: Vec<f64>,
}

impl Drive {
    pub fn new(config: SessionConfig, track: Arc<Track>, geo: Rc<TrackGeo>, settings: &Settings) -> Self {
        let session = Session::new(config, track);
        let n = session.cars.len();
        Drive {
            session,
            geo,
            held: Held::default(),
            steer: 0.0,
            throttle: 0.0,
            brake: 0.0,
            pending_up: false,
            pending_down: false,
            pit_limiter: false,
            last: None,
            acc: 0.0,
            cam_mode: if settings.view_3d {
                CamMode::Cockpit
            } else if settings.camera_rotates {
                CamMode::Chase
            } else {
                CamMode::Fixed
            },
            cam_up: 0.0,
            cam_scale: 0.0,
            cam_center: Vec2::ZERO,
            zoom: settings.camera_zoom,
            skids: VecDeque::new(),
            skid_prev: vec![[None; 4]; n],
            trace: VecDeque::new(),
            trace_t: 0.0,
            pause: None,
            hud: true,
            board: settings.show_leaderboard,
            racing_line: settings.show_racing_line,
            help: false,
            autopilot: None,
            demo: false,
            fps: 60.0,
            sim_ms: 0.0,
            finished_for: 0.0,
            replay: None,
            settings: settings.clone(),
            toast: None,
            wheel_spin: vec![[0.0; 4]; n],
            chase_yaw: 0.0,
            head: [0.0; 3],
            s_hint: vec![0.0; n],
        }
    }

    /// A demo session for the title screen: the player's car is on autopilot too
    pub fn demo(config: SessionConfig, track: Arc<Track>, geo: Rc<TrackGeo>, settings: &Settings) -> Self {
        let mut d = Drive::new(config, track, geo, settings);
        d.demo = true;
        d.hud = false;
        d.cam_mode = if settings.view_3d { CamMode::Chase3d } else { CamMode::Chase };
        d.zoom = 0.8;
        d.toggle_autopilot();
        d
    }

    pub fn restart(&mut self) {
        let config = self.session.config.clone();
        let track = self.session.track.clone();
        let settings = self.settings.clone();
        let geo = self.geo.clone();
        let demo = self.demo;
        *self = if demo { Drive::demo(config, track, geo, &settings) } else { Drive::new(config, track, geo, &settings) };
    }

    pub fn toggle_autopilot(&mut self) {
        if self.autopilot.is_some() {
            self.autopilot = None;
            self.notify("Autopilot off");
        } else {
            let mut def = DRIVERS[0].clone();
            def.code = "YOU";
            let p = self.session.player();
            let ai = AiDriver::new(def, &self.session.track, &p.vehicle.spec, &p.vehicle.setup, 0.95, 7);
            self.autopilot = Some(ai);
            if !self.demo {
                self.notify("Autopilot on");
            }
        }
    }

    pub fn notify(&mut self, text: impl Into<String>) {
        self.toast = Some((text.into(), self.session.time));
    }

    // ── Keyboard ───────────────────────────────────────────────────────────────────────────────────────────────────

    /// A key pressed while driving; returns true when it was used
    pub fn key_down(&mut self, key: &str, held: bool) -> bool {
        if self.replay.is_some() {
            return self.replay_key(key, held);
        }
        if let Some(sel) = self.pause {
            match key {
                "up" | "w" => self.pause = Some((sel + PAUSE_ITEMS.len() - 1) % PAUSE_ITEMS.len()),
                "down" | "s" => self.pause = Some((sel + 1) % PAUSE_ITEMS.len()),
                "escape" | "p" => self.resume(),
                _ => return false,
            }
            return true;
        }
        match key {
            "w" | "up" => self.held.throttle = true,
            "s" | "down" => self.held.brake = true,
            "a" | "left" => self.held.left = true,
            "d" | "right" => self.held.right = true,
            "f" => self.held.half_throttle = true,
            "g" => self.held.half_brake = true,
            "c" => self.held.clutch = true,
            "space" | "z" => self.held.overtake = true,
            _ if held => return false,
            "e" => self.pending_up = true,
            "q" => self.pending_down = true,
            "escape" | "p" => self.pause = Some(0),
            "v" => {
                self.cam_mode = self.cam_mode.next(self.settings.view_3d);
                let m = self.cam_mode.label();
                self.notify(format!("Camera: {m}"));
            }
            "r" => {
                self.racing_line = !self.racing_line;
                self.notify(if self.racing_line { "Racing line on" } else { "Racing line off" });
            }
            "h" => self.hud = !self.hud,
            "j" => self.board = !self.board,
            "i" | "f1" => self.help = !self.help,
            "o" => self.toggle_autopilot(),
            "backspace" => self.restart(),
            "\\" | "backslash" | "l" => {
                self.pit_limiter = !self.pit_limiter;
                self.notify(if self.pit_limiter { "Pit limiter on" } else { "Pit limiter off" });
            }
            ";" | "semicolon" | "m" => {
                let p = self.session.player_mut();
                if p.vehicle.spec.ers.is_some() {
                    p.vehicle.ers_mode = p.vehicle.ers_mode.next();
                    let l = p.vehicle.ers_mode.label();
                    self.notify(format!("ERS mode {l}"));
                }
            }
            "1" | "2" => {
                let p = self.session.player_mut();
                let tc = &mut p.vehicle.setup.tc;
                *tc = if key == "1" { tc.saturating_sub(1) } else { (*tc + 1).min(10) };
                let v = *tc;
                self.notify(format!("Traction control {v}"));
            }
            "3" | "4" => {
                let p = self.session.player_mut();
                let abs = &mut p.vehicle.setup.abs;
                *abs = if key == "3" { abs.saturating_sub(1) } else { (*abs + 1).min(10) };
                let v = *abs;
                self.notify(format!("ABS {v}"));
            }
            "[" | "]" => {
                let p = self.session.player_mut();
                let bb = &mut p.vehicle.setup.brake_bias;
                *bb = clamp(*bb + if key == "[" { -0.005 } else { 0.005 }, 0.45, 0.70);
                let v = *bb * 100.0;
                self.notify(format!("Brake bias {v:.1} % front"));
            }
            "-" | "=" | "+" => {
                self.zoom = clamp(self.zoom * if key == "-" { 1.0 / 1.15 } else { 1.15 }, 0.35, 3.0);
            }
            _ => return false,
        }
        true
    }

    pub fn key_up(&mut self, key: &str) {
        match key {
            "w" | "up" => self.held.throttle = false,
            "s" | "down" => self.held.brake = false,
            "a" | "left" => self.held.left = false,
            "d" | "right" => self.held.right = false,
            "f" => self.held.half_throttle = false,
            "g" => self.held.half_brake = false,
            "c" => self.held.clutch = false,
            "space" | "z" => self.held.overtake = false,
            _ => {}
        }
    }

    pub fn resume(&mut self) {
        self.pause = None;
        self.held = Held::default();
        self.last = None;
    }

    pub fn open_replay(&mut self) {
        let r = &self.session.replay;
        if r.is_empty() {
            self.notify("Nothing recorded yet");
            return;
        }
        self.replay = Some(ReplayView { t: r.start(), playing: true, speed: 1.0, follow: self.session.player });
        self.pause = None;
    }

    fn replay_key(&mut self, key: &str, _held: bool) -> bool {
        let n = self.session.cars.len();
        let (start, end) = (self.session.replay.start(), self.session.replay.end());
        let Some(rv) = self.replay.as_mut() else { return false };
        match key {
            "space" => rv.playing = !rv.playing,
            "left" | "a" => rv.t = (rv.t - 5.0).max(start),
            "right" | "d" => rv.t = (rv.t + 5.0).min(end),
            "up" | "w" => rv.follow = (rv.follow + n - 1) % n,
            "down" | "s" => rv.follow = (rv.follow + 1) % n,
            "1" => rv.speed = 0.25,
            "2" => rv.speed = 0.5,
            "3" => rv.speed = 1.0,
            "4" => rv.speed = 2.0,
            "5" => rv.speed = 4.0,
            "home" => rv.t = start,
            "escape" | "t" => {
                self.replay = None;
                self.last = None;
                // Back to where the replay was opened from: the pause menu, or the results
                if self.session.phase != Phase::Finished && !self.session.player().finished {
                    self.pause = Some(3);
                }
            }
            _ => return false,
        }
        true
    }

    // ── Simulation ─────────────────────────────────────────────────────────────────────────────────────────────────

    /// Advances by the real time since the last frame
    pub fn tick(&mut self) {
        let now = Instant::now();
        let dt = self.last.map(|l| now.duration_since(l).as_secs_f64()).unwrap_or(1.0 / 60.0).min(0.1);
        self.last = Some(now);
        if dt > 0.0 {
            self.fps = lerp(self.fps, 1.0 / dt, 0.05);
        }
        if let Some(rv) = self.replay.as_mut() {
            if rv.playing {
                rv.t = (rv.t + dt * rv.speed).min(self.session.replay.end());
            }
            self.update_camera(dt);
            return;
        }
        if self.pause.is_some() {
            return;
        }
        let t0 = Instant::now();
        self.acc += dt;
        let steps = ((self.acc / DT).floor() as usize).min(60);
        self.acc -= steps as f64 * DT;
        self.run_steps(steps);
        self.roll_wheels(steps as f64 * DT);
        self.sim_ms = lerp(self.sim_ms, t0.elapsed().as_secs_f64() * 1000.0, 0.1);
        self.record_marks(dt);
        if self.session.phase == Phase::Finished || self.session.player().finished {
            self.finished_for += dt;
        }
        if self.demo && self.session.time > 300.0 {
            self.restart();
        }
        self.update_camera(dt);
    }

    /// Runs `steps` physics steps with the current keyboard (or autopilot) inputs
    fn run_steps(&mut self, steps: usize) {
        if steps > 0 {
            self.smooth_inputs(steps as f64 * DT);
        }
        for k in 0..steps {
            let mut inputs = self.player_inputs();
            if k == 0 {
                inputs.shift_up = std::mem::take(&mut self.pending_up);
                inputs.shift_down = std::mem::take(&mut self.pending_down);
            }
            if let Some(ai) = self.autopilot.as_mut() {
                let p = &self.session.cars[self.session.player];
                let mut ai_in = ai.drive(&p.vehicle, &self.session.track, &[], DT);
                if !self.session.lights_out() {
                    ai_in = Inputs { clutch: 1.0, brake: 1.0, ..Default::default() };
                }
                if ai.request_reset {
                    ai.request_reset = false;
                    // Standing on the grid is not being stuck
                    if self.session.lights_out() {
                        self.session.reset_player();
                    }
                }
                inputs = Inputs { pit_limiter: inputs.pit_limiter, ..ai_in };
            }
            self.session.step(inputs);
        }
    }

    /// Simulates ahead without drawing (for tests and screenshots)
    pub fn fast_forward(&mut self, secs: f64) {
        let n = (secs / DT) as usize;
        for _ in 0..n / 50 {
            self.run_steps(50);
            self.record_marks(50.0 * DT);
            if self.session.phase == Phase::Finished {
                break;
            }
        }
        self.cam_scale = 0.0;
        self.update_camera(0.016);
    }

    /// Keyboard pedals and wheel with the settings' rates and speed sensitivity
    fn smooth_inputs(&mut self, dt: f64) {
        let s = &self.settings;
        let v = self.session.player().vehicle.speed();
        let t_target = if self.held.throttle { 1.0 } else if self.held.half_throttle { 0.5 } else { 0.0 };
        let b_target = if self.held.brake { 1.0 } else if self.held.half_brake { 0.5 } else { 0.0 };
        let t_rate = if t_target > self.throttle { 6.0 * s.throttle_ramp } else { 10.0 };
        let b_rate = if b_target > self.brake { 7.0 * s.brake_ramp } else { 12.0 };
        self.throttle = move_toward(self.throttle, t_target, t_rate * dt);
        self.brake = move_toward(self.brake, b_target, b_rate * dt);

        let dir = (self.held.right as i32 - self.held.left as i32) as f64;
        // Less lock at speed: the keyboard is all or nothing, so full lock at 250 km/h would be a spin
        let lock = 1.0 - s.speed_sensitivity * 0.78 * clamp((v - 8.0) / 62.0, 0.0, 1.0);
        let target = dir * lock;
        let returning = target == 0.0 || target.signum() != self.steer.signum();
        let rate = if returning { 4.0 * s.steer_return } else { 2.6 * s.steer_speed };
        self.steer = move_toward(self.steer, target, rate * dt);
    }

    fn player_inputs(&self) -> Inputs {
        Inputs {
            throttle: self.throttle,
            brake: self.brake,
            steer: self.steer,
            clutch: if self.held.clutch { 1.0 } else { 0.0 },
            shift_up: false,
            shift_down: false,
            overtake: self.held.overtake,
            pit_limiter: self.pit_limiter,
        }
    }

    /// Skid marks from locked or sliding tyres, and the 30 Hz input trace
    fn record_marks(&mut self, dt: f64) {
        for (ci, c) in self.session.cars.iter().enumerate() {
            let v = &c.vehicle;
            for w in 0..4 {
                let wh = &v.wheels[w];
                let sliding = v.speed() > 4.0 && (wh.locked || wh.out.norm_slip > 1.15) && !wh.surface.is_off_track();
                let p = v.wheel_pos(w);
                if sliding {
                    if let Some(prev) = self.skid_prev[ci][w] {
                        if prev.distance(p) > 0.4 {
                            self.skids.push_back((prev, p));
                            self.skid_prev[ci][w] = Some(p);
                        }
                    } else {
                        self.skid_prev[ci][w] = Some(p);
                    }
                } else {
                    self.skid_prev[ci][w] = None;
                }
            }
        }
        while self.skids.len() > 5000 {
            self.skids.pop_front();
        }
        self.trace_t += dt;
        if self.trace_t >= 1.0 / 30.0 {
            self.trace_t = 0.0;
            let v = &self.session.player().vehicle;
            self.trace.push_back((v.throttle_applied as f32, v.brake_applied as f32, (v.steer_angle / v.spec.max_steer_rad) as f32));
            while self.trace.len() > 180 {
                self.trace.pop_front();
            }
        }
    }

    /// The car the camera follows and its pose
    fn followed(&self) -> (Vec2, f64, f64) {
        if let Some(rv) = &self.replay {
            if let Some(frames) = self.session.replay.at(rv.t) {
                if let Some(f) = frames.get(rv.follow) {
                    return (f.pos, f.heading, f.speed as f64);
                }
            }
        }
        let idx = if self.demo { self.session.standings()[0] } else { self.session.player };
        let v = &self.session.cars[idx].vehicle;
        (v.pos, v.heading, v.speed())
    }

    /// The index of the car the camera follows
    pub fn followed_index(&self) -> usize {
        if let Some(rv) = &self.replay {
            return rv.follow.min(self.session.cars.len().saturating_sub(1));
        }
        if self.demo {
            self.session.standings()[0]
        } else {
            self.session.player
        }
    }

    /// Everything the 3D view needs this frame: the cars' poses, the camera, the start lights
    pub fn scene3d(&mut self) -> (Vec<r3d::CarPose>, r3d::Camera3d, u32) {
        let track = self.session.track.clone();
        let replay_frames: Option<Vec<CarFrame>> = self.replay.as_ref().and_then(|rv| self.session.replay.at(rv.t));
        if self.s_hint.len() != self.session.cars.len() {
            self.s_hint = vec![0.0; self.session.cars.len()];
        }
        let mut poses = Vec::with_capacity(self.session.cars.len());
        for (i, c) in self.session.cars.iter().enumerate() {
            let v = &c.vehicle;
            let look = r3d::from_core::look(&v.spec, v.setup.compound, [c.color, v.spec.livery[1], v.spec.livery[2]], car_number(i, &c.code, c.is_player));
            let spin = self.wheel_spin.get(i).copied().unwrap_or_default();
            let max_steer = v.spec.max_steer_rad.max(0.01);
            let mut pose = r3d::from_core::pose(v, &track, look, spin, (v.steer_angle / max_steer) as f32);
            if let Some(f) = replay_frames.as_ref().and_then(|fr| fr.get(i)) {
                let pr = track.project(f.pos, Some(self.s_hint[i]));
                let pr = if pr.lateral.abs() > 60.0 { track.project(f.pos, None) } else { pr };
                self.s_hint[i] = pr.s;
                pose.pos = r3d::glam::Vec3::new(f.pos.x as f32, r3d::from_core::road_height(&track, pr.s, pr.lateral), f.pos.y as f32);
                pose.heading = f.heading as f32;
                pose.steer_input = (f.steer as f64 / max_steer) as f32;
                pose.brake = f.brake;
                pose.gear = f.gear as i32;
                pose.speed_kmh = f.speed * 3.6;
                pose.pitch = 0.0;
                pose.roll = 0.0;
                for w in pose.wheels.iter_mut().take(2) {
                    w.steer = f.steer;
                }
            }
            poses.push(pose);
        }
        let car = self.followed_index().min(poses.len().saturating_sub(1));
        let camera = match self.cam_mode {
            CamMode::Cockpit | CamMode::TCam => r3d::Camera3d::Onboard {
                car,
                mount: if self.cam_mode == CamMode::Cockpit { r3d::Onboard::Cockpit } else { r3d::Onboard::TCam },
                head: if self.replay.is_none() && car == self.session.player {
                    r3d::glam::Vec3::new(self.head[0] as f32, self.head[1] as f32, self.head[2] as f32)
                } else {
                    r3d::glam::Vec3::ZERO
                },
                look_yaw: 0.0,
            },
            _ => r3d::Camera3d::Chase { car, yaw: self.chase_yaw as f32, dist: 7.0 / self.zoom.clamp(0.4, 3.0) as f32, height: 1.45 },
        };
        let lights = match self.session.phase {
            Phase::Lights { lit, .. } => lit as u32,
            _ => 0,
        };
        (poses, camera, lights)
    }

    /// Turns every wheel by its speed over `dt`
    fn roll_wheels(&mut self, dt: f64) {
        if self.wheel_spin.len() != self.session.cars.len() {
            self.wheel_spin = vec![[0.0; 4]; self.session.cars.len()];
        }
        for (c, spin) in self.session.cars.iter().zip(self.wheel_spin.iter_mut()) {
            for (k, w) in c.vehicle.wheels.iter().enumerate() {
                spin[k] = ((spin[k] as f64 + w.omega * dt) % std::f64::consts::TAU) as f32;
            }
        }
    }

    fn update_camera(&mut self, dt: f64) {
        let (pos, heading, speed) = self.followed();
        // 3D chase: the camera swings round behind the car with a little lag
        let yk = 1.0 - (-dt * 4.0).exp();
        self.chase_yaw += wrap_angle(heading - self.chase_yaw) * yk;
        if self.cam_scale == 0.0 {
            self.chase_yaw = heading;
        }
        // The head sways with the load: pushed forward under braking, out of the turn in corners
        {
            let v = &self.session.player().vehicle;
            let target = [clamp(v.ay * 0.0011, -0.035, 0.035), clamp(-0.0004 * v.ax.abs(), -0.01, 0.0), clamp(-v.ax * 0.0009, -0.03, 0.03)];
            let hk = 1.0 - (-dt * 6.0).exp();
            for (h, t) in self.head.iter_mut().zip(target) {
                *h = lerp(*h, t, hk);
            }
        }
        // Pull out as speed rises; the wide camera shows the corner after next
        let base = match self.cam_mode {
            CamMode::Chase | CamMode::Cockpit | CamMode::TCam | CamMode::Chase3d => 15.0,
            CamMode::Fixed => 12.0,
            CamMode::Wide => 5.0,
        };
        let target_scale = base * self.zoom / (1.0 + speed / 110.0);
        let k = 1.0 - (-dt * 3.0).exp();
        if self.cam_scale == 0.0 {
            self.cam_scale = target_scale;
            self.cam_up = heading;
            self.cam_center = pos;
        }
        self.cam_scale = lerp(self.cam_scale, target_scale, k);
        let rot_k = 1.0 - (-dt * 5.0).exp();
        self.cam_up += wrap_angle(heading - self.cam_up) * rot_k;
        // Look ahead of the car so more of the road in front is visible
        let ahead = Vec2::from_angle(heading) * (speed * 0.35).min(40.0);
        let target = pos + ahead;
        let ck = 1.0 - (-dt * 8.0).exp();
        self.cam_center = self.cam_center.lerp(target, ck);
        if self.cam_center.distance(target) > 80.0 {
            self.cam_center = target;
        }
    }

    pub fn camera(&self, origin: Point<Pixels>, height: f32) -> Cam {
        // The car sits a little below centre in the chase view
        let o = match self.cam_mode {
            CamMode::Chase => point(origin.x, origin.y + gpui::px(height * 0.1)),
            _ => origin,
        };
        let up = match self.cam_mode {
            CamMode::Chase | CamMode::Cockpit | CamMode::TCam | CamMode::Chase3d => self.cam_up,
            _ => -std::f64::consts::FRAC_PI_2,
        };
        Cam { center: self.cam_center, up, scale: self.cam_scale.max(0.5), origin: o }
    }

    // ── Frame snapshots for the painters ───────────────────────────────────────────────────────────────────────────

    pub fn scene(&self, cam: Cam) -> Scene {
        let s = &self.session;
        let mut cars = Vec::with_capacity(s.cars.len());
        let replay_frames: Option<Vec<CarFrame>> = self.replay.as_ref().and_then(|rv| s.replay.at(rv.t));
        for (i, c) in s.cars.iter().enumerate() {
            let v = &c.vehicle;
            let spec = &v.spec;
            let (pos, heading, steer, brake) = match &replay_frames {
                Some(fr) => match fr.get(i) {
                    Some(f) => (f.pos, f.heading, f.steer as f64, f.brake as f64),
                    None => continue,
                },
                None => (v.pos, v.heading, v.steer_angle, v.brake_applied),
            };
            cars.push(CarDraw {
                pos,
                heading,
                length: spec.length,
                width: spec.width,
                wheelbase: spec.wheelbase,
                front_weight: spec.front_weight,
                open_wheel: matches!(spec.class, CarClass::OpenWheel),
                body: c.color,
                accent: spec.livery[1],
                detail: spec.livery[2],
                steer,
                brake,
                code: c.code.clone(),
                is_player: c.is_player && !self.demo,
                label: !c.is_player || self.replay.is_some(),
                overtake: v.overtake_active,
            });
        }
        let ghost = if self.settings.show_ghost && self.replay.is_none() && !self.demo {
            s.ghost_pose().map(|(pos, heading)| {
                let v = &s.player().vehicle;
                CarDraw {
                    pos,
                    heading,
                    length: v.spec.length,
                    width: v.spec.width,
                    wheelbase: v.spec.wheelbase,
                    front_weight: v.spec.front_weight,
                    open_wheel: false,
                    body: 0,
                    accent: 0,
                    detail: 0,
                    steer: 0.0,
                    brake: 0.0,
                    code: String::new(),
                    is_player: false,
                    label: false,
                    overtake: false,
                }
            })
        } else {
            None
        };
        Scene { cam, cars, ghost, skids: self.skids.iter().copied().collect(), racing_line: self.racing_line, grid: true }
    }

    pub fn map_dots(&self) -> Vec<MapDot> {
        let frames = self.replay.as_ref().and_then(|rv| self.session.replay.at(rv.t));
        self.session
            .cars
            .iter()
            .enumerate()
            .map(|(i, c)| MapDot {
                pos: frames.as_ref().and_then(|f| f.get(i).map(|f| f.pos)).unwrap_or(c.vehicle.pos),
                color: c.color,
                player: c.is_player,
            })
            .collect()
    }

    /// Whether the car is pointing the wrong way round the lap
    pub fn wrong_way(&self) -> bool {
        let v = &self.session.player().vehicle;
        v.speed() > 3.0 && (v.heading - v.track_heading).cos() < -0.35
    }

    pub fn driven_label(&self) -> &'static str {
        match self.session.player().vehicle.spec.drivetrain.driven {
            Driven::Rear => "RWD",
            Driven::Front => "FWD",
        }
    }
}

/// A car's racing number: the AI drivers' own, the player's 1
fn car_number(index: usize, code: &str, player: bool) -> u32 {
    let h = code.bytes().fold(index as u32 * 7 + 3, |a, b| a.wrapping_mul(31).wrapping_add(b as u32));
    if player {
        1
    } else {
        2 + h % 97
    }
}
