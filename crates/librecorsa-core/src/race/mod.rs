//! Sessions (`drive-session.ts`, `ai-race.ts`, `blue-flags.ts`, `course-limits.ts` in spirit): practice, time
//! trial with a ghost, qualifying and races with start lights, lap and sector timing, live gaps and delta, track
//! limits, Overtake Mode eligibility, slipstream, pit stops, car-to-car contact, flags, results and a replay.

pub mod contact;

use crate::ai::{AiDriver, DriverDef, Neighbour, PitPhase};
use crate::math::{Rng, Vec2};
use crate::physics::aero::Wake;
use crate::physics::cars;
use crate::physics::setup::CarSetup;
use crate::physics::spec::CarSpec;
use crate::physics::tyre::Compound;
use crate::physics::vehicle::{Assists, Environment, Inputs, Vehicle, DT};
use crate::replay::Replay;
use crate::track::Track;
use std::sync::Arc;

/// Spacing of the timing checkpoints used for gaps and the live delta (m)
pub const CHECKPOINT_M: f64 = 20.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum SessionKind {
    Practice,
    TimeTrial,
    Qualifying,
    Race,
}

impl SessionKind {
    pub const ALL: [SessionKind; 4] = [SessionKind::Race, SessionKind::Qualifying, SessionKind::TimeTrial, SessionKind::Practice];
    pub fn label(self) -> &'static str {
        match self {
            SessionKind::Practice => "Practice",
            SessionKind::TimeTrial => "Time trial",
            SessionKind::Qualifying => "Qualifying",
            SessionKind::Race => "Race",
        }
    }
    pub fn has_ai(self) -> bool {
        !matches!(self, SessionKind::TimeTrial)
    }
}

#[derive(Debug, Clone)]
pub struct SessionConfig {
    pub kind: SessionKind,
    pub laps: u32,
    /// Qualifying length (s)
    pub minutes: f64,
    pub ai_count: usize,
    /// 0 … 1
    pub ai_skill: f64,
    pub car: CarSpec,
    pub setup: CarSetup,
    pub assists: Assists,
    pub env: Environment,
    pub player_code: String,
    /// Grid slot for the player (0 = pole); None = behind the AI
    pub grid_slot: Option<usize>,
    /// The AI race in the player's car (single make) or in each class's own car
    pub ai_car: Option<CarSpec>,
    pub seed: u32,
}

impl SessionConfig {
    pub fn quick_race(car_id: &str) -> Self {
        let car = cars::by_id(car_id).unwrap_or_else(cars::lc26);
        let setup = CarSetup::baseline(&car);
        SessionConfig {
            kind: SessionKind::Race,
            laps: 5,
            minutes: 10.0,
            ai_count: 7,
            ai_skill: 0.8,
            car,
            setup,
            assists: Assists::default(),
            env: Environment::default(),
            player_code: "YOU".into(),
            grid_slot: None,
            ai_car: None,
            seed: 1,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Phase {
    /// Cars on the grid before the lights (s left)
    Grid(f64),
    /// Lights coming on: how many are lit, and the time since the sequence began
    Lights { lit: u8, t: f64, out_at: f64 },
    Running,
    /// Chequered flag shown; cars finish their lap
    Chequered,
    Finished,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Flag {
    Green,
    Yellow,
    Blue,
    Chequered,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EventKind {
    Info,
    Best,
    Warning,
    Penalty,
    Overtake,
}

#[derive(Debug, Clone)]
pub struct RaceEvent {
    pub time: f64,
    pub kind: EventKind,
    pub text: String,
    /// The car it concerns
    pub car: Option<usize>,
}

#[derive(Debug, Clone)]
pub struct LapRecord {
    pub time: f64,
    pub sectors: Vec<f64>,
    pub valid: bool,
    pub compound: Compound,
}

#[derive(Debug, Clone)]
pub struct Competitor {
    pub code: String,
    pub name: String,
    pub color: u32,
    pub is_player: bool,
    pub vehicle: Vehicle,
    pub ai: Option<AiDriver>,
    pub inputs: Inputs,

    /// Distance covered since the start line at the start (m; negative on the grid)
    pub distance: f64,
    pub laps: u32,
    pub lap_start: f64,
    pub lap_valid: bool,
    pub sector_start: f64,
    pub sector_index: usize,
    pub current_sectors: Vec<f64>,
    pub best_lap: Option<f64>,
    pub best_sectors: Vec<Option<f64>>,
    pub last_lap: Option<f64>,
    pub history: Vec<LapRecord>,
    pub finished: bool,
    pub finish_time: f64,
    pub position: usize,
    pub grid_position: usize,
    pub gap_leader: Gap,
    pub gap_ahead: Gap,
    pub penalty_s: f64,
    pub warnings: u32,
    off_timer: f64,
    off_counted: bool,
    pub pit_stops: u32,
    pit_lap: Option<u32>,
    pub overtake_available: bool,
    pub retired: bool,
    // Timing checkpoints: the last time and lap each was passed
    cp_time: Vec<f64>,
    cp_lap: Vec<u32>,
    cp_last: usize,
    /// This lap's time at each checkpoint (for the live delta and the ghost)
    lap_cp: Vec<f64>,
    pub best_cp: Vec<f64>,
    prev_s: f64,
    pub jump_start: bool,
    start_pos: Vec2,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum Gap {
    #[default]
    None,
    Time(f64),
    Laps(u32),
}

impl Competitor {
    pub fn progress(&self) -> f64 {
        self.distance
    }
    pub fn current_lap_time(&self, now: f64) -> f64 {
        now - self.lap_start
    }
}

#[derive(Debug, Clone)]
pub struct Session {
    pub config: SessionConfig,
    pub track: Arc<Track>,
    pub cars: Vec<Competitor>,
    pub player: usize,
    pub time: f64,
    /// Race time since the lights went out
    pub race_time: f64,
    pub phase: Phase,
    pub flag: Flag,
    pub yellow_sector: Option<u8>,
    pub fastest_lap: Option<(usize, f64)>,
    pub events: Vec<RaceEvent>,
    pub replay: Replay,
    /// The player's best lap as positions every checkpoint, for the time-trial ghost
    pub ghost: Option<Vec<(f64, Vec2, f64)>>,
    ghost_building: Vec<(f64, Vec2, f64)>,
    pub paused: bool,
    rng: Rng,
    checkpoints: usize,
    step_count: u64,
    leader_finished_at: Option<f64>,
}

impl Session {
    pub fn new(config: SessionConfig, track: Arc<Track>) -> Self {
        let mut rng = Rng::new(config.seed.max(1));
        let n_cp = (track.length / CHECKPOINT_M).ceil() as usize;
        let mut cars = Vec::new();
        let ai_defs: Vec<DriverDef> = if config.kind.has_ai() { crate::ai::drivers_for(config.ai_count) } else { vec![] };
        let total = ai_defs.len() + 1;
        let player_slot = config.grid_slot.unwrap_or(total - 1).min(total - 1);
        let grid = if track.grid.len() >= total { track.grid.clone() } else { crate::track::default_grid(track.length, total as u32) };
        let sectors = track.sectors.len().max(1);
        let mut ai_iter = ai_defs.into_iter();
        for slot in 0..total {
            let is_player = slot == player_slot;
            let (code, name, color, def) = if is_player {
                (config.player_code.clone(), config.player_code.clone(), 0xCCFF00, None)
            } else {
                let d = ai_iter.next().expect("driver");
                (d.code.to_string(), d.name.to_string(), d.color, Some(d))
            };
            let car_spec = if is_player { config.car.clone() } else { config.ai_car.clone().unwrap_or_else(|| config.car.clone()) };
            let setup = if is_player { config.setup.clone() } else { CarSetup::baseline(&car_spec) };
            let mut v = Vehicle::new(car_spec.clone(), setup.clone(), if is_player { config.assists } else { Assists::default() }, config.env);
            let ai = def.map(|d| AiDriver::new(d, &track, &car_spec, &setup, config.ai_skill, rng.next_u32()));
            // Start positions
            let (s, lat) = match config.kind {
                SessionKind::Race => {
                    let g = &grid[slot];
                    (g.s, g.lateral)
                }
                SessionKind::TimeTrial => (track.length - 250.0, track.point_at(track.length - 250.0).racing_line),
                _ => {
                    // Spread around the lap, the player last out of the pit straight
                    let s = track.length - 250.0 - slot as f64 * (track.length / total as f64);
                    let s = crate::math::wrap_s(s, track.length);
                    (s, track.point_at(s).racing_line)
                }
            };
            v.place(&track, s, lat);
            if config.kind != SessionKind::Race {
                // Rolling start at a sensible speed
                let speed = ai.as_ref().map(|a| a.profile.at(&track, s)).unwrap_or(40.0).min(60.0);
                v.vx = speed;
                v.gear = 3.min(v.spec.top_gear());
                for w in v.wheels.iter_mut() {
                    w.omega = v.vx / w.radius;
                }
            }
            let start = v.pos;
            let distance = if s > track.length * 0.5 { s - track.length } else { s };
            cars.push(Competitor {
                code,
                name,
                color,
                is_player,
                vehicle: v,
                ai,
                inputs: Inputs::default(),
                distance,
                laps: 0,
                lap_start: 0.0,
                lap_valid: config.kind == SessionKind::Race,
                sector_start: 0.0,
                sector_index: 0,
                current_sectors: Vec::new(),
                best_lap: None,
                best_sectors: vec![None; sectors],
                last_lap: None,
                history: Vec::new(),
                finished: false,
                finish_time: 0.0,
                position: slot + 1,
                grid_position: slot + 1,
                gap_leader: Gap::None,
                gap_ahead: Gap::None,
                penalty_s: 0.0,
                warnings: 0,
                off_timer: 0.0,
                off_counted: false,
                pit_stops: 0,
                pit_lap: None,
                overtake_available: false,
                retired: false,
                cp_time: vec![f64::NAN; n_cp],
                cp_lap: vec![0; n_cp],
                cp_last: usize::MAX,
                lap_cp: vec![f64::NAN; n_cp],
                best_cp: vec![f64::NAN; n_cp],
                prev_s: s,
                jump_start: false,
                start_pos: start,
            });
        }
        // AI pit plans in longer races: one stop somewhere in the middle third
        if config.kind == SessionKind::Race && config.laps >= 12 {
            for c in cars.iter_mut().filter(|c| !c.is_player) {
                let lo = config.laps as f64 * 0.35;
                let hi = config.laps as f64 * 0.65;
                c.pit_lap = Some(rng.range(lo, hi).round() as u32);
            }
        }
        let phase = match config.kind {
            SessionKind::Race => Phase::Grid(2.5),
            _ => Phase::Running,
        };
        let player = player_slot;
        let mut s = Session {
            config,
            track,
            cars,
            player,
            time: 0.0,
            race_time: 0.0,
            phase,
            flag: Flag::Green,
            yellow_sector: None,
            fastest_lap: None,
            events: Vec::new(),
            replay: Replay::new(0.05, 20 * 60 * 20),
            ghost: None,
            ghost_building: Vec::new(),
            paused: false,
            rng,
            checkpoints: n_cp,
            step_count: 0,
            leader_finished_at: None,
        };
        s.event(EventKind::Info, format!("{} · {}", s.config.kind.label(), s.track.name), None);
        s
    }

    pub fn player(&self) -> &Competitor {
        &self.cars[self.player]
    }
    pub fn player_mut(&mut self) -> &mut Competitor {
        &mut self.cars[self.player]
    }

    fn event(&mut self, kind: EventKind, text: String, car: Option<usize>) {
        self.events.push(RaceEvent { time: self.time, kind, text, car });
        if self.events.len() > 200 {
            self.events.drain(0..50);
        }
    }

    /// Events of the last `secs` seconds, newest last
    pub fn recent_events(&self, secs: f64) -> impl Iterator<Item = &RaceEvent> {
        let t = self.time;
        self.events.iter().filter(move |e| t - e.time < secs)
    }

    pub fn lights_out(&self) -> bool {
        !matches!(self.phase, Phase::Grid(_) | Phase::Lights { .. })
    }

    /// Advances the whole session by one physics step (`DT`)
    pub fn step(&mut self, player_inputs: Inputs) {
        if self.paused || self.phase == Phase::Finished {
            return;
        }
        let dt = DT;
        self.time += dt;
        self.step_count += 1;
        self.advance_phase(dt);
        let track = self.track.clone();
        let racing = self.lights_out();
        if racing && self.config.kind == SessionKind::Race {
            self.race_time += dt;
        }

        // Neighbours and wake, every 5 steps (100 Hz)
        let n = self.cars.len();
        let refresh = self.step_count % 5 == 1;
        let mut neighbours: Vec<Vec<Neighbour>> = Vec::new();
        if refresh || n < 2 {
            neighbours = vec![Vec::new(); n];
            for i in 0..n {
                let mut best_gap = f64::INFINITY;
                let mut wake = Wake::default();
                for j in 0..n {
                    if i == j || self.cars[j].retired {
                        continue;
                    }
                    let ds = track.delta(self.cars[i].vehicle.s, self.cars[j].vehicle.s);
                    if ds.abs() < 80.0 {
                        let lapped = (self.cars[j].distance - self.cars[i].distance).abs() > track.length * 0.5;
                        neighbours[i].push(Neighbour { ds, lateral: self.cars[j].vehicle.lateral, speed: self.cars[j].vehicle.vx, lapped });
                        if ds > 0.0 && ds < best_gap {
                            best_gap = ds;
                            wake = Wake::behind(ds, self.cars[j].vehicle.lateral - self.cars[i].vehicle.lateral);
                        }
                    }
                }
                self.cars[i].vehicle.wake = wake;
            }
        }

        // Controls
        for i in 0..n {
            let c = &mut self.cars[i];
            if c.finished && c.vehicle.speed() < 1.0 {
                c.inputs = Inputs { brake: 1.0, ..Default::default() };
                continue;
            }
            let mut inp = if c.is_player {
                player_inputs
            } else if let Some(ai) = c.ai.as_mut() {
                let nb: &[Neighbour] = if refresh { &neighbours[i] } else { &[] };
                if refresh || i % 1 == 0 {
                    let mut x = ai.drive(&c.vehicle, &track, nb, dt);
                    if !refresh {
                        // Racecraft offsets persist; neighbours only refresh at 100 Hz
                        x.overtake = c.inputs.overtake;
                    }
                    x
                } else {
                    c.inputs
                }
            } else {
                Inputs::default()
            };
            if !racing {
                // Held on the clutch until the lights go out: revs only
                inp.clutch = 1.0;
                inp.brake = inp.brake.max(if c.is_player { 0.0 } else { 1.0 });
                if c.is_player {
                    inp.brake = 1.0;
                }
                if !c.is_player {
                    inp.throttle = 0.55;
                }
            }
            if c.finished {
                // Cool-down lap
                inp.throttle = inp.throttle.min(0.45);
                inp.overtake = false;
            }
            inp.overtake = inp.overtake && c.overtake_available;
            c.inputs = inp;
        }

        // Physics
        for c in self.cars.iter_mut() {
            if c.retired {
                continue;
            }
            c.vehicle.step(&c.inputs, &track);
        }
        contact::resolve(&mut self.cars, &track);

        // Timing, track limits, pits, resets
        for i in 0..n {
            self.update_timing(i);
        }
        self.update_positions();
        self.update_flags();

        // Replay at 20 Hz
        if self.replay.due(self.time) {
            let frame: Vec<_> = self.cars.iter().map(|c| crate::replay::CarFrame::of(&c.vehicle)).collect();
            self.replay.push(self.time, frame);
        }
        // Ghost trace for the player's lap
        if self.step_count % 25 == 0 {
            let p = &self.cars[self.player];
            self.ghost_building.push((self.time - p.lap_start, p.vehicle.pos, p.vehicle.heading));
        }
    }

    fn advance_phase(&mut self, dt: f64) {
        match self.phase {
            Phase::Grid(t) => {
                let t = t - dt;
                if t <= 0.0 {
                    let out_at = 5.0 + self.rng.range(0.2, 2.2);
                    self.phase = Phase::Lights { lit: 0, t: 0.0, out_at };
                } else {
                    self.phase = Phase::Grid(t);
                }
            }
            Phase::Lights { t, out_at, .. } => {
                let t = t + dt;
                // A jump start: the player rolls before the lights go out
                let p = &self.cars[self.player];
                if !p.jump_start && p.vehicle.pos.distance(p.start_pos) > 0.6 {
                    self.cars[self.player].jump_start = true;
                    self.cars[self.player].penalty_s += 5.0;
                    let code = self.cars[self.player].code.clone();
                    self.event(EventKind::Penalty, format!("{code}: jump start, +5 s"), Some(self.player));
                }
                if t >= out_at {
                    self.phase = Phase::Running;
                    for c in self.cars.iter_mut() {
                        c.lap_start = self.time;
                        c.sector_start = self.time;
                    }
                    self.event(EventKind::Info, "Lights out".into(), None);
                } else {
                    self.phase = Phase::Lights { lit: (t.floor() as u8 + 1).min(5), t, out_at };
                }
            }
            Phase::Running | Phase::Chequered => {
                if self.config.kind == SessionKind::Qualifying && self.time > self.config.minutes * 60.0 && self.phase == Phase::Running {
                    self.phase = Phase::Chequered;
                    self.flag = Flag::Chequered;
                    self.event(EventKind::Info, "Chequered flag: finish your lap".into(), None);
                }
                if self.phase == Phase::Chequered {
                    let player_done = self.cars[self.player].finished;
                    let all_done = self.cars.iter().all(|c| c.finished || c.retired);
                    let timeout = self.leader_finished_at.map(|t| self.time - t > 45.0).unwrap_or(false);
                    if all_done || (player_done && timeout) {
                        self.phase = Phase::Finished;
                        self.event(EventKind::Info, "Session complete".into(), None);
                    }
                }
            }
            Phase::Finished => {}
        }
    }

    fn update_timing(&mut self, i: usize) {
        let track = self.track.clone();
        let now = self.time;
        let kind = self.config.kind;
        let laps_target = self.config.laps;
        let n_cp = self.checkpoints;
        let racing = self.lights_out();
        let mut events: Vec<(EventKind, String)> = Vec::new();
        let mut fastest: Option<f64> = None;
        let mut new_best_trace = false;
        let mut start_chequer = false;
        {
            let c = &mut self.cars[i];
            let s = c.vehicle.s;
            let d = track.delta(c.prev_s, s);
            c.distance += d;
            let crossed_line = c.prev_s > track.length - 60.0 && s < 60.0 && d > 0.0;
            c.prev_s = s;

            // Stuck AI: back on the track
            if let Some(ai) = c.ai.as_ref() {
                if ai.request_reset && racing {
                    c.vehicle.reset_to_track(&track, s);
                    c.prev_s = c.vehicle.s;
                }
            }

            // Track limits: all four wheels past the white lines for 0.3 s is one excursion
            if c.vehicle.wheels_off == 4 {
                c.off_timer += DT;
                if c.off_timer > 0.3 && !c.off_counted {
                    c.off_counted = true;
                    if c.lap_valid && kind != SessionKind::Race {
                        events.push((EventKind::Warning, format!("{}: lap deleted (track limits)", c.code)));
                    }
                    c.lap_valid = false;
                    if kind == SessionKind::Race && racing {
                        c.warnings += 1;
                        if c.warnings % 4 == 0 {
                            c.penalty_s += 5.0;
                            events.push((EventKind::Penalty, format!("{}: track limits, +5 s", c.code)));
                        } else if c.is_player {
                            events.push((EventKind::Warning, format!("Track limits warning {}/3", c.warnings % 4)));
                        }
                    }
                }
            } else {
                c.off_timer = 0.0;
                c.off_counted = false;
            }

            if racing {
                // Checkpoints
                let cp = ((s / CHECKPOINT_M) as usize).min(n_cp - 1);
                if cp != c.cp_last && d > 0.0 {
                    c.cp_last = cp;
                    c.cp_time[cp] = now;
                    c.cp_lap[cp] = c.laps;
                    c.lap_cp[cp] = now - c.lap_start;
                }
                // Sectors
                let sec_bounds: Vec<f64> = track.sectors.iter().skip(1).map(|x| x.start_s).collect();
                if c.sector_index < sec_bounds.len() {
                    let b = sec_bounds[c.sector_index];
                    if track.delta(b, s) >= 0.0 && track.delta(b, s) < 30.0 && c.distance > 0.0 {
                        let t = now - c.sector_start;
                        c.current_sectors.push(t);
                        c.sector_start = now;
                        c.sector_index += 1;
                    }
                }
                // Overtake Mode: within a second of the car ahead at a detection point
                for z in &track.drs_zones {
                    if track.delta(z.detection_s, s) >= 0.0 && track.delta(z.detection_s, s) < d.max(0.0) + 0.01 {
                        c.overtake_available = matches!(c.gap_ahead, Gap::Time(g) if g < 1.0) && c.laps >= 1 && kind == SessionKind::Race;
                    }
                }

                if crossed_line {
                    let lap_time = now - c.lap_start;
                    let counts = c.distance > track.length * 0.5 || kind != SessionKind::Race;
                    if counts && (c.laps > 0 || kind != SessionKind::Race) && lap_time > 5.0 {
                        if kind == SessionKind::Race || c.history.len() as f64 >= 0.0 {
                            let mut sectors = std::mem::take(&mut c.current_sectors);
                            let used: f64 = sectors.iter().sum();
                            sectors.push(lap_time - used);
                            let first_timed = kind != SessionKind::Race && c.lap_start <= 0.0 && c.history.is_empty() && c.laps == 0 && now < 30.0 && c.distance < track.length * 0.6;
                            let valid = c.lap_valid && !first_timed;
                            c.history.push(LapRecord { time: lap_time, sectors: sectors.clone(), valid, compound: c.vehicle.setup.compound });
                            c.last_lap = Some(lap_time);
                            if valid {
                                for (k, st) in sectors.iter().enumerate() {
                                    if k < c.best_sectors.len() && c.best_sectors[k].map(|b| *st < b).unwrap_or(true) {
                                        c.best_sectors[k] = Some(*st);
                                    }
                                }
                                if c.best_lap.map(|b| lap_time < b).unwrap_or(true) {
                                    c.best_lap = Some(lap_time);
                                    c.best_cp = c.lap_cp.clone();
                                    if c.is_player {
                                        new_best_trace = true;
                                    }
                                }
                                fastest = Some(lap_time);
                            }
                        }
                    }
                    if kind == SessionKind::Race {
                        if c.distance > track.length * 0.5 {
                            c.laps += 1;
                        }
                    } else {
                        c.laps += 1;
                    }
                    c.vehicle.new_lap();
                    c.lap_start = now;
                    c.sector_start = now;
                    c.sector_index = 0;
                    c.current_sectors.clear();
                    c.lap_valid = true;
                    c.lap_cp = vec![f64::NAN; n_cp];
                    // Finish
                    let done = match kind {
                        SessionKind::Race => c.laps >= laps_target || self.phase == Phase::Chequered,
                        SessionKind::Qualifying => self.phase == Phase::Chequered,
                        _ => false,
                    };
                    if done && !c.finished && c.distance > 0.0 {
                        c.finished = true;
                        c.finish_time = self.race_time;
                        if self.phase == Phase::Running {
                            start_chequer = true;
                        }
                    }
                    // AI pit plan
                    if let (Some(pl), Some(ai)) = (c.pit_lap, c.ai.as_mut()) {
                        if c.laps + 1 == pl && ai.pit == PitPhase::None {
                            ai.pit = PitPhase::Requested;
                        }
                    }
                }
            }

            // Pit stop service
            if let Some(ai) = c.ai.as_mut() {
                if ai.pit == PitPhase::Stopped {
                    if c.vehicle.speed() < 0.5 {
                        ai.pit_timer += DT;
                    }
                    if ai.pit_timer > 2.4 {
                        let next = match c.vehicle.setup.compound {
                            Compound::Medium => Compound::Hard,
                            Compound::Hard => Compound::Medium,
                            Compound::Soft => Compound::Medium,
                            x => x,
                        };
                        c.vehicle.service(next, c.vehicle.fuel_kg);
                        ai.pit = PitPhase::Exiting;
                        ai.pit_timer = 0.0;
                        c.pit_stops += 1;
                        events.push((EventKind::Info, format!("{} pits: {}", c.code, next.label())));
                    }
                }
            }
        }
        if start_chequer {
            self.phase = Phase::Chequered;
            self.flag = Flag::Chequered;
            self.leader_finished_at = Some(self.time);
            let code = self.cars[i].code.clone();
            events.push((EventKind::Info, format!("{code} takes the chequered flag")));
        }
        if let Some(t) = fastest {
            if self.fastest_lap.map(|(_, b)| t < b).unwrap_or(true) {
                self.fastest_lap = Some((i, t));
                let code = self.cars[i].code.clone();
                events.push((EventKind::Best, format!("Fastest lap: {code} {}", crate::units::lap_time(t))));
            }
        }
        if new_best_trace {
            let lap_t = self.cars[i].best_lap.unwrap_or(0.0);
            let trace: Vec<_> = self.ghost_building.iter().filter(|p| p.0 >= 0.0 && p.0 <= lap_t + 0.1).cloned().collect();
            if trace.len() > 10 {
                self.ghost = Some(trace);
            }
        }
        if self.cars[i].is_player && self.cars[i].prev_s < 60.0 && self.cars[i].lap_start == now {
            self.ghost_building.clear();
        }
        for (k, t) in events {
            self.event(k, t, Some(i));
        }
    }

    fn update_positions(&mut self) {
        let n = self.cars.len();
        let mut order: Vec<usize> = (0..n).collect();
        let kind = self.config.kind;
        if kind == SessionKind::Race {
            order.sort_by(|&a, &b| {
                let ca = &self.cars[a];
                let cb = &self.cars[b];
                match (ca.finished, cb.finished) {
                    (true, true) => (ca.finish_time + ca.penalty_s).total_cmp(&(cb.finish_time + cb.penalty_s)),
                    (true, false) => std::cmp::Ordering::Less,
                    (false, true) => std::cmp::Ordering::Greater,
                    _ => cb.progress().total_cmp(&ca.progress()),
                }
            });
        } else {
            order.sort_by(|&a, &b| {
                let ba = self.cars[a].best_lap.unwrap_or(f64::INFINITY);
                let bb = self.cars[b].best_lap.unwrap_or(f64::INFINITY);
                ba.total_cmp(&bb)
            });
        }
        for (pos, &i) in order.iter().enumerate() {
            let old = self.cars[i].position;
            self.cars[i].position = pos + 1;
            if kind == SessionKind::Race && self.lights_out() && old > pos + 1 && self.cars[i].is_player && self.step_count % 1 == 0 && old - (pos + 1) == 1 {
                let passed = order.get(pos + 1).map(|&j| self.cars[j].code.clone()).unwrap_or_default();
                if !passed.is_empty() && self.race_time > 3.0 {
                    let text = format!("P{} · passed {}", pos + 1, passed);
                    self.event(EventKind::Overtake, text, Some(i));
                }
            }
        }
        // Gaps
        let leader = order[0];
        for (k, &i) in order.iter().enumerate() {
            if kind != SessionKind::Race {
                let best = self.cars[i].best_lap;
                let lb = self.cars[leader].best_lap;
                self.cars[i].gap_leader = match (best, lb) {
                    (Some(a), Some(b)) if k > 0 => Gap::Time(a - b),
                    _ => Gap::None,
                };
                self.cars[i].gap_ahead = if k > 0 {
                    match (best, self.cars[order[k - 1]].best_lap) {
                        (Some(a), Some(b)) => Gap::Time(a - b),
                        _ => Gap::None,
                    }
                } else {
                    Gap::None
                };
                continue;
            }
            self.cars[i].gap_leader = if k == 0 { Gap::None } else { self.gap_between(leader, i) };
            self.cars[i].gap_ahead = if k == 0 { Gap::None } else { self.gap_between(order[k - 1], i) };
        }
    }

    /// Time gap from car `ahead` to car `behind` at the last checkpoint `behind` passed
    pub fn gap_between(&self, ahead: usize, behind: usize) -> Gap {
        let a = &self.cars[ahead];
        let b = &self.cars[behind];
        if a.finished && b.finished {
            return Gap::Time(b.finish_time + b.penalty_s - a.finish_time - a.penalty_s);
        }
        let laps = ((a.distance - b.distance) / self.track.length).floor();
        if laps >= 1.0 {
            return Gap::Laps(laps as u32);
        }
        if b.cp_last == usize::MAX || b.cp_last >= a.cp_time.len() {
            return Gap::None;
        }
        let tb = b.cp_time[b.cp_last];
        let ta = a.cp_time[b.cp_last];
        if ta.is_nan() || tb.is_nan() {
            // Fall back to distance over speed
            let v = b.vehicle.vx.max(10.0);
            return Gap::Time((a.distance - b.distance) / v);
        }
        Gap::Time((tb - ta).max(0.0))
    }

    /// The player's live delta against their best lap at the last checkpoint (s)
    pub fn live_delta(&self) -> Option<f64> {
        let p = self.player();
        if p.cp_last == usize::MAX {
            return None;
        }
        let best = *p.best_cp.get(p.cp_last)?;
        let cur = *p.lap_cp.get(p.cp_last)?;
        if best.is_nan() || cur.is_nan() {
            None
        } else {
            Some(cur - best)
        }
    }

    /// Where the ghost (the best lap) is at the player's current lap time
    pub fn ghost_pose(&self) -> Option<(Vec2, f64)> {
        let g = self.ghost.as_ref()?;
        let t = self.time - self.player().lap_start;
        let i = g.partition_point(|p| p.0 < t);
        if i == 0 || i >= g.len() {
            return None;
        }
        let (t0, p0, h0) = g[i - 1];
        let (t1, p1, h1) = g[i];
        let f = ((t - t0) / (t1 - t0).max(1e-6)).clamp(0.0, 1.0);
        Some((p0.lerp(p1, f), h0 + crate::math::wrap_angle(h1 - h0) * f))
    }

    fn update_flags(&mut self) {
        if self.flag == Flag::Chequered {
            return;
        }
        let mut yellow = None;
        for c in &self.cars {
            if c.vehicle.wheels_off == 4 && c.vehicle.speed() < 15.0 || c.vehicle.wall_impact > 3.0 {
                yellow = Some(self.track.sector_at(c.vehicle.s));
            }
        }
        self.yellow_sector = yellow;
        let p = &self.cars[self.player];
        let blue = self.config.kind == SessionKind::Race
            && self.cars.iter().any(|c| c.distance - p.distance > self.track.length * 0.5 && {
                let ds = self.track.delta(p.vehicle.s, c.vehicle.s);
                ds < 0.0 && ds > -60.0
            });
        self.flag = if blue {
            Flag::Blue
        } else if yellow.is_some() {
            Flag::Yellow
        } else {
            Flag::Green
        };
    }

    /// Puts the player back on the track (the pause menu's "Reset car")
    pub fn reset_player(&mut self) {
        let track = self.track.clone();
        let c = &mut self.cars[self.player];
        let s = c.vehicle.s;
        c.vehicle.reset_to_track(&track, s);
        c.prev_s = c.vehicle.s;
        c.lap_valid = false;
    }

    /// Standings in order, for the leaderboard and results
    pub fn standings(&self) -> Vec<usize> {
        let mut v: Vec<usize> = (0..self.cars.len()).collect();
        v.sort_by_key(|&i| self.cars[i].position);
        v
    }

    pub fn total_laps(&self) -> Option<u32> {
        match self.config.kind {
            SessionKind::Race => Some(self.config.laps),
            _ => None,
        }
    }

    /// The lap the player is on (1-based), capped at the race length
    pub fn player_lap(&self) -> u32 {
        let p = self.player();
        let l = p.laps + 1;
        self.total_laps().map(|t| l.min(t)).unwrap_or(l)
    }

    /// Time left in a timed session
    pub fn time_left(&self) -> Option<f64> {
        match self.config.kind {
            SessionKind::Qualifying => Some((self.config.minutes * 60.0 - self.time).max(0.0)),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::track::builder;

    #[test]
    fn short_race_runs_to_the_flag() {
        let track = Arc::new(builder::build("test_pad").unwrap());
        let mut cfg = SessionConfig::quick_race("gt3");
        cfg.laps = 2;
        cfg.ai_count = 4;
        let mut s = Session::new(cfg, track);
        // The player is driven by an AI of its own here
        let car = s.player().vehicle.spec.clone();
        let setup = s.player().vehicle.setup.clone();
        let mut me = crate::ai::AiDriver::new(crate::ai::DRIVERS[3].clone(), &s.track, &car, &setup, 0.7, 99);
        let mut t = 0.0;
        while s.phase != Phase::Finished && t < 600.0 {
            let tr = s.track.clone();
            let mut inp = me.drive(&s.player().vehicle, &tr, &[], DT);
            if !s.lights_out() {
                inp.throttle = 0.0;
            }
            if me.request_reset {
                s.reset_player();
            }
            s.step(inp);
            t += DT;
        }
        assert_eq!(s.phase, Phase::Finished, "race did not finish in {t} s");
        assert!(s.fastest_lap.is_some());
        let winner = s.standings()[0];
        assert!(s.cars[winner].finished);
        assert!(s.cars.iter().filter(|c| c.finished).count() >= 3);
        assert!(!s.replay.is_empty());
    }

    #[test]
    fn time_trial_sets_a_ghost() {
        let track = Arc::new(builder::build("test_pad").unwrap());
        let mut cfg = SessionConfig::quick_race("lc26");
        cfg.kind = SessionKind::TimeTrial;
        let mut s = Session::new(cfg, track);
        let car = s.player().vehicle.spec.clone();
        let setup = s.player().vehicle.setup.clone();
        let mut me = crate::ai::AiDriver::new(crate::ai::DRIVERS[0].clone(), &s.track, &car, &setup, 1.0, 5);
        let mut t = 0.0;
        while s.player().history.len() < 2 && t < 300.0 {
            let tr = s.track.clone();
            let inp = me.drive(&s.player().vehicle, &tr, &[], DT);
            s.step(inp);
            t += DT;
        }
        assert!(s.player().best_lap.is_some(), "no timed lap");
        assert!(s.ghost.is_some());
    }
}
