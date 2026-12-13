//! The application root: screens (title, race setup, garage, settings, driving, results), the shared focus model
//! (`docs/DESIGN.md` §7: up/down between rows, left/right change the value, Enter activates, Delete resets, Esc
//! steps back one level, mouse hover focuses) and the frame loop that runs the simulation.

use crate::drive::{CamMode, Drive, PAUSE_ITEMS};
use crate::hud::{self, prompt};
use crate::theme::*;
use crate::view::{paint_map, paint_world, TrackGeo};
use crate::view3d;
use gpui::prelude::*;
use gpui::*;
use librecorsa_core::math::Vec2;
use librecorsa_core::physics::aero::{self, AeroInput, Wake};
use librecorsa_core::physics::{cars, AeroPackage, Assists, CarSetup, CarSpec, Environment, ErsMode};
use librecorsa_core::race::{Gap, Phase, SessionConfig, SessionKind};
use librecorsa_core::settings::Settings;
use librecorsa_core::track::{Track, TrackRegistry};
use librecorsa_core::units::{self, Units};
use std::collections::HashMap;
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Screen {
    Title,
    Setup,
    Garage,
    Settings,
    Drive,
    Results,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Act {
    Prev,
    Next,
    Activate,
    Reset,
}

#[derive(Clone)]
pub enum RowKind {
    Header,
    Choice,
    Slider(f32),
    Toggle(bool),
    Action(ButtonKind),
}

/// One setting row: label and hint on the left, one control on the right
#[derive(Clone)]
pub struct Row {
    pub key: &'static str,
    pub label: String,
    pub hint: String,
    pub value: String,
    pub kind: RowKind,
    pub modified: bool,
}

impl Row {
    fn header(label: &str) -> Row {
        Row { key: "", label: label.into(), hint: String::new(), value: String::new(), kind: RowKind::Header, modified: false }
    }
    fn new(key: &'static str, label: &str, hint: &str, value: impl Into<String>, kind: RowKind) -> Row {
        Row { key, label: label.into(), hint: hint.into(), value: value.into(), kind, modified: false }
    }
    fn modified(mut self, m: bool) -> Row {
        self.modified = m;
        self
    }
    fn focusable(&self) -> bool {
        !matches!(self.kind, RowKind::Header)
    }
}

const TITLE_ITEMS: [(&str, &str); 6] = [
    ("Drive", "Choose a car, a circuit and a session"),
    ("Quick race", "Straight onto the grid with your last setup"),
    ("Time trial", "Alone on track, chasing your own ghost"),
    ("Garage", "Tyres, aero, suspension, brakes, energy"),
    ("Settings", "Driving aids, keyboard steering, HUD, units"),
    ("Quit", "Close LibreCorsa"),
];

pub struct LibreCorsa {
    focus: FocusHandle,
    settings: Settings,
    registry: TrackRegistry,
    cars: Vec<CarSpec>,
    tracks: HashMap<String, (Arc<Track>, Rc<TrackGeo>)>,
    track_errors: Vec<String>,
    screen: Screen,
    /// Focused row (setup, garage, settings) or menu item (title)
    sel: usize,
    title_sel: usize,
    results_sel: usize,
    /// Where Esc goes back to from the garage and settings
    back_to: Screen,
    /// Start position: back of the grid, pole or mid-field
    grid_choice: u8,
    drive: Option<Drive>,
    demo: Option<Drive>,
    notice: Option<String>,
    /// Scroll state of the focused screen's rows, so the keyboard cursor stays in view
    scroll: ScrollHandle,
    /// The 3D renderer, shared by the race and the title screen's demo
    view3d: view3d::Shared,
}

impl LibreCorsa {
    pub fn new(cx: &mut Context<Self>) -> Self {
        let settings = Settings::load();
        let roots = data_roots();
        let registry = TrackRegistry::discover(&roots);
        let mut tracks = HashMap::new();
        let mut track_errors = Vec::new();
        for e in registry.entries.iter().filter(|e| e.available()) {
            match registry.load(&e.id) {
                Ok(t) => {
                    let geo = Rc::new(TrackGeo::new(&t));
                    tracks.insert(e.id.clone(), (Arc::new(t), geo));
                }
                Err(err) => track_errors.push(format!("{}: {err}", e.name)),
            }
        }
        let mut app = LibreCorsa {
            focus: cx.focus_handle(),
            settings,
            registry,
            cars: cars::all(),
            tracks,
            track_errors,
            screen: Screen::Title,
            sel: 0,
            title_sel: 0,
            results_sel: 0,
            back_to: Screen::Title,
            grid_choice: 0,
            drive: None,
            demo: None,
            notice: None,
            scroll: ScrollHandle::new(),
            view3d: view3d::View3d::shared(),
        };
        if !app.tracks.contains_key(&app.settings.track) {
            if let Some(id) = app.track_ids().first() {
                app.settings.track = id.clone();
            }
        }
        if !app.cars.iter().any(|c| c.id == app.settings.car) {
            app.settings.car = app.cars[0].id.to_string();
        }
        app.start_demo();
        if let Ok(start) = std::env::var("LIBRECORSA_START") {
            app.debug_start(&start);
        }
        app
    }

    /// Opens a screen straight away (`LIBRECORSA_START=setup|garage|settings|race|qualifying|tt|practice|results`),
    /// optionally on autopilot (`LIBRECORSA_AUTOPILOT=1`), simulated ahead (`LIBRECORSA_SKIP=<seconds>`) and with a
    /// given camera (`LIBRECORSA_CAMERA`)
    fn debug_start(&mut self, start: &str) {
        let kind = match start {
            "setup" => return self.go(Screen::Setup),
            "garage" => return self.go(Screen::Garage),
            "settings" => return self.go(Screen::Settings),
            "qualifying" => SessionKind::Qualifying,
            "tt" => SessionKind::TimeTrial,
            "practice" => SessionKind::Practice,
            _ => SessionKind::Race,
        };
        if let Ok(l) = std::env::var("LIBRECORSA_LAPS") {
            if let Ok(l) = l.parse() {
                self.settings.laps = l;
            }
        }
        self.start_session(kind);
        if let Some(d) = self.drive.as_mut() {
            if std::env::var("LIBRECORSA_AUTOPILOT").is_ok() {
                d.toggle_autopilot();
                d.toast = None;
            }
            if let Some(secs) = std::env::var("LIBRECORSA_SKIP").ok().and_then(|s| s.parse::<f64>().ok()) {
                d.fast_forward(secs);
            }
            // LIBRECORSA_CAMERA=cockpit|tcam|chase3d|chase|fixed|wide
            if let Ok(c) = std::env::var("LIBRECORSA_CAMERA") {
                d.cam_mode = match c.as_str() {
                    "tcam" => CamMode::TCam,
                    "chase3d" => CamMode::Chase3d,
                    "chase" => CamMode::Chase,
                    "fixed" => CamMode::Fixed,
                    "wide" => CamMode::Wide,
                    _ => CamMode::Cockpit,
                };
            }
            if start == "pause" {
                d.pause = Some(0);
            }
        }
        if start == "results" {
            self.show_results();
        }
    }

    pub fn focus_handle(&self) -> &FocusHandle {
        &self.focus
    }

    fn track_ids(&self) -> Vec<String> {
        self.registry.entries.iter().filter(|e| self.tracks.contains_key(&e.id)).map(|e| e.id.clone()).collect()
    }

    fn car(&self) -> &CarSpec {
        self.cars.iter().find(|c| c.id == self.settings.car).unwrap_or(&self.cars[0])
    }

    fn car_index(&self) -> usize {
        self.cars.iter().position(|c| c.id == self.settings.car).unwrap_or(0)
    }

    fn setup(&self) -> CarSetup {
        let car = self.car();
        let mut s = self.settings.setups.get(car.id).cloned().unwrap_or_else(|| CarSetup::baseline(car));
        s.clamp_to(car);
        s
    }

    fn set_setup(&mut self, s: CarSetup) {
        let id = self.car().id.to_string();
        self.settings.setups.insert(id, s);
    }

    fn save(&mut self) {
        self.settings.sanitize();
        if let Err(e) = self.settings.save() {
            self.notice = Some(format!("Could not save the settings: {e}"));
        }
    }

    fn start_demo(&mut self) {
        let Some((track, geo)) = self.tracks.get(&self.settings.track).cloned().or_else(|| self.tracks.values().next().cloned()) else { return };
        let mut config = SessionConfig::quick_race(self.car().id);
        config.kind = SessionKind::Practice;
        config.ai_count = 5;
        config.ai_skill = 0.9;
        config.grid_slot = Some(0);
        config.seed = 3;
        let mut d = Drive::demo(config, track, geo, &self.settings);
        d.racing_line = false;
        self.demo = Some(d);
    }

    fn session_config(&self, kind: SessionKind) -> SessionConfig {
        let car = self.car().clone();
        let setup = self.setup();
        let s = &self.settings;
        let rain = s.weather_rain;
        SessionConfig {
            kind,
            laps: s.laps,
            minutes: s.qualifying_minutes,
            ai_count: if kind.has_ai() { s.ai_count } else { 0 },
            ai_skill: s.ai_skill,
            car,
            setup,
            assists: Assists { auto_shift: s.auto_shift, auto_clutch: s.auto_clutch },
            env: Environment { ambient_c: s.ambient_c, track_c: s.ambient_c + if rain { 3.0 } else { 12.0 }, water_mm: if rain { 1.2 } else { 0.0 }, wind: Vec2::ZERO },
            player_code: s.player_code.clone(),
            grid_slot: match self.grid_choice {
                0 => None,
                1 => Some(0),
                _ => Some(s.ai_count / 2),
            },
            ai_car: None,
            seed: (std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_millis() as u32).unwrap_or(1)) | 1,
        }
    }

    fn start_session(&mut self, kind: SessionKind) {
        let Some((track, geo)) = self.tracks.get(&self.settings.track).cloned() else {
            self.notice = Some("No circuit is loaded".into());
            return;
        };
        self.settings.session = kind;
        self.save();
        let config = self.session_config(kind);
        self.drive = Some(Drive::new(config, track, geo, &self.settings));
        self.screen = Screen::Drive;
    }

    fn go(&mut self, screen: Screen) {
        if matches!(self.screen, Screen::Garage | Screen::Settings) {
            self.save();
        }
        if matches!(screen, Screen::Garage | Screen::Settings) && !matches!(self.screen, Screen::Garage | Screen::Settings) {
            self.back_to = self.screen;
        }
        if screen == Screen::Title && self.demo.is_none() {
            self.start_demo();
        }
        self.screen = screen;
        self.sel = self.rows().iter().position(|r| r.focusable()).unwrap_or(0);
        self.scroll = ScrollHandle::new();
        self.notice = None;
    }

    // ── Rows per screen ────────────────────────────────────────────────────────────────────────────────────────────

    fn rows(&self) -> Vec<Row> {
        match self.screen {
            Screen::Setup => self.setup_rows(),
            Screen::Garage => self.garage_rows(),
            Screen::Settings => self.settings_rows(),
            _ => Vec::new(),
        }
    }

    fn setup_rows(&self) -> Vec<Row> {
        let s = &self.settings;
        let entry = self.registry.get(&s.track);
        let mut rows = vec![
            Row::header("Session"),
            Row::new("session", "Session", "Race, qualifying, time trial or free practice", s.session.label(), RowKind::Choice),
            Row::new("car", "Car", "Q / E also switch car", self.car().name, RowKind::Choice),
            Row::new("track", "Circuit", entry.map(|e| e.country.as_str()).unwrap_or(""), entry.map(|e| e.name.clone()).unwrap_or_default(), RowKind::Choice),
        ];
        match s.session {
            SessionKind::Race => rows.push(Row::new("laps", "Laps", "Race distance", format!("{}", s.laps), RowKind::Slider(s.laps as f32 / 50.0))),
            SessionKind::Qualifying => rows.push(Row::new("minutes", "Length", "Qualifying session", format!("{:.0} min", s.qualifying_minutes), RowKind::Slider((s.qualifying_minutes / 60.0) as f32))),
            _ => {}
        }
        if s.session.has_ai() {
            rows.push(Row::new("ai_count", "Opponents", "AI drivers on track", format!("{}", s.ai_count), RowKind::Slider(s.ai_count as f32 / librecorsa_core::ai::DRIVERS.len() as f32)));
            rows.push(Row::new("ai_skill", "AI skill", "How close the field drives to the limit", format!("{:.0} %", s.ai_skill * 100.0), RowKind::Slider(s.ai_skill as f32)));
        }
        if s.session == SessionKind::Race {
            rows.push(Row::new("grid", "Start from", "Grid slot", ["Back of the grid", "Pole position", "Mid-field"][self.grid_choice as usize], RowKind::Choice));
        }
        rows.push(Row::header("Conditions"));
        rows.push(Row::new("rain", "Weather", "Standing water changes grip and the best tyre", if s.weather_rain { "Wet" } else { "Dry" }, RowKind::Choice));
        rows.push(Row::new(
            "ambient",
            "Air temperature",
            "Track is warmer in the sun",
            format!("{:.0} {}", s.units.temp(s.ambient_c), s.units.temp_label()),
            RowKind::Slider(((s.ambient_c - 5.0) / 35.0) as f32),
        ));
        rows.push(Row::header("Assists"));
        rows.push(Row::new("auto_shift", "Automatic gears", "Off: E / Q shift", "", RowKind::Toggle(s.auto_shift)));
        rows.push(Row::new("auto_clutch", "Automatic clutch", "Off: C is the clutch pedal", "", RowKind::Toggle(s.auto_clutch)));
        rows.push(Row::header(""));
        rows.push(Row::new("garage", "Garage", "Tune this car before the start", "", RowKind::Action(ButtonKind::Secondary)));
        rows.push(Row::new("start", "Start", "", "", RowKind::Action(ButtonKind::Primary)));
        rows
    }

    fn garage_rows(&self) -> Vec<Row> {
        let car = self.car();
        let st = self.setup();
        let base = CarSetup::baseline(car);
        let pct = |v: f64| format!("{:+.0} %", (v - 1.0) * 100.0);
        let frac = |v: f64, lo: f64, hi: f64| ((v - lo) / (hi - lo)) as f32;
        let mut rows = vec![
            Row::header("Tyres"),
            Row::new("compound", "Compound", "Softer grips more and wears faster", st.compound.label(), RowKind::Choice).modified(st.compound != base.compound),
            Row::new("pressure", "Cold pressure", "Against the tyre's reference pressure", format!("{:+.1} psi", st.pressure_delta_psi), RowKind::Slider(frac(st.pressure_delta_psi, -3.0, 3.0)))
                .modified(st.pressure_delta_psi != base.pressure_delta_psi),
            Row::new("camber_f", "Camber front", "More negative: more cornering grip, less braking", format!("{:+.1}°", st.camber_front_deg), RowKind::Slider(frac(st.camber_front_deg, -1.5, 1.5)))
                .modified(st.camber_front_deg != base.camber_front_deg),
            Row::new("camber_r", "Camber rear", "", format!("{:+.1}°", st.camber_rear_deg), RowKind::Slider(frac(st.camber_rear_deg, -1.5, 1.5))).modified(st.camber_rear_deg != base.camber_rear_deg),
            Row::header("Aero"),
            Row::new("aero", "Aero package", "Wing angles: low drag, balanced or high downforce", st.aero.label(), RowKind::Choice).modified(st.aero != base.aero),
            Row::new("wing_trim", "Front wing trim", "Moves the balance forward or back", format!("{:+.1}°", st.front_wing_trim_deg), RowKind::Slider(frac(st.front_wing_trim_deg, -3.0, 3.0)))
                .modified(st.front_wing_trim_deg != base.front_wing_trim_deg),
            Row::new("ride_f", "Ride height front", "Lower: more ground effect, more bottoming", format!("{:+.0} mm", st.ride_front_mm), RowKind::Slider(frac(st.ride_front_mm, -10.0, 20.0)))
                .modified(st.ride_front_mm != base.ride_front_mm),
            Row::new("ride_r", "Ride height rear", "", format!("{:+.0} mm", st.ride_rear_mm), RowKind::Slider(frac(st.ride_rear_mm, -10.0, 20.0))).modified(st.ride_rear_mm != base.ride_rear_mm),
            Row::header("Suspension"),
            Row::new("spring_f", "Springs front", "Against the car's baseline", pct(st.spring_front), RowKind::Slider(frac(st.spring_front, 0.6, 1.4))).modified(st.spring_front != base.spring_front),
            Row::new("spring_r", "Springs rear", "", pct(st.spring_rear), RowKind::Slider(frac(st.spring_rear, 0.6, 1.4))).modified(st.spring_rear != base.spring_rear),
            Row::new("arb_f", "Anti-roll bar front", "Stiffer front: more understeer", pct(st.arb_front), RowKind::Slider(frac(st.arb_front, 0.6, 1.4))).modified(st.arb_front != base.arb_front),
            Row::new("arb_r", "Anti-roll bar rear", "Stiffer rear: more oversteer", pct(st.arb_rear), RowKind::Slider(frac(st.arb_rear, 0.6, 1.4))).modified(st.arb_rear != base.arb_rear),
            Row::new("diff_power", "Differential on power", "Locks the rear on the throttle", format!("{:.0} %", st.diff_power * 100.0), RowKind::Slider(st.diff_power as f32)).modified(st.diff_power != base.diff_power),
            Row::new("diff_coast", "Differential off power", "Stability on the way into a corner", format!("{:.0} %", st.diff_coast * 100.0), RowKind::Slider(st.diff_coast as f32)).modified(st.diff_coast != base.diff_coast),
            Row::header("Brakes"),
            Row::new("bias", "Brake bias", "Front share; [ ] change it while driving", format!("{:.1} % front", st.brake_bias * 100.0), RowKind::Slider(frac(st.brake_bias, 0.45, 0.70)))
                .modified((st.brake_bias - base.brake_bias).abs() > 1e-9),
            Row::new("pressure_b", "Brake pressure", "Peak line pressure at full pedal", format!("{:.0} %", st.brake_pressure * 100.0), RowKind::Slider(frac(st.brake_pressure, 0.7, 1.0)))
                .modified(st.brake_pressure != base.brake_pressure),
            Row::new("abs", "ABS", "0 is off", format!("{}", st.abs), RowKind::Slider(st.abs as f32 / 10.0)).modified(st.abs != base.abs),
            Row::header("Power"),
            Row::new("tc", "Traction control", "0 is off; 1 / 2 change it while driving", format!("{}", st.tc), RowKind::Slider(st.tc as f32 / 10.0)).modified(st.tc != base.tc),
            Row::new("fuel", "Fuel", "Every kilogram costs lap time", format!("{:.0} kg", st.fuel_kg), RowKind::Slider((st.fuel_kg / car.fuel_tank_kg.max(1.0)) as f32)).modified(st.fuel_kg != base.fuel_kg),
        ];
        if car.ers.is_some() {
            rows.push(Row::new("ers", "ERS mode", "Deploy and harvest; M cycles it while driving", st.ers_mode.label(), RowKind::Choice).modified(st.ers_mode != base.ers_mode));
        }
        rows.push(Row::header(""));
        rows.push(Row::new("reset_all", "Reset setup", "Back to the car's baseline", "", RowKind::Action(ButtonKind::Danger)));
        rows.push(Row::new("back", "Done", "", "", RowKind::Action(ButtonKind::Primary)));
        rows
    }

    fn settings_rows(&self) -> Vec<Row> {
        let s = &self.settings;
        let d = Settings::default();
        vec![
            Row::header("Driver"),
            Row::new("code", "Driver code", "Three letters: type them while this row is focused", s.player_code.clone(), RowKind::Choice),
            Row::new("units", "Units", "Speed, temperature and distance", s.units.label(), RowKind::Choice).modified(s.units != d.units),
            Row::header("Keyboard driving"),
            Row::new("steer_speed", "Steering speed", "How fast the wheel turns toward lock", format!("{:.1}×", s.steer_speed), RowKind::Slider(((s.steer_speed - 0.3) / 2.7) as f32)).modified(s.steer_speed != d.steer_speed),
            Row::new("steer_return", "Steering return", "How fast it centres when released", format!("{:.1}×", s.steer_return), RowKind::Slider(((s.steer_return - 0.3) / 2.7) as f32)).modified(s.steer_return != d.steer_return),
            Row::new("speed_sens", "Speed sensitivity", "Less lock at speed", format!("{:.0} %", s.speed_sensitivity * 100.0), RowKind::Slider(s.speed_sensitivity as f32)).modified(s.speed_sensitivity != d.speed_sensitivity),
            Row::new("throttle_ramp", "Throttle ramp", "Pedal travel speed", format!("{:.1}×", s.throttle_ramp), RowKind::Slider(((s.throttle_ramp - 0.3) / 2.7) as f32)).modified(s.throttle_ramp != d.throttle_ramp),
            Row::new("brake_ramp", "Brake ramp", "", format!("{:.1}×", s.brake_ramp), RowKind::Slider(((s.brake_ramp - 0.3) / 2.7) as f32)).modified(s.brake_ramp != d.brake_ramp),
            Row::new("auto_shift", "Automatic gears", "", "", RowKind::Toggle(s.auto_shift)).modified(s.auto_shift != d.auto_shift),
            Row::new("auto_clutch", "Automatic clutch", "", "", RowKind::Toggle(s.auto_clutch)).modified(s.auto_clutch != d.auto_clutch),
            Row::header("HUD"),
            Row::new("show_leaderboard", "Standings", "J toggles it while driving", "", RowKind::Toggle(s.show_leaderboard)).modified(s.show_leaderboard != d.show_leaderboard),
            Row::new("show_minimap", "Minimap", "", "", RowKind::Toggle(s.show_minimap)).modified(s.show_minimap != d.show_minimap),
            Row::new("show_inputs", "Inputs and g-meter", "", "", RowKind::Toggle(s.show_inputs)).modified(s.show_inputs != d.show_inputs),
            Row::new("show_telemetry", "Telemetry", "Aero, ride height, slip and frame time", "", RowKind::Toggle(s.show_telemetry)).modified(s.show_telemetry != d.show_telemetry),
            Row::new("show_ghost", "Ghost", "Your best lap on track", "", RowKind::Toggle(s.show_ghost)).modified(s.show_ghost != d.show_ghost),
            Row::new("show_racing_line", "Racing line", "R toggles it while driving", "", RowKind::Toggle(s.show_racing_line)).modified(s.show_racing_line != d.show_racing_line),
            Row::new("hud_scale", "HUD size", "", format!("{:.0} %", s.hud_scale * 100.0), RowKind::Slider(((s.hud_scale - 0.7) / 0.8) as f32)).modified(s.hud_scale != d.hud_scale),
            Row::header("Camera"),
            Row::new("view_3d", "3D view", "Cockpit, T-cam and chase cameras; off: the map from above", "", RowKind::Toggle(s.view_3d)).modified(s.view_3d != d.view_3d),
            Row::new("render_scale", "3D resolution", "Lower it if the frame rate drops", format!("{:.0} %", s.render_scale * 100.0), RowKind::Slider(((s.render_scale - 0.5) / 0.5) as f32)).modified(s.render_scale != d.render_scale),
            Row::new("shadows", "Shadows", "The sun's shadows in the 3D view", "", RowKind::Toggle(s.shadows)).modified(s.shadows != d.shadows),
            Row::new("camera_rotates", "Map rotates", "The top-down map turns with the car; V cycles the cameras", "", RowKind::Toggle(s.camera_rotates)).modified(s.camera_rotates != d.camera_rotates),
            Row::new("camera_zoom", "Zoom", "- and = while driving", format!("{:.0} %", s.camera_zoom * 100.0), RowKind::Slider(((s.camera_zoom - 0.4) / 2.6) as f32)).modified(s.camera_zoom != d.camera_zoom),
            Row::header(""),
            Row::new("reset_settings", "Reset settings", "Everything back to the defaults (setups are kept)", "", RowKind::Action(ButtonKind::Danger)),
            Row::new("back", "Done", "", "", RowKind::Action(ButtonKind::Primary)),
        ]
    }

    // ── Applying a row action ──────────────────────────────────────────────────────────────────────────────────────

    fn row_act(&mut self, index: usize, act: Act) {
        let rows = self.rows();
        let Some(row) = rows.get(index) else { return };
        if !row.focusable() {
            return;
        }
        self.sel = index;
        let key = row.key;
        match self.screen {
            Screen::Setup => self.apply_setup(key, act),
            Screen::Garage => self.apply_garage(key, act),
            Screen::Settings => self.apply_settings(key, act),
            _ => {}
        }
    }

    fn apply_setup(&mut self, key: &str, act: Act) {
        let dir = match act {
            Act::Prev => -1,
            Act::Next | Act::Activate => 1,
            Act::Reset => 0,
        };
        let s = &mut self.settings;
        match key {
            "session" => {
                let all = SessionKind::ALL;
                let i = all.iter().position(|k| *k == s.session).unwrap_or(0) as i32;
                s.session = all[(i + dir).rem_euclid(all.len() as i32) as usize];
            }
            "car" => self.cycle_car(dir),
            "track" => {
                let ids = self.track_ids();
                if !ids.is_empty() {
                    let i = ids.iter().position(|t| *t == self.settings.track).unwrap_or(0) as i32;
                    self.settings.track = ids[(i + dir).rem_euclid(ids.len() as i32) as usize].clone();
                }
            }
            "laps" => s.laps = (s.laps as i32 + dir).clamp(1, 50) as u32,
            "minutes" => s.qualifying_minutes = (s.qualifying_minutes + 1.0 * dir as f64).clamp(2.0, 60.0),
            "ai_count" => s.ai_count = (s.ai_count as i32 + dir).clamp(0, librecorsa_core::ai::DRIVERS.len() as i32) as usize,
            "ai_skill" => s.ai_skill = (s.ai_skill + 0.05 * dir as f64).clamp(0.0, 1.0),
            "grid" => self.grid_choice = (self.grid_choice as i32 + dir).rem_euclid(3) as u8,
            "rain" => s.weather_rain = !s.weather_rain,
            "ambient" => s.ambient_c = (s.ambient_c + dir as f64).clamp(5.0, 40.0),
            "auto_shift" => s.auto_shift = !s.auto_shift,
            "auto_clutch" => s.auto_clutch = !s.auto_clutch,
            "garage" if act == Act::Activate => self.go(Screen::Garage),
            "start" if act == Act::Activate => {
                let k = self.settings.session;
                self.start_session(k);
            }
            _ => {}
        }
    }

    fn cycle_car(&mut self, dir: i32) {
        let i = self.car_index() as i32;
        let n = self.cars.len() as i32;
        self.settings.car = self.cars[(i + dir).rem_euclid(n) as usize].id.to_string();
    }

    fn apply_garage(&mut self, key: &str, act: Act) {
        let car = self.car().clone();
        let base = CarSetup::baseline(&car);
        let mut st = self.setup();
        let d = match act {
            Act::Prev => -1.0,
            Act::Next | Act::Activate => 1.0,
            Act::Reset => 0.0,
        };
        let reset = act == Act::Reset;
        macro_rules! step {
            ($field:ident, $inc:expr, $lo:expr, $hi:expr) => {
                st.$field = if reset { base.$field } else { (st.$field + d * $inc).clamp($lo, $hi) }
            };
        }
        match key {
            "compound" => {
                let list = car.compounds();
                let i = list.iter().position(|c| *c == st.compound).unwrap_or(0) as i32;
                st.compound = if reset { base.compound } else { list[(i + d as i32).rem_euclid(list.len() as i32) as usize] };
            }
            "pressure" => step!(pressure_delta_psi, 0.2, -3.0, 3.0),
            "camber_f" => step!(camber_front_deg, 0.1, -1.5, 1.5),
            "camber_r" => step!(camber_rear_deg, 0.1, -1.5, 1.5),
            "aero" => {
                let all = AeroPackage::ALL;
                let i = all.iter().position(|a| *a == st.aero).unwrap_or(1) as i32;
                st.aero = if reset { base.aero } else { all[(i + d as i32).clamp(0, 2) as usize] };
            }
            "wing_trim" => step!(front_wing_trim_deg, 0.25, -3.0, 3.0),
            "ride_f" => step!(ride_front_mm, 1.0, -10.0, 20.0),
            "ride_r" => step!(ride_rear_mm, 1.0, -10.0, 20.0),
            "spring_f" => step!(spring_front, 0.05, 0.6, 1.4),
            "spring_r" => step!(spring_rear, 0.05, 0.6, 1.4),
            "arb_f" => step!(arb_front, 0.05, 0.6, 1.4),
            "arb_r" => step!(arb_rear, 0.05, 0.6, 1.4),
            "diff_power" => step!(diff_power, 0.05, 0.0, 1.0),
            "diff_coast" => step!(diff_coast, 0.05, 0.0, 1.0),
            "bias" => step!(brake_bias, 0.005, 0.45, 0.70),
            "pressure_b" => step!(brake_pressure, 0.02, 0.7, 1.0),
            "fuel" => step!(fuel_kg, 1.0, 1.0, car.fuel_tank_kg),
            "abs" => st.abs = if reset { base.abs } else { (st.abs as i32 + d as i32).clamp(0, 10) as u8 },
            "tc" => st.tc = if reset { base.tc } else { (st.tc as i32 + d as i32).clamp(0, 10) as u8 },
            "ers" => {
                let all = ErsMode::ALL;
                let i = all.iter().position(|m| *m == st.ers_mode).unwrap_or(0) as i32;
                st.ers_mode = if reset { base.ers_mode } else { all[(i + d as i32).rem_euclid(all.len() as i32) as usize] };
            }
            "reset_all" if act == Act::Activate => {
                st = base.clone();
                self.notice = Some(format!("{} setup reset to baseline", car.name));
            }
            "back" if act == Act::Activate => {
                let to = self.back_to;
                self.go(to);
                return;
            }
            _ => {}
        }
        // Fixed-step sliders: avoid 0.30000000000000004 in the file
        for v in [&mut st.pressure_delta_psi, &mut st.camber_front_deg, &mut st.camber_rear_deg, &mut st.front_wing_trim_deg, &mut st.spring_front, &mut st.spring_rear, &mut st.arb_front, &mut st.arb_rear, &mut st.diff_power, &mut st.diff_coast, &mut st.brake_pressure] {
            *v = (*v * 100.0).round() / 100.0;
        }
        st.brake_bias = (st.brake_bias * 1000.0).round() / 1000.0;
        st.clamp_to(&car);
        self.set_setup(st);
    }

    fn apply_settings(&mut self, key: &str, act: Act) {
        let d = match act {
            Act::Prev => -1.0,
            Act::Next | Act::Activate => 1.0,
            Act::Reset => 0.0,
        };
        let reset = act == Act::Reset;
        let def = Settings::default();
        let s = &mut self.settings;
        macro_rules! slide {
            ($field:ident, $inc:expr, $lo:expr, $hi:expr) => {
                s.$field = if reset { def.$field } else { ((s.$field + d * $inc).clamp($lo, $hi) * 100.0).round() / 100.0 }
            };
        }
        macro_rules! toggle {
            ($field:ident) => {
                s.$field = if reset { def.$field } else { !s.$field }
            };
        }
        match key {
            "code" if reset => s.player_code = def.player_code.clone(),
            "units" => s.units = if reset { def.units } else if s.units == Units::Metric { Units::Imperial } else { Units::Metric },
            "steer_speed" => slide!(steer_speed, 0.1, 0.3, 3.0),
            "steer_return" => slide!(steer_return, 0.1, 0.3, 3.0),
            "speed_sens" => slide!(speed_sensitivity, 0.05, 0.0, 1.0),
            "throttle_ramp" => slide!(throttle_ramp, 0.1, 0.3, 3.0),
            "brake_ramp" => slide!(brake_ramp, 0.1, 0.3, 3.0),
            "auto_shift" => toggle!(auto_shift),
            "auto_clutch" => toggle!(auto_clutch),
            "show_leaderboard" => toggle!(show_leaderboard),
            "show_minimap" => toggle!(show_minimap),
            "show_inputs" => toggle!(show_inputs),
            "show_telemetry" => toggle!(show_telemetry),
            "show_ghost" => toggle!(show_ghost),
            "show_racing_line" => toggle!(show_racing_line),
            "hud_scale" => slide!(hud_scale, 0.05, 0.7, 1.5),
            "camera_rotates" => toggle!(camera_rotates),
            "view_3d" => toggle!(view_3d),
            "render_scale" => slide!(render_scale, 0.05, 0.5, 1.0),
            "shadows" => toggle!(shadows),
            "camera_zoom" => slide!(camera_zoom, 0.1, 0.4, 3.0),
            "reset_settings" if act == Act::Activate => {
                let setups = std::mem::take(&mut s.setups);
                *s = Settings { setups, ..Settings::default() };
                self.notice = Some("Settings reset".into());
            }
            "back" if act == Act::Activate => {
                let to = self.back_to;
                self.go(to);
                return;
            }
            _ => {}
        }
        self.save();
    }

    fn move_sel(&mut self, dir: i32) {
        let rows = self.rows();
        if rows.is_empty() {
            return;
        }
        let n = rows.len() as i32;
        let mut i = self.sel as i32;
        for _ in 0..n {
            i = (i + dir).rem_euclid(n);
            if rows[i as usize].focusable() {
                break;
            }
        }
        self.sel = i as usize;
        self.scroll.scroll_to_item(self.sel);
    }

    // ── Keyboard ───────────────────────────────────────────────────────────────────────────────────────────────────

    fn on_key_down(&mut self, ev: &KeyDownEvent, window: &mut Window, cx: &mut Context<Self>) {
        let key = ev.keystroke.key.to_lowercase();
        let key = key.as_str();
        let held = ev.is_held;
        match self.screen {
            Screen::Title => match key {
                "up" | "w" => self.title_sel = (self.title_sel + TITLE_ITEMS.len() - 1) % TITLE_ITEMS.len(),
                "down" | "s" => self.title_sel = (self.title_sel + 1) % TITLE_ITEMS.len(),
                "enter" | "space" if !held => self.title_action(self.title_sel, window, cx),
                "escape" => self.title_sel = TITLE_ITEMS.len() - 1,
                _ => {}
            },
            Screen::Setup | Screen::Garage | Screen::Settings => {
                let typing = self.screen == Screen::Settings && self.rows().get(self.sel).map(|r| r.key) == Some("code");
                if typing && key.len() == 1 && key.chars().all(|c| c.is_ascii_alphanumeric()) && !held {
                    let mut code = self.settings.player_code.clone();
                    if code.len() >= 3 || code == "YOU" {
                        code.clear();
                    }
                    code.push_str(&key.to_uppercase());
                    self.settings.player_code = code;
                    self.save();
                } else if typing && key == "backspace" {
                    self.settings.player_code.pop();
                    if self.settings.player_code.is_empty() {
                        self.settings.player_code = "YOU".into();
                    }
                    self.save();
                } else {
                    match key {
                        "up" | "w" => self.move_sel(-1),
                        "down" | "s" => self.move_sel(1),
                        "left" | "a" => self.row_act(self.sel, Act::Prev),
                        "right" | "d" => self.row_act(self.sel, Act::Next),
                        "enter" | "space" if !held => {
                            let is_action = matches!(self.rows().get(self.sel).map(|r| r.kind.clone()), Some(RowKind::Action(_)) | Some(RowKind::Toggle(_)));
                            if is_action || self.screen != Screen::Setup {
                                self.row_act(self.sel, Act::Activate)
                            } else {
                                let k = self.settings.session;
                                self.start_session(k);
                            }
                        }
                        "delete" | "backspace" | "x" if !held => self.row_act(self.sel, Act::Reset),
                        "q" if self.screen != Screen::Settings => self.cycle_car(-1),
                        "e" if self.screen != Screen::Settings => self.cycle_car(1),
                        "escape" if !held => {
                            let to = if self.screen == Screen::Setup { Screen::Title } else { self.back_to };
                            self.go(to);
                        }
                        _ => {}
                    }
                }
            }
            Screen::Drive => {
                if let Some(d) = self.drive.as_mut() {
                    if let Some(sel) = d.pause {
                        if matches!(key, "enter" | "space") && !held {
                            self.pause_action(sel);
                        } else if key == "t" && !held {
                            self.pause_action(3);
                        } else {
                            d.key_down(key, held);
                        }
                    } else if key == "enter" && !held && (d.session.player().finished || d.session.phase == Phase::Finished) {
                        self.show_results();
                    } else {
                        d.key_down(key, held);
                    }
                }
            }
            Screen::Results => {
                let replaying = self.drive.as_ref().is_some_and(|d| d.replay.is_some());
                if replaying {
                    if let Some(d) = self.drive.as_mut() {
                        d.key_down(key, held);
                    }
                } else {
                    match key {
                        "left" | "up" => self.results_sel = (self.results_sel + 2) % 3,
                        "right" | "down" => self.results_sel = (self.results_sel + 1) % 3,
                        "enter" | "space" if !held => self.results_action(self.results_sel),
                        "t" if !held => self.results_action(0),
                        "escape" if !held => self.results_action(2),
                        _ => {}
                    }
                }
            }
        }
        cx.notify();
    }

    fn on_key_up(&mut self, ev: &KeyUpEvent, _window: &mut Window, cx: &mut Context<Self>) {
        let key = ev.keystroke.key.to_lowercase();
        if let Some(d) = self.drive.as_mut() {
            d.key_up(&key);
        }
        cx.notify();
    }

    fn title_action(&mut self, i: usize, _window: &mut Window, cx: &mut Context<Self>) {
        match i {
            0 => self.go(Screen::Setup),
            1 => self.start_session(SessionKind::Race),
            2 => self.start_session(SessionKind::TimeTrial),
            3 => self.go(Screen::Garage),
            4 => self.go(Screen::Settings),
            _ => {
                self.save();
                cx.quit();
            }
        }
    }

    fn pause_action(&mut self, i: usize) {
        let Some(d) = self.drive.as_mut() else { return };
        match PAUSE_ITEMS.get(i).copied() {
            Some("Resume") => d.resume(),
            Some("Reset car") => {
                d.session.reset_player();
                d.resume();
            }
            Some("Restart session") => d.restart(),
            Some("Watch replay") => d.open_replay(),
            Some("Quit to menu") => {
                self.drive = None;
                self.go(Screen::Title);
            }
            _ => {}
        }
    }

    fn show_results(&mut self) {
        if let Some(d) = self.drive.as_mut() {
            d.pause = None;
            d.replay = None;
        }
        self.results_sel = 1;
        self.screen = Screen::Results;
    }

    fn results_action(&mut self, i: usize) {
        match i {
            0 => {
                if let Some(d) = self.drive.as_mut() {
                    d.open_replay();
                }
            }
            1 => {
                if let Some(d) = self.drive.as_mut() {
                    d.restart();
                    self.screen = Screen::Drive;
                }
            }
            _ => {
                self.drive = None;
                self.go(Screen::Title);
            }
        }
    }

    // ── Rendering ──────────────────────────────────────────────────────────────────────────────────────────────────

    /// The world under the HUD: the 3D view for the 3D cameras, else (or if the GPU will not have it) the map
    fn world_canvas(d: &mut Drive, v3: &view3d::Shared) -> impl IntoElement {
        let use_3d = d.cam_mode.is_3d() && d.settings.view_3d && v3.borrow().failed.is_none();
        if d.cam_mode.is_3d() && v3.borrow().failed.is_some() {
            // The GPU would not draw it: back to the map, and leave the 3D cameras out of the cycle
            d.cam_mode = CamMode::Chase;
            d.settings.view_3d = false;
        }
        let frame3d = use_3d.then(|| {
            let (cars, camera, lights) = d.scene3d();
            view3d::Frame3d {
                track: d.session.track.clone(),
                cars,
                camera,
                lights,
                time: d.session.time as f32,
                render_scale: d.settings.render_scale as f32,
                shadows: d.settings.shadows,
            }
        });
        let v3 = v3.clone();
        let geo = d.geo.clone();
        let chase = d.cam_mode == CamMode::Chase && d.replay.is_none();
        let scene = d.scene(d.camera(point(px(0.0), px(0.0)), 0.0));
        canvas(
            move |_, _, _| {},
            move |bounds, _, window, cx| {
                if let Some(f) = &frame3d {
                    if view3d::paint(&v3, f, bounds, window, cx) {
                        return;
                    }
                }
                let mut scene = scene;
                let c = bounds.center();
                scene.cam.origin = if chase { point(c.x, c.y + bounds.size.height * 0.16) } else { c };
                paint_world(bounds, &geo, &scene, window, cx);
            },
        )
        .absolute()
        .size_full()
    }

    fn render_title(&mut self, cx: &mut Context<Self>) -> Div {
        let mut menu = div().flex().flex_col().gap(px(10.0)).w(px(420.0));
        for (i, (name, hint)) in TITLE_ITEMS.iter().enumerate() {
            let focused = i == self.title_sel;
            let kind = if i == 0 { ButtonKind::Primary } else { ButtonKind::Secondary };
            let (bg, fg) = match (kind, focused) {
                (ButtonKind::Primary, _) => (hex(VOLT), hex(VOID)),
                (_, true) => (hex(TITANIUM), hex(CHALK)),
                _ => (hexa(CARBON, 0.82), hex(FOG)),
            };
            menu = menu.child(
                div()
                    .id(("title", i))
                    .h(px(60.0))
                    .px(px(22.0))
                    .flex()
                    .items_center()
                    .gap(px(14.0))
                    .rounded(px(R_ROW))
                    .bg(bg)
                    .border_2()
                    .border_color(if focused { if i == 0 { hex(CHALK) } else { hex(VOLT) } } else { whitea(0.06) })
                    .cursor_pointer()
                    .on_mouse_move(cx.listener(move |this, _: &MouseMoveEvent, _, cx| {
                        if this.title_sel != i {
                            this.title_sel = i;
                            cx.notify();
                        }
                    }))
                    .on_click(cx.listener(move |this, _, window, cx| {
                        this.title_action(i, window, cx);
                        cx.notify();
                    }))
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .child(display(20.0, *name).text_color(fg))
                            .child(ui(12.0, FontWeight::MEDIUM).text_color(if i == 0 { hexa(VOID, 0.7) } else { hex(SLATE) }).child(*hint)),
                    )
                    .child(div().flex_1())
                    .when(focused, |e| e.child(keycap("Enter", i == 0))),
            );
        }
        let car = self.car();
        let entry = self.registry.get(&self.settings.track);
        let geo = self.tracks.get(&self.settings.track).map(|t| t.1.clone());
        let current = card()
            .w(px(380.0))
            .p(px(18.0))
            .flex()
            .flex_col()
            .gap(px(12.0))
            .child(label("Ready to drive"))
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap(px(10.0))
                    .child(div().w(px(4.0)).h(px(34.0)).rounded(px(2.0)).bg(hex(class_color(car.class))))
                    .child(div().flex().flex_col().child(ui(15.0, FontWeight::SEMIBOLD).text_color(hex(CHALK)).child(car.name)).child(ui(12.0, FontWeight::NORMAL).text_color(hex(SLATE)).child(format!("{} · {:.0} kW · {:.0} kg", car.class.label(), car.peak_power_kw(), car.mass_kg)))),
            )
            .when_some(geo, |e, g| {
                e.child(
                    well().h(px(170.0)).child(canvas(|_, _, _| {}, move |b, _, w, _| paint_map(b, &g, &[], true, 2.5, w)).size_full()),
                )
            })
            .when_some(entry, |e, en| {
                e.child(div().flex().flex_col().child(ui(15.0, FontWeight::SEMIBOLD).text_color(hex(CHALK)).child(en.name.clone())).child(ui(12.0, FontWeight::NORMAL).text_color(hex(SLATE)).child(format!(
                    "{} · {:.2} km · {} turns · {}",
                    en.country,
                    en.length_m / 1000.0,
                    en.turns,
                    if en.clockwise { "clockwise" } else { "anticlockwise" }
                ))))
            });
        let v3 = self.view3d.clone();
        div()
            .size_full()
            .relative()
            .when_some(self.demo.as_mut().map(|d| Self::world_canvas(d, &v3)), |e, c| e.child(c))
            .child(div().absolute().inset_0().bg(linear_gradient(90.0, linear_color_stop(hexa(VOID, 0.96), 0.0), linear_color_stop(hexa(VOID, 0.2), 0.75))))
            .child(
                div()
                    .absolute()
                    .inset_0()
                    .flex()
                    .flex_col()
                    .justify_center()
                    .px(px(72.0))
                    .gap(px(28.0))
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .gap(px(6.0))
                            .child(div().flex().child(display(92.0, "Libre").text_color(hex(CHALK))).child(display(92.0, "Corsa").text_color(hex(VOLT))))
                            .child(ui(16.0, FontWeight::MEDIUM).text_color(hex(FOG)).child("Open-source racing simulator · Rust and gpui edition")),
                    )
                    .child(menu),
            )
            .child(div().absolute().right(px(40.0)).bottom(px(80.0)).child(current))
            .child(footer(&[("↑ ↓", "Move"), ("Enter", "Select"), ("Esc", "Quit")], self.notice.clone()))
    }

    fn render_rows(&self, rows: &[Row], cx: &mut Context<Self>) -> Stateful<Div> {
        let mut col = div().id("rows").size_full().overflow_y_scroll().track_scroll(&self.scroll).flex().flex_col().gap(px(4.0));
        for (i, r) in rows.iter().enumerate() {
            if let RowKind::Header = r.kind {
                col = col.child(div().flex_shrink_0().pt(px(if i == 0 { 0.0 } else { 14.0 })).pb(px(4.0)).px(px(4.0)).child(label(r.label.clone())));
                continue;
            }
            let focused = i == self.sel;
            if let RowKind::Action(kind) = r.kind {
                let key = if focused { Some("Enter") } else { None };
                let mut b = button(("row-btn", i), &r.label, kind, if kind == ButtonKind::Primary { 52.0 } else { 44.0 }, key)
                    .on_mouse_move(cx.listener(move |this, _: &MouseMoveEvent, _, cx| {
                        if this.sel != i {
                            this.sel = i;
                            cx.notify();
                        }
                    }))
                    .on_click(cx.listener(move |this, _, _, cx| {
                        this.row_act(i, Act::Activate);
                        cx.notify();
                    }));
                if focused {
                    b = b.border_2().border_color(if kind == ButtonKind::Primary { hex(CHALK) } else { hex(VOLT) });
                }
                col = col.child(div().flex_shrink_0().pt(px(6.0)).child(b));
                continue;
            }
            let control: AnyElement = match &r.kind {
                RowKind::Toggle(on) => {
                    let on = *on;
                    div()
                        .w(px(52.0))
                        .h(px(30.0))
                        .rounded(px(R_PILL))
                        .bg(if on { hex(VOLT) } else { hex(LINE) })
                        .p(px(3.0))
                        .flex()
                        .when(on, |e| e.justify_end())
                        .child(div().size(px(24.0)).rounded(px(12.0)).bg(if on { hex(VOID) } else { hex(SLATE) }))
                        .into_any_element()
                }
                RowKind::Slider(f) => div()
                    .flex()
                    .items_center()
                    .gap(px(12.0))
                    .child(arrow(("prev", i), "‹", cx, move |this| this.row_act(i, Act::Prev)))
                    .child(div().flex().flex_col().items_end().gap(px(5.0)).child(mono(14.0, FontWeight::BOLD).text_color(hex(CHALK)).child(r.value.clone())).child(meter(*f, if focused { VOLT } else { FOG }, 150.0)))
                    .child(arrow(("next", i), "›", cx, move |this| this.row_act(i, Act::Next)))
                    .into_any_element(),
                _ => div()
                    .flex()
                    .items_center()
                    .gap(px(12.0))
                    .child(arrow(("prev", i), "‹", cx, move |this| this.row_act(i, Act::Prev)))
                    .child(div().min_w(px(150.0)).flex().justify_center().child(ui(15.0, FontWeight::SEMIBOLD).text_color(hex(CHALK)).child(r.value.clone())))
                    .child(arrow(("next", i), "›", cx, move |this| this.row_act(i, Act::Next)))
                    .into_any_element(),
            };
            let is_toggle = matches!(r.kind, RowKind::Toggle(_));
            col = col.child(
                div()
                    .id(("row", i))
                    .flex_shrink_0()
                    .h(px(56.0))
                    .px(px(16.0))
                    .flex()
                    .items_center()
                    .gap(px(12.0))
                    .rounded(px(R_ROW))
                    .border_2()
                    .border_color(if focused { hex(VOLT) } else { hexa(0, 0.0) })
                    .bg(if focused { hexa(VOLT, 0.06) } else { hexa(CARBON, 0.6) })
                    .on_mouse_move(cx.listener(move |this, _: &MouseMoveEvent, _, cx| {
                        if this.sel != i {
                            this.sel = i;
                            cx.notify();
                        }
                    }))
                    .when(is_toggle, |e| {
                        e.cursor_pointer().on_click(cx.listener(move |this, _, _, cx| {
                            this.row_act(i, Act::Activate);
                            cx.notify();
                        }))
                    })
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .flex_1()
                            .min_w(px(0.0))
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .gap(px(8.0))
                                    .child(ui(15.0, FontWeight::SEMIBOLD).text_color(hex(CHALK)).child(r.label.clone()))
                                    .when(r.modified, |e| e.child(div().size(px(6.0)).rounded(px(3.0)).bg(hex(VOLT)))),
                            )
                            .when(!r.hint.is_empty(), |e| e.child(ui(12.0, FontWeight::NORMAL).text_color(hex(SLATE)).truncate().child(r.hint.clone()))),
                    )
                    .child(div().flex_shrink_0().child(control)),
            );
        }
        col
    }

    fn render_setup(&mut self, cx: &mut Context<Self>) -> Div {
        let rows = self.setup_rows();
        // Car browser
        let mut car_list = div().flex().flex_col().gap(px(8.0));
        for (i, c) in self.cars.iter().enumerate() {
            let chosen = c.id == self.settings.car;
            let id = c.id.to_string();
            car_list = car_list.child(
                div()
                    .id(("car", i))
                    .p(px(14.0))
                    .flex()
                    .gap(px(12.0))
                    .rounded(px(R_TILE))
                    .bg(hexa(CARBON, 0.82))
                    .border(px(if chosen { 1.5 } else { 1.0 }))
                    .border_color(if chosen { hex(CHALK) } else { whitea(0.09) })
                    .cursor_pointer()
                    .hover(|s| s.bg(hex(TITANIUM)))
                    .on_click(cx.listener(move |this, _, _, cx| {
                        this.settings.car = id.clone();
                        cx.notify();
                    }))
                    .child(div().w(px(4.0)).rounded(px(2.0)).bg(hex(class_color(c.class))))
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .gap(px(4.0))
                            .flex_1()
                            .child(div().flex().items_center().gap(px(8.0)).child(ui(15.0, FontWeight::SEMIBOLD).text_color(hex(CHALK)).child(c.name)).child(div().flex_1()).when(chosen, |e| e.child(badge("Chosen", CHALK, 20.0))))
                            .child(div().flex().gap(px(6.0)).child(badge(c.class.label(), class_color(c.class), 20.0)).child(badge(format!("{}", c.year), FOG, 20.0)))
                            .child(mono(11.0, FontWeight::SEMIBOLD).text_color(hex(SLATE)).child(format!("{:.0} kW · {:.0} kg · {} gears", c.peak_power_kw(), c.mass_kg, c.top_gear()))),
                    ),
            );
        }
        // Circuit browser
        let mut track_grid = div().flex().flex_wrap().gap(px(12.0));
        for (i, e) in self.registry.entries.iter().enumerate() {
            let Some((_, geo)) = self.tracks.get(&e.id) else { continue };
            let geo = geo.clone();
            let chosen = e.id == self.settings.track;
            let id = e.id.clone();
            track_grid = track_grid.child(
                div()
                    .id(("track", i))
                    .w(px(232.0))
                    .p(px(10.0))
                    .flex()
                    .flex_col()
                    .gap(px(8.0))
                    .rounded(px(R_TILE))
                    .bg(hexa(CARBON, 0.82))
                    .border(px(if chosen { 1.5 } else { 1.0 }))
                    .border_color(if chosen { hex(CHALK) } else { whitea(0.09) })
                    .cursor_pointer()
                    .hover(|s| s.bg(hex(TITANIUM)))
                    .on_click(cx.listener(move |this, _, _, cx| {
                        this.settings.track = id.clone();
                        cx.notify();
                    }))
                    .child(well().h(px(140.0)).child(canvas(|_, _, _| {}, move |b, _, w, _| paint_map(b, &geo, &[], true, 2.0, w)).size_full()))
                    .child(div().flex().items_center().child(ui(14.0, FontWeight::SEMIBOLD).text_color(hex(CHALK)).child(e.name.clone())).child(div().flex_1()).when(chosen, |el| el.child(badge("Chosen", CHALK, 20.0))))
                    .child(mono(11.0, FontWeight::SEMIBOLD).text_color(hex(SLATE)).child(format!("{:.2} km · {} turns · {}", e.length_m / 1000.0, e.turns, if e.clockwise { "CW" } else { "ACW" }))),
            );
        }
        let hosted = self.registry.entries.iter().filter(|e| !e.available()).count();
        let car = self.car();
        let track_info = self.tracks.get(&self.settings.track).map(|(t, _)| t.clone());
        div()
            .size_full()
            .bg(hex(VOID))
            .flex()
            .flex_col()
            .child(header("Race setup", "Choose a car, a circuit and how to race", cx))
            .child(
                div()
                    .flex_1()
                    .flex()
                    .gap(px(18.0))
                    .px(px(32.0))
                    .pb(px(60.0))
                    .min_h(px(0.0))
                    .child(
                        sheet()
                            .w(px(360.0))
                            .flex_shrink_0()
                            .p(px(16.0))
                            .flex()
                            .flex_col()
                            .gap(px(10.0))
                            .child(label("Cars"))
                            .child(div().id("cars-scroll").flex_1().overflow_y_scroll().child(car_list))
                            .child(ui(12.0, FontWeight::NORMAL).text_color(hex(SLATE)).child(car.description)),
                    )
                    .child(
                        sheet()
                            .flex_1()
                            .min_w(px(0.0))
                            .p(px(16.0))
                            .flex()
                            .flex_col()
                            .gap(px(10.0))
                            .child(label("Circuits"))
                            .child(div().id("tracks-scroll").flex_1().overflow_y_scroll().child(track_grid))
                            .when_some(track_info, |e, t| {
                                e.child(ui(12.0, FontWeight::NORMAL).text_color(hex(SLATE)).child(format!(
                                    "{} · {} · {} sectors{}{}",
                                    t.name,
                                    if t.description.is_empty() { t.layout.clone() } else { t.description.clone() },
                                    t.sectors.len(),
                                    if t.drs_zones.is_empty() { String::new() } else { format!(" · {} straight-mode zones", t.drs_zones.len()) },
                                    if t.pit.is_some() { " · pit lane" } else { "" }
                                )))
                            })
                            .when(hosted > 0, |e| e.child(ui(12.0, FontWeight::NORMAL).text_color(hex(DIM)).child(format!("{hosted} more circuits are hosted on librecorsa.org: place their track_data.json under public/tracks/<id>/ to drive them here")))),
                    )
                    .child(sheet().w(px(470.0)).flex_shrink_0().p(px(16.0)).child(self.render_rows(&rows, cx))),
            )
            .child(footer(&[("↑ ↓", "Row"), ("← →", "Change"), ("Q E", "Car"), ("Enter", "Start"), ("Esc", "Back")], self.notice.clone()))
    }

    fn render_garage(&mut self, cx: &mut Context<Self>) -> Div {
        let rows = self.garage_rows();
        let car = self.car().clone();
        let st = self.setup();
        let stat = |l: &str, v: String| well().px(px(12.0)).py(px(8.0)).flex().flex_col().gap(px(2.0)).child(label(l)).child(data(16.0, v));
        // Aero at 250 km/h on the static ride height
        let v = 250.0 / 3.6;
        let ride = |axle: &librecorsa_core::physics::spec::AxleSpec, mm: f64| axle.static_ride_height + mm / 1000.0;
        let plank = ride(&car.front, st.ride_front_mm).min(ride(&car.rear, st.ride_rear_mm));
        let a = aero::compute(&car, &st, &AeroInput { airspeed_sq: v * v, beta: 0.0, heave: 0.0, pitch: 0.0, roll: 0.0, road_front: 0.0, road_rear: 0.0, plank, x_blend: 0.0 }, Wake::default());
        let total = car.mass_kg + st.fuel_kg;
        let mut tyres = div().flex().gap(px(6.0));
        for c in car.compounds() {
            tyres = tyres.child(compound_badge(c, 28.0).when(c == st.compound, |e| e.border_color(hex(CHALK))));
        }
        let left = sheet()
            .w(px(420.0))
            .flex_shrink_0()
            .p(px(20.0))
            .flex()
            .flex_col()
            .gap(px(14.0))
            .child(div().flex().items_center().gap(px(10.0)).child(badge(car.class.label(), class_color(car.class), 24.0)).child(badge(format!("{}", car.year), FOG, 24.0)))
            .child(display(34.0, car.name).text_color(hex(CHALK)))
            .child(ui(14.0, FontWeight::NORMAL).text_color(hex(FOG)).child(car.description))
            .child(
                div()
                    .flex()
                    .flex_wrap()
                    .gap(px(8.0))
                    .child(stat("Peak power", format!("{:.0} kW", car.peak_power_kw())))
                    .child(stat("Mass + fuel", format!("{total:.0} kg")))
                    .child(stat("Weight front", format!("{:.1} %", car.front_weight * 100.0)))
                    .child(stat("Wheelbase", format!("{:.2} m", car.wheelbase)))
                    .child(stat("Gears", format!("{}", car.top_gear())))
                    .child(stat("Rev limit", format!("{:.0}", car.engine.limiter_rpm))),
            )
            .child(label("At 250 km/h"))
            .child(
                div()
                    .flex()
                    .flex_wrap()
                    .gap(px(8.0))
                    .child(stat("Downforce", format!("{:.1} kN", a.down / 1000.0)))
                    .child(stat("Drag", format!("{:.2} kN", a.drag / 1000.0)))
                    .child(stat("Aero balance", format!("{:.1} % F", a.cop_front_pct)))
                    .child(stat("L / D", format!("{:.2}", a.down / a.drag.max(1.0)))),
            )
            .child(label("Compounds"))
            .child(tyres)
            .when(car.ers.is_some(), |e| {
                let ers = car.ers.as_ref().unwrap();
                e.child(label("Energy recovery")).child(
                    div()
                        .flex()
                        .gap(px(8.0))
                        .child(stat("MGU-K", format!("{:.0} kW", ers.max_power_w / 1000.0)))
                        .child(stat("Battery", format!("{:.1} MJ", ers.battery_j / 1e6)))
                        .child(stat("Harvest / lap", format!("{:.1} MJ", ers.harvest_per_lap_j / 1e6))),
                )
            });
        div()
            .size_full()
            .bg(hex(VOID))
            .flex()
            .flex_col()
            .child(header("Garage", "Setups are kept per car and saved with your settings", cx))
            .child(
                div()
                    .flex_1()
                    .min_h(px(0.0))
                    .flex()
                    .gap(px(18.0))
                    .px(px(32.0))
                    .pb(px(60.0))
                    .child(left)
                    .child(sheet().flex_1().min_w(px(0.0)).p(px(16.0)).child(self.render_rows(&rows, cx))),
            )
            .child(footer(&[("↑ ↓", "Row"), ("← →", "Change"), ("Del", "Reset row"), ("Q E", "Car"), ("Esc", "Back")], self.notice.clone()))
    }

    fn render_settings(&mut self, cx: &mut Context<Self>) -> Div {
        let rows = self.settings_rows();
        let path = Settings::path().map(|p| p.display().to_string()).unwrap_or_else(|| "(not saved)".into());
        div()
            .size_full()
            .bg(hex(VOID))
            .flex()
            .flex_col()
            .child(header("Settings", "Saved as you change them", cx))
            .child(
                div()
                    .flex_1()
                    .min_h(px(0.0))
                    .flex()
                    .justify_center()
                    .px(px(32.0))
                    .pb(px(60.0))
                    .child(
                        sheet()
                            .w(px(760.0))
                            .flex_shrink_0()
                            .p(px(16.0))
                            .flex()
                            .flex_col()
                            .gap(px(8.0))
                            .child(self.render_rows(&rows, cx))
                            .child(ui(12.0, FontWeight::NORMAL).text_color(hex(DIM)).child(format!("Settings file: {path}"))),
                    ),
            )
            .child(footer(&[("↑ ↓", "Row"), ("← →", "Change"), ("Del", "Reset row"), ("Esc", "Back")], self.notice.clone()))
    }

    fn render_drive(&mut self, window: &mut Window, cx: &mut Context<Self>) -> Div {
        let Some(d) = self.drive.as_mut() else { return div() };
        d.tick();
        window.request_animation_frame();
        if d.session.phase == Phase::Finished && d.finished_for > 4.0 && d.pause.is_none() && d.replay.is_none() {
            self.show_results();
            return self.render_results(window, cx);
        }
        let v3 = self.view3d.clone();
        let world = Self::world_canvas(self.drive.as_mut().unwrap(), &v3);
        let d = self.drive.as_ref().unwrap();
        let mut root = div().size_full().relative().bg(hex(0x0D1611)).child(world).child(hud::hud(d));
        if let Some(sel) = d.pause {
            root = root.child(self.pause_menu(sel, cx));
        }
        root
    }

    fn pause_menu(&self, sel: usize, cx: &mut Context<Self>) -> Div {
        let d = self.drive.as_ref().unwrap();
        let s = &d.session;
        let mut items = div().flex().flex_col().gap(px(8.0));
        for (i, name) in PAUSE_ITEMS.iter().enumerate() {
            let focused = i == sel;
            let kind = if i == 0 {
                ButtonKind::Primary
            } else if i == PAUSE_ITEMS.len() - 1 {
                ButtonKind::Danger
            } else {
                ButtonKind::Secondary
            };
            let mut b = button(("pause", i), name, kind, 52.0, if focused { Some("Enter") } else { None })
                .w_full()
                .on_mouse_move(cx.listener(move |this, _: &MouseMoveEvent, _, cx| {
                    if let Some(d) = this.drive.as_mut() {
                        if d.pause != Some(i) {
                            d.pause = Some(i);
                            cx.notify();
                        }
                    }
                }))
                .on_click(cx.listener(move |this, _, _, cx| {
                    this.pause_action(i);
                    cx.notify();
                }));
            if focused {
                b = b.border_2().border_color(if i == 0 { hex(CHALK) } else { hex(VOLT) });
            }
            items = items.child(b);
        }
        let p = s.player();
        div().absolute().inset_0().bg(hexa(VOID, 0.55)).flex().items_center().justify_center().child(
            sheet()
                .w(px(460.0))
                .flex_shrink_0()
                .p(px(28.0))
                .flex()
                .flex_col()
                .gap(px(16.0))
                .child(display(44.0, "Paused").text_color(hex(CHALK)))
                .child(ui(14.0, FontWeight::NORMAL).text_color(hex(FOG)).child(format!(
                    "{} · {} · {}",
                    s.config.kind.label(),
                    s.track.name,
                    p.vehicle.spec.name
                )))
                .child(
                    div()
                        .flex()
                        .gap(px(8.0))
                        .child(stat_tile("Lap", format!("{}", s.player_lap())))
                        .child(stat_tile("Best", p.best_lap.map(units::lap_time).unwrap_or_else(|| "-:--.---".into())))
                        .child(stat_tile("Warnings", format!("{}", p.warnings))),
                )
                .child(items)
                .child(div().flex().gap(px(14.0)).child(prompt("↑ ↓", "Move")).child(prompt("Enter", "Select")).child(prompt("Esc", "Resume")).child(prompt("I", "Controls"))),
        )
    }

    fn render_results(&mut self, window: &mut Window, cx: &mut Context<Self>) -> Div {
        let Some(d) = self.drive.as_mut() else { return div() };
        if d.replay.is_some() {
            d.tick();
            window.request_animation_frame();
            let v3 = self.view3d.clone();
            let world = Self::world_canvas(self.drive.as_mut().unwrap(), &v3);
            let d = self.drive.as_ref().unwrap();
            return div().size_full().relative().child(world).child(hud::hud(d));
        }
        let d = self.drive.as_ref().unwrap();
        let s = &d.session;
        let race = s.config.kind == SessionKind::Race;
        let order = s.standings();
        let leader = order[0];
        let fastest = s.fastest_lap;
        let mut table = div().flex().flex_col();
        let head = |t: &str, w: f32| div().w(px(w)).child(label(t));
        table = table.child(
            div()
                .flex()
                .items_center()
                .gap(px(12.0))
                .px(px(14.0))
                .pb(px(8.0))
                .child(head("Pos", 40.0))
                .child(head("Driver", 210.0))
                .child(head("Laps", 50.0))
                .child(head(if race { "Time / gap" } else { "Gap" }, 120.0))
                .child(head("Best lap", 110.0))
                .child(head("Pits", 40.0))
                .child(head("Pen", 50.0)),
        );
        for (k, &i) in order.iter().enumerate() {
            let c = &s.cars[i];
            let time = if race {
                if c.retired {
                    "DNF".to_string()
                } else if !c.finished {
                    "Running".to_string()
                } else if k == 0 {
                    units::lap_time(c.finish_time + c.penalty_s)
                } else {
                    match s.gap_between(leader, i) {
                        Gap::Laps(n) => format!("+{n} lap{}", if n > 1 { "s" } else { "" }),
                        Gap::Time(t) => format!("+{t:.3}"),
                        Gap::None => "—".into(),
                    }
                }
            } else {
                match (c.best_lap, s.cars[leader].best_lap) {
                    (Some(b), Some(l)) if k > 0 => format!("+{:.3}", b - l),
                    (Some(_), _) => "—".into(),
                    _ => "No time".into(),
                }
            };
            let best_col = if fastest.map(|f| f.0) == Some(i) { PURPLE } else { FOG };
            table = table.child(
                div()
                    .h(px(42.0))
                    .flex()
                    .items_center()
                    .gap(px(12.0))
                    .px(px(14.0))
                    .rounded(px(R_ROW))
                    .when(c.is_player, |e| e.bg(hexa(VOLT, 0.08)).border_1().border_color(hexa(VOLT, 0.5)))
                    .child(div().w(px(40.0)).child(display(18.0, format!("{}", k + 1)).text_color(hex(if k < 3 { CHALK } else { FOG }))))
                    .child(
                        div()
                            .w(px(210.0))
                            .flex()
                            .items_center()
                            .gap(px(10.0))
                            .child(div().w(px(4.0)).h(px(22.0)).bg(hex(c.color)))
                            .child(mono(13.0, FontWeight::BOLD).text_color(hex(CHALK)).child(c.code.clone()))
                            .child(ui(13.0, FontWeight::NORMAL).text_color(hex(SLATE)).truncate().child(c.name.clone())),
                    )
                    .child(div().w(px(50.0)).child(data(13.0, format!("{}", c.laps))))
                    .child(div().w(px(120.0)).child(data(13.0, time)))
                    .child(div().w(px(110.0)).child(mono(13.0, FontWeight::BOLD).text_color(hex(best_col)).child(c.best_lap.map(units::lap_time).unwrap_or_else(|| "—".into()))))
                    .child(div().w(px(40.0)).child(data(13.0, format!("{}", c.pit_stops))))
                    .child(div().w(px(50.0)).child(mono(13.0, FontWeight::BOLD).text_color(hex(if c.penalty_s > 0.0 { CRIMSON } else { DIM })).child(if c.penalty_s > 0.0 { format!("+{:.0}s", c.penalty_s) } else { "—".into() }))),
            );
        }
        // The player's laps
        let p = s.player();
        let mut laps = div().flex().flex_col().gap(px(4.0));
        let pb = p.best_lap;
        for (n, lap) in p.history.iter().enumerate() {
            let col = if fastest.is_some_and(|f| f.0 == s.player && (f.1 - lap.time).abs() < 1e-6) {
                PURPLE
            } else if pb.is_some_and(|b| (b - lap.time).abs() < 1e-6) {
                GREEN
            } else if !lap.valid {
                CRIMSON
            } else {
                CHALK
            };
            let mut row = div().h(px(32.0)).flex().items_center().gap(px(10.0)).child(div().w(px(30.0)).child(label(format!("{}", n + 1)))).child(compound_badge(lap.compound, 18.0)).child(div().w(px(90.0)).child(mono(13.0, FontWeight::BOLD).text_color(hex(col)).child(units::lap_time(lap.time))));
            for sct in &lap.sectors {
                row = row.child(div().w(px(62.0)).child(mono(11.0, FontWeight::SEMIBOLD).text_color(hex(SLATE)).child(units::sector_time(*sct))));
            }
            if !lap.valid {
                row = row.child(badge("Invalid", CRIMSON, 20.0));
            }
            laps = laps.child(row);
        }
        if p.history.is_empty() {
            laps = laps.child(ui(13.0, FontWeight::NORMAL).text_color(hex(SLATE)).child("No complete laps yet: a lap counts from line to line."));
        }
        let buttons = ["Watch replay", "Again", "Menu"];
        let mut brow = div().flex().flex_wrap().gap(px(10.0));
        for (i, name) in buttons.iter().enumerate() {
            let focused = i == self.results_sel;
            let kind = if i == 1 { ButtonKind::Primary } else { ButtonKind::Secondary };
            let mut b = button(("res", i), name, kind, 44.0, Some(["T", "Enter", "Esc"][i])).on_click(cx.listener(move |this, _, _, cx| {
                this.results_action(i);
                cx.notify();
            }));
            if focused {
                b = b.border_2().border_color(if i == 1 { hex(CHALK) } else { hex(VOLT) });
            }
            brow = brow.child(b);
        }
        let title = if race { format!("P{} · {}", p.position, s.track.name) } else { format!("{} · {}", s.config.kind.label(), s.track.name) };
        div()
            .size_full()
            .bg(hex(VOID))
            .flex()
            .flex_col()
            .child(div().px(px(32.0)).pt(px(28.0)).pb(px(16.0)).flex().items_end().gap(px(16.0)).child(display(44.0, "Results").text_color(hex(CHALK))).child(div().pb(px(6.0)).child(ui(16.0, FontWeight::MEDIUM).text_color(hex(FOG)).child(title))))
            .child(
                div()
                    .flex_1()
                    .min_h(px(0.0))
                    .flex()
                    .gap(px(18.0))
                    .px(px(32.0))
                    .pb(px(60.0))
                    .child(sheet().flex_1().min_w(px(0.0)).p(px(18.0)).flex().flex_col().gap(px(10.0)).child(label("Classification")).child(div().id("results-table").flex_1().overflow_y_scroll().child(table)))
                    .child(
                        sheet()
                            .w(px(520.0))
                            .flex_shrink_0()
                            .p(px(18.0))
                            .flex()
                            .flex_col()
                            .gap(px(12.0))
                            .child(label("Your laps"))
                            .child(div().id("laps").flex_1().overflow_y_scroll().child(laps))
                            .child(
                                div()
                                    .flex()
                                    .gap(px(8.0))
                                    .child(stat_tile("Best lap", p.best_lap.map(units::lap_time).unwrap_or_else(|| "—".into())))
                                    .child(stat_tile("Fastest", fastest.map(|f| format!("{} {}", s.cars[f.0].code, units::lap_time(f.1))).unwrap_or_else(|| "—".into())))
                                    .child(stat_tile("Car", s.config.car.short.to_string())),
                            )
                            .child(brow),
                    ),
            )
            .child(footer(&[("← →", "Move"), ("Enter", "Select"), ("T", "Replay"), ("Esc", "Menu")], None))
    }
}

fn stat_tile(l: &str, v: String) -> Div {
    well().px(px(12.0)).py(px(8.0)).flex().flex_col().gap(px(2.0)).child(label(l)).child(data(14.0, v))
}

fn arrow(id: impl Into<ElementId>, glyph: &str, cx: &mut Context<LibreCorsa>, f: impl Fn(&mut LibreCorsa) + 'static) -> Stateful<Div> {
    div()
        .id(id)
        .size(px(32.0))
        .flex()
        .items_center()
        .justify_center()
        .rounded(px(R_NUB))
        .bg(hex(WELL))
        .border_1()
        .border_color(hex(LINE))
        .text_color(hex(FOG))
        .cursor_pointer()
        .hover(|s| s.bg(hex(LINE)).text_color(hex(CHALK)))
        .on_click(cx.listener(move |this, _, _, cx| {
            f(this);
            cx.notify();
        }))
        .child(ui(18.0, FontWeight::BOLD).child(glyph.to_string()))
}

fn header(title: &str, hint: &str, cx: &mut Context<LibreCorsa>) -> Div {
    div()
        .px(px(32.0))
        .pt(px(26.0))
        .pb(px(18.0))
        .flex()
        .items_center()
        .gap(px(18.0))
        .child(
            button("back", "Back", ButtonKind::Ghost, 44.0, Some("Esc")).on_click(cx.listener(|this, _, _, cx| {
                let to = if this.screen == Screen::Setup { Screen::Title } else { this.back_to };
                this.go(to);
                cx.notify();
            })),
        )
        .child(div().flex().flex_col().child(display(44.0, title).text_color(hex(CHALK))).child(ui(14.0, FontWeight::NORMAL).text_color(hex(SLATE)).child(hint.to_string())))
}

/// The prompt bar at the screen's foot
fn footer(prompts: &[(&str, &str)], notice: Option<String>) -> Div {
    let mut row = div().absolute().bottom_0().left_0().right_0().h(px(44.0)).px(px(32.0)).flex().items_center().gap(px(18.0)).bg(hexa(VOID, 0.85)).border_t_1().border_color(whitea(0.06));
    for (k, t) in prompts {
        row = row.child(prompt(k, t));
    }
    row = row.child(div().flex_1());
    if let Some(n) = notice {
        row = row.child(ui(12.0, FontWeight::MEDIUM).text_color(hex(AMBER)).child(n));
    }
    row.child(mono(11.0, FontWeight::SEMIBOLD).text_color(hex(DIM)).child(format!("LibreCorsa {} · AGPL-3.0", env!("CARGO_PKG_VERSION"))))
}

/// Where to look for circuit files: the working directory and the folders above the executable
fn data_roots() -> Vec<PathBuf> {
    let mut roots = Vec::new();
    if let Some(p) = std::env::var_os("LIBRECORSA_DATA") {
        roots.push(PathBuf::from(p));
    }
    if let Ok(cwd) = std::env::current_dir() {
        roots.push(cwd);
    }
    if let Ok(exe) = std::env::current_exe() {
        let mut dir = exe.parent().map(|p| p.to_path_buf());
        for _ in 0..4 {
            if let Some(d) = dir {
                roots.push(d.clone());
                dir = d.parent().map(|p| p.to_path_buf());
            }
        }
    }
    roots.dedup();
    roots
}

impl Render for LibreCorsa {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let body = match self.screen {
            Screen::Title => {
                if let Some(d) = self.demo.as_mut() {
                    d.tick();
                    window.request_animation_frame();
                }
                self.render_title(cx)
            }
            Screen::Setup => self.render_setup(cx),
            Screen::Garage => self.render_garage(cx),
            Screen::Settings => self.render_settings(cx),
            Screen::Drive => self.render_drive(window, cx),
            Screen::Results => self.render_results(window, cx),
        };
        if self.screen != Screen::Title && self.demo.is_some() {
            self.demo = None;
        }
        div()
            .size_full()
            .relative()
            .bg(hex(VOID))
            .font_family(UI)
            .text_color(hex(CHALK))
            .track_focus(&self.focus)
            .on_key_down(cx.listener(Self::on_key_down))
            .on_key_up(cx.listener(Self::on_key_up))
            .child(body)
            .when(!self.track_errors.is_empty() && self.screen == Screen::Title, |e| {
                e.child(div().absolute().top(px(16.0)).right(px(16.0)).max_w(px(520.0)).child(card().p(px(12.0)).child(ui(12.0, FontWeight::NORMAL).text_color(hex(AMBER)).child(self.track_errors.join("\n")))))
            })
    }
}
