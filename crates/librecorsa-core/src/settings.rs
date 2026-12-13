//! Player settings, kept as JSON in the user's config folder (`settings-store.ts` in spirit).

use crate::physics::setup::CarSetup;
use crate::race::SessionKind;
use crate::units::Units;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::PathBuf;

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Settings {
    pub player_code: String,
    pub units: Units,
    // Driving
    pub auto_shift: bool,
    pub auto_clutch: bool,
    /// Keyboard steering: how fast the wheel turns toward full lock and back (1 = default)
    pub steer_speed: f64,
    pub steer_return: f64,
    /// Less lock at speed with the keyboard (0 … 1)
    pub speed_sensitivity: f64,
    pub throttle_ramp: f64,
    pub brake_ramp: f64,
    // Session defaults
    pub session: SessionKind,
    pub car: String,
    pub track: String,
    pub laps: u32,
    pub ai_count: usize,
    pub ai_skill: f64,
    pub qualifying_minutes: f64,
    pub weather_rain: bool,
    pub ambient_c: f64,
    /// Saved garage setups per car
    pub setups: HashMap<String, CarSetup>,
    // HUD and view
    pub show_leaderboard: bool,
    pub show_minimap: bool,
    pub show_telemetry: bool,
    pub show_inputs: bool,
    pub show_racing_line: bool,
    pub show_ghost: bool,
    pub camera_rotates: bool,
    pub camera_zoom: f64,
    pub hud_scale: f64,
    /// The 3D view (cockpit, T-cam and chase cameras); off: the top-down map only
    pub view_3d: bool,
    /// The 3D view's resolution as a share of the window's (0.5 … 1)
    pub render_scale: f64,
    pub shadows: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            player_code: "YOU".into(),
            units: Units::Metric,
            auto_shift: true,
            auto_clutch: true,
            steer_speed: 1.0,
            steer_return: 1.0,
            speed_sensitivity: 0.6,
            throttle_ramp: 1.0,
            brake_ramp: 1.0,
            session: SessionKind::Race,
            car: "lc26".into(),
            track: "volt_club".into(),
            laps: 5,
            ai_count: 7,
            ai_skill: 0.8,
            qualifying_minutes: 10.0,
            weather_rain: false,
            ambient_c: 24.0,
            setups: HashMap::new(),
            show_leaderboard: true,
            show_minimap: true,
            show_telemetry: true,
            show_inputs: true,
            show_racing_line: false,
            show_ghost: true,
            camera_rotates: true,
            camera_zoom: 1.0,
            hud_scale: 1.0,
            view_3d: true,
            render_scale: 1.0,
            shadows: true,
        }
    }
}

impl Settings {
    pub fn path() -> Option<PathBuf> {
        let base = std::env::var_os("XDG_CONFIG_HOME")
            .map(PathBuf::from)
            .or_else(|| std::env::var_os("APPDATA").map(PathBuf::from))
            .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")))?;
        Some(base.join("librecorsa").join("settings.json"))
    }

    pub fn load() -> Self {
        Self::path()
            .and_then(|p| std::fs::read_to_string(p).ok())
            .and_then(|t| serde_json::from_str::<Settings>(&t).ok())
            .map(|mut s| {
                s.sanitize();
                s
            })
            .unwrap_or_default()
    }

    pub fn save(&self) -> std::io::Result<()> {
        let Some(p) = Self::path() else { return Ok(()) };
        if let Some(dir) = p.parent() {
            std::fs::create_dir_all(dir)?;
        }
        let text = serde_json::to_string_pretty(self).map_err(std::io::Error::other)?;
        std::fs::write(p, text)
    }

    pub fn sanitize(&mut self) {
        let code: String = self.player_code.chars().filter(|c| c.is_ascii_alphanumeric()).take(3).collect::<String>().to_uppercase();
        self.player_code = if code.is_empty() { "YOU".into() } else { code };
        self.laps = self.laps.clamp(1, 99);
        self.ai_count = self.ai_count.min(crate::ai::DRIVERS.len());
        self.ai_skill = self.ai_skill.clamp(0.0, 1.0);
        self.steer_speed = self.steer_speed.clamp(0.3, 3.0);
        self.steer_return = self.steer_return.clamp(0.3, 3.0);
        self.speed_sensitivity = self.speed_sensitivity.clamp(0.0, 1.0);
        self.camera_zoom = self.camera_zoom.clamp(0.4, 3.0);
        self.hud_scale = self.hud_scale.clamp(0.7, 1.5);
        self.qualifying_minutes = self.qualifying_minutes.clamp(2.0, 60.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn round_trips_and_fills_defaults() {
        let s = Settings { laps: 12, player_code: "abcd".into(), ..Default::default() };
        let text = serde_json::to_string(&s).unwrap();
        let mut back: Settings = serde_json::from_str(&text).unwrap();
        back.sanitize();
        assert_eq!(back.laps, 12);
        assert_eq!(back.player_code, "ABC");
        let partial: Settings = serde_json::from_str(r#"{"laps": 3}"#).unwrap();
        assert_eq!(partial.laps, 3);
        assert_eq!(partial.car, "lc26");
    }
}
