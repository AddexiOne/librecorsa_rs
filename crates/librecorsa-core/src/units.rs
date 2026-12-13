//! Number formatting for the HUD and the menus: lap times, gaps, speeds and temperatures, metric or imperial.

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Units {
    #[default]
    Metric,
    Imperial,
}

impl Units {
    pub fn speed(self, ms: f64) -> f64 {
        match self {
            Units::Metric => ms * 3.6,
            Units::Imperial => ms * 2.236_936,
        }
    }
    pub fn speed_label(self) -> &'static str {
        match self {
            Units::Metric => "KM/H",
            Units::Imperial => "MPH",
        }
    }
    pub fn temp(self, c: f64) -> f64 {
        match self {
            Units::Metric => c,
            Units::Imperial => c * 1.8 + 32.0,
        }
    }
    pub fn temp_label(self) -> &'static str {
        match self {
            Units::Metric => "°C",
            Units::Imperial => "°F",
        }
    }
    pub fn distance(self, m: f64) -> String {
        match self {
            Units::Metric => format!("{:.3} km", m / 1000.0),
            Units::Imperial => format!("{:.3} mi", m / 1609.344),
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Units::Metric => "Metric",
            Units::Imperial => "Imperial",
        }
    }
}

/// 1:23.456
pub fn lap_time(t: f64) -> String {
    if !t.is_finite() || t < 0.0 {
        return "-:--.---".into();
    }
    let ms = (t * 1000.0).round() as u64;
    let m = ms / 60_000;
    let s = (ms / 1000) % 60;
    let f = ms % 1000;
    format!("{m}:{s:02}.{f:03}")
}

/// 23.456 (sectors)
pub fn sector_time(t: f64) -> String {
    if !t.is_finite() {
        return "--.---".into();
    }
    if t >= 60.0 {
        lap_time(t)
    } else {
        format!("{t:.3}")
    }
}

/// +1.234 / −0.567
pub fn delta(d: f64) -> String {
    if !d.is_finite() {
        return "—".into();
    }
    if d < 0.0 {
        format!("−{:.3}", -d)
    } else {
        format!("+{:.3}", d)
    }
}

/// Race clock 12:34
pub fn clock(t: f64) -> String {
    let s = t.max(0.0) as u64;
    format!("{}:{:02}", s / 60, s % 60)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn formats() {
        assert_eq!(lap_time(83.4567), "1:23.457");
        assert_eq!(lap_time(9.0), "0:09.000");
        assert_eq!(delta(-0.5), "−0.500");
        assert_eq!(sector_time(23.4567), "23.457");
        assert_eq!(clock(754.0), "12:34");
    }
}
