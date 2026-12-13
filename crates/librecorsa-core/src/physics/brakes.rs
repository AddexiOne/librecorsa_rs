//! Brake discs: heat in from the friction work, out to the cooling air, and the friction coefficient against disc
//! temperature: carbon-carbon (cold and weak below 300 °C, fading past 1100 °C) or iron (from cold, fading past 650 °C).

use crate::lut::Lut;

#[derive(Debug, Clone)]
pub struct BrakeDisc {
    pub temp_c: f64,
    mu_curve: Lut,
    /// Heat capacity of disc and pads (J/K)
    capacity: f64,
    /// Convective cooling at standstill and per m/s of airflow (W/K)
    cool_base: f64,
    cool_per_ms: f64,
    /// Share of the friction work that goes into the disc
    heat_share: f64,
    pub wear: f64,
}

impl BrakeDisc {
    pub fn new(carbon: bool, ambient_c: f64) -> Self {
        if carbon {
            BrakeDisc {
                temp_c: ambient_c + 150.0,
                mu_curve: Lut::new(&[(0.0, 0.55), (150.0, 0.62), (300.0, 0.86), (450.0, 1.0), (1000.0, 1.0), (1150.0, 0.86), (1300.0, 0.62), (1500.0, 0.45)]),
                capacity: 2600.0,
                cool_base: 6.0,
                cool_per_ms: 2.4,
                heat_share: 0.72,
                wear: 0.0,
            }
        } else {
            BrakeDisc {
                temp_c: ambient_c + 40.0,
                mu_curve: Lut::new(&[(0.0, 0.86), (150.0, 0.97), (250.0, 1.0), (550.0, 1.0), (700.0, 0.84), (850.0, 0.62), (1000.0, 0.5)]),
                capacity: 5200.0,
                cool_base: 4.0,
                cool_per_ms: 1.1,
                heat_share: 0.8,
                wear: 0.0,
            }
        }
    }

    pub fn mu_factor(&self) -> f64 {
        self.mu_curve.eval(self.temp_c)
    }

    /// Optimal window, for the HUD colours
    pub fn window(&self) -> (f64, f64) {
        let pts = self.mu_curve.points();
        let hot: Vec<f64> = pts.filter(|p| p.1 >= 0.999).map(|p| p.0).collect();
        (hot.first().copied().unwrap_or(0.0), hot.last().copied().unwrap_or(1000.0))
    }

    pub fn update(&mut self, torque_nm: f64, omega: f64, speed_ms: f64, ambient_c: f64, wetness: f64, dt: f64) {
        let power = (torque_nm * omega).abs() * self.heat_share;
        let cool = (self.cool_base + self.cool_per_ms * speed_ms.abs()) * (1.0 + 0.6 * wetness) * (self.temp_c - ambient_c);
        // Radiation matters for glowing carbon
        let tk = self.temp_c + 273.15;
        let rad = 0.04 * 5.67e-8 * (tk.powi(4) - (ambient_c + 273.15).powi(4));
        self.temp_c = (self.temp_c + (power - cool - rad) / self.capacity * dt).clamp(ambient_c - 5.0, 1600.0);
        self.wear += power * dt * 1e-12 * (1.0 + (self.temp_c / 900.0).powi(4));
    }
}
