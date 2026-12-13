//! The garage setup: what the player can change before a session (`CarSetup`, the garage screen of the web game).

use super::spec::CarSpec;
use super::tyre::Compound;
use serde::{Deserialize, Serialize};

/// Wing package (`AERO_PACKAGES`): the front, rear and flap angle offsets in degrees
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum AeroPackage {
    Low,
    #[default]
    Balanced,
    High,
}

impl AeroPackage {
    pub const ALL: [AeroPackage; 3] = [AeroPackage::Low, AeroPackage::Balanced, AeroPackage::High];
    pub fn label(self) -> &'static str {
        match self {
            AeroPackage::Low => "Low drag",
            AeroPackage::Balanced => "Balanced",
            AeroPackage::High => "High downforce",
        }
    }
    /// (front, rear, flap) angle offsets (deg)
    pub fn offsets(self) -> (f64, f64, f64) {
        match self {
            AeroPackage::Low => (-1.5, -3.0, -4.0),
            AeroPackage::Balanced => (0.0, 0.0, 0.0),
            AeroPackage::High => (2.0, 3.0, 0.0),
        }
    }
}

/// How the energy store is used (the steering-wheel ERS modes)
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum ErsMode {
    /// Deploy for the whole lap, ending it energy-neutral
    #[default]
    Race,
    /// Hotlap: deploy everywhere the rules allow
    Push,
    /// Harvest on every straight to fill the store
    Charge,
    Off,
}

impl ErsMode {
    pub const ALL: [ErsMode; 4] = [ErsMode::Race, ErsMode::Push, ErsMode::Charge, ErsMode::Off];
    pub fn label(self) -> &'static str {
        match self {
            ErsMode::Race => "RAC",
            ErsMode::Push => "PSH",
            ErsMode::Charge => "CHR",
            ErsMode::Off => "OFF",
        }
    }
    pub fn next(self) -> ErsMode {
        match self {
            ErsMode::Race => ErsMode::Push,
            ErsMode::Push => ErsMode::Charge,
            ErsMode::Charge => ErsMode::Off,
            ErsMode::Off => ErsMode::Race,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CarSetup {
    pub compound: Compound,
    pub aero: AeroPackage,
    /// Extra front-wing angle on top of the package (deg, −3 … +3)
    pub front_wing_trim_deg: f64,
    /// Front brake share (0.45 … 0.70)
    pub brake_bias: f64,
    /// Peak brake pressure (0.7 … 1.0)
    pub brake_pressure: f64,
    /// Spring and anti-roll bar stiffness against the car's baseline (0.6 … 1.4)
    pub spring_front: f64,
    pub spring_rear: f64,
    pub arb_front: f64,
    pub arb_rear: f64,
    /// Ride-height change (mm, −10 … +20)
    pub ride_front_mm: f64,
    pub ride_rear_mm: f64,
    /// Camber change (deg, −1.5 … +1.5)
    pub camber_front_deg: f64,
    pub camber_rear_deg: f64,
    /// Limited-slip lock on power and on the overrun (0 … 1)
    pub diff_power: f64,
    pub diff_coast: f64,
    /// Cold tyre pressure change against the reference (psi, −3 … +3)
    pub pressure_delta_psi: f64,
    pub fuel_kg: f64,
    pub tc: u8,
    pub abs: u8,
    pub ers_mode: ErsMode,
}

impl CarSetup {
    pub fn baseline(car: &CarSpec) -> Self {
        CarSetup {
            compound: car.default_compound(),
            aero: AeroPackage::Balanced,
            front_wing_trim_deg: 0.0,
            brake_bias: car.brakes.front_bias,
            brake_pressure: 1.0,
            spring_front: 1.0,
            spring_rear: 1.0,
            arb_front: 1.0,
            arb_rear: 1.0,
            ride_front_mm: 0.0,
            ride_rear_mm: 0.0,
            camber_front_deg: 0.0,
            camber_rear_deg: 0.0,
            diff_power: car.drivetrain.diff_power_lock,
            diff_coast: car.drivetrain.diff_coast_lock,
            pressure_delta_psi: 0.0,
            fuel_kg: car.fuel_kg,
            tc: car.tc_default,
            abs: car.abs_default,
            ers_mode: ErsMode::Race,
        }
    }

    /// Keeps every value inside the garage's ranges and the car's compounds and tank
    pub fn clamp_to(&mut self, car: &CarSpec) {
        use crate::math::clamp;
        if !car.compounds().contains(&self.compound) {
            self.compound = car.default_compound();
        }
        self.front_wing_trim_deg = clamp(self.front_wing_trim_deg, -3.0, 3.0);
        self.brake_bias = clamp(self.brake_bias, 0.45, 0.70);
        self.brake_pressure = clamp(self.brake_pressure, 0.7, 1.0);
        for v in [&mut self.spring_front, &mut self.spring_rear, &mut self.arb_front, &mut self.arb_rear] {
            *v = clamp(*v, 0.6, 1.4);
        }
        self.ride_front_mm = clamp(self.ride_front_mm, -10.0, 20.0);
        self.ride_rear_mm = clamp(self.ride_rear_mm, -10.0, 20.0);
        self.camber_front_deg = clamp(self.camber_front_deg, -1.5, 1.5);
        self.camber_rear_deg = clamp(self.camber_rear_deg, -1.5, 1.5);
        self.diff_power = clamp(self.diff_power, 0.0, 1.0);
        self.diff_coast = clamp(self.diff_coast, 0.0, 1.0);
        self.pressure_delta_psi = clamp(self.pressure_delta_psi, -3.0, 3.0);
        self.fuel_kg = clamp(self.fuel_kg, 1.0, car.fuel_tank_kg);
        self.tc = self.tc.min(12);
        self.abs = self.abs.min(12);
    }
}
