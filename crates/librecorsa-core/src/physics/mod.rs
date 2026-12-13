//! Vehicle physics: car data, tyres, aerodynamics, brakes, the garage setup and the car itself.

pub mod aero;
pub mod brakes;
pub mod cars;
pub mod setup;
pub mod spec;
pub mod tyre;
pub mod vehicle;

pub use setup::{AeroPackage, CarSetup, ErsMode};
pub use spec::{CarClass, CarSpec};
pub use tyre::Compound;
pub use vehicle::{Assists, Environment, Inputs, Vehicle, DT};
