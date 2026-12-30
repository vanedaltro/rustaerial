//! Atmosphere and flight forces of rustaerial.
//!
//! - [`standard_atmosphere`] gives the air at an altitude.
//! - [`SimpleFluid`] is the force of air or water on every body, by the two
//!   simple models of MuJoCo.
//!
//! All forces depend on the velocity relative to the air, which
//! [`BodyMotion::air_velocity`](rustaerial_model::BodyMotion::air_velocity) gives
//! for any point of a body. A body that drifts with the wind feels nothing.

mod atmosphere;
mod ellipsoid;
mod fluid;
#[cfg(test)]
mod tests;

pub use atmosphere::{Air, standard_atmosphere};
pub use fluid::SimpleFluid;
