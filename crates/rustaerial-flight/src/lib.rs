//! Atmosphere and flight forces of rustaerial.
//!
//! - [`standard_atmosphere`] gives the air at an altitude.
//! - [`SimpleFluid`] is the force of air or water on every body, by the two
//!   simple models of MuJoCo.
//! - [`AreaDrag`] is the drag of bodies by areas along their axes.
//! - [`Propulsion`] is the force of rotors. It also moves their speeds and the charge
//!   of the batteries on. [`propeller_load`] is what a single propeller does,
//!   and [`rotor_loads`] what each rotor of a model does in a state.
//! - [`AircraftForces`] are the forces that functions and tables describe, as in files of
//!   JSBSim, and the named values of such an aircraft.
//! - [`EarthField`] is the magnetic field of the Earth.
//! - [`Surroundings`] adds no force. It tells the sensors of a model the pressure of the
//!   air and that field.
//!
//! All forces depend on the velocity relative to the air, which
//! [`BodyMotion::air_velocity`](rustaerial_model::BodyMotion::air_velocity) gives
//! for any point of a body. A body that drifts with the wind feels nothing.

mod aircraft;
mod atmosphere;
mod drag;
mod drivetrain;
mod ellipsoid;
mod fluid;
mod magnetic;
mod propeller;
mod propulsion;
#[cfg(test)]
mod rotor_tests;
mod surroundings;
#[cfg(test)]
mod tests;

pub use aircraft::{AircraftForces, mach_of_calibrated};
pub use atmosphere::{Air, standard_atmosphere};
pub use drag::AreaDrag;
pub use fluid::SimpleFluid;
pub use magnetic::EarthField;
pub use propeller::{PropellerLoad, propeller_load};
pub use propulsion::{Propulsion, RotorLoad, rotor_loads};
pub use surroundings::Surroundings;
