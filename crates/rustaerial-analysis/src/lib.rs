//! Steady states of vehicles, and what follows from them: linear models and sweeps.
//!
//! ```no_run
//! use std::sync::Arc;
//! use rustaerial_analysis::{Flight, Trim, Trimmer};
//! use rustaerial_model::State;
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let model = Arc::new(rustaerial_format::load_file("examples/quadrotor.xml")?.model);
//! // All actuators are free, and so are pitch and bank.
//! let trim = Trim::new(&model, 1, Flight::hover());
//! let found = Trimmer::new(model.clone(), &trim)?.find(&State::new(&model))?;
//! assert!(found.is_steady(), "{found}");
//! for value in &found.unknowns {
//!     println!("{} = {}", value.name, value.value);
//! }
//! # Ok(())
//! # }
//! ```
//!
//! - A [`Trim`] says what is asked: a [`Flight`] with its speed and path, the [`Control`]s, what
//!   joints do, which accelerations have to vanish, and what is better if there are many answers.
//! - A [`Trimmer`] finds a state for it, or the nearest one with what is in the way: [`Found`].
//! - An [`Evaluator`] computes the accelerations of a state without a step, and lets everything
//!   that has a memory come to rest.
//! - A [`Measure`] is a number that follows from a state, such as the angle of attack.
//! - [`modes`] has ready settings, [`linear`] linear models, and [`sweep`] many steady states in
//!   a grid.
//! - A [`request`] asks for all of these with the names of the model, as the command line, Python
//!   and learning tasks do.
//! - [`solve`] has the solver for equations within limits, which knows nothing of vehicles.
//!
//! # What steady means
//!
//! The velocity in the axes of the body does not change, and neither does how fast it turns. So a
//! turn with constant bank and a pull-up at its lowest point are steady too. Joints rest. Rotors
//! turn as fast as they do in the end for their commands, batteries have the voltage of that
//! current, and control systems of aircraft show what they do after a long time: see
//! [`Evaluator::settle`]. The controllers that a model has for its rotors are switched off,
//! because the trim gives the control values that they would.
//!
//! Charge that is used and the height in a climb go on changing, so a state can be steady for a
//! while only.

mod control;
mod error;
mod evaluate;
mod flight;
mod found;
pub mod linear;
mod measure;
pub mod modes;
mod names;
mod place;
pub mod request;
pub mod solve;
pub mod sweep;
mod tie;
mod trim;
mod trimmer;

pub use control::{Control, Place};
pub use error::TrimError;
pub use evaluate::Evaluator;
pub use flight::{Flight, Number, SpeedOf};
pub use found::{Found, Left, Outcome, Value};
pub use measure::Measure;
pub use trim::{Axes, Condition, JointRule, Preference, Trim};
pub use trimmer::Trimmer;
