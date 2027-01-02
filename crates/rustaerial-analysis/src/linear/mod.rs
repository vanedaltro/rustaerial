//! Linear models around a state: how small changes go on, for the design of controllers.
//!
//! ```no_run
//! # use std::sync::Arc;
//! # use rustaerial_analysis::{Flight, Trim, Trimmer};
//! use rustaerial_analysis::linear::{Linearization, Linearizer};
//! # use rustaerial_model::State;
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # let model = Arc::new(rustaerial_format::load_file("examples/quadrotor.xml")?.model);
//! # let found = Trimmer::new(model.clone(), &Trim::new(&model, 1, Flight::hover()))?
//! #     .find(&State::new(&model))?;
//! let asked = Linearization::new(&model);
//! let linear = Linearizer::new(model, &asked)?.at(&found.state)?;
//! for mode in linear.modes()? {
//!     println!("{:.2} rad/s with a damping of {:.2}", mode.frequency, mode.damping);
//! }
//! std::fs::write("hover.npz", linear.to_npz())?;
//! # Ok(())
//! # }
//! ```
//!
//! A [`Linearization`] says what are states, inputs and outputs, each with a name and a unit that
//! can be changed. A [`Linearizer`] computes a [`LinearModel`] for it: the matrices of
//!
//! ```text
//! x' = A x + B u        or, from step to step,   x(next) = A x + B u
//! y  = C x + D u
//! ```
//!
//! where `x`, `u` and `y` are differences from the state at which it was computed.
//!
//! # What the states mean
//!
//! Each free joint has twelve, without the redundant number of an attitude:
//!
//! - the place: ahead, to the left, and the height. These are horizontal and vertical, and turn with
//!   the heading of the vehicle.
//! - the attitude: small turns about the same axes. Unlike the angles of Euler, they have no
//!   attitude at which they fail, so a tail-sitter in a hover is like any other vehicle. Near level
//!   flight they are about roll, pitch and heading. To have these, ask for
//!   [`Measure`]s as outputs.
//! - the velocity of the origin of the body along its own axes, and its turning about them.
//!
//! So a steady turn has a linear model that stays the same, like straight flight. Hinges and slides
//! have a place and a rate. Ball joints have small turns about the axes of their body, from where it
//! would be if it turned on as before.
//!
//! # Lags and memory
//!
//! A linear model can have the speeds of rotors and engines, and activations of actuators, as
//! states. What is left out of the list has reached its end at any time.
//!
//! A motor whose speed controller is told a thrust or a speed gets there in one step of the
//! simulation. Meanwhile it turns its body the other way, often more than the air does in a tenth of
//! a second. So its rotor is a state too, with a lag of half a step, which has the same delay.
//! Without the speeds of its rotors, a model has nothing of what speeding them up does to the yaw.
//!
//! Control systems of aircraft run in steps, so their filters have no rates.
//! [`Linearizer::at`] takes them at their end, and can have their integrals as states.
//! [`Linearizer::over_steps`] goes from step to step as the simulation does, and there
//! [`Linearizer::add_memory`] finds all they remember.

mod coordinate;
mod eigen;
mod files;
mod linearizer;
mod memory;
mod model;

use rustaerial_model::{Model, Quantity};

pub use coordinate::{Coordinate, StateOf};
pub use eigen::{Mode, eigenvalues};
pub use linearizer::Linearizer;
pub(crate) use memory::check_size;
pub use model::{Check, LinearModel, Matrix, Signal};

use crate::{Control, Measure, Place, TrimError};

/// What a linear model has.
#[derive(Clone, Debug, PartialEq)]
pub struct Linearization {
    /// Its states. One that is left out stays as it is, or is at its end if it is a lag.
    pub states: Vec<Coordinate>,
    /// Its inputs.
    pub inputs: Vec<Input>,
    /// Its outputs.
    pub outputs: Vec<Output>,
}

/// An input of a linear model.
#[derive(Clone, Debug, PartialEq)]
pub struct Input {
    /// What it changes, with its name. Its value is not used, but its limits say how large a
    /// change can be.
    pub control: Control,
    /// Its unit, for the reader.
    pub unit: String,
    /// How many of this unit are 1 in the unit of the control.
    pub factor: f64,
}

/// An output of a linear model.
#[derive(Clone, Debug, PartialEq)]
pub struct Output {
    /// Its name.
    pub name: String,
    /// Its unit, for the reader.
    pub unit: String,
    /// How many of this unit are 1 in SI units and radians, or in the unit of a property.
    pub factor: f64,
    /// What it is.
    pub seen: Seen,
}

/// What an [`Output`] shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Seen {
    /// The state with this number, in the unit that the state has.
    State(usize),
    /// A number that follows from the state of a vehicle.
    Measure {
        /// The body of the vehicle.
        body: usize,
        /// What.
        measure: Measure,
    },
}

impl Linearization {
    /// All joints and [lags](Coordinate::lags) as states, all actuators as inputs, and all states
    /// as outputs.
    ///
    /// The place ahead and to the side seldom matters: remove what is not wanted.
    #[must_use]
    pub fn new(model: &Model<f64>) -> Self {
        let mut states = Coordinate::motion(model);
        states.extend(Coordinate::lags(model));
        let inputs = Control::actuators(model).into_iter();
        let inputs = inputs.map(|control| Input::new(control, "")).collect();
        let mut asked = Self { states, inputs, outputs: Vec::new() };
        asked.show_states();
        asked
    }

    /// Makes the states the outputs, in their order. Call it again after a change of the states.
    pub fn show_states(&mut self) {
        let show = |(number, state): (usize, &Coordinate)| Output {
            name: state.name.clone(),
            unit: state.unit.clone(),
            factor: 1.0,
            seen: Seen::State(number),
        };
        self.outputs = self.states.iter().enumerate().map(show).collect();
    }

    /// Keeps only the states with these names, in this order, and shows them.
    ///
    /// # Errors
    ///
    /// The first name that no state has.
    pub fn take_states(&mut self, names: &[&str]) -> Result<(), TrimError> {
        let find = |name: &&str| {
            let found = self.states.iter().find(|state| state.name == **name);
            found.cloned().ok_or_else(|| {
                let all: Vec<_> = self.states.iter().map(|state| state.name.as_str()).collect();
                TrimError::new(format!(
                    "no state is called '{name}'; there are: {}",
                    all.join(", ")
                ))
            })
        };
        self.states = names.iter().map(find).collect::<Result<_, _>>()?;
        self.show_states();
        Ok(())
    }
}

impl Input {
    /// A control in its own unit.
    #[must_use]
    pub fn new(control: Control, unit: &str) -> Self {
        Self { control, unit: unit.to_owned(), factor: 1.0 }
    }

    /// Whether it changes this number of an aircraft.
    pub(crate) fn writes(&self, number: usize) -> bool {
        let is_it = |place: &Place| place.quantity == Quantity::Properties && place.index == number;
        self.control.places.iter().any(is_it)
    }
}

impl Output {
    /// A measure of a vehicle, in SI units and radians.
    #[must_use]
    pub fn new(name: &str, unit: &str, body: usize, measure: Measure) -> Self {
        Self {
            name: name.to_owned(),
            unit: unit.to_owned(),
            factor: 1.0,
            seen: Seen::Measure { body, measure },
        }
    }
}
