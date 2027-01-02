//! What a trim has found.

use std::fmt::{self, Display, Formatter};
use std::sync::Arc;

use rustaerial_math::Real;
use rustaerial_model::{BatchState, Model, Quantity, State};
use rustaerial_sim::Simulation;

use crate::{Flight, Number, Trim, TrimError};

/// What kind of answer it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// A steady state.
    Steady,
    /// All equations hold at this moment, but something that a control system remembers goes on
    /// changing, such as an integral whose input is not zero. [`Found::restless`] has it.
    Restless,
    /// All equations hold, but only because the vehicle touches something, or hangs on something
    /// that does not move.
    Touching,
    /// All equations hold for the vehicle, but it is tied to a body that does not go along, such as
    /// a load on a rope that still falls. [`Found::tied_to`] has it.
    Tied,
    /// No steady state was found. The state is the nearest one.
    NotFound,
}

/// A free number, and what was found for it.
#[derive(Clone, Debug, PartialEq)]
pub struct Value {
    /// Its name: one of a [`Flight`] such as `angle of attack`, that of the
    /// control, or `joint` and its name.
    pub name: String,
    /// The value.
    pub value: f64,
    /// Whether it is at the upper limit, at the lower one, or at none.
    pub limit: Option<bool>,
    /// If no steady state was found and it is at a limit, how much that limit is in the way: how
    /// fast the sum of squares of what is left would fall, for each scale of this number. Zero
    /// if it is not.
    pub pressure: f64,
    /// If no steady state was found and it is at no limit: how much more would be left a little to
    /// each side of it, where less is the better side, as a share of what is left here. Above
    /// zero, the number gives the most that it can, as the angle of attack does in a stall. Zero
    /// if it is not so.
    pub peak: f64,
}

/// What is left of an equation.
#[derive(Clone, Debug, PartialEq)]
pub struct Left {
    /// Its name, such as `upward acceleration`.
    pub name: String,
    /// What is left, in SI units. An acceleration is the one that the vehicle has.
    pub value: f64,
    /// That in the scale of the equation, which the solver makes as small as it can.
    pub share: f64,
}

/// The answer to a [`Trim`]. `Display` says it in words.
#[derive(Clone, Debug)]
pub struct Found {
    /// What kind of answer it is.
    pub outcome: Outcome,
    /// The state. A simulation can begin with it, see [`start`](Self::start).
    pub state: State<f64>,
    /// All free numbers, in the order of the flight, the controls and the joints.
    pub unknowns: Vec<Value>,
    /// What is left of each equation.
    pub left: Vec<Left>,
    /// The power that it takes, as [`Measure::Power`](crate::Measure::Power).
    pub power: f64,
    /// How many directions of steady states there are here, among which the preference chose.
    pub freedom: usize,
    /// Whether the preference has found its best, at least among those near. Always true if there
    /// is nothing to choose.
    pub is_best: bool,
    /// What goes on changing, by the names of the aircraft or its place.
    pub restless: Vec<String>,
    /// The body to which the vehicle is [tied](Outcome::Tied).
    pub tied_to: Option<String>,
    /// How often the accelerations were computed.
    pub evaluations: usize,
    pub(crate) model: Arc<Model<f64>>,
}

impl Found {
    /// Whether this is a steady state.
    #[must_use]
    pub fn is_steady(&self) -> bool {
        self.outcome == Outcome::Steady
    }

    /// The value of a free number by its name.
    #[must_use]
    pub fn value(&self, name: &str) -> Option<f64> {
        self.unknowns.iter().find(|value| value.name == name).map(|value| value.value)
    }

    /// The whole flight that this is, by the numbers of [`Flight::NAMES`]: those that were given or
    /// found, and for the others what the state has. `trim` is the one that was asked for.
    ///
    /// # Errors
    ///
    /// When the trim is for another model.
    pub fn flight(&self, trim: &Trim) -> Result<[f64; Flight::COUNT], TrimError> {
        let now = Flight::of(&self.model, &self.state, trim.body)?;
        let mut flight = [0.0; Flight::COUNT];
        let numbers = trim.flight.numbers().into_iter().zip(now.numbers()).zip(Flight::NAMES);
        for (value, ((asked, now), name)) in flight.iter_mut().zip(numbers) {
            *value = match (self.value(name), asked, now) {
                (Some(found), ..) => found,
                (None, Number::Given(value), _) | (None, _, Number::Given(value)) => value,
                _ => 0.0,
            };
        }
        Ok(flight)
    }

    /// The limits that are in the way of a steady state, the strongest first. Empty for a steady
    /// one, and also if no limit would help, as when more lift would be needed than any angle of
    /// attack gives: see [`limiting`](Self::limiting).
    #[must_use]
    pub fn limits(&self) -> Vec<&Value> {
        let mut limits: Vec<_> =
            self.unknowns.iter().filter(|value| value.pressure > 0.0).collect();
        limits.sort_by(|a, b| b.pressure.total_cmp(&a.pressure));
        limits
    }

    /// The number that prevents a steady state: the one with the strongest [limit](Self::limits),
    /// or else the one that gives already the [most](Value::peak) that it can. `None` for a steady
    /// one. [`left`](Self::left) says what is missing.
    #[must_use]
    pub fn limiting(&self) -> Option<&Value> {
        let peaks = self.unknowns.iter().filter(|value| value.peak > 0.0);
        let peak = || peaks.max_by(|a, b| a.peak.total_cmp(&b.peak));
        self.limits().first().copied().or_else(peak)
    }

    /// The state for a model that was built from the same description, also in 32 bit.
    ///
    /// # Errors
    ///
    /// If the model is another one.
    pub fn state_for<T: Real>(&self, model: &Model<T>) -> Result<State<T>, TrimError> {
        // With one copy in each block, the numbers of a quantity are in the same order for both.
        let mut from = BatchState::<f64>::with_width(&self.model, 1, 1)?;
        let mut to = BatchState::<T>::with_width(model, 1, 1)?;
        from.store(0, &self.state)?;
        for quantity in Quantity::ALL {
            let (from, to) = (from.array(quantity), to.array_mut(quantity));
            if from.len() != to.len() {
                return Err(TrimError::new("the state belongs to another model"));
            }
            for (to, from) in to.iter_mut().zip(from) {
                *to = T::from_f64(*from);
            }
        }
        to.steps_mut().copy_from_slice(from.steps());
        let mut state = State::new(model);
        to.load(0, &mut state)?;
        Ok(state)
    }

    /// Lets all copies of a simulation begin here. The simulation has the same model, also in 32
    /// bit.
    ///
    /// Controllers of the model for this vehicle are switched off in the state, so that the
    /// controls that were found stay.
    ///
    /// # Errors
    ///
    /// If the simulation has another model.
    pub fn start<T: Real>(&self, simulation: &mut Simulation<T>) -> Result<(), TrimError> {
        let state = self.state_for(simulation.model())?;
        for copy in 0..simulation.states().copies() {
            simulation.states_mut().store(copy, &state)?;
        }
        Ok(())
    }
}

impl Display for Found {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self.outcome {
            Outcome::Steady => write!(f, "a steady state")?,
            Outcome::Restless => write!(
                f,
                "no acceleration is left, but these go on changing: {}",
                self.restless.join(", ")
            )?,
            Outcome::Touching => {
                write!(
                    f,
                    "no acceleration is left, but only because the vehicle touches something \
                     or hangs on it"
                )?;
            }
            Outcome::Tied => write!(
                f,
                "no acceleration of the vehicle is left, but it is tied to the body '{}', which \
                 does not go along with it",
                self.tied_to.as_deref().unwrap_or_default()
            )?,
            Outcome::NotFound => {
                write!(f, "there is no steady state; at the nearest, ")?;
                let largest =
                    self.left.iter().max_by(|a, b| a.share.abs().total_cmp(&b.share.abs()));
                match largest {
                    Some(left) => write!(f, "the {} is {:.3}", left.name, left.value)?,
                    None => write!(f, "nothing is left")?,
                }
                match self.limiting() {
                    Some(Value { name, value, limit: Some(is_upper), .. }) => {
                        let side = if *is_upper { "upper" } else { "lower" };
                        write!(f, " with the {name} at its {side} limit of {value:.3}")?;
                    }
                    Some(Value { name, value, .. }) => write!(
                        f,
                        " with the {name} at {value:.3}, and both more and less of it are worse"
                    )?,
                    None => write!(f, ", and the search found no limit that would change that")?,
                }
            }
        }
        Ok(())
    }
}
