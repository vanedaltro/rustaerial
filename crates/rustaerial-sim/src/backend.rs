use std::error::Error;
use std::fmt::{self, Display, Formatter};

use rustaerial_math::Real;
use rustaerial_model::{BatchState, Quantity, StateError};

/// Something that can step the copies of a model, such as the processor or a
/// GPU. It gets the model when it is made.
///
/// A call makes many steps, so that a backend with its own memory has to copy
/// the states there and back only once for each call.
pub trait Backend<T: Real>: Send {
    /// Makes `steps` steps with every copy that has not failed. The states have
    /// the sizes of the model, and there is one place for a failure for each copy.
    ///
    /// A copy whose step gives values that are not finite stays as it was before
    /// that step, and its failure is noted. This must not change other copies.
    ///
    /// The same input must give the same result, to the last bit.
    ///
    /// # Errors
    ///
    /// When the backend itself fails, for example because the GPU is gone.
    fn step(&mut self, copies: &mut Snapshot<T>, steps: usize) -> Result<(), SimulationError>;
}

/// The complete state of a simulation. Together with the model and the stages, it
/// decides everything that follows.
#[derive(Clone, Debug, PartialEq)]
pub struct Snapshot<T> {
    /// The states of all copies, and the seed.
    pub states: BatchState<T>,
    /// For each copy, why it stopped.
    pub failures: Vec<Option<Failure<T>>>,
}

/// Nothing, without memory.
impl<T> Default for Snapshot<T> {
    fn default() -> Self {
        Self { states: BatchState::default(), failures: Vec::new() }
    }
}

/// A copy that stopped because its next step gives infinite or NaN values.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Failure<T> {
    /// The number of the copy.
    pub copy: usize,
    /// The time at which that step begins. The copy still has its state of this
    /// time, the last that is valid.
    pub time: T,
    /// The quantity that already had such a value, for example because the user
    /// wrote it, or else the first that would get one.
    pub quantity: Quantity,
}

impl<T: Real> Display for Failure<T> {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        let Self { copy, time, quantity } = self;
        write!(f, "copy {copy} stopped at {time} s: {quantity:?} would not be finite")
    }
}

/// A simulation that cannot be made or continued.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SimulationError {
    /// The states do not fit.
    State(StateError),
    /// The backend cannot work. The text says why.
    Backend(String),
}

impl Display for SimulationError {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::State(error) => error.fmt(f),
            Self::Backend(problem) => f.write_str(problem),
        }
    }
}

impl Error for SimulationError {}

impl From<StateError> for SimulationError {
    fn from(error: StateError) -> Self {
        Self::State(error)
    }
}
