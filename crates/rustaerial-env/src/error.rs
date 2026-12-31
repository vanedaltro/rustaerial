use std::error::Error;
use std::fmt::{self, Display, Formatter};

use rustaerial_model::{BuildError, StateError};
use rustaerial_sim::SimulationError;

/// Environments that cannot be made or continued.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum EnvError {
    /// Something in the description of the task is wrong.
    Task {
        /// Where, such as `reward 'closeness'`. Empty for the text as a whole.
        place: String,
        /// What is wrong, and what would be right.
        problem: String,
    },
    /// The model cannot be built with the settings of the task.
    Model(BuildError),
    /// The engine cannot work.
    Engine(SimulationError),
    /// A setting of the batch is wrong, or what was given to a call does not fit.
    Batch(String),
    /// A term of the caller failed.
    OwnTerm {
        /// Its name.
        term: String,
        /// What it said.
        problem: String,
    },
    /// The last call failed in the middle. Only a reset of all environments, or going back
    /// to a saved batch, gives a state that means something.
    NeedsReset,
}

impl EnvError {
    /// Something in the description of the task is wrong.
    #[must_use]
    pub fn task(place: &str, problem: impl Into<String>) -> Self {
        Self::Task { place: place.to_owned(), problem: problem.into() }
    }
}

impl Display for EnvError {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::Task { place, problem } if place.is_empty() => write!(f, "task: {problem}"),
            Self::Task { place, problem } => write!(f, "task: {place}: {problem}"),
            Self::Model(error) => write!(f, "the model for this task: {error}"),
            Self::Engine(error) => error.fmt(f),
            Self::Batch(problem) => f.write_str(problem),
            Self::OwnTerm { term, problem } => write!(f, "own term '{term}': {problem}"),
            Self::NeedsReset => {
                f.write_str("the last call failed in the middle; reset all environments first")
            }
        }
    }
}

impl Error for EnvError {}

impl From<BuildError> for EnvError {
    fn from(error: BuildError) -> Self {
        Self::Model(error)
    }
}

impl From<SimulationError> for EnvError {
    fn from(error: SimulationError) -> Self {
        Self::Engine(error)
    }
}

impl From<StateError> for EnvError {
    fn from(error: StateError) -> Self {
        Self::Engine(error.into())
    }
}
