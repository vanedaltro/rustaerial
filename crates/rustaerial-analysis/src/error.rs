use std::error::Error;
use std::fmt::{self, Display, Formatter};

use rustaerial_model::StateError;

/// Why a trim, a linear model or a sweep cannot be computed. That no steady state exists is not
/// an error, see [`Found`](crate::Found).
#[derive(Clone, Debug, PartialEq)]
pub struct TrimError {
    problem: String,
    is_stop: bool,
}

impl TrimError {
    /// With this text, which says what is wrong and what to do.
    #[must_use]
    pub fn new(problem: impl Into<String>) -> Self {
        Self { problem: problem.into(), is_stop: false }
    }

    /// The calculation was [told to stop](crate::Evaluator::stop_when).
    pub(crate) fn stopped() -> Self {
        Self { is_stop: true, ..Self::new("the calculation was stopped") }
    }

    /// Whether nothing is wrong, but the calculation was
    /// [told to stop](crate::Evaluator::stop_when).
    #[must_use]
    pub fn is_stop(&self) -> bool {
        self.is_stop
    }

    /// The same, with where it happened in front.
    pub(crate) fn at(self, place: &str) -> Self {
        if self.is_stop { self } else { Self::new(format!("at {place}: {}", self.problem)) }
    }
}

impl Display for TrimError {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.write_str(&self.problem)
    }
}

impl Error for TrimError {}

impl From<StateError> for TrimError {
    fn from(error: StateError) -> Self {
        Self::new(error.to_string())
    }
}
