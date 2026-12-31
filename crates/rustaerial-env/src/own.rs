use std::fmt::{self, Debug, Formatter};
use std::ops::Range;

use rustaerial_model::BatchState;

use crate::{Field, TermSpec};

/// What an [`OwnTerm`] is for.
#[derive(Clone, Debug, PartialEq)]
pub enum OwnKind {
    /// Part of what an agent sees, with these numbers.
    Observation(Vec<Field>),
    /// Part of the reward.
    Reward,
    /// A reason to end the episode: any number but zero ends it.
    End,
}

/// The function of an own term. It fills a table with a row for each agent of each
/// environment, and says in words what went wrong if it cannot.
pub type OwnFunction<T> = dyn FnMut(&OwnInput<'_, T>, &mut [T]) -> Result<(), String> + Send;

/// A term of the caller that gets the whole batch at once, for languages in which a call for
/// each environment would take too long. A task names it like any other term, once.
///
/// It is called once for each step, on the thread of the caller. An observation is called
/// again if environments began a new episode, and then only their rows count.
pub struct OwnTerm<T> {
    /// Its name in a task.
    pub name: String,
    /// What it is for.
    pub kind: OwnKind,
    /// What it needs to know: observations that are made for it, and not shown to the policy
    /// unless the task has them too.
    pub inputs: Vec<TermSpec>,
    /// The function.
    pub run: Box<OwnFunction<T>>,
}

impl<T> Debug for OwnTerm<T> {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        let Self { name, kind, inputs, .. } = self;
        f.debug_struct("OwnTerm")
            .field("name", name)
            .field("kind", kind)
            .field("inputs", inputs)
            .finish_non_exhaustive()
    }
}

/// What an own term can read.
#[derive(Clone, Copy, Debug)]
pub struct OwnInput<'a, T> {
    /// How many environments there are.
    pub envs: usize,
    /// How many agents each has.
    pub agents: usize,
    /// The inputs of all own terms: a row of [`width`](Self::width) numbers for each agent of
    /// each environment.
    pub table: &'a [T],
    /// The numbers in a row.
    pub width: usize,
    /// The names of the inputs of this term, and the columns where they are.
    pub columns: &'a [(String, Range<usize>)],
    /// `None` in the call of each step. In the call for new episodes, says for each environment
    /// whether it has begun one.
    pub started: Option<&'a [bool]>,
    /// The states of all environments.
    pub states: &'a BatchState<T>,
}

impl<'a, T> OwnInput<'a, T> {
    /// The numbers of one input for each agent of each environment, one after the other.
    /// `None` if the term did not ask for it.
    #[must_use]
    pub fn rows(&self, input: &str) -> Option<impl ExactSizeIterator<Item = &'a [T]> + use<'a, T>> {
        let (_, columns) = self.columns.iter().find(|(name, _)| name == input)?;
        let (table, width) = (self.table, self.width);
        Some((0..self.envs * self.agents).map(move |row| &table[row * width..][columns.clone()]))
    }
}
