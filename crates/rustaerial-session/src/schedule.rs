//! Runs in which values change on the way, such as the wind.

use serde::{Deserialize, Serialize};

use crate::{Change, Length, RunEnd, RunSummary, Session, SessionError, Speed};

/// A change at a moment of a run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LaterChange {
    /// How many simulated seconds after the beginning of the run. It happens at the first step
    /// that is not earlier.
    pub after: f64,
    /// What changes then.
    #[serde(flatten)]
    pub change: Change,
}

/// Changes with the number of steps after which they come, in this order.
type Moments<'c> = Vec<(u64, &'c LaterChange)>;

impl LaterChange {
    /// Reads `2.5 path=value`, or `2.5 1:path=value` for copy 1.
    ///
    /// # Errors
    ///
    /// If it has another form.
    pub fn from_text(text: &str) -> Result<Self, SessionError> {
        let parts = text.trim().split_once(char::is_whitespace);
        let read = parts.and_then(|(after, rest)| Some((after.parse().ok()?, rest.trim())));
        let Some((after, change)) = read else {
            let problem = format!("'{text}' is not of the form 'seconds path=value'");
            return Err(SessionError::Request(problem));
        };
        Ok(Self { after, change: Change::for_copies(change)? })
    }
}

impl Session {
    /// Runs all copies, and changes values on the way. The flight is the same as with a
    /// [`change`](Self::change) between two runs. Changes of the same step happen together, in
    /// their order.
    ///
    /// # Errors
    ///
    /// As for [`check_scheduled`](Self::check_scheduled), before the first step. As for
    /// [`run`](Self::run) and [`change`](Self::change), where a change turns out to be
    /// impossible only when it comes; the session is then at that moment.
    pub fn run_scheduled(
        &mut self,
        length: Length,
        speed: Speed,
        later: &[LaterChange],
    ) -> Result<RunSummary, SessionError> {
        let (steps, moments) = self.moments(length, later)?;
        self.check_run(length, speed)?;
        let mut sum: Option<RunSummary> = None;
        let mut made = 0;
        for now in moments.chunk_by(|(one, _), (other, _)| one == other) {
            let next = now[0].0;
            // A change at the very beginning comes before the first row of a recording.
            if next > made {
                let part = self.run(Length::Steps(next - made), speed)?;
                made = next;
                let is_over = part.end != RunEnd::Completed;
                let all = joined(sum.take(), part);
                if is_over {
                    return Ok(RunSummary { steps_left: steps - all.steps, ..all });
                }
                sum = Some(all);
            }
            let now: Vec<Change> = now.iter().map(|(_, later)| later.change.clone()).collect();
            self.change(&now)?;
        }
        let part = self.run(Length::Steps(steps - made), speed)?;
        let all = joined(sum, part);
        Ok(RunSummary { steps_left: steps - all.steps, ..all })
    }

    /// Finds out whether [`run_scheduled`](Self::run_scheduled) would begin, as
    /// [`check_run`](Self::check_run) does.
    ///
    /// # Errors
    ///
    /// When the length or speed makes no sense, a change comes after the end, its value does not
    /// exist or cannot change during a run, or its content has the wrong form.
    pub fn check_scheduled(
        &mut self,
        length: Length,
        speed: Speed,
        later: &[LaterChange],
    ) -> Result<(), SessionError> {
        self.moments(length, later)?;
        self.check_run(length, speed)
    }

    /// The number of steps, and after how many of them each change comes, in this order.
    fn moments<'c>(
        &self,
        length: Length,
        later: &'c [LaterChange],
    ) -> Result<(u64, Moments<'c>), SessionError> {
        let steps = self.steps_of(length)?;
        let mut moments = Vec::with_capacity(later.len());
        for change in later {
            let step = self.steps_of(Length::Seconds(change.after))?;
            if step >= steps {
                let LaterChange { after, change } = change;
                let problem =
                    format!("the change of {} after {after} s is not in the run", change.path);
                return Err(SessionError::Request(problem));
            }
            self.check_later(&change.change)?;
            moments.push((step, change));
        }
        // Equal ones stay in their order.
        moments.sort_by_key(|(step, _)| *step);
        Ok((steps, moments))
    }
}

/// What a run did together with the one before it, if there was one.
fn joined(before: Option<RunSummary>, run: RunSummary) -> RunSummary {
    let Some(before) = before else { return run };
    RunSummary {
        steps: before.steps + run.steps,
        simulated_time: before.simulated_time + run.simulated_time,
        wall_time: before.wall_time + run.wall_time,
        warnings: [before.warnings, run.warnings].concat(),
        ..run
    }
}
