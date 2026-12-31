use std::ops::ControlFlow;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::{Session, SessionError};

/// How far a run goes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Length {
    /// This many seconds of simulated time. If that is no whole number of steps, the
    /// last step goes beyond it.
    Seconds(f64),
    /// This many steps.
    Steps(u64),
}

/// How fast a run goes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Speed {
    /// As fast as possible.
    #[default]
    Fast,
    /// This many simulated seconds in each real one. A machine that is too slow for it
    /// goes as fast as it can.
    RealTime(f64),
}

/// Why a run ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RunEnd {
    /// It went as far as it should. Some copies can have failed, see
    /// [`RunSummary::failures`].
    Completed,
    /// The caller stopped it. Another run goes on from there.
    Paused,
    /// Every copy failed.
    Failed,
}

/// A copy that stopped, because its next step would give infinite or undefined
/// numbers.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct CopyFailure {
    /// The number of the copy.
    pub copy: usize,
    /// The time in seconds of its last valid state, which it still has.
    pub time: f64,
    /// What would not be finite, for example `Velocities`.
    pub quantity: String,
}

/// What a run did.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct RunSummary {
    /// Why it ended.
    pub end: RunEnd,
    /// How many steps it made with each copy that did not fail.
    pub steps: u64,
    /// How many are left if it was paused or failed.
    pub steps_left: u64,
    /// The simulated time in seconds at its end.
    pub time: f64,
    /// How many seconds of simulated time it took.
    pub simulated_time: f64,
    /// How many real seconds it took.
    pub wall_time: f64,
    /// How many copies there are.
    pub copies: usize,
    /// How many threads shared the work.
    pub threads: usize,
    /// All copies that have failed since the start.
    pub failures: Vec<CopyFailure>,
    /// Limits of the engine that copies exceeded, and what to do about it. A copy gives
    /// each warning once, in the first run in which it happens.
    pub warnings: Vec<String>,
}

/// How long the simulation runs before the session looks up. Then it calls the
/// watcher, writes the recording to the disk and waits for the real time.
const TICK: Duration = Duration::from_millis(10);

/// A run that can begin.
struct Plan {
    /// The steps of the session at its end.
    last: u64,
    /// Simulated seconds in each real one, if that matters.
    pace: Option<f64>,
    /// The steps after which the clock must be looked at.
    most_at_once: u64,
}

impl Session {
    /// Runs all copies.
    ///
    /// # Errors
    ///
    /// When the length or speed makes no sense, or the recording cannot be written.
    /// A copy that fails is not an error, see [`RunSummary::failures`].
    pub fn run(&mut self, length: Length, speed: Speed) -> Result<RunSummary, SessionError> {
        self.run_watched(length, speed, &mut |_| ControlFlow::Continue(()))
    }

    /// Makes some steps as fast as possible.
    ///
    /// # Errors
    ///
    /// When the recording cannot be written.
    pub fn step(&mut self, steps: u64) -> Result<RunSummary, SessionError> {
        self.run(Length::Steps(steps), Speed::Fast)
    }

    /// Runs all copies, and calls `watch` about every 10 ms, or after each step that
    /// takes longer. It can look at the session, and pause the run with
    /// [`ControlFlow::Break`]. To go on, run the [`steps_left`](RunSummary::steps_left).
    /// The results are the same as without a pause.
    ///
    /// # Errors
    ///
    /// As for [`run`](Self::run). After an error of the recording, the copies are where
    /// it happened, and the recording is closed.
    pub fn run_watched(
        &mut self,
        length: Length,
        speed: Speed,
        watch: &mut dyn FnMut(&Self) -> ControlFlow<()>,
    ) -> Result<RunSummary, SessionError> {
        if self.following.is_some() {
            return self.take_newest();
        }
        let first = self.steps;
        let Plan { last, pace, most_at_once } = self.prepare(length, speed)?;
        self.refresh_recording()?;
        let started = Instant::now();
        let mut end = RunEnd::Completed;
        self.record_rows()?;
        // The steps until the next look at the clock. Finds its size by itself, so that
        // looking takes no time worth mentioning.
        let mut tick = 1;
        while self.steps < last {
            let ticked = Instant::now();
            let until = last.min(self.steps.saturating_add(tick));
            while self.steps < until {
                let next =
                    self.recording.as_ref().map_or(until, super::record::Recording::next_row);
                self.make_steps(until.min(next).min(self.next_moment()) - self.steps)?;
                self.record_rows()?;
                if self.next_moment() <= self.steps {
                    self.remember();
                }
            }
            let spent = ticked.elapsed();
            if spent < TICK / 2 {
                tick = tick.saturating_mul(2).min(most_at_once);
            } else if spent > TICK * 2 {
                tick = (tick / 2).max(1);
            }
            self.flush_recording()?;
            if self.simulation.failures().count() == self.simulation.states().copies() {
                end = RunEnd::Failed;
                break;
            }
            let simulated = self.clock.time(self.steps) - self.clock.time(first);
            let due = pace.map(|factor| started + duration(simulated / factor));
            if self.wait(due, watch).is_break() && self.steps < last {
                end = RunEnd::Paused;
                break;
            }
        }
        if end == RunEnd::Failed {
            // The clock went on until this was noticed.
            let steps = self.simulation.states().steps();
            let copies = self.simulation.states().copies();
            self.steps = steps.iter().take(copies).copied().max().unwrap_or(first).max(first);
            // The last valid state is what people want to see.
            self.remember();
        }
        Ok(RunSummary {
            end,
            steps: self.steps - first,
            steps_left: last - self.steps,
            time: self.time(),
            simulated_time: self.clock.time(self.steps) - self.clock.time(first),
            wall_time: started.elapsed().as_secs_f64(),
            copies: self.simulation.states().copies(),
            threads: self.simulation.threads(),
            failures: self.failures(),
            warnings: self.new_warnings(),
        })
    }

    /// Finds out whether [`run`](Self::run) would accept this, and starts the threads,
    /// but makes no step. Call it before [`start_recording`](Self::start_recording), so
    /// that a run that is refused costs no file.
    ///
    /// # Errors
    ///
    /// When the length or speed makes no sense, or the system does not give so many
    /// threads.
    pub fn check_run(&mut self, length: Length, speed: Speed) -> Result<(), SessionError> {
        self.prepare(length, speed).map(drop)
    }

    fn prepare(&mut self, length: Length, speed: Speed) -> Result<Plan, SessionError> {
        let steps = self.steps_of(length)?;
        let pace = match speed {
            Speed::Fast => None,
            Speed::RealTime(factor) if factor.is_finite() && factor > 0.0 => Some(factor),
            Speed::RealTime(_) => {
                return Err(SessionError::Request("the speed must be above zero".into()));
            }
        };
        let last = self.steps.checked_add(steps).ok_or_else(too_long)?;
        let most_at_once = pace.map_or(u64::MAX, |factor| {
            whole((TICK.as_secs_f64() * factor / self.timestep()).floor()).max(1)
        });
        // A recording can only make the number of threads smaller, so a check without
        // it has started enough.
        let recorded = self.recording.as_ref().map_or(u64::MAX, super::record::Recording::every);
        self.choose_threads(steps, recorded.min(most_at_once))?;
        Ok(Plan { last, pace, most_at_once })
    }

    /// The copies that failed since the start.
    #[must_use]
    pub fn failures(&self) -> Vec<CopyFailure> {
        let failures = self.simulation.failures();
        failures
            .map(|failure| CopyFailure {
                copy: failure.copy,
                time: failure.time,
                quantity: format!("{:?}", failure.quantity),
            })
            .collect()
    }

    fn make_steps(&mut self, steps: u64) -> Result<(), SessionError> {
        if self.hands.is_some() {
            for _ in 0..steps {
                self.control();
                self.simulation.step(1)?;
                self.steps += 1;
            }
            return Ok(());
        }
        let mut left = steps;
        while left > 0 {
            // Only a 32-bit machine needs more than one call.
            let some = usize::try_from(left).unwrap_or(usize::MAX);
            self.simulation.step(some)?;
            left -= some as u64;
        }
        self.steps += steps;
        Ok(())
    }

    /// Calls `watch` once, and again for as long as there is time left.
    fn wait(
        &self,
        due: Option<Instant>,
        watch: &mut dyn FnMut(&Self) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        loop {
            watch(self)?;
            let left = due.map_or(Duration::ZERO, |due| due.duration_since(Instant::now()));
            if left.is_zero() {
                return ControlFlow::Continue(());
            }
            std::thread::sleep(left.min(TICK));
        }
    }

    fn timestep(&self) -> f64 {
        self.simulation.model().options().timestep
    }

    pub(crate) fn steps_of(&self, length: Length) -> Result<u64, SessionError> {
        /// Above this, a number of steps is no longer exact as a time.
        const MOST: f64 = 9_007_199_254_740_992.0;
        let seconds = match length {
            Length::Steps(steps) => return Ok(steps),
            Length::Seconds(seconds) => seconds,
        };
        if !seconds.is_finite() || seconds < 0.0 {
            return Err(SessionError::Request("the duration must be zero or more".into()));
        }
        let steps = seconds / self.timestep();
        // 5 s are 2500 steps of 2 ms, not 2501 because of rounding.
        let nearest = steps.round();
        let steps = if (steps - nearest).abs() <= 1e-9 * nearest { nearest } else { steps.ceil() };
        if steps < MOST { Ok(whole(steps)) } else { Err(too_long()) }
    }
}

fn too_long() -> SessionError {
    SessionError::Request("the run has too many steps".into())
}

/// A whole number that is not negative. Too large ones become the largest.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "the conversion stays in range by itself"
)]
pub(crate) fn whole(number: f64) -> u64 {
    number as u64
}

/// A very long time becomes a year.
fn duration(seconds: f64) -> Duration {
    Duration::try_from_secs_f64(seconds).unwrap_or(Duration::from_hours(8760))
}
