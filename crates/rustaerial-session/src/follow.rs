//! Shows a model that another program simulates.

use std::sync::{Arc, Mutex, PoisonError};
use std::time::Instant;

use rustaerial::model::Quantity;

use crate::time::Clock;
use crate::{RunEnd, RunSummary, Session, SessionError};

/// One moment of a model that is simulated elsewhere.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Elsewhere {
    /// Which run it belongs to. Its earlier moments are forgotten when another one comes.
    pub episode: u64,
    /// How many steps this run had.
    pub steps: u64,
    /// What is known of the state. The rest stays as at the start, also what is empty here
    /// because the other program does without it, for example without sensors.
    pub numbers: Vec<(Quantity, Vec<f64>)>,
}

/// Where the moments for a session come in, see [`Session::follow`].
#[derive(Clone, Debug, Default)]
pub struct Inlet(Arc<Mutex<Option<Elsewhere>>>);

impl Inlet {
    /// Leaves a moment for the next step. One that was not taken yet is forgotten.
    pub fn put(&self, moment: Elsewhere) {
        *self.0.lock().unwrap_or_else(PoisonError::into_inner) = Some(moment);
    }

    fn take(&self) -> Option<Elsewhere> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner).take()
    }
}

/// What a session that follows remembers.
#[derive(Debug)]
pub(crate) struct Following {
    inlet: Inlet,
    episode: Option<u64>,
}

impl Session {
    /// Simulates nothing from now on, but shows what another program does with this model, for
    /// example a training. A run or step of any length then only takes the newest moment that
    /// was put into the [`Inlet`]. Moments, their history and all values are read as before,
    /// and nothing can be changed. The session should have one copy, and steps as long as those
    /// of the other program.
    pub fn follow(&mut self) -> Inlet {
        self.clock = Clock::new(0.0, self.builder.options.timestep);
        let inlet = Inlet::default();
        self.following = Some(Following { inlet: inlet.clone(), episode: None });
        inlet
    }

    pub(crate) fn check_is_ours(&self) -> Result<(), SessionError> {
        if self.following.is_none() {
            return Ok(());
        }
        let problem = "this model is simulated by another program, so here it can only be watched";
        Err(SessionError::Request(problem.into()))
    }

    /// Takes the newest moment, if there is one. After an error all is as before.
    pub(crate) fn take_newest(&mut self) -> Result<RunSummary, SessionError> {
        let started = Instant::now();
        let newest = self.following.as_ref().and_then(|following| following.inlet.take());
        if let Some(Elsewhere { episode, steps, numbers }) = newest {
            let states = self.simulation.states_mut();
            for (quantity, numbers) in &numbers {
                let size = states.size(*quantity);
                // The delays of sensors are its last numbers, and a program that leaves the
                // sensors out does not have them.
                let fits = [0, size].contains(&numbers.len())
                    || *quantity == Quantity::Variation && numbers.len() < size;
                if !fits {
                    let problem = format!(
                        "the other program has another model than this file: it has {} numbers \
                         for {quantity:?}, not {size}",
                        numbers.len()
                    );
                    return Err(SessionError::Request(problem));
                }
                if !numbers.iter().all(|number| number.is_finite()) {
                    let problem = format!("{quantity:?} of the other program is not finite");
                    return Err(SessionError::Request(problem));
                }
            }
            for (quantity, numbers) in &numbers {
                for (place, number) in states.array_mut(*quantity).iter_mut().zip(numbers) {
                    *place = *number;
                }
            }
            let time = self.clock.time(steps);
            states.array_mut(Quantity::Time).fill(time);
            states.array_mut(Quantity::TimeCarry).fill(0.0);
            states.steps_mut().fill(steps);
            let is_another = self.following.as_mut().is_some_and(|following| {
                following.episode.replace(episode) != Some(episode) || steps < self.steps
            });
            self.steps = steps;
            if is_another {
                self.begin_history_again();
            } else {
                self.remember();
            }
        }
        Ok(RunSummary {
            end: RunEnd::Completed,
            steps: 0,
            steps_left: 0,
            time: self.time(),
            simulated_time: 0.0,
            wall_time: started.elapsed().as_secs_f64(),
            copies: self.simulation.states().copies(),
            threads: self.simulation.threads(),
            failures: Vec::new(),
            warnings: Vec::new(),
        })
    }
}
