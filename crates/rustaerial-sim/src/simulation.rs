use std::sync::Arc;

use rustaerial_dynamics::Contact;
use rustaerial_math::Real;
use rustaerial_model::{BatchState, Model, Stages, State, StateError};

use crate::{Backend, CpuBackend, Failure, SimulationError, Snapshot};

/// Many copies of one model, or a single one, that move on their own.
#[derive(Debug)]
pub struct Simulation<T: Real, B = CpuBackend<T>> {
    model: Arc<Model<T>>,
    backend: B,
    copies: Snapshot<T>,
}

impl<T: Real> Simulation<T> {
    /// This many copies in the starting state of the model, on the processor with
    /// one thread. The simple fluid forces, drag areas and rotors act if the model has
    /// them.
    ///
    /// # Errors
    ///
    /// When there is no memory for so many, or a controller cannot fly its vehicle.
    pub fn new(model: Arc<Model<T>>, copies: usize) -> Result<Self, SimulationError> {
        let (backend, problem) = CpuBackend::with_problem(Arc::clone(&model), Stages::new());
        if let Some(problem) = problem {
            return Err(SimulationError::Backend(problem.to_string()));
        }
        Self::with_backend(model, copies, backend)
    }

    /// Replaces all force stages by these, except for the simple fluid forces, drag
    /// areas and rotors of the model, which are always added.
    #[must_use]
    pub fn with_stages(mut self, stages: Stages<T>) -> Self {
        self.backend.set_stages(stages);
        self
    }

    /// Gives the rotors of every copy the speeds that they reach in the end with the
    /// present control values and motion, and the batteries the voltages that belong
    /// to them. This uses no time and no charge.
    ///
    /// Rotors stand still in a new state and after [`reset`](Self::reset). So set the
    /// control values and call this to begin in flight. A copy with values that are
    /// not finite stays as it is.
    ///
    /// # Errors
    ///
    /// When the states were replaced by some of other sizes.
    pub fn settle_rotors(&mut self) -> Result<(), SimulationError> {
        self.copies.states.check(&self.model)?;
        self.copies.failures.resize(self.copies.states.copies(), None);
        self.backend.settle_rotors(&mut self.copies);
        Ok(())
    }

    /// Where the shapes of a copy touch in its present state, with the forces there. This
    /// calculates them anew, because copies do not store them.
    ///
    /// The state of a copy says for less work whether something touched during any step:
    /// [`State::record`].
    ///
    /// # Errors
    ///
    /// When there is no such copy, or the states were replaced by some of other sizes.
    ///
    /// # Panics
    ///
    /// Only if a force stage panics.
    pub fn contacts(&mut self, copy: usize) -> Result<&[Contact<T>], StateError> {
        let states = &self.copies.states;
        states.check(&self.model)?;
        let copies = states.copies();
        let state = states.copy(copy).ok_or(StateError::NoSuchCopy { copy, copies })?;
        self.backend.contacts(&state)
    }

    /// Lets an equality of two places hold its bodies where they are now in a copy, for example
    /// a gripper and the load between its fingers. Nothing jumps, and the momentum of both
    /// together stays. [`CopyMut::set_equality`](rustaerial_model::CopyMut::set_equality)
    /// releases them again.
    ///
    /// The forces act at the first place of the equality, for example between the fingers. How
    /// far the other body is from there does not matter, so a program should first look
    /// whether they touch, as with [`contacts`](Self::contacts): far away, the load swings like
    /// on a long and soft lever before it comes to rest.
    ///
    /// # Errors
    ///
    /// When there is no such copy or equality, when the equality is about joints or tendons, or
    /// when the state is not finite. Nothing is changed then.
    pub fn attach(&mut self, copy: usize, equality: usize) -> Result<(), StateError> {
        let states = &mut self.copies.states;
        states.check(&self.model)?;
        let copies = states.copies();
        let mut state = states.copy_mut(copy).ok_or(StateError::NoSuchCopy { copy, copies })?;
        self.backend.attach(&mut state, equality)
    }

    /// What the sensors of a copy would show in its present state if they had no errors, no
    /// rate and no delay, in the order of their readings. The readings themselves are in the
    /// state: [`State::sensor_values`].
    ///
    /// # Errors
    ///
    /// When there is no such copy, or the states were replaced by some of other sizes.
    ///
    /// # Panics
    ///
    /// Only if a force stage panics.
    pub fn true_sensor_values(&mut self, copy: usize) -> Result<&[T], StateError> {
        let states = &self.copies.states;
        states.check(&self.model)?;
        let copies = states.copies();
        let state = states.copy(copy).ok_or(StateError::NoSuchCopy { copy, copies })?;
        self.backend.true_sensor_values(&state)
    }

    /// Shares the work among this many threads, at least one. More than the
    /// machine has processors makes it slower.
    ///
    /// # Errors
    ///
    /// When the system does not give so many.
    pub fn with_threads(mut self, threads: usize) -> Result<Self, SimulationError> {
        self.set_threads(threads)?;
        Ok(self)
    }

    /// Shares the work among another number of threads from now on. The results stay
    /// the same. Starting threads takes longer than many steps.
    ///
    /// # Errors
    ///
    /// When the system does not give so many. Those of before then go on.
    pub fn set_threads(&mut self, threads: usize) -> Result<(), SimulationError> {
        self.backend.set_threads(threads)
    }

    /// How many threads share the work.
    #[must_use]
    pub fn threads(&self) -> usize {
        self.backend.threads()
    }
}

impl<T: Real, B: Backend<T>> Simulation<T, B> {
    /// The same on another backend, which must have been made for this model.
    ///
    /// # Errors
    ///
    /// When there is no memory for so many copies.
    pub fn with_backend(
        model: Arc<Model<T>>,
        copies: usize,
        backend: B,
    ) -> Result<Self, SimulationError> {
        let states = BatchState::new(&model, copies)?;
        let copies = Snapshot { states, failures: vec![None; copies] };
        Ok(Self { model, backend, copies })
    }

    /// Chooses the random numbers. The seed is 0 otherwise.
    #[must_use]
    pub fn with_seed(mut self, seed: u64) -> Self {
        self.copies.states.set_seed(seed);
        self
    }

    /// The model.
    #[must_use]
    pub fn model(&self) -> &Arc<Model<T>> {
        &self.model
    }

    /// The states of all copies.
    #[must_use]
    pub fn states(&self) -> &BatchState<T> {
        &self.copies.states
    }

    /// The states of all copies, to change them. A copy that failed stays stopped
    /// until [`reset`](Self::reset).
    pub fn states_mut(&mut self) -> &mut BatchState<T> {
        &mut self.copies.states
    }

    /// Makes `steps` steps with every copy that has not failed.
    ///
    /// # Errors
    ///
    /// When the states were replaced by some of other sizes, or the backend
    /// fails. A copy that fails is not an error; see [`failures`](Self::failures).
    ///
    /// # Panics
    ///
    /// Only if a force stage panics.
    pub fn step(&mut self, steps: usize) -> Result<(), SimulationError> {
        self.copies.states.check(&self.model)?;
        // Differs only if the user replaced the states by more or fewer.
        self.copies.failures.resize(self.copies.states.copies(), None);
        self.backend.step(&mut self.copies, steps)
    }

    /// The copies that stopped, and why.
    pub fn failures(&self) -> impl Iterator<Item = &Failure<T>> {
        self.copies.failures.iter().flatten()
    }

    /// Puts a copy into the starting state of the model, and lets it run again if
    /// it had failed. Its number of steps goes on, so that it gets new random
    /// numbers instead of those of its last run.
    ///
    /// # Errors
    ///
    /// When there is no such copy.
    pub fn reset(&mut self, copy: usize) -> Result<(), StateError> {
        let states = &mut self.copies.states;
        let steps = states.copy(copy).map_or(0, |copy| copy.steps());
        states.store(copy, &State { steps, ..State::new(&self.model) })?;
        if let Some(failure) = self.copies.failures.get_mut(copy) {
            *failure = None;
        }
        Ok(())
    }

    /// Everything that [`restore`](Self::restore) needs to continue from here.
    #[must_use]
    pub fn save(&self) -> Snapshot<T> {
        self.copies.clone()
    }

    /// Goes back to a saved state, also one of another simulation of this model.
    /// What follows is the same as it was then, if the stages are the same.
    ///
    /// The saved state must be of this model. Only the sizes are compared, so a
    /// state of another model with the same bodies and joints is not noticed. The
    /// masses in it then replace those of this model.
    ///
    /// # Errors
    ///
    /// When the saved state has other sizes. Nothing is changed then.
    pub fn restore(&mut self, snapshot: &Snapshot<T>) -> Result<(), StateError> {
        snapshot.states.check(&self.model)?;
        self.copies.clone_from(snapshot);
        Ok(())
    }
}
