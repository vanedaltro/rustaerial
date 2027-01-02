use std::fmt::{self, Debug, Formatter};
use std::mem;
use std::panic::resume_unwind;
use std::sync::Arc;

use rustaerial_dynamics::{Contact, Workspace, attach, forward, measure, settle_rotors, step};
use rustaerial_flight::{AircraftForces, AreaDrag, Propulsion, SimpleFluid, Surroundings};
use rustaerial_math::Real;
use rustaerial_model::{
    BlocksMut, BuildError, CopyMut, CopyRef, Model, StageKind, Stages, State, StateError,
};

use crate::multirotor::Controllers;
use crate::{Backend, Failure, SimulationError, Snapshot, Team};

/// Steps copies on the processor.
///
/// Each thread takes whole blocks of copies. It makes all steps of one copy
/// before it goes on to the next, which keeps the copy in the fastest memory.
pub struct CpuBackend<T: Real> {
    physics: Physics<T>,
    parts: Vec<Part<T>>,
    /// Only for more than one thread.
    team: Option<Team<Work<T>>>,
}

impl<T: Real> CpuBackend<T> {
    /// One thread. The simple fluid forces, drag areas and rotors are added to the
    /// stages if the model has them.
    #[must_use]
    pub fn new(model: Arc<Model<T>>, stages: Stages<T>) -> Self {
        Self::with_problem(model, stages).0
    }

    /// The same, and what is wrong with a controller of the model, which is left out then.
    pub(crate) fn with_problem(
        model: Arc<Model<T>>,
        stages: Stages<T>,
    ) -> (Self, Option<BuildError>) {
        let parts = vec![Part::new(&model)];
        let (stages, problem) = all_stages(&model, stages);
        let physics = Physics { model, stages: Arc::new(stages) };
        (Self { physics, parts, team: None }, problem)
    }

    pub(crate) fn set_stages(&mut self, stages: Stages<T>) {
        self.physics.stages = Arc::new(with_model_stages(&self.physics.model, stages));
    }

    /// Gives the rotors of every copy that has not failed the speeds that fit their
    /// control values. A copy where that is not possible stays as it is: its next
    /// step will fail.
    pub(crate) fn settle_rotors(&mut self, copies: &mut Snapshot<T>) {
        let Physics { model, stages } = &self.physics;
        let [Part { state, workspace }, ..] = &mut self.parts[..] else { return };
        for (number, failure) in copies.failures.iter().enumerate() {
            if failure.is_none()
                && let Some(mut copy) = copies.states.copy_mut(number)
            {
                copy.as_ref().load(state);
                if settle_rotors(model, stages, state, workspace).is_ok() {
                    // Cannot fail, because the state came from here.
                    let _ = copy.store_motion(state);
                }
            }
        }
    }

    /// The contacts in this state.
    pub(crate) fn contacts(&mut self, copy: &CopyRef<'_, T>) -> Result<&[Contact<T>], StateError> {
        let Physics { model, stages } = &self.physics;
        let [Part { state, workspace }, ..] = &mut self.parts[..] else { return Ok(&[]) };
        copy.load(state);
        forward(model, stages, state, workspace)?;
        Ok(workspace.contacts())
    }

    /// Lets an equality hold its bodies where they are in this copy.
    pub(crate) fn attach(
        &mut self,
        copy: &mut CopyMut<'_, T>,
        equality: usize,
    ) -> Result<(), StateError> {
        let [Part { state, workspace }, ..] = &mut self.parts[..] else { return Ok(()) };
        copy.as_ref().load(state);
        attach(&self.physics.model, state, workspace, equality)?;
        copy.set_held_place(equality, &state.held_places[equality])?;
        copy.set_equality(equality, true)
    }

    /// What the sensors would show in this state without errors.
    pub(crate) fn true_sensor_values(&mut self, copy: &CopyRef<'_, T>) -> Result<&[T], StateError> {
        let Physics { model, stages } = &self.physics;
        let [Part { state, workspace }, ..] = &mut self.parts[..] else { return Ok(&[]) };
        copy.load(state);
        measure(model, stages, state, workspace)
    }

    pub(crate) fn threads(&self) -> usize {
        self.team.as_ref().map_or(1, Team::threads)
    }

    pub(crate) fn set_threads(&mut self, threads: usize) -> Result<(), SimulationError> {
        self.team = if threads <= 1 { None } else { Some(Team::new(threads, Work::share)?) };
        // With more parts than threads, a thread that is done early finds more
        // work. The pool has an upper limit for threads.
        let parts = if self.team.is_some() { 4 * self.threads() } else { 1 };
        self.parts = (0..parts).map(|_| Part::new(&self.physics.model)).collect();
        Ok(())
    }
}

impl<T: Real> Debug for CpuBackend<T> {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.debug_struct("CpuBackend")
            .field("stages", &self.physics.stages)
            .field("threads", &self.threads())
            .finish_non_exhaustive()
    }
}

impl<T: Real> Backend<T> for CpuBackend<T> {
    fn step(&mut self, copies: &mut Snapshot<T>, steps: usize) -> Result<(), SimulationError> {
        let Some(team) = &self.team else {
            self.physics.step(&mut self.parts, copies, steps);
            return Ok(());
        };
        // Moving these moves only a few pointers.
        let (copies_moved, parts) = (mem::take(copies), mem::take(&mut self.parts));
        let work = Work { physics: self.physics.clone(), parts, copies: copies_moved, steps };
        let (work, result) = team.run(work);
        *copies = work.copies;
        self.parts = work.parts;
        result.unwrap_or_else(|panic| resume_unwind(panic));
        Ok(())
    }
}

/// Adds the stages for what is in the model itself: the simple fluid forces, drag areas,
/// aircraft, rotors, controllers, and what sensors measure of the air. For programs that step a
/// state with `rustaerial_dynamics` themselves; a [`Simulation`](crate::Simulation) does it
/// always.
#[must_use]
pub fn with_model_stages<T: Real>(model: &Model<T>, stages: Stages<T>) -> Stages<T> {
    all_stages(model, stages).0
}

/// See [`with_model_stages`]. Also what is wrong with a controller.
fn all_stages<T: Real>(model: &Model<T>, stages: Stages<T>) -> (Stages<T>, Option<BuildError>) {
    let mut stages = with_parts_of(model, stages);
    // Last, because how the vehicles fly depends on all the others.
    match Controllers::new(model, &stages) {
        Ok(Some(controllers)) => stages.add(StageKind::Propulsion, controllers),
        Ok(None) => {}
        Err(problem) => return (stages, Some(problem)),
    }
    (stages, None)
}

/// Adds what the model has besides controllers, as [`with_model_stages`] does. For calculations
/// where the control values come from somewhere else, such as steady states.
#[must_use]
pub fn with_parts_of<T: Real>(model: &Model<T>, mut stages: Stages<T>) -> Stages<T> {
    if let Some(fluid) = SimpleFluid::new(model) {
        stages.add(StageKind::Air, fluid);
    }
    if let Some(drag) = AreaDrag::new(model) {
        stages.add(StageKind::Aerodynamics, drag);
    }
    if let Some(aircraft) = AircraftForces::new(model) {
        stages.add(StageKind::Aerodynamics, aircraft.with_magnetic_field(model));
    }
    if let Some(propulsion) = Propulsion::new(model) {
        stages.add(StageKind::Propulsion, propulsion);
    }
    if let Some(surroundings) = Surroundings::new(model) {
        stages.add(StageKind::Air, surroundings);
    }
    stages
}

struct Work<T: Real> {
    physics: Physics<T>,
    parts: Vec<Part<T>>,
    copies: Snapshot<T>,
    steps: usize,
}

impl<T: Real> Work<T> {
    fn share(&mut self) {
        self.physics.step(&mut self.parts, &mut self.copies, self.steps);
    }
}

/// What all copies share.
#[derive(Clone)]
struct Physics<T: Real> {
    model: Arc<Model<T>>,
    stages: Arc<Stages<T>>,
}

/// The memory for stepping some of the copies. It has no `Clone` on purpose: a clone does
/// not keep the memory that is set aside, so steps would allocate.
struct Part<T: Real> {
    state: State<T>,
    workspace: Workspace<T>,
}

impl<T: Real> Part<T> {
    fn new(model: &Model<T>) -> Self {
        Self { state: State::new(model), workspace: Workspace::new(model) }
    }
}

type Failures<T> = [Option<Failure<T>>];

impl<T: Real> Physics<T> {
    fn step(&self, parts: &mut [Part<T>], copies: &mut Snapshot<T>, steps: usize) {
        self.share(parts, copies.states.blocks_mut(), &mut copies.failures, steps);
    }

    /// Halves the work until there is one part for each piece. More than one part
    /// may only be given on a thread of the team.
    fn share(
        &self,
        parts: &mut [Part<T>],
        blocks: BlocksMut<'_, T>,
        failures: &mut Failures<T>,
        steps: usize,
    ) {
        let pieces = parts.len().min(blocks.len());
        if pieces > 1 {
            let half = pieces / 2;
            let middle = blocks.len() * half / pieces;
            let (blocks, more_blocks) = blocks.split_at(middle);
            let (failures, more_failures) =
                failures.split_at_mut(blocks.copies().min(failures.len()));
            let (parts, more_parts) = parts.split_at_mut(half);
            rayon_core::join(
                || self.share(parts, blocks, failures, steps),
                || self.share(more_parts, more_blocks, more_failures, steps),
            );
        } else if let [part, ..] = parts {
            self.step_blocks(part, blocks, failures, steps);
        }
    }

    fn step_blocks(
        &self,
        part: &mut Part<T>,
        blocks: BlocksMut<'_, T>,
        failures: &mut Failures<T>,
        steps: usize,
    ) {
        let mut failures = failures.iter_mut();
        for mut block in blocks {
            let first = block.first_copy();
            for (lane, failure) in failures.by_ref().take(block.copies()).enumerate() {
                if failure.is_none()
                    && let Some(mut copy) = block.copy_mut(lane)
                {
                    *failure = self.step_copy(part, first + lane, &mut copy, steps);
                }
            }
        }
    }

    /// Returns the failure if there was one.
    fn step_copy(
        &self,
        part: &mut Part<T>,
        number: usize,
        copy: &mut CopyMut<'_, T>,
        steps: usize,
    ) -> Option<Failure<T>> {
        let Part { state, workspace } = part;
        copy.as_ref().load(state);
        let result = (0..steps).try_for_each(|_| step(&self.model, &self.stages, state, workspace));
        let failure = match result {
            Err(StateError::NotFinite { quantity } | StateError::WrongSize { quantity, .. }) => {
                Some(Failure { copy: number, time: state.time, quantity })
            }
            // The other errors are not about steps.
            _ => None,
        };
        // Cannot fail, because the state came from here.
        copy.store_motion(state).ok()?;
        if !self.model.controllers().is_empty() {
            for (place, control) in copy.controls_mut().iter_mut().zip(&state.controls) {
                *place = *control;
            }
        }
        failure
    }
}
