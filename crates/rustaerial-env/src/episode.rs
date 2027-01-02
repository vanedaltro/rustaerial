//! What happens to one environment during a call.

use rustaerial_dynamics::{Workspace, measure, settle_rotors, step};
use rustaerial_math::Real;
use rustaerial_model::{CopyMut, RandomKey, State};

use crate::draw::{Purpose, first_step};
use crate::plan::{Placed, Plan, Source, whole_steps};
use crate::registry::Observe;
use crate::tables::{Row, Sizes};
use crate::touch::feel;
use crate::{Draw, ResetMode, Touch, View};

/// Where an environment is in its episode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Status {
    /// The next action moves it.
    #[default]
    Flying,
    /// The episode is over, and the next one has not begun.
    Over,
    /// Something is not finite, so this call ends the episode. If it is an observation of the
    /// first moment, the next call does.
    Failed,
}

/// The places in the list of reasons that are no end terms.
const RUNNING: u32 = 0;
const TIME_LIMIT: u32 = 1;
const NOT_FINITE: u32 = 2;
const FIRST_END: u32 = 3;

/// The memory of a thread for one environment.
pub(crate) struct Worker<T: Real> {
    /// The number of the environment that it works on.
    pub env: usize,
    state: State<T>,
    workspace: Workspace<T>,
    /// The control values of one vehicle.
    controls: Vec<T>,
    /// The actions that arrive at the vehicles now, if they can be late.
    arrived: Vec<T>,
    /// The velocities before the step. Empty if nothing can touch.
    velocities: Vec<T>,
}

/// What own terms gave: for each a table with a row for each agent of each environment.
pub(crate) type OwnValues<T> = [Vec<T>];

impl<T: Real> Worker<T> {
    pub fn new(plan: &Plan<T>) -> Self {
        let model = &plan.setup.model;
        let state = State::new(model);
        // More than any vehicle has.
        let controls = vec![T::ZERO; state.controls.len() + state.properties.len()];
        let Sizes { agents, actions, late, .. } = plan.sizes;
        let arrived = vec![T::ZERO; if late > 0 { agents * actions } else { 0 }];
        let velocities = if plan.owners.is_empty() { Vec::new() } else { state.velocities.clone() };
        Self { env: 0, state, workspace: Workspace::new(model), controls, arrived, velocities }
    }
}

/// How a term sees a row. A macro, because the rest of the row must stay free to be written.
macro_rules! view {
    ($plan:expr, $state:expr, $row:expr, $agent:expr) => {
        view!($plan, $state, $row, $agent, &*$row.commands)
    };
    ($plan:expr, $state:expr, $row:expr, $agent:expr, $commands:expr) => {
        View {
            setup: &$plan.setup,
            state: $state,
            agent: $agent,
            actions_made: $row.actions_made[0],
            actions: &*$row.applied,
            previous: &*$row.previous,
            commands: $commands,
            touches: &*$row.touches,
        }
    };
}

impl<T: Real> Plan<T> {
    /// The first half of a call: the action, and all terms that are calculated here.
    pub fn fly(&self, worker: &mut Worker<T>, copy: &mut CopyMut<'_, T>, row: &mut Row<'_, T>) {
        row.started[0] = false;
        row.rewards.fill(T::ZERO);
        row.term_rewards.fill(T::ZERO);
        if row.status[0] == Status::Over {
            // The action is ignored.
            row.started[0] = self.reset == ResetMode::NextStep;
            return;
        }
        copy.as_ref().load(&mut worker.state);
        worker.state.key.seed = row.seeds[0];
        let is_given = row.actions.iter().all(|value| value.is_finite());
        if row.status[0] == Status::Flying && !(is_given && self.act(worker, copy, row)) {
            row.status[0] = Status::Failed;
        }
        row.actions_made[0] = row.actions_made[0].saturating_add(1);
        self.command(&worker.state, worker.state.key.copy, row, false);
        self.observe(&worker.state, row, false);
        self.judge(&worker.state, row);
    }

    /// Returns whether everything stayed finite. If not, the state is the last that was.
    fn act(&self, worker: &mut Worker<T>, copy: &mut CopyMut<'_, T>, row: &mut Row<'_, T>) -> bool {
        row.previous.copy_from_slice(row.applied);
        if !row.late.is_empty() {
            row.late.copy_within(..row.late.len() - row.applied.len(), row.applied.len());
            row.late[..row.applied.len()].copy_from_slice(row.applied);
        }
        row.touches.fill(Touch::default());
        let ranges = self.action_ranges.iter().cycle();
        for ((applied, wanted), [low, high]) in
            row.applied.iter_mut().zip(&*row.actions).zip(ranges)
        {
            let value = wanted.select_less(*low, *low, *wanted);
            *applied = high.select_less(value, *high, value);
        }
        if self.acts_in_flight {
            let env = worker.state.key.copy;
            for (index, term) in self.random.iter().enumerate() {
                let draw = Draw::new(row.seeds[0], env, row.episodes[0], Purpose::Random(index));
                term.in_flight(&self.setup, &draw, row.actions_made[0], &mut worker.state);
            }
        }
        let is_finite = (0..self.setup.steps_per_action).all(|number| {
            self.control(worker, row, number);
            let Worker { state, workspace, velocities, .. } = worker;
            if !velocities.is_empty() {
                velocities.copy_from_slice(&state.velocities);
            }
            let is_done = step(&self.setup.model, &self.stages, state, workspace).is_ok();
            if !velocities.is_empty() {
                let contacts = workspace.contacts();
                feel(&self.setup, &self.owners, contacts, state, velocities, row.touches);
            }
            is_done
        });
        let state = &worker.state;
        let is_stored = if self.acts_in_flight {
            copy.store(state).is_ok()
        } else {
            for (place, control) in copy.controls_mut().iter_mut().zip(&state.controls) {
                *place = *control;
            }
            copy.store_motion(state).is_ok()
        };
        is_finite && is_stored
    }

    /// Lets the action term write the control values. `number` is that of the engine step
    /// within the action.
    fn control(&self, worker: &mut Worker<T>, row: &mut Row<'_, T>, number: u32) {
        self.arrive(&mut worker.arrived, row, number);
        for (agent, vehicle) in self.setup.vehicles.iter().enumerate() {
            let properties = self.action.properties(agent);
            let count = vehicle.actuators.len() + properties.len();
            let controls = &mut worker.controls[..count];
            let memory = part(row.memory, agent, self.sizes.memory);
            let actions = if worker.arrived.is_empty() { &*row.applied } else { &worker.arrived };
            let view = View { actions, ..view!(self, &worker.state, row, agent) };
            self.action.control(&view, memory, controls);
            for (&place, control) in vehicle.controls.iter().zip(&*controls) {
                worker.state.controls[place] = *control;
            }
            let values = &worker.controls[vehicle.actuators.len()..];
            for (&place, value) in properties.iter().zip(values) {
                worker.state.properties[place] = *value;
            }
        }
    }

    /// Finds the action that each vehicle has received by this engine step.
    fn arrive(&self, arrived: &mut [T], row: &Row<'_, T>, number: u32) {
        if arrived.is_empty() {
            return;
        }
        let size = self.sizes.actions;
        for ((agent, arrived), delay) in
            arrived.chunks_exact_mut(size).enumerate().zip(&*row.delays)
        {
            // How many actions ago it was chosen.
            let age = delay.saturating_sub(number).div_ceil(self.setup.steps_per_action) as usize;
            let from = match age {
                0 => &row.applied[agent * size..][..size],
                _ => &row.late[((age - 1) * self.sizes.agents + agent) * size..][..size],
            };
            arrived.copy_from_slice(from);
        }
    }

    /// Starts or updates the commands.
    fn command(&self, state: &State<T>, env: u32, row: &mut Row<'_, T>, is_start: bool) {
        let action = row.actions_made[0];
        for (index, (term, place)) in self.commands.iter().zip(&self.setup.commands).enumerate() {
            let draw = Draw::new(row.seeds[0], env, row.episodes[0], Purpose::Command(index));
            for agent in 0..self.sizes.agents {
                let mut draw = draw.for_vehicle(agent).for_action(action);
                let values = part(row.commands, agent, self.sizes.commands);
                let values = &mut values[place.columns.clone()];
                let view = view!(self, state, row, agent, &[]);
                if is_start {
                    term.start(&view, &mut draw, values);
                } else {
                    term.update(&view, &mut draw, values);
                }
            }
        }
    }

    /// Writes what the agents see, and what own terms asked for.
    fn observe(&self, state: &State<T>, row: &mut Row<'_, T>, is_start: bool) {
        for agent in 0..self.sizes.agents {
            let view = view!(self, state, row, agent);
            observe(&self.observations, &view, row.observations, self.sizes.observations);
            observe(&self.inputs, &view, row.inputs, self.sizes.inputs);
        }
        self.remember(row, is_start, |term| matches!(term, Source::Here(_)));
    }

    /// Adds earlier values to the observations that show some.
    fn remember(
        &self,
        row: &mut Row<'_, T>,
        is_start: bool,
        is_chosen: impl Fn(&Source<dyn Observe<T>>) -> bool,
    ) {
        if self.sizes.past == 0 {
            return;
        }
        let with_past = self.observations.iter().filter(|placed| !placed.past.is_empty());
        for placed in with_past.filter(|placed| is_chosen(&placed.term)) {
            for agent in 0..self.sizes.agents {
                let seen = part(row.observations, agent, self.sizes.observations);
                let past = &mut part(row.past, agent, self.sizes.past)[placed.past.clone()];
                let size = placed.columns.len();
                let (now, earlier) = seen[placed.columns.start..].split_at_mut(size);
                // Later nobody would see it any more.
                note_not_finite(row.status, now);
                if is_start {
                    past.chunks_exact_mut(size).for_each(|slot| slot.copy_from_slice(now));
                }
                earlier[..past.len()].copy_from_slice(past);
                past.copy_within(..past.len() - size, size);
                past[..size].copy_from_slice(now);
            }
        }
    }

    /// Calculates rewards and ends.
    fn judge(&self, state: &State<T>, row: &mut Row<'_, T>) {
        for agent in 0..self.sizes.agents {
            let view = view!(self, state, row, agent);
            let rewards = part(row.term_rewards, agent, self.sizes.rewards);
            for (value, placed) in rewards.iter_mut().zip(&self.rewards) {
                if let Source::Here(term) = &placed.term {
                    *value = term.reward(&view) * placed.factor;
                }
            }
            let ends = part(row.term_ends, agent, self.sizes.ends);
            for (value, placed) in ends.iter_mut().zip(&self.ends) {
                if let Source::Here(term) = &placed.term {
                    *value = term.has_ended(&view);
                }
            }
        }
    }

    /// The second half of a call: adds up, decides whether the episode is over, and begins the
    /// next one.
    pub fn finish(
        &self,
        worker: &mut Worker<T>,
        copy: &mut CopyMut<'_, T>,
        row: &mut Row<'_, T>,
        own: &OwnValues<T>,
    ) {
        if row.started[0] {
            self.begin(worker, copy, row);
            return;
        }
        if row.status[0] == Status::Over {
            return;
        }
        let env = worker.env;
        self.take_own(env, row, own);
        // Learning goes wrong for good after a single such number.
        note_not_finite(row.status, row.observations);
        note_not_finite(row.status, row.term_rewards);
        for agent in 0..self.sizes.agents {
            let terms = part(row.term_rewards, agent, self.sizes.rewards);
            let sums = part(row.term_returns, agent, self.sizes.rewards);
            for (term, sum) in terms.iter().zip(sums) {
                *sum += *term;
                row.rewards[agent] += *term;
            }
            row.returns[agent] += row.rewards[agent];
        }
        note_not_finite(row.status, row.rewards);
        let reason = if row.status[0] == Status::Failed {
            NOT_FINITE
        } else if let Some(end) = self.first_end(row) {
            end
        } else if row.actions_made[0] >= self.setup.action_limit {
            TIME_LIMIT
        } else {
            RUNNING
        };
        row.reasons[0] = reason;
        row.timed_out[0] = reason == TIME_LIMIT;
        row.ended[0] = reason >= NOT_FINITE;
        if reason != RUNNING {
            row.final_observations.copy_from_slice(row.observations);
            row.final_returns.copy_from_slice(row.returns);
            row.final_term_returns.copy_from_slice(row.term_returns);
            row.final_lengths[0] = row.actions_made[0];
            row.status[0] = Status::Over;
            if self.reset == ResetMode::SameStep {
                row.started[0] = true;
                self.start(worker, copy, row);
            }
        }
    }

    /// The first end term that has caught an agent.
    fn first_end(&self, row: &Row<'_, T>) -> Option<u32> {
        let has_caught = |end: &usize| {
            row.term_ends.iter().skip(*end).step_by(self.sizes.ends).any(|caught| *caught)
        };
        let end = (0..self.sizes.ends).find(has_caught)?;
        u32::try_from(end).ok().map(|end| FIRST_END + end)
    }

    /// Copies what own terms gave into the row.
    fn take_own(&self, env: usize, row: &mut Row<'_, T>, own: &OwnValues<T>) {
        self.take_own_observations(env, row, own, false);
        for agent in 0..self.sizes.agents {
            let at = env * self.sizes.agents + agent;
            let rewards = part(row.term_rewards, agent, self.sizes.rewards);
            for (value, placed) in rewards.iter_mut().zip(&self.rewards) {
                if let Source::Own(index) = placed.term {
                    *value = own[index][at] * placed.factor;
                }
            }
            let ends = part(row.term_ends, agent, self.sizes.ends);
            for (value, placed) in ends.iter_mut().zip(&self.ends) {
                if let Source::Own(index) = placed.term {
                    *value = own[index][at] != T::ZERO;
                }
            }
        }
    }

    /// The same for observations alone, after environments have started.
    pub fn take_own_observations(
        &self,
        env: usize,
        row: &mut Row<'_, T>,
        own: &OwnValues<T>,
        is_start: bool,
    ) {
        for agent in 0..self.sizes.agents {
            let values = part(row.observations, agent, self.sizes.observations);
            for placed in &self.observations {
                if let Source::Own(index) = placed.term {
                    let values = &mut values[placed.columns.clone()];
                    let at = (env * self.sizes.agents + agent) * values.len();
                    for (value, own) in values.iter_mut().zip(&own[index][at..]) {
                        *value = *own * placed.factor;
                    }
                }
            }
        }
        self.remember(row, is_start, |term| matches!(term, Source::Own(_)));
    }

    /// Begins an episode in a call that did nothing else with the environment.
    pub fn begin(&self, worker: &mut Worker<T>, copy: &mut CopyMut<'_, T>, row: &mut Row<'_, T>) {
        row.rewards.fill(T::ZERO);
        row.term_rewards.fill(T::ZERO);
        row.term_ends.fill(false);
        (row.ended[0], row.timed_out[0], row.reasons[0]) = (false, false, RUNNING);
        self.start(worker, copy, row);
    }

    /// Begins the next episode. The results of the call stay.
    fn start(&self, worker: &mut Worker<T>, copy: &mut CopyMut<'_, T>, row: &mut Row<'_, T>) {
        // The batch has made sure that there are not more.
        let env = u32::try_from(worker.env).unwrap_or(u32::MAX);
        // From the largest number, which stands for no episode yet, to zero.
        row.episodes[0] = row.episodes[0].wrapping_add(1);
        row.actions_made[0] = 0;
        row.returns.fill(T::ZERO);
        row.term_returns.fill(T::ZERO);
        row.memory.fill(T::ZERO);
        row.commands.fill(T::ZERO);
        row.touches.fill(Touch::default());
        for agent in 0..self.sizes.agents {
            self.action.start(part(row.applied, agent, self.sizes.actions));
        }
        let (seed, episode) = (row.seeds[0], row.episodes[0]);
        self.load_start(worker, seed, env, episode);
        for (index, term) in self.random.iter().enumerate() {
            let draw = Draw::new(seed, env, episode, Purpose::Random(index));
            term.start(&self.setup, &draw, &mut worker.state);
        }
        if self.starts_from_state {
            for agent in 0..self.sizes.agents {
                let action = part(row.applied, agent, self.sizes.actions);
                self.action.start_from(&self.setup, agent, &worker.state, action);
            }
        }
        row.previous.copy_from_slice(row.applied);
        row.late
            .chunks_exact_mut(row.applied.len())
            .for_each(|old| old.copy_from_slice(row.applied));
        self.delay(row, env);
        self.command(&worker.state, env, row, true);
        self.control(worker, row, 0);
        let is_possible = self.settle(worker) && copy.store(&worker.state).is_ok();
        row.status[0] = if is_possible { Status::Flying } else { Status::Failed };
        if !is_possible {
            // The first action will end the episode. Until then the state is one that holds.
            self.load_start(worker, seed, env, episode);
            // Cannot fail, because it came from the model.
            let _ = copy.store(&worker.state);
        }
        self.observe(&worker.state, row, true);
        note_not_finite(row.status, row.observations);
    }

    /// Decides how late actions are in this episode.
    fn delay(&self, row: &mut Row<'_, T>, env: u32) {
        if self.sizes.late == 0 {
            return;
        }
        for (agent, delay) in row.delays.iter_mut().enumerate() {
            let seconds = self.random.iter().enumerate().map(|(index, term)| {
                let purpose = Purpose::Random(index);
                let draw = Draw::new(row.seeds[0], env, row.episodes[0], purpose);
                term.action_delay(&draw.for_vehicle(agent))
            });
            // More than was promised has no place.
            let kept = u32::try_from(self.sizes.late).unwrap_or(u32::MAX);
            let most = kept.saturating_mul(self.setup.steps_per_action);
            *delay = whole_steps(&self.setup, seconds.sum()).min(most);
        }
    }

    /// Loads the state of the model.
    fn load_start(&self, worker: &mut Worker<T>, seed: u64, env: u32, episode: u64) {
        if let Some(start) = self.start.copy(0) {
            start.load(&mut worker.state);
        }
        worker.state.key = RandomKey { seed, copy: env };
        worker.state.steps = first_step(episode);
    }

    /// Gives the rotors the speeds of the first controls, and the sensors readings. Returns
    /// whether everything is finite.
    fn settle(&self, worker: &mut Worker<T>) -> bool {
        let Worker { state, workspace, .. } = worker;
        let model = &self.setup.model;
        if state.not_finite().is_some()
            || settle_rotors(model, &self.stages, state, workspace).is_err()
        {
            return false;
        }
        // No step has measured anything yet. Zeros would be wrong, so the truth stands in.
        let Ok(truth) = measure(model, &self.stages, state, workspace) else { return false };
        state.sensor_values.copy_from_slice(truth);
        state.not_finite().is_none()
    }
}

/// Writes the observations of one agent into its part of the row.
fn observe<T: Real>(
    terms: &[Placed<T, dyn Observe<T>>],
    view: &View<'_, T>,
    row: &mut [T],
    size: usize,
) {
    let row = part(row, view.agent, size);
    for placed in terms {
        if let Source::Here(term) = &placed.term {
            let values = &mut row[placed.columns.clone()];
            term.observe(view, values);
            for value in values {
                *value *= placed.factor;
            }
        }
    }
}

/// The numbers of one agent in a row.
fn part<X>(row: &mut [X], agent: usize, size: usize) -> &mut [X] {
    &mut row[agent * size..][..size]
}

/// Puts zero in the place of what is not finite. If there was something, the episode has failed.
pub(crate) fn note_not_finite<T: Real>(status: &mut [Status], values: &mut [T]) {
    for value in values {
        if !value.is_finite() {
            *value = T::ZERO;
            status[0] = Status::Failed;
        }
    }
}
