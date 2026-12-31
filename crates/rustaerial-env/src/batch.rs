use std::fmt::{self, Debug, Formatter};
use std::mem;
use std::num::NonZero;
use std::panic::{AssertUnwindSafe, catch_unwind, resume_unwind};
use std::sync::Arc;
use std::thread::available_parallelism;

use rustaerial_math::Real;
use rustaerial_model::{BatchState, BlocksMut, ModelBuilder};
use rustaerial_sim::Team;

use crate::episode::{Worker, note_not_finite};
use crate::own::OwnInput;
use crate::plan::{Compiled, Own, Plan, compile};
use crate::registry::Registry;
use crate::tables::{TableRows, Tables};
use crate::{EnvError, Layout, Setup, Task};

/// When the next episode of an environment begins after one is over.
///
/// Whatever the mode, the call in which an episode ends gives the last reward, whether it
/// ended or ran out of time, the reason, and the last observation in
/// [`EnvBatch::final_observations`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ResetMode {
    /// In the same call: [`EnvBatch::observations`] has the first observation of the next
    /// episode. No call is wasted. This is `AutoresetMode.SAME_STEP` of Gymnasium.
    #[default]
    SameStep,
    /// In the next call, which ignores the action of this environment and gives no reward:
    /// [`EnvBatch::observations`] has the last observation first, and the first one of the
    /// next episode a call later. This is `AutoresetMode.NEXT_STEP` of Gymnasium.
    NextStep,
    /// When the caller asks for it with [`EnvBatch::reset_some`]. Until then steps leave the
    /// environment as it is, and give no reward. This is `AutoresetMode.DISABLED` of
    /// Gymnasium.
    Manual,
}

/// How many environments there are, and how they run. The task says what they do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BatchOptions {
    /// How many environments.
    pub envs: usize,
    /// How many threads share the work, `None` for one on each processor. The results do not
    /// depend on it. No more are started than there are blocks of 8 environments.
    pub threads: Option<usize>,
    /// The seed of all environments. They differ all the same.
    pub seed: u64,
    /// When a new episode begins.
    pub reset: ResetMode,
}

/// One environment with the seed 0.
impl Default for BatchOptions {
    fn default() -> Self {
        Self { envs: 1, threads: None, seed: 0, reset: ResetMode::default() }
    }
}

/// What moves to the threads and back.
struct Data<T> {
    states: BatchState<T>,
    tables: Tables<T>,
    /// What each own term gave.
    own: Vec<Vec<T>>,
}

impl<T> Default for Data<T> {
    fn default() -> Self {
        Self { states: BatchState::default(), tables: Tables::default(), own: Vec::new() }
    }
}

/// What the threads do with every environment.
#[derive(Clone, Copy, Debug)]
enum Phase {
    /// A whole step.
    Step,
    /// Its first half, up to where own terms are needed.
    Fly,
    /// Its second half.
    Finish,
    /// Begins an episode where `started` is set.
    Begin,
    /// Takes the observations of own terms where `started` is set.
    TakeOwn,
}

struct Work<T: Real> {
    plan: Arc<Plan<T>>,
    workers: Vec<Worker<T>>,
    data: Data<T>,
    phase: Phase,
}

/// The state of a batch in the middle of its episodes, from [`EnvBatch::save`].
#[derive(Clone, Debug)]
pub struct SavedBatch<T> {
    /// With all settings, to notice a batch of another task.
    task: Task,
    states: BatchState<T>,
    tables: Tables<T>,
}

/// Many environments of one task. A single one is a batch of one.
///
/// All arrays are flat. They have a row for each environment, in it one for each agent if the
/// number belongs to an agent, and in that the numbers that [`layout`](Self::layout) names.
/// They stay at the same place in memory as long as the batch exists.
pub struct EnvBatch<T: Real> {
    plan: Arc<Plan<T>>,
    task: Task,
    layout: Layout,
    envs: usize,
    data: Data<T>,
    workers: Vec<Worker<T>>,
    /// Only for more than one thread.
    team: Option<Team<Work<T>>>,
    own: Vec<Own<T>>,
    needs_reset: bool,
}

impl<T: Real> EnvBatch<T> {
    /// Makes the environments and begins the first episode of each.
    ///
    /// `builder` has the model that the task names. `registry` has the terms that a task can
    /// name; the default has those of this crate.
    ///
    /// # Errors
    ///
    /// Names what is wrong with the task, its first term or setting that is not right, or
    /// what the options ask for and cannot be had.
    pub fn new(
        task: &Task,
        builder: &ModelBuilder,
        options: &BatchOptions,
        registry: Registry<T>,
    ) -> Result<Self, EnvError> {
        let BatchOptions { envs, threads, seed, reset } = *options;
        if envs == 0 {
            return Err(EnvError::Batch("'envs' must be at least 1".into()));
        }
        if threads == Some(0) {
            return Err(EnvError::Batch(
                "'threads' must be at least 1; leave it out for one on each processor".into(),
            ));
        }
        let Compiled { plan, task, layout, own } = compile(task, builder, registry, reset)?;
        let no_memory = || EnvError::Batch(format!("there is no memory for {envs} environments"));
        let states = BatchState::new(&plan.setup.model, envs)?;
        let mut tables = Tables::new(envs, &plan.sizes).ok_or_else(no_memory)?;
        tables.seeds.numbers.fill(seed);
        // The first reset makes it zero.
        tables.episodes.numbers.fill(u64::MAX);
        tables.started.numbers.fill(true);
        let rows = envs * plan.sizes.agents;
        let own_values = own.iter().map(|own| vec![T::ZERO; rows * own.size]).collect();

        let threads = threads.unwrap_or_else(|| available_parallelism().map_or(1, NonZero::get));
        let threads = threads.min(envs.div_ceil(states.width()));
        let team = if threads > 1 { Some(Team::new(threads, Work::share)?) } else { None };
        // With more workers than threads, a thread that is done early finds more work.
        let workers = team.as_ref().map_or(1, |team| 4 * team.threads());
        let mut batch = Self {
            workers: (0..workers).map(|_| Worker::new(&plan)).collect(),
            plan: Arc::new(plan),
            task,
            layout,
            envs,
            data: Data { states, tables, own: own_values },
            team,
            own,
            needs_reset: false,
        };
        batch.begin()?;
        Ok(batch)
    }

    /// Lets every environment carry out its action in [`actions_mut`](Self::actions_mut), and
    /// calculates everything that the other functions here give. Environments whose episode
    /// is over begin the next one as the [`ResetMode`] says.
    ///
    /// Numbers of an action that are outside of their range are cut to it. An environment
    /// ends with the reason `not_finite` if its action, state, observation or reward is not
    /// finite. Its last observation is that of its last finite state, with zeros for numbers
    /// that are not finite. If already the first observation of an episode is not finite, the
    /// next step ends it. The others do not notice.
    ///
    /// Allocates no memory, unless an own term does.
    ///
    /// # Errors
    ///
    /// When an own term fails. The batch then needs a [`reset`](Self::reset).
    ///
    /// # Panics
    ///
    /// Only if a term or a force stage panics.
    pub fn step(&mut self) -> Result<(), EnvError> {
        if self.needs_reset {
            return Err(EnvError::NeedsReset);
        }
        if self.own.is_empty() {
            self.run(Phase::Step);
            return Ok(());
        }
        // Until all is done, the environments are between two moments.
        self.needs_reset = true;
        self.run(Phase::Fly);
        self.call_own(false)?;
        self.run(Phase::Finish);
        self.show_starts_to_own()?;
        self.needs_reset = false;
        Ok(())
    }

    /// Begins a new episode in all environments.
    ///
    /// With a seed, all begin again with their first episode, which is the same whenever this
    /// seed is given. Without, each goes on with its next.
    ///
    /// # Errors
    ///
    /// When an own term fails.
    ///
    /// # Panics
    ///
    /// As [`step`](Self::step).
    pub fn reset(&mut self, seed: Option<u64>) -> Result<(), EnvError> {
        let tables = &mut self.data.tables;
        if let Some(seed) = seed {
            tables.seeds.numbers.fill(seed);
            tables.episodes.numbers.fill(u64::MAX);
        }
        tables.started.numbers.fill(true);
        self.begin()
    }

    /// Begins a new episode in the chosen environments, and leaves the others as they are.
    /// With `seeds`, one for each environment, the chosen ones get theirs and begin again
    /// with their first episode. Afterwards [`started`](Self::started) is what was chosen.
    ///
    /// Two environments with the same seed still differ, because their number counts too.
    ///
    /// # Errors
    ///
    /// When a list does not have a value for each environment, an own term fails, or all
    /// environments need a reset.
    ///
    /// # Panics
    ///
    /// As [`step`](Self::step).
    pub fn reset_some(&mut self, chosen: &[bool], seeds: Option<&[u64]>) -> Result<(), EnvError> {
        self.check_length("the list of chosen environments", chosen.len())?;
        if let Some(seeds) = seeds {
            self.check_length("the list of seeds", seeds.len())?;
        }
        if self.needs_reset && chosen.contains(&false) {
            return Err(EnvError::NeedsReset);
        }
        let tables = &mut self.data.tables;
        tables.started.numbers.copy_from_slice(chosen);
        for (env, seed) in seeds.into_iter().flatten().enumerate().filter(|(env, _)| chosen[*env]) {
            tables.seeds.numbers[env] = *seed;
            tables.episodes.numbers[env] = u64::MAX;
        }
        self.begin()
    }

    fn check_length(&self, what: &str, found: usize) -> Result<(), EnvError> {
        if found == self.envs {
            return Ok(());
        }
        let envs = self.envs;
        Err(EnvError::Batch(format!(
            "{what} has {found} values, but there are {envs} environments"
        )))
    }

    /// Everything that [`restore`](Self::restore) needs to go on from here, in the middle of
    /// all episodes. What own terms remember is not in it.
    ///
    /// # Errors
    ///
    /// When the last call failed in the middle, since nobody can go on from there.
    pub fn save(&self) -> Result<SavedBatch<T>, EnvError> {
        if self.needs_reset {
            return Err(EnvError::NeedsReset);
        }
        let Data { states, tables, .. } = &self.data;
        Ok(SavedBatch { task: self.task.clone(), states: states.clone(), tables: tables.clone() })
    }

    /// Goes back to a saved state, also one of another batch of the same task and size. What
    /// follows is the same as it was then, if the actions are.
    ///
    /// A task has the name of its model, but not what is in it. So another model under the same
    /// name is noticed only if its sizes differ.
    ///
    /// # Errors
    ///
    /// When a setting of the task or a size differs. Nothing is changed then.
    pub fn restore(&mut self, saved: &SavedBatch<T>) -> Result<(), EnvError> {
        if saved.task != self.task {
            return Err(EnvError::Batch("the saved batch is of another task".into()));
        }
        saved.states.check(&self.plan.setup.model)?;
        if saved.states.copies() != self.envs || !self.data.tables.copy_from(&saved.tables) {
            let problem = "the saved batch has another number of environments";
            return Err(EnvError::Batch(problem.into()));
        }
        self.data.states.clone_from(&saved.states);
        self.needs_reset = false;
        Ok(())
    }

    /// Begins an episode where `started` is set.
    fn begin(&mut self) -> Result<(), EnvError> {
        self.needs_reset = true;
        self.run(Phase::Begin);
        self.show_starts_to_own()?;
        self.needs_reset = false;
        Ok(())
    }

    /// Lets own terms see the first observations of new episodes.
    fn show_starts_to_own(&mut self) -> Result<(), EnvError> {
        let has_started = self.data.tables.started.numbers.contains(&true);
        if has_started && self.own.iter().any(Own::is_seen) {
            self.call_own(true)?;
            self.run(Phase::TakeOwn);
        }
        Ok(())
    }

    /// Calls all own terms, or only those that are needed for new episodes.
    fn call_own(&mut self, is_start: bool) -> Result<(), EnvError> {
        let Data { states, tables, own: values } = &mut self.data;
        for (own, values) in self.own.iter_mut().zip(values) {
            if is_start && !own.is_seen() {
                continue;
            }
            let Own { term, inputs, .. } = own;
            let input = OwnInput {
                envs: self.envs,
                agents: self.plan.sizes.agents,
                table: &tables.inputs.numbers,
                width: self.plan.sizes.inputs,
                columns: inputs,
                started: is_start.then_some(&tables.started.numbers[..]),
                states,
            };
            (term.run)(&input, values)
                .map_err(|problem| EnvError::OwnTerm { term: term.name.clone(), problem })?;
        }
        Ok(())
    }

    fn run(&mut self, phase: Phase) {
        // Moving these moves only a few pointers.
        let mut work = Work {
            plan: Arc::clone(&self.plan),
            workers: mem::take(&mut self.workers),
            data: mem::take(&mut self.data),
            phase,
        };
        let result;
        if let Some(team) = &self.team {
            (work, result) = team.run(work);
        } else {
            // As the team does. Without it a panic would free the arrays, which stay in their
            // place for as long as the batch exists.
            result = catch_unwind(AssertUnwindSafe(|| work.share()));
        }
        self.workers = work.workers;
        self.data = work.data;
        if let Err(panic) = result {
            self.needs_reset = true;
            resume_unwind(panic);
        }
    }

    /// How many environments there are.
    #[must_use]
    pub fn envs(&self) -> usize {
        self.envs
    }

    /// How many agents each environment has.
    #[must_use]
    pub fn agents(&self) -> usize {
        self.plan.sizes.agents
    }

    /// How many threads share the work.
    #[must_use]
    pub fn threads(&self) -> usize {
        self.team.as_ref().map_or(1, Team::threads)
    }

    /// The task with all settings, also those that were not given. The same task again gives
    /// the same environments.
    #[must_use]
    pub fn task(&self) -> &Task {
        &self.task
    }

    /// What the numbers in the arrays mean.
    #[must_use]
    pub fn layout(&self) -> &Layout {
        &self.layout
    }

    /// The model, the vehicles and the times.
    #[must_use]
    pub fn setup(&self) -> &Setup<T> {
        &self.plan.setup
    }

    /// The states of all environments, in blocks of 8.
    #[must_use]
    pub fn states(&self) -> &BatchState<T> {
        &self.data.states
    }

    /// The states, to change them between two calls. Observations follow with the next step.
    pub fn states_mut(&mut self) -> &mut BatchState<T> {
        &mut self.data.states
    }

    /// What the agents shall do, to be written before each step: `envs * agents` rows, each
    /// with the numbers of [`Layout::actions`]. They stay until changed.
    pub fn actions_mut(&mut self) -> &mut [T] {
        &mut self.data.tables.actions.numbers
    }

    /// What the vehicles are told: `envs * agents` rows, each with the numbers of
    /// [`Layout::commands`].
    #[must_use]
    pub fn commands(&self) -> &[T] {
        &self.data.tables.commands.numbers
    }

    /// The commands, to change them between two calls. A command term may change them again.
    pub fn commands_mut(&mut self) -> &mut [T] {
        &mut self.data.tables.commands.numbers
    }
}

/// Functions that give one array each.
macro_rules! results {
    ($($(#[$doc:meta])* $name:ident: $type:ty;)*) => {
        impl<T: Real> EnvBatch<T> {
            $(
                $(#[$doc])*
                #[must_use]
                pub fn $name(&self) -> &[$type] {
                    &self.data.tables.$name.numbers
                }
            )*
        }
    };
}

results! {
    /// What the agents see now, to choose the next action: `envs * agents` rows, each with the
    /// numbers of [`Layout::observations`].
    observations: T;
    /// What they saw last in the episode that was over in this call. In the rows of other
    /// environments are older numbers, which mean nothing.
    final_observations: T;
    /// The reward of each agent of each environment for this step.
    rewards: T;
    /// The same for each term of [`Layout::rewards`], with its weight.
    term_rewards: T;
    /// Which agents each term of [`Layout::ends`] has caught in this step: `envs * agents`
    /// rows. For example it tells which of two vehicles has left the room.
    term_ends: bool;
    /// For each environment, whether its episode ended in this step. What comes after has no
    /// value for learning.
    ended: bool;
    /// For each environment, whether its episode ran out of time in this step. Then it could
    /// have gone on, and learning has to estimate what would have come. Never at the same
    /// time as [`ended`](Self::ended): if both happen, it ended.
    timed_out: bool;
    /// For each environment why, as a place in [`Layout::reasons`]. Zero while it runs.
    reasons: u32;
    /// For each environment, whether [`observations`](Self::observations) is the first of an
    /// episode.
    started: bool;
    /// The seed of each environment.
    seeds: u64;
    /// The number of the present episode of each environment, counted from 0 since it got
    /// its seed.
    episodes: u64;
    /// How many actions the present episode of each environment has had.
    actions_made: u32;
    /// For each agent of each environment, the sum of its rewards in the present episode.
    returns: T;
    /// The same for the last episode that was over.
    final_returns: T;
    /// The same for each term of [`Layout::rewards`].
    final_term_returns: T;
    /// For each environment, how many actions the last episode had that was over.
    final_lengths: u32;
}

impl<T: Real> Debug for EnvBatch<T> {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.debug_struct("EnvBatch")
            .field("task", &self.task.name)
            .field("envs", &self.envs)
            .field("agents", &self.agents())
            .field("threads", &self.threads())
            .finish_non_exhaustive()
    }
}

impl<T: Real> Work<T> {
    fn share(&mut self) {
        let Self { plan, workers, data, phase } = self;
        let Data { states, tables, own } = data;
        let piece = Piece { plan, own, phase: *phase };
        piece.share(workers, states.blocks_mut(), tables.rows(), 0);
    }
}

/// What all threads read during a phase.
#[derive(Clone, Copy)]
struct Piece<'a, T: Real> {
    plan: &'a Plan<T>,
    own: &'a [Vec<T>],
    phase: Phase,
}

impl<T: Real> Piece<'_, T> {
    /// Halves the work until there is one worker for each piece. More than one worker may only
    /// be given on a thread of the team.
    fn share(
        self,
        workers: &mut [Worker<T>],
        blocks: BlocksMut<'_, T>,
        mut rows: TableRows<'_, T>,
        first_env: usize,
    ) {
        let pieces = workers.len().min(blocks.len());
        if pieces > 1 {
            let half = pieces / 2;
            let middle = blocks.len() * half / pieces;
            let (blocks, more_blocks) = blocks.split_at(middle);
            let envs = blocks.copies();
            let (rows, more_rows) = rows.split_at(envs);
            let (workers, more_workers) = workers.split_at_mut(half);
            rayon_core::join(
                || self.share(workers, blocks, rows, first_env),
                || self.share(more_workers, more_blocks, more_rows, first_env + envs),
            );
        } else if let [worker, ..] = workers {
            worker.env = first_env;
            for mut block in blocks {
                for lane in 0..block.copies() {
                    let mut row = rows.next_row();
                    let Some(mut copy) = block.copy_mut(lane) else { continue };
                    let plan = self.plan;
                    match self.phase {
                        Phase::Step => {
                            plan.fly(worker, &mut copy, &mut row);
                            plan.finish(worker, &mut copy, &mut row, self.own);
                        }
                        Phase::Fly => plan.fly(worker, &mut copy, &mut row),
                        Phase::Finish => plan.finish(worker, &mut copy, &mut row, self.own),
                        Phase::Begin if row.started[0] => plan.begin(worker, &mut copy, &mut row),
                        Phase::TakeOwn if row.started[0] => {
                            plan.take_own_observations(worker.env, &mut row, self.own, true);
                            note_not_finite(row.status, row.observations);
                        }
                        Phase::Begin | Phase::TakeOwn => {}
                    }
                    worker.env += 1;
                }
            }
        }
    }
}
