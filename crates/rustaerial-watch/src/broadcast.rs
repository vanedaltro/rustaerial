//! The side of the training: counts what its environments do.

use std::io;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError, TryLockError};
use std::thread::{Builder, JoinHandle};
use std::time::{Duration, Instant, SystemTime};

use rustaerial_env::EnvBatch;
use rustaerial_math::Real;
use rustaerial_model::ContactMode;

use crate::Folder;
use crate::folder::Claim;
use crate::format::{Episode, QUANTITIES, State, Training, VERSION};
use crate::history::Counts;
use crate::post;

/// The time between two times that the training leaves something for the other thread.
const PERIOD: Duration = Duration::from_nanos(1_000_000_000 / 30);
/// Longer names are cut off.
const LONGEST_NAME: usize = 200;

/// How to open a [`Broadcast`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Options {
    /// What people read in the list of trainings, for example what is tried and the seed.
    pub title: String,
    /// Where to put the socket. Without one, where all programs of this user look.
    pub folder: Option<Folder>,
}

/// Where the training and the thread that talks to watchers leave things for each other. Both
/// hold it only for a moment, and the training never waits for it.
#[derive(Debug)]
pub(crate) struct Table {
    pub training: Training,
    /// Changes with `training`.
    pub edition: u32,
    pub counts: Counts,
    /// When the training was here.
    pub seen: Instant,
    /// The environments that somebody looks at.
    pub wanted: Vec<usize>,
    /// Their newest states.
    pub states: Vec<State>,
    /// Whether the training is over.
    pub is_over: bool,
}

pub(crate) type Shared = Arc<Mutex<Table>>;

/// It is whole at any time.
pub(crate) fn lock(table: &Mutex<Table>) -> MutexGuard<'_, Table> {
    table.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Lets others watch a training, until it is dropped. See the page of the crate.
#[derive(Debug)]
pub struct Broadcast {
    path: PathBuf,
    claim: Claim,
    shared: Shared,
    thread: Option<JoinHandle<()>>,
    /// The threads of a process do not come along when it forks.
    process: u32,
    batch: Batch,
    /// What the other thread does not have yet.
    counts: Counts,
    last: Instant,
}

/// What has to be known about the environments that are shown.
#[derive(Debug, Default)]
struct Batch {
    training: Training,
    steps_per_action: u32,
    /// The place in the list of all reasons for each reason of these environments.
    reasons: Vec<usize>,
    /// The number of the last episode of each environment that was counted, while it is still
    /// said to be over. Without automatic resets, that is so for more than one step.
    counted: Vec<Option<u64>>,
    /// Why the last episode of each was over, as a place in the list of all reasons.
    last_reasons: Vec<Option<usize>>,
}

impl Broadcast {
    /// Opens a socket for watchers. They see something after [`show`](Self::show).
    ///
    /// # Errors
    ///
    /// When there cannot be a socket that is only for this user, or no thread.
    pub fn open(options: Options) -> io::Result<Self> {
        let folder = options.folder.map_or_else(Folder::of_user, Ok)?;
        let (listener, path, claim) = folder.listen()?;
        let title = shorter(&options.title);
        let process = std::process::id();
        let training = Training { version: VERSION, title, process, ..Training::default() };
        let shared = Arc::new(Mutex::new(Table {
            training: training.clone(),
            edition: 0,
            counts: Counts::default(),
            seen: Instant::now(),
            wanted: Vec::new(),
            states: Vec::new(),
            is_over: false,
        }));
        let theirs = Arc::clone(&shared);
        let thread = listener.set_nonblocking(true).and_then(|()| {
            Builder::new().name("broadcast".into()).spawn(move || post::serve(&listener, &theirs))
        });
        let thread = thread.inspect_err(|_| {
            let _ = std::fs::remove_file(&path);
            claim.end();
        })?;
        Ok(Self {
            path,
            claim,
            shared,
            thread: Some(thread),
            process,
            batch: Batch { training, ..Batch::default() },
            counts: Counts::default(),
            last: Instant::now(),
        })
    }

    /// The socket.
    #[must_use]
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Shows these environments from now on, instead of others. What was counted stays, so that
    /// a training can go on with another task. `model` is the file of the model; without it,
    /// watchers see numbers but cannot draw an environment.
    pub fn show<T: Real>(&mut self, batch: &EnvBatch<T>, model: Option<&Path>) {
        let (task, layout, setup) = (batch.task(), batch.layout(), batch.setup());
        let mut reasons = std::mem::take(&mut self.batch.training.reasons);
        let places = layout.reasons.iter().map(|reason| {
            reasons.iter().position(|known| known == reason).unwrap_or_else(|| {
                reasons.push(reason.clone());
                reasons.len() - 1
            })
        });
        let places = places.collect();
        let options = setup.model.options();
        let contact = match options.constraints.contact {
            ContactMode::Off => "off",
            ContactMode::Detect => "detect",
            ContactMode::Solve => "solve",
        };
        let old = std::mem::take(&mut self.batch.training);
        let training = Training {
            batch: old.batch.saturating_add(1),
            task: shorter(&task.name),
            model: model.map(|path| std::path::absolute(path).unwrap_or_else(|_| path.into())),
            model_changed: model.and_then(changed),
            envs: batch.envs(),
            agents: layout.agents.iter().map(|name| shorter(name)).collect(),
            threads: batch.threads(),
            action_time: setup.action_time,
            timestep: options.timestep.to_f64(),
            contact: contact.into(),
            sensors: task.sensors,
            reasons,
            ..old
        };
        self.batch = Batch {
            training: training.clone(),
            steps_per_action: setup.steps_per_action,
            reasons: places,
            counted: vec![None; batch.envs()],
            last_reasons: vec![None; batch.envs()],
        };
        if self.is_forked() {
            return;
        }
        let mut table = lock(&self.shared);
        table.training = training;
        table.edition += 1;
        // Their numbers mean something else now.
        table.states.clear();
    }

    /// Counts what happened in the last [`step`](EnvBatch::step) of the environments that are
    /// shown. Call it once after each. It only reads, and never waits.
    pub fn note<T: Real>(&mut self, batch: &EnvBatch<T>) {
        if batch.envs() != self.batch.counted.len() || self.is_forked() {
            // Not what is shown, or in a process in which nobody listens.
            return;
        }
        self.count(batch);
        let now = Instant::now();
        if now - self.last < PERIOD {
            return;
        }
        let mut table = match self.shared.try_lock() {
            Ok(table) => table,
            Err(TryLockError::Poisoned(table)) => table.into_inner(),
            // After the next step then.
            Err(TryLockError::WouldBlock) => return,
        };
        self.last = now;
        table.seen = now;
        table.counts.add(&self.counts);
        self.counts = Counts::default();
        let table = &mut *table;
        table.states.clear();
        table.states.extend(table.wanted.iter().filter_map(|env| self.batch.state(batch, *env)));
    }

    fn count<T: Real>(&mut self, batch: &EnvBatch<T>) {
        self.counts.steps += self.batch.counted.len() as u64;
        let over = batch.ended().iter().zip(batch.timed_out());
        for (env, (counted, (ended, timed_out))) in
            self.batch.counted.iter_mut().zip(over).enumerate()
        {
            if !(*ended || *timed_out) {
                *counted = None;
                continue;
            }
            let episode = batch.episodes()[env];
            if counted.replace(episode) == Some(episode) {
                continue;
            }
            let agents = batch.agents();
            let returns = &batch.final_returns()[env * agents..][..agents];
            let sum: f64 = returns.iter().map(|sum| sum.to_f64()).sum();
            #[allow(clippy::cast_precision_loss, reason = "at most 256")]
            let mean = sum / agents as f64;
            self.counts.episodes += 1;
            self.counts.returns += mean;
            self.counts.actions += u64::from(batch.final_lengths()[env]);
            let reasons = &mut self.counts.reasons;
            if let Some(place) = self.batch.reasons.get(batch.reasons()[env] as usize) {
                self.batch.last_reasons[env] = Some(*place);
                if reasons.len() <= *place {
                    reasons.resize(self.batch.training.reasons.len(), 0);
                }
                reasons[*place] += 1;
            }
        }
    }

    fn is_forked(&self) -> bool {
        self.process != std::process::id()
    }
}

impl Batch {
    /// An environment as it is now. `None` if there is no such one, or its state is not finite.
    fn state<T: Real>(&self, batch: &EnvBatch<T>, env: usize) -> Option<State> {
        let copy = batch.states().copy(env)?;
        let numbers = QUANTITIES.map(|(quantity, name)| {
            let numbers = copy.quantity(quantity);
            (name.to_owned(), numbers.iter().map(Real::to_f64).collect::<Vec<_>>())
        });
        let agents = batch.agents();
        let row = |table: &[T]| -> Vec<f64> {
            table[env * agents..][..agents].iter().map(|number| number.to_f64()).collect()
        };
        let actions = batch.actions_made()[env];
        let state = State {
            env,
            episode: batch.episodes()[env],
            actions,
            steps: u64::from(actions) * u64::from(self.steps_per_action),
            returns: row(batch.returns()),
            last: self.last_reasons[env].map(|reason| Episode {
                returns: row(batch.final_returns()),
                actions: batch.final_lengths()[env],
                reason,
            }),
            numbers: numbers.into(),
        };
        let last = state.last.iter().flat_map(|last| &last.returns);
        let mut all = state.numbers.values().flatten().chain(&state.returns).chain(last);
        all.all(|number| number.is_finite()).then_some(state)
    }
}

/// Tells watchers that the training is over, for which it takes at most a part of a second.
impl Drop for Broadcast {
    fn drop(&mut self) {
        if self.is_forked() {
            // All of it belongs to the other process.
            std::mem::forget(self.thread.take());
            return;
        }
        {
            let mut table = lock(&self.shared);
            table.counts.add(&self.counts);
            table.is_over = true;
        }
        if let Some(thread) = self.thread.take() {
            thread.thread().unpark();
            // If it panicked, that was said already.
            let _ = thread.join();
        }
        let _ = std::fs::remove_file(&self.path);
        self.claim.end();
    }
}

fn shorter(name: &str) -> String {
    name.chars().take(LONGEST_NAME).collect()
}

/// When a file was changed last, in seconds since 1970.
pub(crate) fn changed(path: &Path) -> Option<u64> {
    let changed = std::fs::metadata(path).ok()?.modified().ok()?;
    Some(changed.duration_since(SystemTime::UNIX_EPOCH).ok()?.as_secs())
}
