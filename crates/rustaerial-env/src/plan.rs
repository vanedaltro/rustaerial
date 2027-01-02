//! Turns the description of a task into terms that know their places in the arrays.

use std::ops::Range;
use std::sync::Arc;

use rustaerial_analysis::Evaluator;
use rustaerial_math::Real;
use rustaerial_model::{BatchState, ModelBuilder, Stages, State};
use rustaerial_sim::multirotor::let_go;
use rustaerial_sim::with_model_stages;

use crate::draw::{MOST_TERMS, MOST_VEHICLES};
use crate::own::{OwnKind, OwnTerm};
use crate::registry::{Action, Command, End, Entry, Observe, Randomise, Registry, Reward};
use crate::settings::suggestion;
use crate::setup::vehicles;
use crate::tables::Sizes;
use crate::terms::random::air::prepare;
use crate::terms::random::trim::START_TRIM;
use crate::{CommandPlace, EnvError, Field, ResetMode, Settings, Setup, Task, TermSpec};

/// Everything that threads share.
pub(crate) struct Plan<T: Real> {
    pub setup: Setup<T>,
    pub stages: Stages<T>,
    /// One copy in the state of the model, in which every episode begins.
    pub start: BatchState<T>,
    pub reset: ResetMode,
    pub action: Box<dyn Action<T>>,
    pub action_ranges: Vec<[T; 2]>,
    pub commands: Vec<Box<dyn Command<T>>>,
    pub random: Vec<Box<dyn Randomise<T>>>,
    /// Whether episodes begin with the action for the state that the terms chose.
    pub starts_from_state: bool,
    pub acts_in_flight: bool,
    pub observations: Vec<Placed<T, dyn Observe<T>>>,
    pub rewards: Vec<Placed<T, dyn Reward<T>>>,
    pub ends: Vec<Placed<T, dyn End<T>>>,
    /// The observations that own terms asked for.
    pub inputs: Vec<Placed<T, dyn Observe<T>>>,
    pub sizes: Sizes,
    /// The agent that each body belongs to. Empty if nothing can touch.
    pub owners: Vec<Option<usize>>,
}

/// A term with its place in the row of an agent.
pub(crate) struct Placed<T, D: ?Sized> {
    pub term: Source<D>,
    pub columns: Range<usize>,
    /// The scale of an observation, or the weight of a reward.
    pub factor: T,
    /// Where an observation keeps its earlier values, the last ones first.
    pub past: Range<usize>,
}

/// Who calculates a term.
pub(crate) enum Source<D: ?Sized> {
    Here(Box<D>),
    /// The own term with this number.
    Own(usize),
}

/// What the numbers in the arrays of a batch mean.
#[derive(Clone, Debug, PartialEq)]
pub struct Layout {
    /// The names of the agents.
    pub agents: Vec<String>,
    /// The numbers of an action, for each agent.
    pub actions: Vec<Field>,
    /// The numbers of the commands, for each agent.
    pub commands: Vec<Field>,
    /// The numbers of an observation, for each agent.
    pub observations: Vec<Field>,
    /// The names of the reward terms.
    pub rewards: Vec<String>,
    /// The names of the end terms.
    pub ends: Vec<String>,
    /// What each number in the list of reasons means: `running`, `time_limit`, `not_finite`,
    /// and then the end terms.
    pub reasons: Vec<String>,
}

/// The most values of one observation that the policy sees at once.
const MOST_HISTORY: u32 = 64;

/// The reasons that are no end terms.
pub(crate) const REASONS: [&str; 3] = ["running", "time_limit", "not_finite"];

/// An own term with its places.
pub(crate) struct Own<T> {
    pub term: OwnTerm<T>,
    /// The names and places of its inputs.
    pub inputs: Vec<(String, Range<usize>)>,
    /// How many numbers it gives for each agent.
    pub size: usize,
}

impl<T> Own<T> {
    /// Whether it is an observation.
    pub fn is_seen(&self) -> bool {
        matches!(self.term.kind, OwnKind::Observation(_))
    }
}

/// What comes out of the description of a task.
pub(crate) struct Compiled<T: Real> {
    pub plan: Plan<T>,
    /// The task with all settings.
    pub task: Task,
    pub layout: Layout,
    pub own: Vec<Own<T>>,
}

/// The own terms that wait for a use, and those that have one.
struct OwnTerms<T> {
    waiting: Vec<OwnTerm<T>>,
    used: Vec<Own<T>>,
}

impl<T: Real> OwnTerms<T> {
    /// The number of the own term with this name and kind.
    fn use_one(&mut self, name: &str, is_kind: impl Fn(&OwnKind) -> bool) -> Option<usize> {
        let index =
            self.waiting.iter().position(|term| term.name == name && is_kind(&term.kind))?;
        let term = self.waiting.remove(index);
        let size = match &term.kind {
            OwnKind::Observation(fields) => fields.len(),
            OwnKind::Reward | OwnKind::End => 1,
        };
        self.used.push(Own { term, inputs: Vec::new(), size });
        Some(self.used.len() - 1)
    }

    fn names(&self, is_kind: impl Fn(&OwnKind) -> bool) -> Vec<&str> {
        let terms = self.waiting.iter().filter(|term| is_kind(&term.kind));
        terms.map(|term| term.name.as_str()).collect()
    }
}

pub(crate) fn compile<T: Real>(
    task: &Task,
    builder: &ModelBuilder,
    registry: Registry<T>,
    reset: ResetMode,
) -> Result<Compiled<T>, EnvError> {
    let Registry { actions, commands, random, observations, rewards, ends, own } = registry;
    let mut own = OwnTerms { waiting: own, used: Vec::new() };
    let mut task = task.clone();
    let mut setup = setup(&mut task, builder)?;

    let mut made_commands = Vec::new();
    check_list("command", &task.commands, &[])?;
    for spec in &mut task.commands {
        let command = make("command", &commands, spec, &setup)?;
        let start = setup.commands.last().map_or(0, |last: &CommandPlace| last.columns.end);
        let fields = command.fields();
        let columns = start..start + fields.len();
        setup.commands.push(CommandPlace { name: spec.name.clone(), fields, columns });
        made_commands.push(command);
    }
    let action = make("action", &actions, &mut task.action, &setup)?;
    let action_fields = action.fields();
    let action_ranges = ranges(&task.action, &action_fields)?;
    setup.action_size = action_fields.len();

    check_list("random", &task.random, &[])?;
    let mut made_random = Vec::new();
    for spec in &mut task.random {
        made_random.push(make("random", &random, spec, &setup)?);
    }

    let seen = see(&observations, &mut task.observations, &setup, &mut own)?;
    let Seen { terms: made_observations, fields: seen, past } = seen;

    check_list("reward", &task.rewards, &[])?;
    let is_reward = |kind: &OwnKind| *kind == OwnKind::Reward;
    let rewards =
        single("reward", Some("weight"), &rewards, &mut task.rewards, &setup, &mut own, is_reward)?;
    check_list("end", &task.ends, &REASONS)?;
    let is_end = |kind: &OwnKind| *kind == OwnKind::End;
    let ends = single("end", None, &ends, &mut task.ends, &setup, &mut own, is_end)?;

    let inputs = inputs(&mut own.used, &observations, &setup)?;
    let delay = made_random.iter().map(|term| term.most_action_delay()).sum::<f64>();
    let late = whole_steps(&setup, delay).div_ceil(setup.steps_per_action);
    let sizes = Sizes {
        agents: setup.vehicles.len(),
        actions: action_fields.len(),
        commands: setup.commands.last().map_or(0, |last| last.columns.end),
        memory: action.memory(),
        observations: seen.len(),
        rewards: rewards.len(),
        ends: ends.len(),
        inputs: inputs.last().map_or(0, |last| last.columns.end),
        past,
        late: late as usize,
    };
    let labels = |specs: &[TermSpec]| specs.iter().map(|spec| spec.name.clone()).collect();
    let end_names: Vec<String> = labels(&task.ends);
    let commands = setup.commands.iter();
    let layout = Layout {
        agents: setup.vehicles.iter().map(|vehicle| vehicle.name.clone()).collect(),
        actions: action_fields,
        commands: commands.flat_map(|place| named(&place.name, place.fields.clone())).collect(),
        observations: seen,
        rewards: labels(&task.rewards),
        reasons: REASONS.map(str::to_owned).into_iter().chain(end_names.iter().cloned()).collect(),
        ends: end_names,
    };
    // The action takes the place of the controllers of the model.
    let mut start = State::new(&setup.model);
    for vehicle in &setup.vehicles {
        let_go(&setup.model, vehicle, &mut start);
    }
    let mut starts = BatchState::new(&setup.model, 1)?;
    starts.store(0, &start)?;
    let owners = if setup.model.shape_pairs().is_empty() { Vec::new() } else { owners(&setup) };
    let plan = Plan {
        stages: with_model_stages(&setup.model, Stages::new()),
        start: starts,
        setup,
        reset,
        action,
        action_ranges,
        commands: made_commands,
        starts_from_state: made_random.iter().any(|term| term.sets_controls()),
        acts_in_flight: made_random.iter().any(|term| term.acts_in_flight()),
        random: made_random,
        observations: made_observations,
        rewards,
        ends,
        inputs,
        sizes,
        owners,
    };
    Ok(Compiled { plan, task, layout, own: own.used })
}

/// The observations of a policy.
struct Seen<T: Real> {
    terms: Vec<Placed<T, dyn Observe<T>>>,
    /// Their numbers, with the earlier ones.
    fields: Vec<Field>,
    /// How many numbers have to be remembered.
    past: usize,
}

fn see<T: Real>(
    entries: &[Entry<T, dyn Observe<T>>],
    specs: &mut [TermSpec],
    setup: &Setup<T>,
    own: &mut OwnTerms<T>,
) -> Result<Seen<T>, EnvError> {
    let (mut seen, mut past) = (Vec::new(), 0);
    check_list("observation", specs, &[])?;
    let is_observation = |kind: &OwnKind| matches!(kind, OwnKind::Observation(_));
    let mut made_observations = Vec::new();
    for spec in specs {
        let mut settings = settings("observation", spec);
        let scale = settings.number("scale", 1.0)?;
        let history = settings.whole("history", 1, [1, MOST_HISTORY])?;
        let term = source(&mut settings, entries, spec, setup, own, is_observation)?;
        spec.settings = settings.finish()?;
        let fields = match &term {
            Source::Here(term) => term.fields(),
            Source::Own(index) => match &own.used[*index].term.kind {
                OwnKind::Observation(fields) => fields.clone(),
                OwnKind::Reward | OwnKind::End => Vec::new(),
            },
        };
        let start = seen.len();
        let size = fields.len();
        let fields: Vec<Field> =
            named(&spec.name, fields).map(|field| Field { scale, ..field }).collect();
        for age in 0..history {
            seen.extend(fields.iter().map(|field| match age {
                0 => field.clone(),
                _ => Field { name: format!("{}@{age}", field.name), ..field.clone() },
            }));
        }
        let columns = start..start + size;
        let kept = past..past + size * (history as usize - 1);
        past = kept.end;
        made_observations.push(Placed { term, columns, factor: T::from_f64(scale), past: kept });
    }
    if seen.is_empty() {
        return Err(EnvError::task("observation", "is missing: the policy would see nothing"));
    }
    Ok(Seen { terms: made_observations, fields: seen, past })
}

/// Builds the model, and writes what the task left open into the task.
fn setup<T: Real>(task: &mut Task, builder: &ModelBuilder) -> Result<Setup<T>, EnvError> {
    if task.steps_per_action == 0 {
        return Err(EnvError::task("steps_per_action", "must be at least 1"));
    }
    let mut builder = builder.clone();
    let options = &mut builder.options;
    options.timestep = *task.timestep.get_or_insert(options.timestep);
    options.integrator = *task.integrator.get_or_insert(options.integrator);
    let contact = &mut options.constraints.contact;
    *contact = *task.contact.get_or_insert(*contact);
    let action_time = options.timestep * f64::from(task.steps_per_action);
    if !task.sensors {
        builder.clear_sensors();
    }
    prepare(&task.random, &mut builder.air)?;
    let model = Arc::new(builder.build::<T>()?);
    let needs_trims = task.random.iter().any(|spec| spec.term == START_TRIM);
    let trims = needs_trims.then(|| builder.build::<f64>()).transpose()?;
    let trims = trims.map(|model| Evaluator::new(Arc::new(model)).with_names(builder.aircraft()));
    let vehicles = vehicles(&model, &task.vehicles)?;
    task.vehicles = vehicles.iter().map(|vehicle| vehicle.name.clone()).collect();
    // A limit that a person wrote as a whole number of actions stays one after rounding.
    let actions = (task.time_limit / action_time * (1.0 - 1e-9)).ceil();
    if !(1.0..=f64::from(u32::MAX)).contains(&actions) {
        let most = f64::from(u32::MAX) * action_time;
        let problem = format!("must be above 0 and at most {most} s, not {}", task.time_limit);
        return Err(EnvError::task("time_limit", problem));
    }
    Ok(Setup {
        model,
        vehicles,
        steps_per_action: task.steps_per_action,
        action_time,
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "checked")]
        action_limit: actions as u32,
        commands: Vec::new(),
        aircraft: builder.aircraft().iter().map(|aircraft| aircraft.properties.clone()).collect(),
        action_size: 0,
        trims,
    })
}

/// The nearest number of engine steps to a time in seconds.
pub(crate) fn whole_steps<T: Real>(setup: &Setup<T>, seconds: f64) -> u32 {
    let steps = (seconds / setup.model.options().timestep.to_f64()).round();
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it saturates")]
    let steps = steps as u32;
    steps
}

/// The agent that each body of the model belongs to.
fn owners<T: Real>(setup: &Setup<T>) -> Vec<Option<usize>> {
    let of = |body| setup.vehicles.iter().position(|vehicle| vehicle.bodies.contains(&body));
    (0..setup.model.bodies().len()).map(of).collect()
}

/// The settings of a term, which gets its full name on this occasion.
fn settings(kind: &str, spec: &mut TermSpec) -> Settings {
    spec.name = spec.label().to_owned();
    Settings::new(format!("{kind} '{}'", spec.name), spec.settings.clone())
}

/// Finds a term by name and makes it. Its settings then have the defaults too.
fn make<T: Real, D: ?Sized>(
    kind: &str,
    entries: &[Entry<T, D>],
    spec: &mut TermSpec,
    setup: &Setup<T>,
) -> Result<Box<D>, EnvError> {
    let mut settings = settings(kind, spec);
    let entry = entries.iter().find(|entry| entry.name == spec.term);
    let entry = entry.ok_or_else(|| unknown(&settings, entries, spec, &[]))?;
    let term = (entry.make)(&mut settings, setup)?;
    spec.settings = settings.finish()?;
    Ok(term)
}

/// The same for a kind that can have own terms. The caller finishes the settings.
fn source<T: Real, D: ?Sized>(
    settings: &mut Settings,
    entries: &[Entry<T, D>],
    spec: &TermSpec,
    setup: &Setup<T>,
    own: &mut OwnTerms<T>,
    is_kind: impl Fn(&OwnKind) -> bool + Copy,
) -> Result<Source<D>, EnvError> {
    // Own terms come first, so that a caller can replace one of ours.
    if let Some(index) = own.use_one(&spec.term, is_kind) {
        return Ok(Source::Own(index));
    }
    let entry = entries.iter().find(|entry| entry.name == spec.term);
    let entry = entry.ok_or_else(|| {
        if own.used.iter().any(|own| own.term.name == spec.term && is_kind(&own.term.kind)) {
            return settings
                .error("an own term can be used only once; add it again by another name");
        }
        unknown(settings, entries, spec, &own.names(is_kind))
    })?;
    Ok(Source::Here((entry.make)(settings, setup)?))
}

/// Makes all terms of a kind that give a single number for each agent. `factor` is the setting
/// that multiplies it.
fn single<T: Real, D: ?Sized>(
    kind: &str,
    factor: Option<&str>,
    entries: &[Entry<T, D>],
    specs: &mut [TermSpec],
    setup: &Setup<T>,
    own: &mut OwnTerms<T>,
    is_kind: impl Fn(&OwnKind) -> bool + Copy,
) -> Result<Vec<Placed<T, D>>, EnvError> {
    let mut placed = Vec::new();
    for (index, spec) in specs.iter_mut().enumerate() {
        let mut settings = settings(kind, spec);
        let factor = factor.map_or(Ok(1.0), |factor| settings.number(factor, 1.0))?;
        let term = source(&mut settings, entries, spec, setup, own, is_kind)?;
        spec.settings = settings.finish()?;
        placed.push(Placed {
            term,
            columns: index..index + 1,
            factor: T::from_f64(factor),
            past: 0..0,
        });
    }
    Ok(placed)
}

fn unknown<T, D: ?Sized>(
    settings: &Settings,
    entries: &[Entry<T, D>],
    spec: &TermSpec,
    own: &[&str],
) -> EnvError {
    let names: Vec<&str> = entries.iter().map(|entry| entry.name).chain(own.to_vec()).collect();
    settings.error(format!("there is no term '{}'{}", spec.term, suggestion(&spec.term, &names)))
}

/// Terms of one list need names that differ, and there is a limit for their number.
fn check_list(kind: &str, specs: &[TermSpec], taken: &[&str]) -> Result<(), EnvError> {
    if specs.len() > MOST_TERMS {
        let problem = format!("there are {} terms, but at most {MOST_TERMS}", specs.len());
        return Err(EnvError::task(kind, problem));
    }
    for (index, spec) in specs.iter().enumerate() {
        let label = spec.label();
        if taken.contains(&label) || specs[..index].iter().any(|other| other.label() == label) {
            let problem = "another one has this name; give this one a 'name' of its own";
            return Err(EnvError::task(&format!("{kind} '{label}'"), problem));
        }
    }
    Ok(())
}

fn ranges<T: Real>(spec: &TermSpec, fields: &[Field]) -> Result<Vec<[T; 2]>, EnvError> {
    let range = |field: &Field| {
        let range = field.range.filter(|[low, high]| low <= high);
        range.map(|range| range.map(T::from_f64)).ok_or_else(|| {
            let problem = format!("the number '{}' has no range", field.name);
            EnvError::task(&format!("action '{}'", spec.name), problem)
        })
    };
    fields.iter().map(range).collect()
}

/// Puts the name of the term before that of each number.
fn named(term: &str, fields: Vec<Field>) -> impl Iterator<Item = Field> {
    fields.into_iter().map(move |field| {
        let name =
            if field.name.is_empty() { term.to_owned() } else { format!("{term}/{}", field.name) };
        Field { name, ..field }
    })
}

/// Makes the observations that own terms asked for.
fn inputs<T: Real>(
    own: &mut [Own<T>],
    observations: &[Entry<T, dyn Observe<T>>],
    setup: &Setup<T>,
) -> Result<Vec<Placed<T, dyn Observe<T>>>, EnvError> {
    let mut inputs: Vec<Placed<T, dyn Observe<T>>> = Vec::new();
    for Own { term, inputs: places, .. } in own {
        check_list(&format!("own term '{}', input", term.name), &term.inputs, &[])?;
        for spec in &mut term.inputs {
            let kind = format!("own term '{}', input", term.name);
            let made = make(&kind, observations, spec, setup)?;
            let start = inputs.last().map_or(0, |last| last.columns.end);
            let columns = start..start + made.fields().len();
            places.push((spec.name.clone(), columns.clone()));
            let term = Source::Here(made);
            inputs.push(Placed { term, columns, factor: T::ONE, past: 0..0 });
        }
    }
    Ok(inputs)
}

// What `Draw` can tell apart.
const _: () = assert!(MOST_TERMS <= 32 && MOST_VEHICLES <= 256);
