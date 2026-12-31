use std::collections::BTreeMap;

use rustaerial_model::{ContactMode, Integrator};
use serde::ser::SerializeMap;
use serde::{Serialize, Serializer};

use crate::settings::{Settings, Value};
use crate::{EnvError, settings};

/// The description of a task: which terms make up its observations, rewards and ends, and
/// how an episode runs.
///
/// It is written in TOML, in JSON, or as a [`Value`], with the names of the fields here,
/// except that lists of terms have the singular: `[[observation]]`. A term is a table with
/// its name as `term`, or only that name.
///
/// ```
/// use rustaerial_env::Task;
///
/// let task = Task::from_toml(r#"
/// model = "quadrotor.xml"
/// time_limit = 10
/// observation = ["target_offset", { term = "velocity", scale = 0.5 }]
/// action = "motor"
///
/// [[command]]
/// term = "position"
/// position = [0, 0, 1]
///
/// [[reward]]
/// term = "closeness"
/// "#)?;
/// assert_eq!(task.observations.len(), 2);
///
/// let error = Task::from_toml("model = 'a.xml'\naction = 'motor'\ntime_limt = 10").unwrap_err();
/// assert_eq!(
///     error.to_string(),
///     "task: unknown setting 'time_limt'; did you mean 'time_limit'?"
/// );
/// # Ok::<(), rustaerial_env::EnvError>(())
/// ```
///
/// Whether the terms exist and accept their settings is checked by
/// [`EnvBatch::new`](crate::EnvBatch::new). [`EnvBatch::task`](crate::EnvBatch::task) then
/// has every setting, also those that were not given.
#[derive(Clone, Debug, PartialEq)]
pub struct Task {
    /// What it is called. It can be empty.
    pub name: String,
    /// The file of the model, relative to that of the task. This crate reads no files: who
    /// makes the environments has to load it.
    pub model: String,
    /// The length of an engine step in seconds. `None` takes that of the model.
    pub timestep: Option<f64>,
    /// How the engine makes a step: `euler`, `implicitfast` or `rk4`. `None` takes that of
    /// the model.
    pub integrator: Option<Integrator>,
    /// What happens when bodies touch: `off`, `detect` to notice it without any force, or
    /// `solve`. `None` takes that of the model.
    pub contact: Option<ContactMode>,
    /// Whether the sensors of the model work. Without them a step is faster, and no term can
    /// use one. True if not given.
    pub sensors: bool,
    /// How many engine steps each action lasts, at most 10,000.
    pub steps_per_action: u32,
    /// After how many seconds an episode runs out of time, rounded up to whole actions.
    pub time_limit: f64,
    /// The names of the bodies that the policy flies, one for each agent. Each is directly
    /// in the world and has a free joint. Empty takes all such bodies.
    pub vehicles: Vec<String>,
    /// What an action means.
    pub action: TermSpec,
    /// What the vehicles are told to do.
    pub commands: Vec<TermSpec>,
    /// What differs from one episode to the next.
    pub random: Vec<TermSpec>,
    /// What the policy sees, in the order of the array.
    pub observations: Vec<TermSpec>,
    /// What the policy is rewarded for.
    pub rewards: Vec<TermSpec>,
    /// What ends an episode. If several happen at once, the first in this list is the
    /// reason.
    pub ends: Vec<TermSpec>,
}

/// A term by name, with its settings.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TermSpec {
    /// Which term.
    pub term: String,
    /// What this use of it is called, for example in the names of observations. Empty is
    /// the same as `term`. Two terms of one list need different names.
    pub name: String,
    /// Its settings. Those that are not given have their defaults.
    pub settings: BTreeMap<String, Value>,
}

impl TermSpec {
    /// A term with its default settings.
    #[must_use]
    pub fn new(term: &str) -> Self {
        Self { term: term.to_owned(), ..Self::default() }
    }

    /// The same with this setting.
    #[must_use]
    pub fn with(mut self, setting: &str, value: impl Into<Value>) -> Self {
        self.settings.insert(setting.to_owned(), value.into());
        self
    }

    /// The same with another name.
    #[must_use]
    pub fn named(self, name: &str) -> Self {
        Self { name: name.to_owned(), ..self }
    }

    /// What this use of the term is called.
    #[must_use]
    pub fn label(&self) -> &str {
        if self.name.is_empty() { &self.term } else { &self.name }
    }

    fn from_value(place: &str, value: Value) -> Result<Self, EnvError> {
        let mut settings = match value {
            Value::Text(term) => return Ok(Self::new(&term)),
            Value::Table(settings) => settings,
            other => {
                let problem = format!("must be the name of a term or a table, not {other}");
                return Err(EnvError::task(place, problem));
            }
        };
        let mut head = settings.clone();
        head.retain(|key, _| key == "term" || key == "name");
        let mut head = Settings::new(place, head);
        let term = head.text("term", None)?;
        let name = head.text("name", Some(""))?;
        settings.retain(|key, _| key != "term" && key != "name");
        Ok(Self { term, name, settings })
    }
}

/// `term`, `name` and the settings, all in one table.
impl Serialize for TermSpec {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let mut map = serializer.serialize_map(None)?;
        map.serialize_entry("term", &self.term)?;
        if self.label() != self.term {
            map.serialize_entry("name", &self.name)?;
        }
        for (name, value) in &self.settings {
            map.serialize_entry(name, value)?;
        }
        map.end()
    }
}

const INTEGRATORS: [(&str, Integrator); 3] = [
    ("euler", Integrator::Euler),
    ("implicitfast", Integrator::ImplicitFast),
    ("rk4", Integrator::RungeKutta4),
];

const CONTACT_MODES: [(&str, ContactMode); 3] =
    [("off", ContactMode::Off), ("detect", ContactMode::Detect), ("solve", ContactMode::Solve)];

/// One of the words in such a list, or `None` if the setting is not given.
fn choice<X: Copy, const N: usize>(
    settings: &mut Settings,
    name: &str,
    words: [(&str, X); N],
) -> Result<Option<X>, EnvError> {
    if !settings.has(name) {
        return Ok(None);
    }
    let choice = settings.choice(name, None, &words.map(|(word, _)| word))?;
    Ok(Some(words[choice].1))
}

/// The word for a value in such a list.
fn word<X: PartialEq>(words: &[(&'static str, X)], value: Option<X>) -> Option<&'static str> {
    let value = value?;
    words.iter().find(|(_, other)| *other == value).map(|(word, _)| *word)
}

/// Two milliseconds make 20 ms, a common period for a policy.
const STEPS_PER_ACTION: u32 = 10;
/// More take so long that a program seems to hang, and a step cannot be interrupted.
const MOST_STEPS_PER_ACTION: u32 = 10_000;

impl Task {
    /// Reads a task from TOML.
    ///
    /// # Errors
    ///
    /// When the text is not TOML, or names the first setting that is wrong.
    pub fn from_toml(text: &str) -> Result<Self, EnvError> {
        // The message has the line and shows it.
        let value = toml::from_str(text).map_err(|error| EnvError::task("", error.to_string()))?;
        Self::from_value(value)
    }

    /// Reads a task from JSON.
    ///
    /// # Errors
    ///
    /// When the text is not JSON, or names the first setting that is wrong.
    pub fn from_json(text: &str) -> Result<Self, EnvError> {
        let value =
            serde_json::from_str(text).map_err(|error| EnvError::task("", error.to_string()))?;
        Self::from_value(value)
    }

    /// Reads a task from values, such as those of a Python dictionary.
    ///
    /// # Errors
    ///
    /// Names the first setting that is wrong.
    pub fn from_value(value: Value) -> Result<Self, EnvError> {
        let given = match value {
            Value::Table(given) => given,
            other => return Err(EnvError::task("", format!("must be a table, not {other}"))),
        };
        let mut settings = Settings::new("", given);
        let name = settings.text("name", Some(""))?;
        let model = settings.text("model", Some(""))?;
        let timestep = if settings.has("timestep") {
            Some(settings.positive("timestep", None)?)
        } else {
            None
        };
        let integrator = choice(&mut settings, "integrator", INTEGRATORS)?;
        let contact = choice(&mut settings, "contact", CONTACT_MODES)?;
        let sensors = settings.flag("sensors", true)?;
        let steps_per_action =
            settings.whole("steps_per_action", STEPS_PER_ACTION, [1, MOST_STEPS_PER_ACTION])?;
        let time_limit = settings.positive("time_limit", None)?;
        let vehicles = settings.value("vehicles", Some(Value::List(Vec::new())))?;
        let vehicles = names(&vehicles).ok_or_else(|| {
            settings.wrong("vehicles", "a list of names of bodies", &vehicles, None)
        })?;
        let action = settings.value("action", None)?;
        let task = Self {
            name,
            model,
            timestep,
            integrator,
            contact,
            sensors,
            steps_per_action,
            time_limit,
            vehicles,
            action: TermSpec::from_value("action", action)?,
            commands: terms(&mut settings, "command")?,
            random: terms(&mut settings, "random")?,
            observations: terms(&mut settings, "observation")?,
            rewards: terms(&mut settings, "reward")?,
            ends: terms(&mut settings, "end")?,
        };
        // What is optional counts as known, so that a message can suggest it.
        for optional in ["timestep", "integrator", "contact"] {
            settings.value(optional, Some(Value::from("")))?;
        }
        settings.finish()?;
        Ok(task)
    }

    /// The task as TOML, which [`from_toml`](Self::from_toml) reads again.
    ///
    /// # Errors
    ///
    /// Only for values that TOML cannot hold, which no checked task has.
    pub fn to_toml(&self) -> Result<String, EnvError> {
        toml::to_string(&Written::of(self)).map_err(|error| EnvError::task("", error.to_string()))
    }

    /// The task as JSON, which [`from_json`](Self::from_json) reads again.
    ///
    /// # Errors
    ///
    /// Only for values that JSON cannot hold, which no checked task has.
    pub fn to_json(&self) -> Result<String, EnvError> {
        serde_json::to_string_pretty(&Written::of(self))
            .map_err(|error| EnvError::task("", error.to_string()))
    }
}

/// A task in the order in which a person reads it.
#[derive(Serialize)]
struct Written<'a> {
    name: &'a str,
    model: &'a str,
    #[serde(skip_serializing_if = "Option::is_none")]
    timestep: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    integrator: Option<&'static str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    contact: Option<&'static str>,
    sensors: bool,
    steps_per_action: u32,
    time_limit: settings::Value,
    vehicles: &'a [String],
    action: &'a TermSpec,
    #[serde(skip_serializing_if = "<[_]>::is_empty")]
    command: &'a [TermSpec],
    #[serde(skip_serializing_if = "<[_]>::is_empty")]
    random: &'a [TermSpec],
    #[serde(skip_serializing_if = "<[_]>::is_empty")]
    observation: &'a [TermSpec],
    #[serde(skip_serializing_if = "<[_]>::is_empty")]
    reward: &'a [TermSpec],
    #[serde(skip_serializing_if = "<[_]>::is_empty")]
    end: &'a [TermSpec],
}

impl<'a> Written<'a> {
    fn of(task: &'a Task) -> Self {
        Self {
            name: &task.name,
            model: &task.model,
            timestep: task.timestep,
            integrator: word(&INTEGRATORS, task.integrator),
            contact: word(&CONTACT_MODES, task.contact),
            sensors: task.sensors,
            steps_per_action: task.steps_per_action,
            time_limit: task.time_limit.into(),
            vehicles: &task.vehicles,
            action: &task.action,
            command: &task.commands,
            random: &task.random,
            observation: &task.observations,
            reward: &task.rewards,
            end: &task.ends,
        }
    }
}

fn names(value: &Value) -> Option<Vec<String>> {
    let Value::List(list) = value else { return None };
    let name = |value: &Value| match value {
        Value::Text(name) => Some(name.clone()),
        _ => None,
    };
    list.iter().map(name).collect()
}

fn terms(settings: &mut Settings, kind: &str) -> Result<Vec<TermSpec>, EnvError> {
    match settings.value(kind, Some(Value::List(Vec::new())))? {
        Value::List(list) => list
            .into_iter()
            .enumerate()
            .map(|(index, term)| TermSpec::from_value(&format!("{kind} {}", index + 1), term))
            .collect(),
        other => Err(settings.wrong(kind, "a list of terms", &other, None)),
    }
}
