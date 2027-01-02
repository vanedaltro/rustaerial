use std::cell::RefCell;
use std::io;
use std::path::PathBuf;
use std::sync::Arc;

use rustaerial::format::{Disk, Files};
use rustaerial::model::scene::{Keyframe, Scene};
use rustaerial::model::{BatchState, ModelBuilder, Quantity, StateError};
use rustaerial::{Loader, Model, Simulation, State};
use serde::{Deserialize, Serialize};

use crate::contact::Warned;
use crate::fly::Hands;
use crate::follow::Following;
use crate::history::{Era, Remembering as Remembered};
use crate::names::segment;
use crate::record::Recording;
use crate::state_changes::{StateChange, StateChanges, write_states};
use crate::threads;
use crate::time::Clock;
use crate::values::fields::Owner;
use crate::values::{Motions, Selected, Source, Values, for_copies, reserve};
use crate::{Data, Problem, SessionError, ValueInfo, When};

/// Where a model comes from.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ModelSource {
    /// A file.
    File(PathBuf),
    /// A text.
    Text {
        /// The model.
        text: String,
        /// Where it would be, for the files that it names. It can be empty.
        path: String,
    },
}

/// What to load, and how the copies start.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LoadRequest {
    /// The model.
    pub model: ModelSource,
    /// Whether warnings are errors.
    #[serde(default)]
    pub strict: bool,
    /// How many copies there are, at least one.
    #[serde(default = "one")]
    pub copies: usize,
    /// How many threads share the work. Without a number, a run uses as many as it
    /// gains from. The results are the same.
    #[serde(default)]
    pub threads: Option<usize>,
    /// What all random numbers depend on.
    #[serde(default)]
    pub seed: u64,
    /// The keyframe of the file to start from: its name, or its number as `@0`. For an
    /// aircraft of JSBSim, the name of a file with initial conditions in its folder.
    #[serde(default)]
    pub keyframe: Option<String>,
    /// What is different from the file. Also how the copies start.
    #[serde(default)]
    pub changes: Vec<Change>,
    /// Whether rotors begin with the speeds that fit their control values. Otherwise
    /// they stand still. A speed among the changes counts more than this.
    #[serde(default)]
    pub settle_rotors: bool,
}

fn one() -> usize {
    1
}

impl LoadRequest {
    /// One copy of a model in a file, as the file describes it.
    pub fn file(path: impl Into<PathBuf>) -> Self {
        Self::of(ModelSource::File(path.into()))
    }

    /// One copy of a model in a text.
    pub fn text(text: impl Into<String>) -> Self {
        Self::of(ModelSource::Text { text: text.into(), path: String::new() })
    }

    fn of(model: ModelSource) -> Self {
        Self {
            model,
            strict: false,
            copies: 1,
            threads: None,
            seed: 0,
            keyframe: None,
            changes: Vec::new(),
            settle_rotors: false,
        }
    }
}

/// A value that should become another.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Change {
    /// The path of a value or component, or a pattern that chooses several.
    pub path: String,
    /// What it becomes.
    pub to: Data,
    /// The copy, or nothing for all of them.
    #[serde(default)]
    pub copy: Option<usize>,
}

impl Change {
    /// A number for all copies.
    pub fn new(path: impl Into<String>, to: f64) -> Self {
        Self { path: path.into(), to: Data::Number(to), copy: None }
    }

    /// A change for all copies as a person types it: `path=value`. See
    /// [`Data::from_text`] for the value.
    ///
    /// # Errors
    ///
    /// If there is no `=`.
    pub fn from_text(text: &str) -> Result<Self, SessionError> {
        // A name in the path can have a `=`, but no value has one.
        let (path, value) = text.rsplit_once('=').ok_or_else(|| {
            SessionError::Request(format!("'{text}' is not of the form path=value"))
        })?;
        Ok(Self { path: path.trim().into(), to: Data::from_text(value), copy: None })
    }

    /// The same, or `2:path=value` for one copy. No path begins with a number.
    ///
    /// # Errors
    ///
    /// If there is no `=`.
    pub fn for_copies(text: &str) -> Result<Self, SessionError> {
        let copy = text.split_once(':').and_then(|(copy, rest)| Some((copy.parse().ok()?, rest)));
        match copy {
            Some((copy, rest)) => Ok(Self { copy: Some(copy), ..Self::from_text(rest)? }),
            None => Self::from_text(text),
        }
    }
}

/// A value with what it is now.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Reading {
    /// What the value is.
    #[serde(flatten)]
    pub info: ValueInfo,
    /// Its content.
    pub data: Data,
}

/// What a session holds.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct SessionInfo {
    /// The name of the model, empty if it has none.
    pub model: String,
    /// The path of its file, if it has one.
    pub file: Option<PathBuf>,
    /// How many bodies there are, without the world.
    pub bodies: usize,
    /// How many joints there are.
    pub joints: usize,
    /// How many actuators there are.
    pub actuators: usize,
    /// How many rotors there are.
    pub rotors: usize,
    /// How many batteries there are.
    pub batteries: usize,
    /// How many sensors there are.
    pub sensors: usize,
    /// The mass of all bodies together in kg, as the model has it.
    pub mass: f64,
    /// The keyframes to start from, by the names that [`LoadRequest::keyframe`]
    /// takes.
    pub keyframes: Vec<String>,
    /// The length of a step in seconds.
    pub timestep: f64,
    /// How many copies there are.
    pub copies: usize,
    /// What all random numbers depend on.
    pub seed: u64,
    /// How many steps were made since the start.
    pub steps: u64,
    /// The simulated time in seconds.
    pub time: f64,
}

/// A model that is simulated.
pub struct Session {
    file: Option<PathBuf>,
    /// Everything that was read from the disk, which a recording must not replace.
    pub(crate) files_read: Vec<PathBuf>,
    warnings: Vec<Problem>,
    scene: Scene,
    /// The parameters of the file.
    pub(crate) loaded: Arc<ModelBuilder>,
    /// The present parameters.
    pub(crate) builder: Arc<ModelBuilder>,
    pub(crate) values: Arc<Values>,
    /// The model with these two, for moments that outlive a change.
    pub(crate) era: Arc<Era>,
    pub(crate) simulation: Simulation<f64>,
    pub(crate) start: Start,
    /// Steps since the start, of the copies that did not fail.
    pub(crate) steps: u64,
    pub(crate) clock: Clock,
    /// The number that was asked for.
    pub(crate) threads: Option<usize>,
    pub(crate) recording: Option<Recording>,
    pub(crate) remembering: Option<Remembered>,
    /// Who flies copy 0, if somebody does.
    pub(crate) hands: Option<Hands>,
    /// Set if another program simulates this model.
    pub(crate) following: Option<Following>,
    pub(crate) warned: Warned,
}

/// How the copies start, besides what the model says.
#[derive(Clone, Debug, Default)]
pub(crate) struct Start {
    copies: usize,
    pub(crate) seed: u64,
    pub(crate) keyframe: Option<(String, Keyframe)>,
    settle_rotors: bool,
    states: StateChanges,
}

/// What was needed to read values, for the next ones of the same copy.
#[derive(Default)]
pub(crate) struct Looked {
    motions: Option<Motions>,
    builder: Option<ModelBuilder>,
}

/// Remembers which files are read.
pub(crate) struct Remembering<'f> {
    files: &'f dyn Files,
    read: RefCell<Vec<PathBuf>>,
}

impl<'f> Remembering<'f> {
    pub fn new(files: &'f dyn Files) -> Self {
        Self { files, read: RefCell::default() }
    }

    pub fn into_files(self) -> Vec<PathBuf> {
        self.read.into_inner()
    }
}

impl Files for Remembering<'_> {
    fn read(&self, path: &str) -> io::Result<Vec<u8>> {
        let content = self.files.read(path)?;
        self.read.borrow_mut().push(path.into());
        Ok(content)
    }

    fn exists(&self, path: &str) -> bool {
        self.files.exists(path)
    }

    fn refusal(&self, path: &str) -> Option<String> {
        self.files.refusal(path)
    }

    fn reserve(&self, bytes: u64) -> io::Result<()> {
        self.files.reserve(bytes)
    }
}

impl Session {
    /// Loads a model from the disk and puts its copies at the start.
    ///
    /// # Errors
    ///
    /// [`SessionError::Model`] with everything that is wrong with the file, or what is
    /// wrong with the rest of the request.
    pub fn load(request: &LoadRequest) -> Result<Self, SessionError> {
        Self::load_with(request, &Disk)
    }

    /// The same with files from somewhere else, for example only from one folder.
    ///
    /// # Errors
    ///
    /// As for [`load`](Self::load).
    pub fn load_with(request: &LoadRequest, files: &dyn Files) -> Result<Self, SessionError> {
        if request.copies == 0 {
            return Err(SessionError::Request("at least one copy is needed".into()));
        }
        let read = Remembering::new(files);
        let loader = Loader::new().with_files(&read);
        let loader = if request.strict { loader.strict() } else { loader };
        // For an aircraft of JSBSim this is a file with initial conditions.
        let loader = match &request.keyframe {
            Some(name) => loader.with_start(name),
            None => loader,
        };
        let (loaded, file) = match &request.model {
            ModelSource::File(path) => (loader.load_file(path), Some(path.clone())),
            ModelSource::Text { text, path } => (loader.load_text(text, path), None),
        };
        let problems = |report: &rustaerial::format::Report| {
            report.messages().iter().map(Problem::from).collect::<Vec<_>>()
        };
        let loaded = loaded.map_err(|error| SessionError::Model(problems(&error.report)))?;
        let mut builder = loaded.builder;
        let scene = loaded.scene;
        let keyframe = match &request.keyframe {
            Some(name) => Some((name.clone(), find_keyframe(&scene.keyframes, name)?.clone())),
            None => None,
        };
        let start = Start {
            copies: request.copies,
            seed: request.seed,
            keyframe,
            settle_rotors: request.settle_rotors,
            states: StateChanges::default(),
        };
        if request.copies > 1 {
            // Whoever gives the files may also limit the memory.
            let bytes = rustaerial::format::bytes_for_copies(&loaded.model, request.copies);
            files.reserve(bytes).map_err(|error| {
                SessionError::Request(format!("{} copies are too many: {error}", request.copies))
            })?;
        }
        let values = Values::new(&mut builder, &loaded.model);
        let simulation = start.simulation(&Arc::new(loaded.model))?;
        let (builder, values) = (Arc::new(builder), Arc::new(values));
        let mut session = Self {
            era: Era::new(simulation.model(), &builder, &values),
            file,
            files_read: read.into_files(),
            warnings: problems(&loaded.warnings),
            scene,
            clock: Clock::new(0.0, builder.options.timestep),
            loaded: Arc::clone(&builder),
            builder,
            values,
            simulation,
            start,
            steps: 0,
            threads: None,
            recording: None,
            remembering: None,
            hands: None,
            following: None,
            warned: Warned::default(),
        };
        session.set_threads(request.threads)?;
        session.change_with(&request.changes, files)?;
        session.restart_clock();
        Ok(session)
    }

    /// What has no effect in the model file.
    #[must_use]
    pub fn warnings(&self) -> &[Problem] {
        &self.warnings
    }

    /// What the session holds now.
    #[must_use]
    pub fn info(&self) -> SessionInfo {
        let model = self.simulation.model();
        SessionInfo {
            model: self.scene.name.clone(),
            file: self.file.clone(),
            bodies: model.bodies().len() - 1,
            joints: model.joints().len(),
            actuators: model.actuators().len(),
            rotors: model.rotors().len(),
            batteries: model.batteries().len(),
            sensors: model.sensors().len(),
            mass: model.bodies().iter().map(|body| body.mass.mass).sum(),
            keyframes: self.scene.keyframes.iter().enumerate().map(keyframe_name).collect(),
            timestep: self.builder.options.timestep,
            copies: self.start.copies,
            seed: self.start.seed,
            steps: self.steps,
            time: self.time(),
        }
    }

    /// The simulated time in seconds.
    #[must_use]
    pub fn time(&self) -> f64 {
        self.clock.time(self.steps)
    }

    /// The model as it is now, for programs that draw it.
    #[must_use]
    pub fn model(&self) -> &Arc<Model<f64>> {
        self.simulation.model()
    }

    /// The shapes, cameras and lights of the model, for programs that draw them. They stay
    /// as the file has them.
    #[must_use]
    pub fn scene(&self) -> &Scene {
        &self.scene
    }

    /// The states of all copies, for programs that draw them.
    #[must_use]
    pub fn states(&self) -> &BatchState<f64> {
        self.simulation.states()
    }

    /// Chooses how many threads share the work from now on. Without a number, a run
    /// uses as many as it gains from. The results are the same.
    ///
    /// # Errors
    ///
    /// For zero threads.
    pub fn set_threads(&mut self, threads: Option<usize>) -> Result<(), SessionError> {
        if threads == Some(0) {
            return Err(SessionError::Request("at least one thread is needed".into()));
        }
        self.threads = threads;
        Ok(())
    }

    /// All named values, in the order of the model.
    pub fn values(&self) -> impl ExactSizeIterator<Item = &ValueInfo> {
        self.values.entries().iter().map(|entry| &entry.info)
    }

    /// The values that have all words of `text` in their path, unit or description.
    /// Capital letters do not matter. An empty text finds everything.
    #[must_use]
    pub fn search(&self, text: &str) -> Vec<&ValueInfo> {
        // The disk never ends it.
        self.search_with(text, &Disk).unwrap_or_default()
    }

    /// The same, but [`Files::reserve`] is asked again and again whether to go on, for programs
    /// that have a time limit.
    ///
    /// # Errors
    ///
    /// When `files` says no.
    pub fn search_with(
        &self,
        text: &str,
        files: &dyn Files,
    ) -> Result<Vec<&ValueInfo>, SessionError> {
        let mut words: Vec<String> = text.split_whitespace().map(str::to_lowercase).collect();
        words.sort_unstable();
        words.dedup();
        let mut found = Vec::new();
        for info in self.values() {
            reserve(files, 0)?;
            let text = format!("{}\n{}\n{}", info.path, info.unit, info.description);
            let text = text.to_lowercase();
            if words.iter().all(|word| text.contains(word)) {
                found.push(info);
            }
        }
        Ok(found)
    }

    /// Reads a value, or one of its components, of a copy.
    ///
    /// # Errors
    ///
    /// When there is no such value or copy.
    pub fn read(&self, path: &str, copy: usize) -> Result<Data, SessionError> {
        let selected = self.values.find(path)?;
        self.check_copy(copy)?;
        self.read_selected(selected, copy, &mut Looked::default())
    }

    /// Reads all values that a pattern chooses, such as `rotor/*/speed` or
    /// `body/chassis`. `*` chooses everything.
    ///
    /// # Errors
    ///
    /// When it chooses nothing, or there is no such copy.
    pub fn read_all(&self, pattern: &str, copy: usize) -> Result<Vec<Reading>, SessionError> {
        self.check_copy(copy)?;
        // Looking at a copy once is enough for all values.
        let mut looked = Looked::default();
        let read = |selected: Selected| {
            Ok(Reading {
                info: self.values.entry(selected).info.clone(),
                data: self.read_selected(selected, copy, &mut looked)?,
            })
        };
        self.whole_values(pattern, &Disk)?.into_iter().map(read).collect()
    }

    /// The values that a pattern chooses. Those of which it chooses all components are
    /// one, and not one for each.
    fn whole_values(
        &self,
        pattern: &str,
        files: &dyn Files,
    ) -> Result<Vec<Selected>, SessionError> {
        if let Some(selected) = self.values.look_up(pattern) {
            return Ok(vec![selected]);
        }
        let chosen = self.values.choose(pattern, files)?;
        let mut values = Vec::new();
        for same in chosen.chunk_by(|a, b| a.value == b.value) {
            let whole = Selected { value: same[0].value, component: None };
            if same.len() == self.values.entry(whole).info.components.len() {
                values.push(whole);
            } else {
                values.extend(same);
            }
        }
        Ok(values)
    }

    /// The paths of all values that a pattern chooses, as [`read_all`](Self::read_all) has
    /// them, and what each is. It reads none, so a program can read only those that it needs.
    ///
    /// # Errors
    ///
    /// When it chooses nothing.
    pub fn find_all(&self, pattern: &str) -> Result<Vec<(String, &ValueInfo)>, SessionError> {
        self.find_all_with(pattern, &Disk)
    }

    /// The same, but [`Files::reserve`] is asked again and again whether to go on.
    ///
    /// # Errors
    ///
    /// As for [`find_all`](Self::find_all), and when `files` says no.
    pub fn find_all_with(
        &self,
        pattern: &str,
        files: &dyn Files,
    ) -> Result<Vec<(String, &ValueInfo)>, SessionError> {
        let chosen = self.whole_values(pattern, files)?.into_iter();
        Ok(chosen
            .map(|selected| (self.values.path(selected), &self.values.entry(selected).info))
            .collect())
    }

    /// What people want to see of a copy after a run: all of
    /// [`DEFAULT_RECORDING`](crate::DEFAULT_RECORDING) that the model has.
    ///
    /// # Errors
    ///
    /// When there is no such copy.
    pub fn present_state(&self, copy: usize) -> Result<Vec<Reading>, SessionError> {
        self.check_copy(copy)?;
        let mut state = Vec::new();
        for pattern in crate::DEFAULT_RECORDING {
            // Not every model has joints, rotors and so on.
            state.extend(self.read_all(pattern, copy).unwrap_or_default());
        }
        Ok(state)
    }

    pub(crate) fn check_copy(&self, copy: usize) -> Result<(), SessionError> {
        let copies = self.start.copies;
        if copy < copies {
            return Ok(());
        }
        let problem = format!("there is no copy {copy}: there are {copies}, counted from 0");
        Err(SessionError::Request(problem))
    }

    /// `looked` is filled when it is needed, and then used again for the same copy.
    pub(crate) fn read_selected(
        &self,
        selected: Selected,
        copy: usize,
        Looked { motions, builder }: &mut Looked,
    ) -> Result<Data, SessionError> {
        if let Source::Parameter(..) = self.values.entry(selected).source {
            let builder = builder.get_or_insert_with(|| (*self.builder).clone());
            return Ok(self.values.read_parameter(selected, builder));
        }
        let model = self.simulation.model();
        let view = self.simulation.states().copy(copy);
        let view = view.ok_or_else(|| SessionError::Engine("no such copy".into()))?;
        if self.values.needs_motions(selected) && motions.is_none() {
            motions.insert(Motions::new(model)).look_at(model, &view);
        }
        let who = (&view, self.start.seed, copy);
        Ok(self.values.read(selected, &self.builder, model, who, motions.as_ref()))
    }

    /// Changes values, all of them or none. The crate documentation says what a
    /// change does.
    ///
    /// # Errors
    ///
    /// When a value does not exist, cannot be changed now, or would get a content
    /// that makes no sense. Also while a recording is open, if it has the start already,
    /// or if one of its columns would get another unit. Nothing is changed then.
    pub fn change(&mut self, changes: &[Change]) -> Result<(), SessionError> {
        self.change_with(changes, &Disk)
    }

    /// The same, but [`Files::reserve`] is asked for the memory of the changes, and again and
    /// again whether to go on.
    ///
    /// # Errors
    ///
    /// As for [`change`](Self::change), and when `files` says no.
    pub fn change_with(
        &mut self,
        changes: &[Change],
        files: &dyn Files,
    ) -> Result<(), SessionError> {
        if changes.is_empty() {
            return Ok(());
        }
        self.check_is_ours()?;
        let is_at_start = self.steps == 0;
        if is_at_start {
            self.check_no_rows("the recording has the start already; finish it before a change")?;
        }
        // Those of the start are copied, so that nothing has changed after an error.
        let mut reserved = self.start.states.bytes();
        reserve(files, reserved)?;
        let mut start = self.start.clone();
        let mut states = StateChanges::default();
        // Copying the description takes time in large models, and only parameters
        // need it.
        let mut builder: Option<ModelBuilder> = None;
        for change in changes {
            for selected in self.whole_values(&change.path, files)? {
                let bytes = start.states.bytes().saturating_add(states.bytes());
                reserve(files, bytes.saturating_sub(reserved))?;
                reserved = reserved.max(bytes);
                let path = self.values.path(selected);
                self.check_change(selected, &path, change.copy)?;
                let problem = |problem: String| SessionError::value(&path, problem);
                let entry = self.values.entry(selected);
                let mut write = |place: (Owner, usize)| {
                    let builder = builder.get_or_insert_with(|| (*self.builder).clone());
                    let to = &change.to;
                    self.values.write_parameter(builder, place, selected.component, to)
                };
                match entry.source {
                    Source::Seed => match change.to {
                        Data::Integer(seed) => start.seed = seed,
                        _ => return Err(problem("a whole number from 0 is needed".into())),
                    },
                    Source::Parameter(owner, field) => write((owner, field)).map_err(problem)?,
                    Source::State { .. } | Source::Scaled { .. } => {
                        let accepted = entry.source.accept(selected.component, &change.to);
                        let (slots, parameter, numbers) = accepted.map_err(problem)?;
                        let copy = change.copy;
                        if copy.is_none() && (is_at_start || parameter.is_some()) {
                            // What single copies had is no longer true.
                            start.states.replace(selected, None, &numbers);
                            if let Some(place) = parameter {
                                write(place).map_err(problem)?;
                            }
                        }
                        // The parameters bring their own numbers to the start.
                        if copy.is_some() || parameter.is_none() || !is_at_start {
                            // At the start, later changes of this call must find it.
                            let list = if is_at_start { &mut start.states } else { &mut states };
                            list.add(StateChange { selected, slots, copy, numbers });
                        }
                    }
                    _ => return Err(problem("it cannot be changed".into())),
                }
            }
        }
        let present = self.simulation.model();
        let model = match &builder {
            Some(builder) => Arc::new(build(builder)?),
            None => Arc::clone(present),
        };
        let has_masses = start.states.iter().chain(states.iter()).any(StateChange::is_of_mass);
        // Units can follow from parameters.
        let values = builder.as_mut().map(|builder| Values::new(builder, &model));
        if let Some(values) = &values {
            // How much the sensors before it remember moves the bias of a sensor.
            for change in start.states.iter_mut() {
                change.slots = values.slots(change.selected).unwrap_or(change.slots);
            }
        }
        if let (Some(values), Some(recording)) = (&values, &self.recording) {
            recording.check_units(values)?;
        }
        let description = builder.as_ref().unwrap_or(&self.builder);
        let simulation = if is_at_start {
            let simulation = start.simulation(&model)?;
            check_masses(description, &model, simulation.states(), &start.states, files)?;
            simulation
        } else {
            if builder.is_some() && has_masses {
                // Otherwise the next reset could fail.
                let simulation = start.simulation(&model)?;
                check_masses(description, &model, simulation.states(), &start.states, files)?;
            }
            let mut copies = self.simulation.save();
            write_states(&mut copies.states, states.iter());
            check_masses(description, &model, &copies.states, &states, files)?;
            let mut simulation = Simulation::new(Arc::clone(&model), copies.states.copies())?;
            simulation.restore(&copies).map_err(|error| SessionError::Engine(error.to_string()))?;
            simulation
        };
        // Gains follow from parameters too.
        let hands = if builder.is_some() { self.hands_for(&model)? } else { None };
        self.simulation = self.with_same_threads(simulation)?;
        self.start = start;
        if let (Some(builder), Some(values)) = (builder, values) {
            self.builder = Arc::new(builder);
            self.values = Arc::new(values);
            self.era = Era::new(&model, &self.builder, &self.values);
            self.hands = hands;
        }
        if is_at_start {
            self.restart_clock();
            self.begin_history_again();
        } else {
            self.remember_change();
        }
        Ok(())
    }

    /// Refuses with these words if a recording is open that has rows already.
    fn check_no_rows(&self, problem: &str) -> Result<(), SessionError> {
        match &self.recording {
            Some(recording) if recording.has_rows() => Err(SessionError::Request(problem.into())),
            _ => Ok(()),
        }
    }

    /// A new simulation has one thread.
    fn with_same_threads(
        &self,
        mut simulation: Simulation<f64>,
    ) -> Result<Simulation<f64>, SessionError> {
        let threads = self.simulation.threads();
        if threads > 1 {
            simulation.set_threads(threads)?;
        }
        Ok(simulation)
    }

    /// Whether this value can be changed at this moment.
    fn check_change(
        &self,
        selected: Selected,
        path: &str,
        copy: Option<usize>,
    ) -> Result<(), SessionError> {
        let info = &self.values.entry(selected).info;
        let refuse = |problem: &str| Err(SessionError::value(path, problem));
        if let Some(copy) = copy {
            self.check_copy(copy)?;
            if !info.is_per_copy {
                return refuse("it is the same for all copies, so it cannot change for one");
            }
        }
        match (info.change, info.kind) {
            (When::Never, crate::ValueKind::Parameter) => {
                refuse("it belongs to the structure of the model; change the model file")
            }
            (When::Never, _) => refuse("it follows from the simulation and can only be read"),
            (When::AtStart, _) if self.steps > 0 => {
                refuse("it can only be changed before the first step; reset first")
            }
            // They decide when its rows are.
            (When::AtStart, _) if self.recording.is_some() => {
                refuse("it cannot be changed while a recording is open")
            }
            (When::AtStart | When::Always, _) => Ok(()),
        }
    }

    /// Whether a change can be made later in a run, as far as one can know before.
    pub(crate) fn check_later(&self, change: &Change) -> Result<(), SessionError> {
        for selected in self.whole_values(&change.path, &Disk)? {
            let path = self.values.path(selected);
            self.check_change(selected, &path, change.copy)?;
            let entry = self.values.entry(selected);
            if entry.info.change == When::AtStart {
                let problem = "it can only be changed before the first step";
                return Err(SessionError::value(&path, problem));
            }
            if let Source::State { .. } | Source::Scaled { .. } = entry.source {
                let accepted = entry.source.accept(selected.component, &change.to);
                accepted.map_err(|problem| SessionError::value(&path, problem))?;
            }
        }
        Ok(())
    }

    /// Goes back to the start: the state after loading, with what was changed before
    /// the first step. Parameters keep their present values. Copies that failed run
    /// again.
    ///
    /// # Errors
    ///
    /// While a recording is open that has rows, because its times would go back.
    pub fn reset(&mut self) -> Result<(), SessionError> {
        self.reset_and_change_with(&[], &Disk)
    }

    /// Goes back to the start and changes values there, both or none.
    ///
    /// # Errors
    ///
    /// As for [`reset`](Self::reset) and [`change_with`](Self::change_with). The session is
    /// then where it was.
    pub fn reset_and_change_with(
        &mut self,
        changes: &[Change],
        files: &dyn Files,
    ) -> Result<(), SessionError> {
        self.check_is_ours()?;
        self.check_no_rows("finish the recording before a reset")?;
        let simulation = self.start.simulation(self.simulation.model())?;
        let simulation = self.with_same_threads(simulation)?;
        let old = std::mem::replace(&mut self.simulation, simulation);
        let steps = std::mem::take(&mut self.steps);
        if let Err(error) = self.change_with(changes, files) {
            (self.simulation, self.steps) = (old, steps);
            return Err(error);
        }
        if let Some(recording) = &mut self.recording {
            recording.begin_at_start();
        }
        self.restart_clock();
        self.restart_flying();
        self.begin_history_again();
        Ok(())
    }

    fn restart_clock(&mut self) {
        let start = self.simulation.states().copy(0).map_or(0.0, |copy| copy.time());
        self.steps = 0;
        self.warned = Warned::default();
        self.clock = Clock::new(start, self.builder.options.timestep);
    }

    /// How many bytes of memory the changes at the start take, estimated from above. Loading the
    /// model did not ask for them.
    #[must_use]
    pub fn change_bytes(&self) -> u64 {
        self.start.states.bytes()
    }

    /// Uses the number of threads that this many calls of so many steps gain from.
    pub(crate) fn choose_threads(
        &mut self,
        steps: u64,
        steps_per_call: u64,
    ) -> Result<(), SessionError> {
        let threads = self.threads.unwrap_or_else(|| {
            threads::best(self.simulation.model(), self.start.copies, steps, steps_per_call)
        });
        if threads != self.simulation.threads() {
            self.simulation.set_threads(threads)?;
        }
        Ok(())
    }
}

impl Start {
    /// One copy as the file has it.
    pub fn of_file(&self) -> Self {
        Self { copies: 1, seed: self.seed, keyframe: self.keyframe.clone(), ..Self::default() }
    }

    /// The copies at the start.
    pub fn simulation(&self, model: &Arc<Model<f64>>) -> Result<Simulation<f64>, SessionError> {
        let engine = |error: StateError| SessionError::Engine(error.to_string());
        let mut simulation = Simulation::new(Arc::clone(model), self.copies)?.with_seed(self.seed);
        let states = simulation.states_mut();
        if let Some((_, keyframe)) = &self.keyframe {
            let mut state = State::new(model);
            state.set_time(keyframe.time);
            state.positions.clone_from(&keyframe.positions);
            state.velocities.clone_from(&keyframe.velocities);
            state.controls.clone_from(&keyframe.controls);
            state.activations.clone_from(&keyframe.activations);
            for copy in 0..self.copies {
                states.store(copy, &state).map_err(engine)?;
            }
        }
        write_states(states, self.states.iter());
        // A battery that is not full has another voltage before the first step too.
        if self.states.iter().any(|change| change.slots.quantity == Quantity::Batteries) {
            for_copies(states, None, |copy| {
                for number in 0..model.batteries().len() {
                    let view = copy.as_ref();
                    if let Some(mut state) = view.battery(number)
                        && let Some(battery) = view.varied_battery(model, number)
                        && state.charge_used > 0.0
                    {
                        state.voltage = battery.open_voltage(&state);
                        // There is such a battery.
                        let _ = copy.set_battery(number, &state);
                    }
                }
            });
        }
        if self.settle_rotors {
            simulation.settle_rotors()?;
            // A speed that was asked for counts more. Settling leaves the other numbers
            // of a rotor alone, so writing them again does no harm.
            let rotors = |change: &&StateChange| change.slots.quantity == Quantity::Rotors;
            write_states(simulation.states_mut(), self.states.iter().filter(rotors));
        }
        Ok(simulation)
    }
}

/// How many numbers of [`Quantity::Masses`] each body has.
const MASS_NUMBERS: usize = 11;

/// Checks the masses that these changes gave to copies. Their numbers depend on each
/// other, so this comes after all changes.
fn check_masses(
    builder: &ModelBuilder,
    model: &Model<f64>,
    states: &BatchState<f64>,
    changes: &StateChanges,
    files: &dyn Files,
) -> Result<(), SessionError> {
    let masses = || changes.iter().filter(|change| change.is_of_mass());
    for change in masses().filter(|change| change.copy.is_none()) {
        reserve(files, 0)?;
        let body = change.slots.first / MASS_NUMBERS;
        let masses = (0..states.copies()).filter_map(|copy| states.copy(copy)?.mass(body));
        for mass in masses {
            let path = format!("body/{}", segment(model.body_name(body), body));
            let is_aircraft = model.aircraft().iter().any(|aircraft| aircraft.body == body);
            let checked = if is_aircraft { mass.check_estimate() } else { mass.check() };
            checked.map_err(|problem| SessionError::value(&path, problem.to_string()))?;
        }
    }
    // The builder also knows that a body that moves needs mass.
    let mut copies: Vec<usize> = masses().filter_map(|change| change.copy).collect();
    copies.sort_unstable();
    copies.dedup();
    for copy in copies {
        // Each builds the model again.
        reserve(files, 0)?;
        let mut builder = builder.clone();
        let handles: Vec<_> = builder.bodies().map(|(handle, _)| handle).collect();
        for handle in handles {
            let number = model.body_number(handle);
            let mass = number.and_then(|number| states.copy(copy)?.mass(number));
            if let (Some(body), Some(mass)) = (builder.body_mut(handle), mass) {
                body.mass = mass;
            }
        }
        build(&builder)?;
    }
    Ok(())
}

pub(crate) fn build(builder: &ModelBuilder) -> Result<Model<f64>, SessionError> {
    let problems = builder.problems::<f64>();
    if problems.is_empty() {
        return builder.build().map_err(|error| SessionError::Request(error.to_string()));
    }
    let problems: Vec<String> = problems.iter().map(ToString::to_string).collect();
    Err(SessionError::Request(problems.join("\n")))
}

fn keyframe_name((number, keyframe): (usize, &Keyframe)) -> String {
    if keyframe.name.is_empty() { format!("@{number}") } else { keyframe.name.clone() }
}

fn find_keyframe<'k>(keyframes: &'k [Keyframe], name: &str) -> Result<&'k Keyframe, SessionError> {
    let number = name.strip_prefix('@').and_then(|number| number.parse::<usize>().ok());
    let named = keyframes.iter().find(|keyframe| !name.is_empty() && keyframe.name == name);
    named.or_else(|| keyframes.get(number?)).ok_or_else(|| {
        let names: Vec<_> = keyframes.iter().enumerate().map(keyframe_name).collect();
        let known = match names.len() {
            0 => "the model has none".to_owned(),
            _ => format!("the model has {}", names.join(", ")),
        };
        SessionError::Request(format!("there is no keyframe '{name}': {known}"))
    })
}
