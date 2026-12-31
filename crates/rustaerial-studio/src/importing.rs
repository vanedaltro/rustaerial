//! An import of a CAD file that somebody guides: what was found, what they changed, and the
//! way to a model. It knows nothing about windows.
//!
//! All that is decided is in the [`Settings`], which the command `rustaerial import` reads too,
//! so both make the same model of them. Everything that can take long has a thread of its own,
//! and tells when it is done; [`Importing::update`] then takes it over.

pub mod fields;
mod preview;

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::mpsc::{Receiver, TryRecvError, channel};
use std::thread::Builder;

use rustaerial_cad::{
    Assembly, AxesSettings, CadError, Confidence, JointKind, ModelFiles, PartSettings, Plan, Role,
    Settings, Source, Suggestion, Unit, UnitChoice, UnitSource, Watch, draft, joint_at,
    plan_watched, read, rotor_at, sensor_at, suggest,
};
use rustaerial_math::Vec3;
use rustaerial_render::{Camera, Driver};

use crate::drawing::{Drawing, Picture};
use crate::{Orbit, PIXELS};
use fields::{Content, Field, Key};
use preview::{Look, Preview};

/// The steps of an import. All are open at any time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Page {
    /// Whether the size and the axes are right.
    Size,
    /// What each part is, and what it weighs.
    Parts,
    /// Rotors, joints and sensors.
    Things,
    /// Battery and motors.
    Drive,
    /// Mass, balance, warnings, and writing the model.
    Finish,
}

impl Page {
    /// All of them in their order.
    pub const ALL: [Self; 5] = [Self::Size, Self::Parts, Self::Things, Self::Drive, Self::Finish];

    /// What it is called.
    #[must_use]
    pub fn title(self) -> &'static str {
        match self {
            Self::Size => "Size",
            Self::Parts => "Parts",
            Self::Things => "Rotors",
            Self::Drive => "Drive",
            Self::Finish => "Model",
        }
    }
}

/// Something that is marked at the vehicle, by its place in the settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs, reason = "the names say it")]
pub enum Thing {
    Rotor(usize),
    Joint(usize),
    Sensor(usize),
}

/// What can be put at a part.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs, reason = "the names say it")]
pub enum Kind {
    Rotor,
    Joint,
    Sensor,
}

/// A line about a thing.
#[derive(Clone, Debug, PartialEq)]
pub struct ThingRow {
    /// Which one.
    pub thing: Thing,
    /// What it is called.
    pub name: String,
    /// Whether it gets into the model.
    pub is_confirmed: bool,
    /// How sure the guess is, if it was one.
    pub confidence: Option<Confidence>,
    /// Why it was guessed.
    pub reason: String,
}

/// A line about a part.
#[derive(Clone, Debug, PartialEq)]
pub struct PartRow {
    /// Its name.
    pub name: String,
    /// How many parts are around it.
    pub depth: usize,
    /// What it is, if it is not just a body.
    pub role: &'static str,
    /// Whether that is only a guess.
    pub is_guess: bool,
    /// Its mass without the parts in it, for people.
    pub mass: String,
}

/// What a thread works on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Work {
    Read,
    Guess,
    Draft,
    Make,
    Save,
}

/// What came of it.
enum Done {
    Read(Result<Box<Loaded>, String>),
    Guessed(Vec<Suggestion>),
    Drafted(Box<Result<Plan, CadError>>),
    /// The files, and those that are in the way.
    Made(Result<(ModelFiles, Vec<PathBuf>), CadError>),
    Saved(Result<PathBuf, CadError>),
}

struct Job {
    work: Work,
    watch: Arc<Watch>,
    done: Receiver<Done>,
}

/// A file that was read.
struct Loaded {
    assembly: Arc<Assembly>,
    settings: Settings,
    axes: Option<(AxesSettings, String)>,
    preview: Preview,
    drawing: Drawing,
}

type Tell = Arc<dyn Fn() + Send + Sync>;

/// An import from its file to its model.
pub struct Importing {
    /// The name of the file, for people.
    pub title: String,
    /// The CAD file.
    path: PathBuf,
    settings: Settings,
    /// The settings before the file was read again.
    before: Option<Settings>,
    loaded: Option<Shown>,
    rows: Vec<PartRow>,
    page: Page,
    part: Option<usize>,
    thing: Option<Thing>,
    /// What the model would be, and whether something changed since.
    draft: Option<Result<Plan, CadError>>,
    is_stale: bool,
    /// What was typed that is no value, and why.
    wrong: Option<(Key, String)>,
    /// What went wrong, for people.
    problem: Option<String>,
    folder: PathBuf,
    /// A model that waits until somebody agrees to replace files.
    waiting: Option<(ModelFiles, Vec<PathBuf>)>,
    written: Option<PathBuf>,
    /// Counts how often the fields changed by something else than typing.
    edition: usize,
    job: Option<Job>,
    tell: Tell,
}

/// What is there to see of a file.
struct Shown {
    assembly: Arc<Assembly>,
    /// How the vehicle seems to lie.
    axes: Option<(AxesSettings, String)>,
    preview: Preview,
    drawing: Drawing,
    orbit: Orbit,
}

impl std::fmt::Debug for Importing {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Importing").field("path", &self.path).finish_non_exhaustive()
    }
}

impl Drop for Importing {
    /// A thread that still works ends soon, and nobody waits for it.
    fn drop(&mut self) {
        self.stop();
    }
}

impl Importing {
    /// Begins to read a CAD file, or that of the settings of an earlier import. `tell` is
    /// called whenever there is something new to show.
    ///
    /// # Errors
    ///
    /// If the settings are wrong.
    pub fn open(path: &Path, tell: impl Fn() + Send + Sync + 'static) -> Result<Self, CadError> {
        let Source { path: cad, settings } = Source::open(path)?;
        let stem = cad.file_stem().unwrap_or_default();
        // Beside the settings of an earlier import is its model. Another one gets its own
        // folder.
        let folder = if settings == Settings::default() {
            cad.with_file_name(stem)
        } else {
            path.parent().unwrap_or(Path::new("")).to_owned()
        };
        let mut own = Self {
            title: cad.file_name().unwrap_or(cad.as_os_str()).to_string_lossy().into_owned(),
            path: cad,
            settings,
            before: None,
            loaded: None,
            rows: Vec::new(),
            page: Page::Size,
            part: None,
            thing: None,
            draft: None,
            is_stale: false,
            wrong: None,
            problem: None,
            folder,
            waiting: None,
            written: None,
            edition: 0,
            job: None,
            tell: Arc::new(tell),
        };
        own.read();
        Ok(own)
    }

    /// Lets a thread do something, instead of what the last one does.
    fn begin(&mut self, work: Work, what: impl FnOnce(&Watch) -> Done + Send + 'static) {
        self.stop();
        let (sender, done) = channel();
        let watch = Arc::new(Watch::default());
        let (theirs, tell) = (Arc::clone(&watch), Arc::clone(&self.tell));
        let thread = Builder::new().name("import".into()).spawn(move || {
            // Nobody waits any more after a stop.
            let _ = sender.send(what(&theirs));
            tell();
        });
        match thread {
            Ok(_) => self.job = Some(Job { work, watch, done }),
            Err(error) => self.problem = Some(error.to_string()),
        }
    }

    /// Stops what takes long, and goes back to how it was before.
    pub fn stop(&mut self) {
        let Some(job) = self.job.take() else { return };
        job.watch.cancel();
        match job.work {
            Work::Read => {
                if let Some(before) = self.before.take() {
                    self.settings = before;
                    self.edition += 1;
                }
            }
            Work::Draft => self.is_stale = true,
            Work::Guess | Work::Make | Work::Save => {}
        }
    }

    fn read(&mut self) {
        let (path, settings) = (self.path.clone(), self.settings.clone());
        let tell = Arc::clone(&self.tell);
        let old = self.loaded.as_ref().map(|shown| shown.drawing.focus().1);
        self.begin(Work::Read, move |watch| {
            let load = || -> Result<Box<Loaded>, String> {
                let assembly = read(&path, &settings, watch).map_err(|own| own.to_string())?;
                let preview = Preview::new(&assembly).map_err(|own| own.to_string())?;
                let (model, scene) = (&preview.model, &preview.scene);
                let drawing = Drawing::still(model, scene, Driver::Best, move || tell());
                let drawing = drawing.map_err(|own| own.to_string())?;
                let mut settings = settings;
                if let (Some(old), Some(unit)) = (old, &settings.unit) {
                    let ratio = ratio(drawing.focus().1 / old, unit.length);
                    scale(&mut settings, ratio);
                }
                let found = suggest(&assembly, &settings);
                let axes = add(&mut settings, found);
                let assembly = Arc::new(assembly);
                Ok(Box::new(Loaded { assembly, settings, axes, preview, drawing }))
            };
            Done::Read(load())
        });
    }

    /// Takes over what is ready, and begins what comes next. Returns whether it changed
    /// something.
    pub fn update(&mut self) -> bool {
        let Some(job) = &self.job else { return self.begin_draft() };
        let done = match job.done.try_recv() {
            Ok(done) => done,
            Err(TryRecvError::Empty) => return false,
            Err(TryRecvError::Disconnected) => {
                self.stop();
                self.problem = Some("the import ended unexpectedly; try it again".into());
                return true;
            }
        };
        self.job = None;
        match done {
            Done::Read(Ok(loaded)) => {
                let Loaded { assembly, settings, axes, preview, drawing } = *loaded;
                self.settings = settings;
                self.before = None;
                let (_, radius) = drawing.focus();
                let orbit = Orbit::around(Vec3::ZERO, radius);
                self.loaded = Some(Shown { assembly, axes, preview, drawing, orbit });
                self.edition += 1;
                self.changed();
                self.see_all();
            }
            Done::Read(Err(problem)) => {
                if let Some(before) = self.before.take() {
                    self.settings = before;
                    self.edition += 1;
                }
                self.problem = Some(problem);
            }
            Done::Guessed(found) => {
                let axes = add(&mut self.settings, found);
                if let Some(shown) = &mut self.loaded {
                    shown.axes = axes;
                }
                self.edition += 1;
                self.changed();
            }
            Done::Drafted(plan) => {
                self.draft = Some(*plan);
                self.show();
            }
            Done::Made(Ok((files, there))) if there.is_empty() => self.save(files, false),
            Done::Made(Ok(waiting)) => self.waiting = Some(waiting),
            Done::Saved(Ok(path)) => self.written = Some(path),
            Done::Made(Err(error)) | Done::Saved(Err(error)) => {
                self.problem = Some(error.to_string());
            }
        }
        self.begin_draft();
        true
    }

    /// Something in the settings changed.
    fn changed(&mut self) {
        self.is_stale = true;
        self.waiting = None;
        self.show();
        self.begin_draft();
    }

    fn begin_draft(&mut self) -> bool {
        // While one is made, others wait, so that the last one counts.
        let Some(shown) = self.loaded.as_ref().filter(|_| self.is_stale && self.job.is_none())
        else {
            return false;
        };
        let (assembly, settings) = (Arc::clone(&shown.assembly), self.settings.clone());
        self.begin(Work::Draft, move |_| Done::Drafted(Box::new(draft(&assembly, &settings))));
        self.is_stale = false;
        true
    }

    /// Whether there are parts to look at.
    #[must_use]
    pub fn is_open(&self) -> bool {
        self.loaded.is_some()
    }

    /// What takes long now, for people. Until it ends or is [stopped](Self::stop), changes have
    /// no effect.
    #[must_use]
    pub fn busy(&self) -> Option<String> {
        let job = self.job.as_ref()?;
        Some(match (job.work, job.watch.progress()) {
            (Work::Draft, _) => return None,
            (Work::Read, (_, 0)) => format!("Reading {}", self.title),
            (Work::Read, (done, all)) => format!("Measuring {done} of {all} shapes"),
            (Work::Guess, _) => "Looking for rotors and more".into(),
            (Work::Make, _) => "Making the model".into(),
            (Work::Save, _) => "Writing the model".into(),
        })
    }

    /// What went wrong, for people.
    #[must_use]
    pub fn problem(&self) -> Option<&str> {
        self.problem.as_deref()
    }

    /// Forgets the problem.
    pub fn dismiss(&mut self) {
        self.problem = None;
    }

    /// The model, once it is written.
    pub fn take_written(&mut self) -> Option<PathBuf> {
        self.written.take()
    }

    /// Everything that is decided.
    #[must_use]
    pub fn settings(&self) -> &Settings {
        &self.settings
    }

    /// What the file has, once it is read.
    #[must_use]
    pub fn assembly(&self) -> Option<&Assembly> {
        self.loaded.as_ref().map(|shown| &*shown.assembly)
    }

    /// What the model would be, without shapes for contact, or why there can be none yet.
    /// `None` until it is known. While something new is calculated, it is the last one.
    #[must_use]
    pub fn draft(&self) -> Option<Result<&Plan, &CadError>> {
        self.draft.as_ref().map(Result::as_ref)
    }

    /// Whether [`draft`](Self::draft) is that of the present settings.
    #[must_use]
    pub fn is_ready(&self) -> bool {
        self.loaded.is_some() && !self.is_stale && self.job.is_none()
    }

    /// The step that is shown.
    #[must_use]
    pub fn page(&self) -> Page {
        self.page
    }

    /// Goes to a step.
    pub fn go_to(&mut self, page: Page) {
        self.page = page;
        self.wrong = None;
    }

    /// Goes to the next step.
    pub fn go_on(&mut self) {
        let place = Page::ALL.iter().position(|page| *page == self.page).unwrap_or(0);
        self.go_to(Page::ALL[(place + 1).min(Page::ALL.len() - 1)]);
    }

    /// Changes whenever fields have other contents without somebody typing them.
    #[must_use]
    pub fn edition(&self) -> usize {
        self.edition
    }

    /// The settings that belong to the step and to what is chosen.
    #[must_use]
    pub fn fields(&self) -> Vec<Field> {
        let Some(shown) = &self.loaded else { return Vec::new() };
        match self.page {
            Page::Size => {
                let unit = match (&self.settings.unit, shown.assembly.unit) {
                    (Some(unit), _) => Some(unit.length),
                    (None, UnitSource::Chosen(unit) | UnitSource::Assumed(unit)) => Some(unit),
                    (None, UnitSource::File) => None,
                };
                fields::of_size(&self.settings, unit)
            }
            Page::Parts => {
                let mut all = fields::of_mass(&self.settings);
                if let Some(path) = self.part.and_then(|part| shown.assembly.parts.get(part)) {
                    let known = self.settings.parts.iter().find(|own| own.path == path.path);
                    all.extend(fields::of_part(&known.cloned().unwrap_or_default()));
                }
                all
            }
            Page::Things => {
                self.thing.map_or_else(Vec::new, |own| fields::of_thing(&self.settings, own))
            }
            Page::Drive => fields::of_drive(&self.settings),
            Page::Finish => Vec::new(),
        }
    }

    /// What is wrong with the text that was typed last into a field.
    #[must_use]
    pub fn wrong(&self, key: Key) -> Option<&str> {
        self.wrong.as_ref().filter(|(own, _)| *own == key).map(|(_, why)| why.as_str())
    }

    /// Changes a setting by the text in its field: a name, a number, one of the choices, or
    /// `true` and `false`. A text that is none of them changes nothing and is
    /// [`wrong`](Self::wrong).
    pub fn set(&mut self, key: Key, text: &str) {
        let same = self.fields().into_iter().find(|field| field.key == key);
        let same = same.is_some_and(|field| match field.content {
            Content::Text(own) => own == text.trim(),
            Content::Choice(names, chosen) => {
                // To choose a guess again is to agree with it.
                chosen.is_some_and(|own| names[own] == text)
                    && !matches!(key, Key::Unit | Key::PartRole)
            }
            Content::Flag(own) => own.to_string() == text,
        });
        self.wrong = None;
        if same || self.busy().is_some() {
            return;
        }
        if key == Key::Unit {
            self.set_unit(text);
            return;
        }
        let path = self.part_path().map(str::to_owned);
        match fields::set(&mut self.settings, key, text, self.thing, path.as_deref()) {
            Ok(()) if matches!(key, Key::Up | Key::Front) => {
                self.edition += 1;
                self.guess_again();
                self.see_all();
            }
            Ok(()) => {
                // These change other fields too.
                if matches!(
                    key,
                    Key::Toward | Key::Axis(_) | Key::PartHull | Key::PartWall | Key::JointKind
                ) || matches!(key, Key::From | Key::To)
                {
                    self.edition += 1;
                }
                self.changed();
            }
            Err(why) => self.wrong = Some((key, why)),
        }
    }

    fn set_unit(&mut self, text: &str) {
        let Some(length) = fields::unit(text) else { return };
        let before = self.settings.clone();
        self.settings.unit = Some(UnitChoice { length, confirmed: true, reason: String::new() });
        let unit = self.loaded.as_ref().map(|shown| shown.assembly.unit);
        if let Some(UnitSource::Chosen(own) | UnitSource::Assumed(own)) = unit
            && own == length
        {
            self.changed();
            return;
        }
        self.read();
        self.before = Some(before);
    }

    /// Looks again for what nobody agreed with, because the axes are others.
    fn guess_again(&mut self) {
        // Who agreed with one of them has looked at all.
        if self.settings.rotors.iter().all(|own| !own.confirmed) {
            self.settings.rotors.clear();
        }
        if self.settings.sensors.iter().all(|own| !own.confirmed) {
            self.settings.sensors.clear();
        }
        self.thing = None;
        self.changed();
        let Some(shown) = &self.loaded else { return };
        let (assembly, settings) = (Arc::clone(&shown.assembly), self.settings.clone());
        self.begin(Work::Guess, move |_| Done::Guessed(suggest(&assembly, &settings)));
    }

    /// The unit that was guessed, with its reason, if somebody has to agree.
    #[must_use]
    pub fn unit_guess(&self) -> Option<&UnitChoice> {
        self.settings.unit.as_ref().filter(|unit| !unit.confirmed)
    }

    /// How the vehicle seems to lie, with the reason, if that is not how it is shown.
    #[must_use]
    pub fn axes_guess(&self) -> Option<(&AxesSettings, &str)> {
        let (axes, reason) = self.loaded.as_ref()?.axes.as_ref()?;
        (self.settings.axes != Some(*axes)).then_some((axes, reason))
    }

    /// Agrees with [`axes_guess`](Self::axes_guess).
    pub fn accept_axes(&mut self) {
        if self.busy().is_some() {
            return;
        }
        if let Some((axes, _)) = self.axes_guess() {
            // The guesses for the rotors fit it already.
            self.settings.axes = Some(*axes);
            self.edition += 1;
            self.changed();
            self.see_all();
        }
    }

    /// Agrees with all guesses about parts, or about rotors, joints and sensors.
    pub fn accept(&mut self, page: Page) {
        if self.busy().is_some() {
            return;
        }
        match page {
            Page::Parts => {
                self.settings.parts.iter_mut().for_each(|own| own.confirmed = true);
            }
            Page::Things => {
                let Settings { rotors, joints, sensors, .. } = &mut self.settings;
                let rotors = rotors.iter_mut().map(|own| &mut own.confirmed);
                let joints = joints.iter_mut().map(|own| &mut own.confirmed);
                let sensors = sensors.iter_mut().map(|own| &mut own.confirmed);
                for own in rotors.chain(joints).chain(sensors) {
                    *own = true;
                }
            }
            Page::Size | Page::Drive | Page::Finish => return,
        }
        self.changed();
    }

    /// The size of everything along the axes of the vehicle, in m.
    #[must_use]
    pub fn size(&self) -> Option<[f64; 3]> {
        let shown = self.loaded.as_ref()?;
        let pose = preview::pose(&self.settings);
        let parts = shown.assembly.parts.iter().enumerate();
        let boxes = parts.filter_map(|(index, part)| {
            let surface = shown.assembly.shape_of(index)?.surface.as_ref()?;
            Some(surface.bounds(&(pose * part.frame)))
        });
        let [low, high] = boxes.reduce(|[a, b], [c, d]| {
            let [low, high] = [[a, c], [b, d]].map(|pair| pair.map(Vec3::to_array));
            [
                Vec3::from_array(std::array::from_fn(|k| low[0][k].min(low[1][k]))),
                Vec3::from_array(std::array::from_fn(|k| high[0][k].max(high[1][k]))),
            ]
        })?;
        Some((high - low).to_array())
    }

    /// All parts, in the order of [`Assembly::parts`].
    #[must_use]
    pub fn parts(&self) -> &[PartRow] {
        &self.rows
    }

    fn part_rows(&self, assembly: &Assembly) -> Vec<PartRow> {
        let known: HashMap<&str, &PartSettings> =
            self.settings.parts.iter().map(|own| (&*own.path, own)).collect();
        let masses = match &self.draft {
            Some(Ok(plan)) => &plan.part_masses[..],
            _ => &[],
        };
        let mut depths: Vec<usize> = Vec::new();
        let parts = assembly.parts.iter().enumerate().map(|(index, part)| {
            let depth = part.parent.map_or(0, |parent| depths[parent] + 1);
            depths.push(depth);
            let own = known.get(&*part.path);
            let role = match own.and_then(|own| own.role) {
                None | Some(Role::Body) => "",
                Some(Role::Propeller) => "propeller",
                Some(Role::Motor) => "motor",
                Some(Role::Battery) => "battery",
                Some(Role::Ignore) => "left out",
            };
            let shape = assembly.shape_of(index);
            let mass = match masses.get(index) {
                Some(mass) if *mass > 0.0 => format!("{} g", rounded(mass * 1e3, 4)),
                _ if shape.is_some_and(|shape| shape.volume.is_none()) => "no volume".into(),
                _ => String::new(),
            };
            let is_guess = own.is_some_and(|own| !own.confirmed);
            PartRow { name: part.name.clone(), depth, role, is_guess, mass }
        });
        parts.collect()
    }

    /// All rotors, joints and sensors.
    #[must_use]
    pub fn things(&self) -> Vec<ThingRow> {
        let mut rows = Vec::new();
        let mut add = |thing, name: &str, is_confirmed, confidence, reason: &str| {
            let (name, reason) = (name.to_owned(), reason.to_owned());
            rows.push(ThingRow { thing, name, is_confirmed, confidence, reason });
        };
        let Settings { rotors, joints, sensors, .. } = &self.settings;
        for (index, own) in rotors.iter().enumerate() {
            add(Thing::Rotor(index), &own.name, own.confirmed, own.confidence, &own.reason);
        }
        for (index, own) in joints.iter().enumerate() {
            add(Thing::Joint(index), &own.name, own.confirmed, own.confidence, &own.reason);
        }
        for (index, own) in sensors.iter().enumerate() {
            add(Thing::Sensor(index), &own.name, own.confirmed, own.confidence, &own.reason);
        }
        rows
    }

    /// The part that is chosen.
    #[must_use]
    pub fn chosen_part(&self) -> Option<usize> {
        self.part
    }

    /// The rotor, joint or sensor that is chosen.
    #[must_use]
    pub fn chosen_thing(&self) -> Option<Thing> {
        self.thing
    }

    fn part_path(&self) -> Option<&str> {
        let part = self.assembly()?.parts.get(self.part?)?;
        Some(&part.path)
    }

    /// Chooses a part, or none.
    pub fn choose_part(&mut self, part: Option<usize>) {
        self.part = part;
        self.edition += 1;
        self.wrong = None;
        self.show();
    }

    /// Chooses a rotor, joint or sensor, or none.
    pub fn choose_thing(&mut self, thing: Option<Thing>) {
        self.thing = thing;
        self.edition += 1;
        self.wrong = None;
        self.show();
    }

    /// Chooses what is at a place of the picture. While rotors are marked, that is the one at
    /// this part, if there is one.
    pub fn choose_at(&mut self, camera: &Camera, size: [u32; 2], at: [f64; 2]) {
        let Some(Shown { assembly, preview, .. }) = &self.loaded else { return };
        let part = preview.pick(assembly, &preview::pose(&self.settings), camera, size, at);
        let is_at = |path: Option<&String>| {
            let own = path.and_then(|path| assembly.find(path));
            own.zip(part).is_some_and(|(own, part)| assembly.is_within(part, own))
        };
        let rotor = self.settings.rotors.iter().position(|own| is_at(own.part.as_ref()));
        if self.page == Page::Things {
            self.thing = rotor.map(Thing::Rotor);
        }
        self.choose_part(part);
    }

    /// Lets a rotor, joint or sensor get into the model, or not.
    pub fn confirm(&mut self, thing: Thing, is_confirmed: bool) {
        if self.busy().is_some() {
            return;
        }
        let Settings { rotors, joints, sensors, .. } = &mut self.settings;
        let own = match thing {
            Thing::Rotor(index) => rotors.get_mut(index).map(|own| &mut own.confirmed),
            Thing::Joint(index) => joints.get_mut(index).map(|own| &mut own.confirmed),
            Thing::Sensor(index) => sensors.get_mut(index).map(|own| &mut own.confirmed),
        };
        if let Some(own) = own {
            *own = is_confirmed;
            self.changed();
        }
    }

    /// Puts something at the chosen part, where its shape suggests, and chooses it.
    pub fn add(&mut self, kind: Kind) {
        if self.busy().is_some() {
            return;
        }
        let (Some(shown), Some(part)) = (&self.loaded, self.part) else { return };
        let (assembly, settings) = (&*shown.assembly, &mut self.settings);
        let thing = match kind {
            Kind::Rotor => rotor_at(assembly, part, settings).map(|own| {
                settings.rotors.push(own);
                Thing::Rotor(settings.rotors.len() - 1)
            }),
            Kind::Joint => joint_at(assembly, part, settings).map(|own| {
                settings.joints.push(own);
                Thing::Joint(settings.joints.len() - 1)
            }),
            Kind::Sensor => sensor_at(assembly, part, settings).map(|own| {
                settings.sensors.push(own);
                Thing::Sensor(settings.sensors.len() - 1)
            }),
        };
        if thing.is_none() {
            self.problem = Some("this part has no shape, so nothing can be put at it".into());
            return;
        }
        self.choose_thing(thing);
        self.changed();
    }

    /// Takes the chosen rotor, joint or sensor away.
    pub fn remove(&mut self) {
        if self.busy().is_some() {
            return;
        }
        let Settings { rotors, joints, sensors, .. } = &mut self.settings;
        match self.thing {
            Some(Thing::Rotor(index)) if index < rotors.len() => _ = rotors.remove(index),
            Some(Thing::Joint(index)) if index < joints.len() => _ = joints.remove(index),
            Some(Thing::Sensor(index)) if index < sensors.len() => _ = sensors.remove(index),
            _ => return,
        }
        self.choose_thing(None);
        self.changed();
    }

    /// Turns the axis of the chosen rotor, joint or sensor around.
    pub fn reverse(&mut self) {
        let Some(thing) = self.thing else { return };
        let axis = match thing {
            Thing::Rotor(index) => self.settings.rotors.get(index).map(|own| own.axis),
            Thing::Joint(index) => self.settings.joints.get(index).map(|own| own.axis),
            Thing::Sensor(index) => self.settings.sensors.get(index).and_then(|own| own.axis),
        };
        for (index, side) in axis.into_iter().flatten().enumerate() {
            self.set(Key::Axis(index), &(0.0 - side).to_string());
        }
    }

    /// The folder in which the model will be.
    #[must_use]
    pub fn folder(&self) -> &Path {
        &self.folder
    }

    /// Takes another folder for the model. One that is being made is made again, because its
    /// settings say where the drawing is as seen from its folder.
    pub fn set_folder(&mut self, folder: PathBuf) {
        self.folder = folder;
        self.waiting = None;
        if self.job.as_ref().is_some_and(|job| job.work == Work::Make) {
            self.stop();
            self.write();
        }
    }

    /// Makes the model and writes it into the folder. If files are in the way,
    /// [`in_the_way`](Self::in_the_way) has them, and nothing is written yet.
    pub fn write(&mut self) {
        let Some(shown) = self.loaded.as_ref().filter(|_| self.busy().is_none()) else { return };
        self.problem = None;
        self.waiting = None;
        let (assembly, settings) = (Arc::clone(&shown.assembly), self.settings.clone());
        let (cad, folder) = (self.path.clone(), self.folder.clone());
        self.begin(Work::Make, move |watch| {
            let made = plan_watched(&assembly, &settings, watch).and_then(|plan| {
                let files = plan.files()?.with_settings(&settings, &cad, &folder)?;
                let there = files.existing(&folder);
                Ok((files, there))
            });
            Done::Made(made)
        });
    }

    /// The files that a new model would replace, if somebody has to agree to that.
    #[must_use]
    pub fn in_the_way(&self) -> Option<&[PathBuf]> {
        self.waiting.as_ref().map(|(_, there)| &there[..])
    }

    /// Writes the model in place of the files that are [in the way](Self::in_the_way), or
    /// leaves them.
    pub fn replace(&mut self, is_agreed: bool) {
        if let Some((files, _)) = self.waiting.take()
            && is_agreed
        {
            self.save(files, true);
        }
    }

    fn save(&mut self, files: ModelFiles, replace: bool) {
        let folder = self.folder.clone();
        self.begin(Work::Save, move |_| Done::Saved(files.save(folder, replace)));
    }

    /// Where the camera is.
    pub fn orbit_mut(&mut self) -> Option<&mut Orbit> {
        self.loaded.as_mut().map(|shown| &mut shown.orbit)
    }

    /// Sees everything again.
    pub fn see_all(&mut self) {
        let pose = preview::pose(&self.settings);
        if let Some(shown) = &mut self.loaded {
            let (center, radius) = shown.drawing.focus();
            shown.orbit = Orbit::around(pose.point_to_parent(center), radius);
            // Without anything around the vehicle, it can be larger than in a simulation.
            shown.orbit.zoom(0.6);
        }
    }

    /// The size of the picture in pixels. Also passes on where the camera is.
    pub fn set_size(&self, size: [u32; 2]) {
        if let Some(shown) = &self.loaded {
            shown.drawing.look(|view| {
                (view.size, view.order, view.orbit) = (size, PIXELS, shown.orbit);
            });
        }
    }

    /// Draws what is marked and chosen, and says it in the list of parts.
    fn show(&mut self) {
        let Some(shown) = &self.loaded else { return };
        self.rows = self.part_rows(&shown.assembly);
        let Shown { assembly, preview, drawing, .. } = shown;
        let still = Look {
            assembly,
            settings: &self.settings,
            plan: self.draft.as_ref().and_then(|draft| draft.as_ref().ok()),
            part: self.part,
            thing: self.thing,
            radius: drawing.focus().1,
        }
        .still(preview);
        drawing.look(|view| view.still = Some(Arc::new(still)));
    }

    /// Takes the newest picture, if there is one that was not taken.
    #[must_use]
    pub fn take_picture(&self) -> Option<Result<Picture, String>> {
        Some(self.loaded.as_ref()?.drawing.take()?.map_err(|error| error.to_string()))
    }
}

/// Puts guesses into the settings, and returns the one for the axes, which they cannot hold.
fn add(settings: &mut Settings, found: Vec<Suggestion>) -> Option<(AxesSettings, String)> {
    let mut axes = None;
    for suggestion in found {
        match suggestion {
            Suggestion::Axes(own, reason) => axes = Some((own, reason)),
            other => _ = settings.add(other),
        }
    }
    axes
}

/// How much larger lengths are now that they are in this unit. Sizes were measured, which gives
/// the ratio with some rounding, but the unit before was one of a few, too.
fn ratio(measured: f64, unit: Unit) -> f64 {
    let mut exact = Unit::ALL.into_iter().map(|before| unit.metres() / before.metres());
    exact.find(|exact| (measured / exact - 1.0).abs() < 1e-4).unwrap_or(measured)
}

/// Changes all lengths in the settings, because those of the file are others now.
fn scale(settings: &mut Settings, ratio: f64) {
    let place = |place: &mut [f64; 3]| place.iter_mut().for_each(|side| *side *= ratio);
    if let Some(axes) = &mut settings.axes {
        place(&mut axes.origin);
    }
    for own in &mut settings.rotors {
        place(&mut own.position);
        own.diameter *= ratio;
    }
    for own in &mut settings.joints {
        place(&mut own.position);
        if own.kind == JointKind::Slide {
            own.range = own.range.map(|range| range.map(|end| end * ratio));
        }
    }
    settings.sensors.iter_mut().for_each(|own| place(&mut own.position));
    for wall in settings.parts.iter_mut().filter_map(|own| own.wall.as_mut()) {
        *wall *= ratio;
    }
}

/// So many notes about a model are shown.
const MOST_NOTES: usize = 50;

/// What to know about a model, for people. Notes about the whole vehicle come first, because a
/// file can have one for each part, and only some of these are shown.
#[must_use]
pub fn notes(plan: &Plan) -> Vec<String> {
    let (whole, parts): (Vec<_>, Vec<_>) = plan.notes.iter().partition(|note| note.part.is_none());
    let mut lines: Vec<String> =
        whole.into_iter().chain(parts).take(MOST_NOTES).map(ToString::to_string).collect();
    let more = plan.notes.len() - lines.len();
    if more > 0 {
        lines.push(format!("{more} more about parts, which `rustaerial import` shows"));
    }
    lines
}

/// A number with so many digits that count.
#[must_use]
pub fn rounded(value: f64, digits: usize) -> f64 {
    let rounded = format!("{value:.*e}", digits.saturating_sub(1)).parse().unwrap_or(value);
    // Without the sign of a zero.
    rounded + 0.0
}

#[cfg(test)]
mod tests;
