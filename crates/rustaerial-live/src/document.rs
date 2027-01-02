//! A model that is open: its run, a recording, and what a person looks at. It knows nothing
//! about windows and terminals.

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::mpsc::channel;
use std::sync::{Arc, Mutex, PoisonError};

use rustaerial_cad::Source;
use rustaerial_math::{Frame, Vec3};
use rustaerial_model::Model;
use rustaerial_model::scene::Scene;
use rustaerial_render::{Camera, Driver, GROUPS, Overlay, PixelOrder};
use rustaerial_session::{
    Analysis, Change, ContactAction, Course, Data, FlyRequest, Flying, LoadRequest, ModelSource,
    Moment, Part, PartKind, Reader, RecordRate, RecordRequest, ReplayRequest, SavedStart, Session,
    SessionError, ValueInfo, When,
};

use crate::marks::{Show, Trails};
use crate::{
    Controls, Drawing, Level, Mark, Marks, Orbit, Picture, Plots, Simulation, Sticks, Timeline,
    pick::pick,
};

/// About how much memory the earlier moments of a run, and those of a recording, may need.
const MEMORY: usize = 256 << 20;
/// So many moments are read for plots at once. More would be noticed as a jerk.
const READ_AT_ONCE: usize = 4000;
/// So often a recording has a row, unless the steps of the model do not allow it.
const ROWS_PER_SECOND: f64 = 100.0;

/// A file that the app can open.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum OpenRequest {
    /// A model.
    Model(PathBuf),
    /// A model, and the file with the start that it takes.
    Start(PathBuf, PathBuf),
    /// A recording, and the model that it was made with, unless that is open already.
    Recording(PathBuf, Option<PathBuf>),
    /// A CAD file, or the settings of an import, to make a model of it.
    Import(PathBuf),
}

impl OpenRequest {
    /// Finds out by their names what files are.
    ///
    /// # Errors
    ///
    /// If there are not one model, one recording, or one of each, or a model and a start. The
    /// message is for people.
    pub fn from_paths(paths: &[PathBuf]) -> Result<Self, String> {
        let is_recording = |path: &&PathBuf| {
            let end = path.extension().and_then(|end| end.to_str()).unwrap_or_default();
            ["csv", "parquet"].iter().any(|known| end.eq_ignore_ascii_case(known))
        };
        let is_start = |path: &PathBuf| path.extension().is_some_and(|end| end == "json");
        match paths {
            [start, model] | [model, start]
                if is_start(start)
                    && !is_start(model)
                    && !is_recording(&model)
                    && !Source::is_for(model) =>
            {
                return Ok(Self::Start(model.clone(), start.clone()));
            }
            _ => {}
        }
        let (recordings, models): (Vec<&PathBuf>, Vec<&PathBuf>) =
            paths.iter().partition(is_recording);
        match (&models[..], &recordings[..]) {
            ([file], []) if Source::is_for(file) => Ok(Self::Import((*file).clone())),
            ([model], []) => Ok(Self::Model((*model).clone())),
            (_, [recording])
                if !models.iter().any(|file| Source::is_for(file)) && models.len() < 2 =>
            {
                let model = models.first().map(|model| (*model).clone());
                Ok(Self::Recording((*recording).clone(), model))
            }
            ([], []) => Err("There is no file to open.".into()),
            _ => Err(
                "Open one model, with a recording or a start if you like, one recording, or one \
                      CAD file."
                    .into(),
            ),
        }
    }
}

/// What the simulation thread said last.
#[derive(Clone, Debug, Default)]
struct News {
    controls: Option<Controls>,
    moment: Option<Arc<Moment>>,
    flying: Option<Flying>,
    is_recording: bool,
    /// Something to tell that is no mistake.
    done: Option<String>,
    /// Whether the autopilot was refused since the last look.
    was_refused: bool,
}

/// A recording that is shown instead of the run.
#[derive(Debug)]
struct Shown {
    name: String,
    timeline: Timeline,
    is_playing: bool,
    speed: f64,
}

/// What the file of a model said when it was read. Two are equal if the same model came of
/// both.
#[derive(Clone, Debug, PartialEq)]
pub struct Origin {
    model: Arc<Model<f64>>,
    scene: Arc<Scene>,
}

impl Origin {
    fn of(session: &Session) -> Self {
        Self { model: Arc::clone(session.model()), scene: Arc::new(session.scene().clone()) }
    }
}

/// A recording that was read.
#[derive(Debug)]
pub struct Recording {
    /// The model as its file is now.
    origin: Origin,
    name: String,
    timeline: Timeline,
    warnings: Vec<String>,
}

impl Recording {
    /// Reads a recording, with the file of the model that it was made with. It takes as long
    /// as it takes, so call it from a thread that may wait.
    ///
    /// # Errors
    ///
    /// When it is no recording of this model.
    pub fn read(model: &Path, recording: &Path) -> Result<Self, SessionError> {
        let session = Session::load(&LoadRequest::file(model))?;
        let request =
            ReplayRequest { path: recording.into(), format: None, copy: None, memory: MEMORY };
        let replay = session.read_recording(&request)?;
        let now = replay.history.last();
        let now = now.ok_or_else(|| SessionError::Request("the recording is empty".into()))?;
        let mut timeline = Timeline::new(replay.history, now);
        timeline.look_at_share(0.0);
        let origin = Origin::of(&session);
        Ok(Self { origin, name: title(recording), timeline, warnings: replay.warnings })
    }

    /// The model that it was read with. A [`Document`] only shows recordings of its own, see
    /// [`Document::origin`].
    #[must_use]
    pub fn origin(&self) -> &Origin {
        &self.origin
    }
}

/// A row in the list of values.
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    /// What it is.
    pub info: ValueInfo,
    /// How it is at the moment that is shown, for people.
    pub text: String,
    /// Whether it can be changed now.
    pub can_change: bool,
}

/// An open model.
pub struct Document {
    /// The name of its file, or something else for people.
    pub title: String,
    /// The file.
    path: Option<PathBuf>,
    /// What people should know about the file.
    warnings: Vec<String>,
    /// The curves.
    pub plots: Plots,
    /// What is shown on top of the 3D view.
    pub marks: Marks,
    trails: Trails,
    /// Whether the curves do not have all moments yet.
    is_reading: bool,
    parts: Vec<Part>,
    values: Vec<ValueInfo>,
    /// The place of each value among them, by its path.
    places: HashMap<String, usize>,
    origin: Origin,
    chosen: Option<usize>,
    run: Timeline,
    shown: Option<Shown>,
    reader: Reader,
    plot_reader: Reader,
    orbit: Orbit,
    level: Option<Level>,
    course: Option<Course>,
    can_hover: bool,
    problem: Option<String>,
    news: Arc<Mutex<News>>,
    seen: News,
    // The simulation has to end first: it may still write a recording.
    simulation: Simulation,
    drawing: Drawing,
}

impl std::fmt::Debug for Document {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Document").field("title", &self.title).finish_non_exhaustive()
    }
}

impl Document {
    /// Loads a model. It takes as long as it takes, so call it from a thread that may wait.
    /// `tell` is called whenever there is something new to show.
    ///
    /// # Errors
    ///
    /// When the file is wrong, as the loader explains it, or the model cannot be drawn.
    pub fn open(
        path: &Path,
        tell: impl Fn() + Clone + Send + 'static,
    ) -> Result<Self, SessionError> {
        Self::load(&LoadRequest::file(path), tell)
    }

    /// The same at a start that a file has, such as one that a trim has found.
    ///
    /// # Errors
    ///
    /// As [`open`](Self::open), and when the start cannot be read or does not fit the model.
    pub fn open_at(
        path: &Path,
        start: &Path,
        tell: impl Fn() + Clone + Send + 'static,
    ) -> Result<Self, SessionError> {
        let mut request = LoadRequest::file(path);
        SavedStart::read(start, &Analysis::default())?.put_into(&mut request)?;
        Self::load(&request, tell)
    }

    /// The same with changes, another start and so on.
    ///
    /// # Errors
    ///
    /// As [`open`](Self::open), and when something does not fit the model.
    pub fn load(
        request: &LoadRequest,
        tell: impl Fn() + Clone + Send + 'static,
    ) -> Result<Self, SessionError> {
        let session = Session::load(request)?;
        let path = match &request.model {
            ModelSource::File(path) => Some(path.clone()),
            ModelSource::Text { .. } => None,
        };
        let title = path.as_deref().map_or(String::new(), title);
        let mut document = Self::new(session, title, tell)?;
        document.path = path;
        Ok(document)
    }

    /// Shows a session, which waits at its present moment.
    ///
    /// # Errors
    ///
    /// When it cannot be drawn, or the system gives no threads.
    pub fn new(
        mut session: Session,
        title: String,
        tell: impl Fn() + Clone + Send + 'static,
    ) -> Result<Self, SessionError> {
        let drawing = Drawing::start(&session, Driver::Best, tell.clone())?;
        let history = session.keep_history(MEMORY);
        let moment = Arc::new(session.moment());
        let mut warnings: Vec<String> =
            session.warnings().iter().map(ToString::to_string).collect();
        warnings.extend(drawing.left_out().iter().cloned());
        let (center, radius) = drawing.focus();
        let values: Vec<ValueInfo> = session.values().cloned().collect();
        let places = values.iter().enumerate();
        let places = places.map(|(place, info)| (info.path.clone(), place)).collect();
        let parts = session.outline();
        let origin = Origin::of(&session);
        let can_hover = session.can_hover();

        let news = Arc::<Mutex<News>>::default();
        let theirs = Arc::clone(&news);
        let show = drawing.publisher();
        let mut was_running = false;
        let simulation = Simulation::start(session, move |session, controls| {
            let moment = Arc::new(session.moment());
            show(Arc::clone(&moment));
            let flying = session.flying();
            let mut news = theirs.lock().unwrap_or_else(PoisonError::into_inner);
            news.controls = Some(controls.clone());
            news.moment = Some(moment);
            news.flying = flying;
            news.is_recording = session.is_recording();
            drop(news);
            // While it runs, the program looks again by itself, or new pictures tell it. After
            // an order there may be none.
            if !controls.is_running || !was_running {
                tell();
            }
            was_running = controls.is_running;
        });
        let simulation = simulation.map_err(|error| SessionError::Engine(error.to_string()))?;
        Ok(Self {
            title,
            path: None,
            warnings,
            plots: Plots::default(),
            marks: Marks::default(),
            trails: Trails::default(),
            is_reading: false,
            parts,
            values,
            places,
            origin,
            chosen: None,
            reader: Reader::new(&moment)?,
            plot_reader: Reader::new(&moment)?,
            run: Timeline::new(history, moment),
            shown: None,
            orbit: Orbit::around(center, radius),
            level: None,
            course: None,
            can_hover,
            problem: None,
            news,
            seen: News::default(),
            simulation,
            drawing,
        })
    }

    /// The file of the model, if it has one.
    #[must_use]
    pub fn path(&self) -> Option<&Path> {
        self.path.as_deref()
    }

    /// The model as it was when it was opened, whatever was changed since.
    #[must_use]
    pub fn origin(&self) -> &Origin {
        &self.origin
    }

    /// Shows a recording of this model instead of its run, which pauses. One that was read with
    /// another model, for example because its file was edited since, would move the wrong
    /// shapes, so it is refused as a [`problem`](Self::problem).
    pub fn show_recording(&mut self, recording: Recording) {
        self.stop_flying();
        self.dismiss();
        if recording.origin != self.origin {
            let name = recording.name;
            let problem = format!("{name}: the file of the model has changed. Open both again.");
            self.problem = Some(problem);
            return;
        }
        self.simulation.ask(|_, controls| controls.is_running = false);
        self.warnings.extend(recording.warnings);
        let (name, timeline) = (recording.name, recording.timeline);
        self.shown = Some(Shown { name, timeline, is_playing: false, speed: 1.0 });
        self.read_again();
    }

    /// Goes back from a recording to the run.
    pub fn close_recording(&mut self) {
        self.shown = None;
        self.read_again();
    }

    /// The run and a recording have different moments.
    fn read_again(&mut self) {
        self.plots.read_again();
        self.trails.read_again();
    }

    /// The name of the recording that is shown.
    #[must_use]
    pub fn recording_name(&self) -> Option<&str> {
        self.shown.as_ref().map(|shown| shown.name.as_str())
    }

    /// Takes over what happened since the last picture, `time` seconds ago.
    pub fn update(&mut self, time: f64) {
        {
            let mut news = self.news.lock().unwrap_or_else(PoisonError::into_inner);
            let done = news.done.take().or(self.seen.done.take());
            self.seen = News { done, ..news.clone() };
            if std::mem::take(&mut news.was_refused) {
                (self.level, self.course) = (None, None);
            }
        }
        self.run.update(self.seen.moment.clone());
        if let Some(shown) = &mut self.shown
            && shown.is_playing
        {
            let at = shown.timeline.shown().time() + time * shown.speed;
            // The nearest moment can be the one before, so the time is kept, not the moment.
            shown
                .timeline
                .look_at(at.max(shown.timeline.earlier().unwrap_or(0.0) + time * shown.speed));
            shown.is_playing = !shown.timeline.is_live();
        }
        let timeline = self.shown.as_ref().map_or(&self.run, |shown| &shown.timeline);
        self.is_reading = !self.plots.update(timeline, &mut self.plot_reader, READ_AT_ONCE);
        self.look();
    }

    /// Whether the curves are not complete yet, because a long run is read in parts. Each
    /// [`update`](Self::update) reads the next one.
    #[must_use]
    pub fn is_reading(&self) -> bool {
        self.is_reading
    }

    /// What is shown on top now: what is wanted, except for what a recording does not have.
    #[must_use]
    pub fn shown_marks(&self) -> Marks {
        if self.shown.is_some() { self.marks.of_recording() } else { self.marks }
    }

    /// What the lengths in the picture mean, for people.
    #[must_use]
    pub fn legend(&self) -> Vec<String> {
        self.drawing.scales().map_or_else(Vec::new, |scales| scales.legend(self.shown_marks()))
    }

    /// Tells the drawing thread what to show.
    fn look(&mut self) {
        let marks = self.shown_marks();
        let timeline = self.shown.as_ref().map_or(&self.run, |shown| &shown.timeline);
        let moment =
            (self.shown.is_some() || !timeline.is_live()).then(|| Arc::clone(timeline.shown()));
        let trail = if marks.has(Mark::Trails) {
            self.trails.until_shown(timeline, &mut self.plot_reader, READ_AT_ONCE)
        } else {
            Arc::default()
        };
        let chosen = self.chosen.map(|part| self.parts[part].body).filter(|body| *body > 0);
        let orbit = self.orbit;
        self.drawing.look(|view| {
            (view.orbit, view.moment, view.marks, view.chosen) = (orbit, moment, marks, chosen);
            view.trail = trail;
        });
    }

    /// The moments of the run, or of the recording.
    #[must_use]
    pub fn timeline(&self) -> &Timeline {
        self.shown.as_ref().map_or(&self.run, |shown| &shown.timeline)
    }

    /// The same, to look at another moment. The recording stops for it.
    pub fn timeline_mut(&mut self) -> &mut Timeline {
        match &mut self.shown {
            Some(shown) => {
                shown.is_playing = false;
                &mut shown.timeline
            }
            None => &mut self.run,
        }
    }

    /// The moment that is nearest to a time, which need not be shown.
    #[must_use]
    pub fn moment_at(&self, time: f64) -> Arc<Moment> {
        Arc::clone(self.timeline().at(time))
    }

    /// Adds something that people should know, before all else.
    pub fn warn(&mut self, text: String) {
        self.warnings.insert(0, text);
    }

    /// Says that something went wrong around this model, until it is dismissed.
    pub fn complain(&mut self, problem: String) {
        self.problem = Some(problem);
    }

    /// Nobody needs to read them again.
    pub fn forget_warnings(&mut self) {
        self.warnings.clear();
    }

    /// What people should know about the files.
    #[must_use]
    pub fn warnings(&self) -> &[String] {
        &self.warnings
    }

    /// What went wrong last, or why the run stopped.
    #[must_use]
    pub fn problem(&self) -> Option<&str> {
        let theirs = self.seen.controls.as_ref().and_then(|controls| controls.problem.as_deref());
        self.problem.as_deref().or(theirs)
    }

    /// The problem, if it is that the simulation failed. It stands still until a reset.
    #[must_use]
    pub fn failure(&self) -> Option<&str> {
        let controls = self.seen.controls.as_ref()?;
        controls.has_failed.then(|| controls.problem.as_deref().unwrap_or("The simulation failed."))
    }

    /// Something that is done, such as a recording that was written.
    #[must_use]
    pub fn done(&self) -> Option<&str> {
        self.seen.done.as_deref()
    }

    /// Forgets what went wrong, and what is done.
    pub fn dismiss(&mut self) {
        self.problem = None;
        self.seen.done = None;
        self.news.lock().unwrap_or_else(PoisonError::into_inner).done = None;
        self.control(|controls| controls.problem = None);
    }

    /// Changes how the run goes on. It is seen at once, also before the simulation hears of it.
    fn control(&mut self, change: impl Fn(&mut Controls) + Send + 'static) {
        change(self.seen.controls.get_or_insert_with(Controls::default));
        let mut news = self.news.lock().unwrap_or_else(PoisonError::into_inner);
        change(news.controls.get_or_insert_with(Controls::default));
        drop(news);
        self.simulation.ask(move |_, controls| change(controls));
    }

    /// Whether time goes on.
    #[must_use]
    pub fn is_running(&self) -> bool {
        match &self.shown {
            Some(shown) => shown.is_playing,
            None => self.seen.controls.as_ref().is_some_and(|controls| controls.is_running),
        }
    }

    /// Whether the machine cannot keep up with the speed.
    #[must_use]
    pub fn is_late(&self) -> bool {
        self.shown.is_none()
            && self
                .seen
                .controls
                .as_ref()
                .is_some_and(|controls| controls.is_running && controls.is_late)
    }

    /// Runs, or pauses. A run goes on from the present, a recording from the moment that is
    /// shown, and from its start if that is the end.
    pub fn run_or_pause(&mut self) {
        let is_running = !self.is_running();
        if let Some(shown) = &mut self.shown {
            if is_running && shown.timeline.is_live() {
                shown.timeline.look_at_share(0.0);
            }
            shown.is_playing = is_running;
            return;
        }
        if is_running {
            self.run.go_live();
        }
        self.dismiss();
        self.control(move |controls| controls.is_running = is_running);
    }

    /// Makes one step and pauses. In a recording, it goes to the next moment.
    pub fn step(&mut self) {
        self.steps(1);
    }

    /// The same with many. As they are made at once, whoever wants more than some thousand
    /// waits for them.
    pub fn steps(&mut self, count: u32) {
        if self.shown.is_some() || !self.run.is_live() {
            self.timeline_mut().go(isize::try_from(count).unwrap_or(isize::MAX));
            return;
        }
        self.simulation.ask(move |session, controls| {
            controls.is_running = false;
            controls.note_run(session.step(count.into()));
        });
    }

    /// Goes back to the start.
    pub fn reset(&mut self) {
        if self.shown.is_some() {
            self.timeline_mut().look_at_share(0.0);
            return;
        }
        self.dismiss();
        self.run.go_live();
        self.simulation.ask(|session, controls| {
            controls.is_running = false;
            controls.note(session.reset());
            controls.has_failed = false;
        });
    }

    /// How many simulated seconds pass in each real one.
    #[must_use]
    pub fn speed(&self) -> f64 {
        match &self.shown {
            Some(shown) => shown.speed,
            None => self.seen.controls.as_ref().map_or(1.0, |controls| controls.speed),
        }
    }

    /// Changes that.
    pub fn set_speed(&mut self, speed: f64) {
        if let Some(shown) = &mut self.shown {
            shown.speed = speed;
        } else {
            self.control(move |controls| controls.speed = speed);
        }
    }

    /// The bodies, joints, rotors and so on, each after the one above it.
    #[must_use]
    pub fn parts(&self) -> &[Part] {
        &self.parts
    }

    /// The part that is chosen, by its place among them.
    #[must_use]
    pub fn chosen(&self) -> Option<usize> {
        self.chosen
    }

    /// Chooses a part, or none.
    pub fn choose(&mut self, part: Option<usize>) {
        self.chosen = part.filter(|part| *part < self.parts.len());
    }

    /// Finds what is at a place of a picture of this moment, and chooses it. The world counts
    /// as nothing.
    pub fn choose_at(&mut self, moment: &Moment, camera: &Camera, size: [u32; 2], at: [f64; 2]) {
        let bodies: Vec<Frame<f64>> = (0..moment.model().bodies().len())
            .map_while(|body| self.reader.body(moment, body))
            .collect();
        // The renderer shows the groups that MuJoCo shows, too.
        let groups: [bool; GROUPS] = std::array::from_fn(|group| group < 3);
        let body = pick(&self.origin.scene, &bodies, groups, camera, at, size);
        // Bodies are the first parts.
        self.choose(body.filter(|body| *body > 0));
    }

    /// Where the camera is.
    #[must_use]
    pub fn orbit(&self) -> &Orbit {
        &self.orbit
    }

    /// Moves the camera.
    pub fn orbit_mut(&mut self) -> &mut Orbit {
        &mut self.orbit
    }

    /// Sees everything again.
    pub fn see_all(&mut self) {
        let (center, radius) = self.drawing.focus();
        self.orbit = Orbit::around(center, radius);
    }

    /// Where a body is at the moment that is shown, and how it is turned.
    pub fn pose(&mut self, body: usize) -> Option<Frame<f64>> {
        let moment = Arc::clone(self.timeline().shown());
        self.reader.body(&moment, body)
    }

    fn position(&mut self, body: usize) -> Option<Vec3<f64>> {
        self.pose(body).map(|pose| pose.position)
    }

    /// Moves the camera with a body from now on, or not any more.
    pub fn follow(&mut self, body: Option<usize>) {
        let followed = self.orbit.follows.and_then(|body| self.position(body));
        let next = body.and_then(|body| Some((body, self.position(body)?)));
        self.orbit.follow(followed, next);
    }

    /// Looks at the chosen body and follows it. If it is followed already, it lets it go.
    pub fn follow_chosen(&mut self) {
        let body = self.chosen.map(|part| self.parts[part].body).filter(|body| *body > 0);
        match body {
            Some(body) if self.orbit.follows != Some(body) => {
                self.follow(Some(body));
                self.orbit.target = Vec3::ZERO;
            }
            _ => self.follow(None),
        }
    }

    /// The shapes of the model, for whoever draws them without the renderer.
    #[must_use]
    pub fn scene(&self) -> &Arc<Scene> {
        &self.origin.scene
    }

    /// Fills in what is on top of the 3D view at the moment that is shown, as in the pictures.
    ///
    /// # Errors
    ///
    /// When it cannot be calculated.
    pub fn fill_overlay(&mut self, overlay: &mut Overlay) -> Result<(), SessionError> {
        overlay.clear();
        let marks = self.shown_marks();
        let Some(scales) = self.drawing.scales() else { return Ok(()) };
        let timeline = self.shown.as_ref().map_or(&self.run, |shown| &shown.timeline);
        let trail = if marks.has(Mark::Trails) {
            self.trails.until_shown(timeline, &mut self.plot_reader, READ_AT_ONCE)
        } else {
            Arc::default()
        };
        let chosen = self.chosen.map(|part| self.parts[part].body).filter(|body| *body > 0);
        let show = Show { marks, chosen, trail: &trail };
        show.fill(overlay, scales, &mut self.reader, timeline.shown())
    }

    /// Changes how large the picture is, in pixels. Nothing is drawn while one of them is zero,
    /// as at the start.
    pub fn set_size(&self, size: [u32; 2]) {
        self.drawing.look(|view| view.size = size);
    }

    /// Changes how the pixels of the picture have their colours.
    pub fn set_order(&self, order: PixelOrder) {
        self.drawing.look(|view| view.order = order);
    }

    /// Takes the newest picture, if there is one that was not taken.
    #[must_use]
    pub fn take_picture(&self) -> Option<Result<Picture, String>> {
        Some(self.drawing.take()?.map_err(|error| error.to_string()))
    }

    /// The values that belong to the chosen part and contain all words of a text in their
    /// path or description. Without a chosen part, all of them count.
    #[must_use]
    pub fn search(&self, text: &str) -> Vec<usize> {
        let words: Vec<String> = text.split_whitespace().map(str::to_lowercase).collect();
        let part = self.chosen.map(|part| format!("{}/", self.parts[part].path));
        let is_meant = |info: &ValueInfo| {
            // Who searches wants to find it wherever it is.
            if words.is_empty() {
                return part.as_ref().is_none_or(|part| info.path.starts_with(part));
            }
            let path = info.path.to_lowercase();
            let description = info.description.to_lowercase();
            words.iter().all(|word| path.contains(word) || description.contains(word))
        };
        // Of a recording, only what it has.
        let recorded: Option<HashSet<&str>> = self
            .shown
            .as_ref()
            .map(|shown| shown.timeline.shown().values().map(|info| info.path.as_str()).collect());
        let is_there = |info: &ValueInfo| {
            recorded.as_ref().is_none_or(|recorded| recorded.contains(info.path.as_str()))
        };
        let values = self.values.iter().enumerate();
        let found = values.filter(|(_, info)| is_there(info) && is_meant(info));
        found.map(|(value, _)| value).collect()
    }

    /// The number of the value with this path, for the functions that take one.
    #[must_use]
    pub fn find(&self, path: &str) -> Option<usize> {
        self.places.get(path).copied()
    }

    /// What a value is.
    #[must_use]
    pub fn info(&self, value: usize) -> Option<&ValueInfo> {
        self.values.get(value)
    }

    /// A value as the list shows it.
    pub fn row(&mut self, value: usize) -> Option<Row> {
        let info = self.values.get(value)?.clone();
        let moment = Arc::clone(self.timeline().shown());
        let text = match self.reader.read(&moment, &info.path) {
            Ok(data) => text(&data),
            Err(_) => "not recorded".into(),
        };
        let can_change = self.shown.is_none()
            && match info.change {
                When::Always => true,
                When::AtStart => self.run.end() == 0.0,
                When::Never => false,
            };
        Some(Row { info, text, can_change })
    }

    /// All numbers of a value at the moment that is shown, as they can be typed again.
    pub fn exact_text(&mut self, value: usize) -> Option<String> {
        let path = self.values.get(value)?.path.clone();
        let moment = Arc::clone(self.timeline().shown());
        self.reader.read(&moment, &path).ok().map(|data| exact_text(&data))
    }

    /// Whether a value has numbers, so that it can have a curve.
    pub fn has_curve(&mut self, value: usize) -> bool {
        let moment = Arc::clone(self.timeline().shown());
        let Some(info) = self.values.get(value) else { return false };
        crate::plots::has_curve(&mut self.reader, &moment, info)
    }

    /// Adds the curves of a value, or takes them away.
    pub fn plot_or_not(&mut self, value: usize) {
        let Some(info) = self.values.get(value) else { return };
        if self.plots.has(info) {
            self.plots.remove(info);
        } else {
            self.plots.add(info);
        }
    }

    /// A single number at the moment that is shown.
    pub fn number(&mut self, path: &str) -> Option<f64> {
        let moment = Arc::clone(self.timeline().shown());
        self.reader.number(&moment, path)
    }

    /// The same at another moment.
    pub fn number_at(&mut self, moment: &Moment, path: &str) -> Option<f64> {
        self.reader.number(moment, path)
    }

    /// Where shapes touch at the moment that is shown.
    ///
    /// # Errors
    ///
    /// For a recording, which does not have that.
    pub fn contacts(&mut self) -> Result<Vec<ContactAction>, SessionError> {
        let moment = Arc::clone(self.timeline().shown());
        Ok(self.reader.loads(&moment)?.contacts)
    }

    /// Changes a value of the run to what a person typed. The simulation says if it is not
    /// possible, see [`problem`](Self::problem).
    pub fn change(&mut self, value: usize, typed: &str) {
        let Some(path) = self.values.get(value).map(|info| info.path.clone()) else { return };
        self.make(Change { path, to: Data::from_text(typed), copy: None }, None);
    }

    /// The same with a path, which can be a pattern that chooses several values. When it is
    /// done, [`done`](Self::done) says so.
    pub fn set(&mut self, change: Change) {
        let says = format!("Set {} to {}", change.path, exact_text(&change.to));
        self.make(change, Some(says));
    }

    fn make(&mut self, change: Change, says: Option<String>) {
        self.dismiss();
        if self.shown.is_some() {
            self.problem = Some("Nothing in a recording can be changed.".into());
            return;
        }
        // The change is made in the present, so that is what should be seen.
        self.run.go_live();
        let news = Arc::clone(&self.news);
        self.simulation.ask(move |session, controls| {
            if controls.note(session.change(&[change])).is_some() && says.is_some() {
                news.lock().unwrap_or_else(PoisonError::into_inner).done = says;
            }
        });
    }

    /// Whether a file is being written.
    #[must_use]
    pub fn is_recording(&self) -> bool {
        self.seen.is_recording
    }

    /// Writes the run into a file from now on, with the usual values and those of all curves.
    pub fn start_recording(&mut self, path: PathBuf) {
        self.dismiss();
        let curves = self.plots.list.iter().flat_map(|plot| &plot.curves);
        let curves: Vec<String> = curves.map(|curve| curve.path.clone()).collect();
        self.simulation.ask(move |session, controls| {
            let every = 1.0 / (ROWS_PER_SECOND * session.model().options().timestep);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "rounded")]
            let rate = RecordRate::EverySteps(every.round().max(1.0) as u64);
            let mut values = Vec::new();
            if !curves.is_empty() {
                values
                    .extend(rustaerial_session::DEFAULT_RECORDING.iter().map(ToString::to_string));
                values.extend(curves);
            }
            // The dialog of the system has asked whether an existing file is replaced.
            let request =
                RecordRequest { path, format: None, values, rate, copies: None, overwrite: true };
            controls.note(session.start_recording(&request));
        });
    }

    /// Finishes the file.
    pub fn finish_recording(&mut self) {
        let news = Arc::clone(&self.news);
        self.simulation.ask(move |session, controls| {
            if let Some(summary) = controls.note(session.finish_recording()) {
                let mut news = news.lock().unwrap_or_else(PoisonError::into_inner);
                let (rows, path) = (summary.rows, summary.path.display());
                news.done = Some(format!("Recorded {rows} rows into {path}"));
            }
        });
    }

    /// How the vehicle is flown by hand, if it is.
    #[must_use]
    pub fn level(&self) -> Option<Level> {
        self.level.filter(|_| self.shown.is_none())
    }

    /// What the simulation says about who flies.
    #[must_use]
    pub fn flying(&self) -> Option<&Flying> {
        self.seen.flying.as_ref()
    }

    /// The body that is chosen, if it moves freely.
    fn chosen_vehicle(&self) -> Option<usize> {
        let body = self.parts[self.chosen?].body;
        self.is_vehicle(body).then_some(body)
    }

    fn is_vehicle(&self, body: usize) -> bool {
        use rustaerial_model::JointKind::Free;
        let joints = self.origin.model.joints();
        joints.iter().any(|joint| joint.body == body && joint.kind == Free)
    }

    /// The body that a person most likely means: the chosen vehicle, or the first one. There is
    /// none if nothing in the model moves freely.
    #[must_use]
    pub fn vehicle(&self) -> Option<usize> {
        let bodies = self.origin.model.bodies().len();
        self.chosen_vehicle().or_else(|| (0..bodies).find(|body| self.is_vehicle(*body)))
    }

    /// Flies the chosen vehicle, or the first one, and follows it with the camera.
    pub fn fly(&mut self, level: Level) {
        let Some(vehicle) = self.take_off(level) else { return };
        self.course = None;
        let request = FlyRequest { level: level.name().into(), vehicle };
        self.simulation.ask(move |session, controls| {
            if controls.note(session.fly(&request)).is_none() {
                session.stop_flying();
            }
        });
    }

    /// Lets an autopilot hold the chosen vehicle, or the first one, still in the air, and
    /// follows it with the camera. [`stop_flying`](Self::stop_flying) ends that.
    pub fn hover(&mut self) {
        let Some(vehicle) = self.take_off(Level::Velocity) else { return };
        self.course = Some(Course::default());
        let news = Arc::clone(&self.news);
        self.simulation.ask(move |session, controls| {
            if controls.note(session.hover(vehicle.as_deref())).is_none() {
                session.stop_flying();
                news.lock().unwrap_or_else(PoisonError::into_inner).was_refused = true;
            }
        });
    }

    /// What the autopilot shall do, if it flies.
    #[must_use]
    pub fn course(&self) -> Option<Course> {
        self.course.filter(|_| self.shown.is_none())
    }

    /// Tells the autopilot something else. Without one, nothing happens.
    pub fn set_course(&mut self, course: Course) {
        if self.course().is_none() {
            return;
        }
        // It moves the vehicle in the present, so that is what should be seen.
        self.run.go_live();
        self.course = Some(course);
        self.simulation.ask(move |session, controls| {
            // It may have been refused, which was said then.
            if session.flying().is_some_and(|flying| flying.autopilot.is_some()) {
                controls.note(session.set_course(course));
            }
        });
    }

    /// Whether an autopilot can fly this model, as it was when it was opened.
    #[must_use]
    pub fn can_hover(&self) -> bool {
        self.can_hover
    }

    /// What is the same for a person and an autopilot. Returns the name of the vehicle if one is
    /// chosen, or nothing at all if a recording is shown.
    #[allow(clippy::option_option, reason = "only the outer one says whether it is possible")]
    fn take_off(&mut self, level: Level) -> Option<Option<String>> {
        if self.shown.is_some() {
            self.problem = Some("Close the recording to fly.".into());
            return None;
        }
        self.dismiss();
        self.run.go_live();
        let chosen = self.chosen_vehicle();
        if self.level.is_none()
            && let Some(body) = self.vehicle()
            && self.orbit.follows.is_none()
        {
            self.follow(Some(body));
            self.orbit.target = Vec3::ZERO;
        }
        self.level = Some(level);
        let model = self.run.shown().model();
        let vehicle = chosen.map(|body| model.body_name(body).to_owned());
        Some(vehicle.filter(|name| !name.is_empty()))
    }

    /// Lets go. The control values stay as they are.
    pub fn stop_flying(&mut self) {
        self.course = None;
        if self.level.take().is_some() {
            self.simulation.ask(|session, _| session.stop_flying());
        }
    }

    /// Tells the vehicle what the hands want now.
    pub fn steer(&self, sticks: Sticks) {
        let Some(level) = self.level() else { return };
        self.simulation.ask(move |session, controls| {
            // It may have been refused, which was said then.
            let Some(flying) = session.flying() else { return };
            let heading = heading(session, flying.body).unwrap_or(0.0);
            controls.note(session.steer(&level.action(sticks, heading)));
        });
    }
}

impl Document {
    /// Ends the run. Returns what is wrong if a recording was open and cannot be finished.
    #[must_use]
    pub fn close(self) -> Option<String> {
        self.finish_last()
    }

    /// Finishes a recording if one is open, and waits for it.
    fn finish_last(&self) -> Option<String> {
        let (tell, told) = channel();
        self.simulation.ask(move |session, _| {
            if session.is_recording()
                && let Err(error) = session.finish_recording()
            {
                let _ = tell.send(error.to_string());
            }
        });
        // Without a mistake, nothing comes, and this ends when the order is done.
        let problem = told.recv().ok()?;
        Some(format!("The recording could not be finished. {problem}"))
    }
}

impl Drop for Document {
    fn drop(&mut self) {
        // A file without its end is hard to read. When the app ends, only the terminal is left
        // to tell of a mistake.
        if let Some(problem) = self.finish_last() {
            eprintln!("error: {problem}");
        }
    }
}

/// Where a body with a free joint looks, in radians around z.
fn heading(session: &Session, body: usize) -> Option<f64> {
    let model = session.model();
    let joint = model.joints().iter().find(|joint| joint.body == body)?;
    let copy = session.states().copy(0)?;
    let numbers = copy.quantity(rustaerial_model::Quantity::Positions);
    let number = |index: usize| numbers.get(joint.position + 3 + index);
    let (w, x, y, z) = (number(0)?, number(1)?, number(2)?, number(3)?);
    Some((2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z)))
}

fn title(path: &Path) -> String {
    path.file_name().unwrap_or(path.as_os_str()).to_string_lossy().into_owned()
}

/// A value with as many digits as a person reads while it moves.
#[must_use]
pub fn text(data: &Data) -> String {
    match data {
        Data::Number(number) => number_text(*number),
        Data::Vector(numbers) => {
            let numbers: Vec<String> = numbers.iter().map(|number| number_text(*number)).collect();
            numbers.join("  ")
        }
        other => exact_text(other),
    }
}

/// A value with all its digits, as it can be typed again.
fn exact_text(data: &Data) -> String {
    let join = |numbers: &[f64]| {
        let numbers: Vec<String> = numbers.iter().map(f64::to_string).collect();
        numbers.join(" ")
    };
    match data {
        Data::Flag(flag) => flag.to_string(),
        Data::Integer(number) => number.to_string(),
        Data::Number(number) => number.to_string(),
        Data::Vector(numbers) => join(numbers),
        Data::Table(rows) => {
            let rows: Vec<String> = rows.iter().map(|row| join(row)).collect();
            rows.join(", ")
        }
        Data::Text(text) => text.clone(),
        Data::Nothing => "none".into(),
    }
}

/// A number with about four digits.
#[must_use]
pub fn number_text(number: f64) -> String {
    let size = number.abs();
    if size == 0.0 {
        "0".into()
    } else if !number.is_finite() {
        "none".into()
    } else if !(1e-3..1e6).contains(&size) {
        format!("{number:.3e}")
    } else if size < 10.0 {
        format!("{number:.3}")
    } else if size < 1000.0 {
        format!("{number:.2}")
    } else {
        format!("{number:.0}")
    }
}

/// How a part is called in the tree.
#[must_use]
pub fn kind_name(kind: PartKind) -> &'static str {
    match kind {
        PartKind::Body => "body",
        PartKind::Joint => "joint",
        PartKind::Actuator => "actuator",
        PartKind::Rotor => "rotor",
        PartKind::Sensor => "sensor",
        PartKind::Battery => "battery",
    }
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use rustaerial_session::{FileRequest, TrimRequest, Wanted};

    use super::*;

    const EXAMPLES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");

    fn example() -> PathBuf {
        Path::new(EXAMPLES).join("quadrotor.xml")
    }

    fn open() -> Document {
        Document::open(&example(), || {}).unwrap()
    }

    /// A folder for the files of one test, which goes away with it.
    struct Folder(PathBuf);

    impl Folder {
        fn new(name: &str) -> Self {
            let path =
                std::env::temp_dir().join(format!("rustaerial-live-{name}-{}", std::process::id()));
            std::fs::create_dir_all(&path).unwrap();
            Self(path)
        }
    }

    impl Drop for Folder {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    /// Updates until something is so.
    fn wait(document: &mut Document, is_so: impl Fn(&mut Document) -> bool) {
        let started = Instant::now();
        loop {
            document.update(0.01);
            if is_so(document) {
                return;
            }
            assert!(started.elapsed() < Duration::from_secs(20), "{:?}", document.problem());
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    fn find(document: &Document, path: &str) -> usize {
        document.values.iter().position(|info| info.path == path).unwrap()
    }

    #[test]
    fn names_say_what_a_file_is() {
        let request = |paths: &[&str]| {
            let paths: Vec<PathBuf> = paths.iter().map(PathBuf::from).collect();
            OpenRequest::from_paths(&paths)
        };
        assert_eq!(request(&["a.xml"]), Ok(OpenRequest::Model("a.xml".into())));
        assert_eq!(request(&["a.urdf"]), Ok(OpenRequest::Model("a.urdf".into())));
        assert_eq!(request(&["a.CSV"]), Ok(OpenRequest::Recording("a.CSV".into(), None)));
        let both = OpenRequest::Recording("a.parquet".into(), Some("b.xml".into()));
        assert_eq!(request(&["a.parquet", "b.xml"]), Ok(both.clone()));
        assert_eq!(request(&["b.xml", "a.parquet"]), Ok(both));
        for file in ["a.step", "a.STL", "a.glb", "a.import.toml", "a.sldprt"] {
            assert_eq!(request(&[file]), Ok(OpenRequest::Import(file.into())));
        }
        assert!(request(&["a.step", "b.csv"]).is_err());
        assert!(request(&[]).is_err());
        assert!(request(&["a.xml", "b.xml"]).is_err());
        assert!(request(&["a.xml", "b.xml", "c.csv"]).is_err());
    }

    /// What the control system of an aircraft shall do is found and changed as any value, which is
    /// what the desktop app does with what a person types.
    #[test]
    fn an_aircraft_gets_commands() {
        let path = Path::new(EXAMPLES).join("aircraft/courier/courier.xml");
        let mut document = Document::open(&path, || {}).unwrap();
        let command = find(&document, "hold/roll-rad");
        assert!(document.search("roll-rad").contains(&command));
        document.change(command, "0.3");
        wait(&mut document, |document| document.number("hold/roll-rad") == Some(0.3));
        document.steps(100);
        wait(&mut document, |document| document.timeline().shown().steps() == 100);
        let aileron = document.number("fcs/left-aileron-pos-rad").unwrap();
        assert!(aileron.abs() > 0.01, "{aileron}");
    }

    /// What `rustaerial trim --output` has written is the start, and that of every reset.
    #[test]
    fn a_model_opens_in_a_steady_flight() {
        let model = Path::new(EXAMPLES).join("quadrotor.xml");
        let folder = Folder::new("steady");
        let start = folder.0.join("cruise.json");
        let session = Session::load(&LoadRequest::file(&model)).unwrap();
        let wanted = [("speed", Wanted::Given(5.0))];
        let analysis = Analysis::default();
        let trimmed = session.trim(&TrimRequest::flight(wanted), &analysis).unwrap();
        let file = FileRequest { path: start.clone(), overwrite: false };
        trimmed.start.write(&file, &analysis).unwrap();

        let request = OpenRequest::from_paths(&[start.clone(), model.clone()]).unwrap();
        assert_eq!(request, OpenRequest::Start(model.clone(), start.clone()));
        let mut document = Document::open_at(&model, &start, || {}).unwrap();
        assert_eq!(document.number("body/chassis/velocity/x"), Some(5.0));
        document.steps(100);
        wait(&mut document, |document| document.timeline().shown().steps() == 100);
        let speed = document.number("body/chassis/velocity/x").unwrap();
        assert!((speed - 5.0).abs() < 1e-6, "{speed}");
        assert!(Document::open_at(&model, &model, || {}).is_err());
    }

    #[test]
    fn a_broken_model_is_explained_by_the_loader() {
        let folder = Folder::new("broken");
        let path = folder.0.join("broken.xml");
        std::fs::write(&path, "<mujoco><worldbody><bodi/></worldbody></mujoco>").unwrap();
        let problem = Document::open(&path, || {}).unwrap_err().to_string();
        assert!(problem.contains("broken.xml:1") && problem.contains("bodi"), "{problem}");
        let problem = Document::open(Path::new("no/such.xml"), || {}).unwrap_err().to_string();
        assert!(problem.contains("no/such.xml"), "{problem}");
    }

    /// The first scenario of the specification.
    #[test]
    fn dragging_the_time_bar_back_shows_that_moment_everywhere() {
        if !rustaerial_render::can_test() {
            return;
        }
        let mut document = open();
        let value = find(&document, "body/chassis/position");
        document.plot_or_not(value);
        document.set_size([64, 48]);
        document.set_speed(4.0);
        document.run_or_pause();
        wait(&mut document, |document| document.timeline().end() > 1.0);
        document.timeline_mut().look_at_share(0.25);
        document.update(0.0);
        let time = document.timeline().shown().time();
        assert!(time < 0.6);
        // It still runs, and everything shows the same moment.
        wait(&mut document, |document| {
            document
                .take_picture()
                .is_some_and(|picture| picture.unwrap().moment.unwrap().time() == time)
        });
        let height = document.number("body/chassis/position/z").unwrap();
        assert_eq!(
            document.row(value).unwrap().text.split("  ").last().unwrap(),
            number_text(height)
        );
        let times = document.plots.times(document.timeline());
        assert!(times[0] <= time && time <= times[1]);
        let line = document.plots.list[0].curves[2].line(times, 10_000);
        assert!(line[0].contains(&[time, height]));
        assert!(document.is_running() && document.timeline().end() > 1.0);
        document.timeline_mut().go_live();
        document.update(0.0);
        assert!(document.timeline().shown().time() > 1.0);
    }

    /// The last scenario of the specification: the same bytes with and without the app,
    /// although somebody looks around, looks back and plots meanwhile.
    #[test]
    fn a_recording_is_the_same_with_and_without_the_app() {
        let folder = Folder::new("same");
        let [with, without] = ["with.csv", "without.csv"].map(|name| folder.0.join(name));
        let control = |document: &mut Document, name: &str, to| {
            document.change(find(document, &format!("actuator/{name}/control")), to);
        };

        let mut document = open();
        document.set_size([64, 48]);
        for (name, to) in [("m1", "2.9"), ("m2", "2.95"), ("m3", "3"), ("m4", "2.97")] {
            control(&mut document, name, to);
        }
        document.start_recording(with.clone());
        document.set_speed(5.0);
        document.run_or_pause();
        let all: Vec<usize> = document.search("speed");
        for turn in 0..100 {
            document.orbit_mut().turn(0.01, 0.0);
            document.plot_or_not(all[turn % all.len()]);
            document.timeline_mut().look_at_share(if turn % 2 == 0 { 0.5 } else { 1.0 });
            document.update(0.01);
            let _ = document.take_picture();
            std::thread::sleep(Duration::from_millis(4));
        }
        document.run_or_pause();
        document.finish_recording();
        wait(&mut document, |document| document.done().is_some());
        assert!(!document.is_recording());
        let steps = document.run.end() / 0.002;
        document.timeline_mut().go_live();
        document.update(0.0);
        let steps = steps.round().max(document.run.shown().time() / 0.002).round();
        assert!(steps > 100.0);
        drop(document);

        let mut session = Session::load(&LoadRequest::file(example())).unwrap();
        for (name, to) in [("m1", 2.9), ("m2", 2.95), ("m3", 3.0), ("m4", 2.97)] {
            session.change(&[Change::new(format!("actuator/{name}/control"), to)]).unwrap();
        }
        let request = RecordRequest {
            path: without.clone(),
            format: None,
            values: Vec::new(),
            rate: RecordRate::EverySteps(5),
            copies: None,
            overwrite: false,
        };
        session.start_recording(&request).unwrap();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "above")]
        session.step(steps as u64).unwrap();
        session.finish_recording().unwrap();
        let [with, without] = [with, without].map(|path| std::fs::read(path).unwrap());
        assert!(with.len() > 1000);
        assert!(with == without, "{} and {} bytes", with.len(), without.len());
    }

    #[test]
    fn a_recording_is_shown_like_a_run() {
        let folder = Folder::new("replay");
        let path = folder.0.join("flight.parquet");
        let mut document = open();
        document.start_recording(path.clone());
        document.set_speed(10.0);
        document.run_or_pause();
        wait(&mut document, |document| document.timeline().end() > 1.0);
        // The file is complete, although nobody finished it.
        drop(document);

        let mut document = open();
        document.show_recording(Recording::read(&example(), &path).unwrap());
        document.update(0.0);
        assert_eq!(document.recording_name(), Some("flight.parquet"));
        assert_eq!(document.timeline().shown().time(), 0.0);
        let end = document.timeline().end();
        assert!(end >= 0.99);
        // Only what is in it is found, and curves have its values.
        let found = document.search("");
        assert!(found.len() > 8 && found.len() < document.values.len());
        let mut texts = found.into_iter().map(|value| document.row(value).unwrap().text);
        assert!(texts.all(|text| text != "not recorded"));
        let height = find(&document, "body/chassis/position");
        document.plot_or_not(height);
        document.run_or_pause();
        document.update(0.25);
        document.update(0.25);
        assert!((document.timeline().shown().time() - 0.5).abs() < 0.006);
        assert!(document.is_running());
        // It stops at the end, and begins again from the start.
        document.update(end);
        assert!(!document.is_running() && document.timeline().shown().time() == end);
        document.run_or_pause();
        document.update(0.1);
        assert!((document.timeline().shown().time() - 0.1).abs() < 0.006);
        document.step();
        assert!(!document.is_running());
        let value = find(&document, "body/chassis/mass");
        assert!(!document.row(value).unwrap().can_change);
        document.fly(Level::Velocity);
        assert!(document.level().is_none() && document.problem().is_some());
        document.dismiss();
        let points = |document: &Document| {
            document.plots.list[0].curves[2].line([0.0, 10.0], 10_000).concat().len()
        };
        document.update(0.0);
        assert_eq!(points(&document), document.timeline().moments().len());
        document.close_recording();
        document.update(0.0);
        assert_eq!((document.timeline().end(), points(&document)), (0.0, 1));
        let problem = Recording::read(&example(), &example()).unwrap_err().to_string();
        assert!(problem.contains("quadrotor.xml"), "{problem}");
        assert_eq!(document.recording_name(), None);
    }

    /// Without its shapes, a recording would move the wrong ones, and nobody would notice.
    #[test]
    fn a_recording_of_an_edited_model_is_refused() {
        const MODEL: &str = "<mujoco><worldbody><body name='b' pos='0 0 1'><freejoint/>
            <geom type='box' size='.1 .1 .1'/></body></worldbody></mujoco>";
        let folder = Folder::new("edited");
        let [model, path] = ["box.xml", "box.csv"].map(|name| folder.0.join(name));
        std::fs::write(&model, MODEL).unwrap();
        let mut session = Session::load(&LoadRequest::file(&model)).unwrap();
        let request = RecordRequest {
            path: path.clone(),
            format: None,
            values: Vec::new(),
            rate: RecordRate::EverySteps(5),
            copies: None,
            overwrite: false,
        };
        session.start_recording(&request).unwrap();
        session.step(20).unwrap();
        session.finish_recording().unwrap();

        let mut document = Document::open(&model, || {}).unwrap();
        // A change of a value is none of the file.
        let mass = find(&document, "body/b/mass");
        document.change(mass, "2.5");
        wait(&mut document, |document| document.row(mass).unwrap().text == "2.500");
        document.show_recording(Recording::read(&model, &path).unwrap());
        assert_eq!((document.recording_name(), document.problem()), (Some("box.csv"), None));
        document.close_recording();

        std::fs::write(&model, MODEL.replace(".1 .1 .1", ".3 .02 .02")).unwrap();
        let recording = Recording::read(&model, &path).unwrap();
        assert_ne!(recording.origin(), document.origin());
        document.show_recording(recording);
        assert_eq!(document.recording_name(), None);
        assert!(document.problem().unwrap().contains("has changed"), "{:?}", document.problem());
    }

    /// With files that cannot grow beyond some kilobytes, as if the disk was full. A process
    /// has this limit as a whole, so the test starts itself again under it.
    #[cfg(unix)]
    #[test]
    fn a_recording_that_cannot_be_finished_is_not_lost_in_silence() {
        const NAME: &str =
            "document::tests::a_recording_that_cannot_be_finished_is_not_lost_in_silence";
        const LIMITED: &str = "RUSTAERIAL_TEST_LIMITED";
        if let Some(folder) = std::env::var_os(LIMITED) {
            let record = |name: &str| {
                let mut document = open();
                document.start_recording(Path::new(&folder).join(name));
                document.set_speed(10.0);
                document.run_or_pause();
                wait(&mut document, |document| document.timeline().end() > 1.0);
                assert_eq!((document.is_recording(), document.problem()), (true, None));
                document
            };
            let problem = record("closed.parquet").close().unwrap();
            assert!(problem.contains("closed.parquet"), "{problem}");
            drop(record("dropped.parquet"));
            return;
        }
        let folder = Folder::new("full");
        let limited = "trap '' XFSZ; ulimit -f 8; exec \"$0\" --exact \"$1\" --nocapture";
        let output = std::process::Command::new("sh")
            .args(["-c", limited])
            .arg(std::env::current_exe().unwrap())
            .arg(NAME)
            .env(LIMITED, &folder.0)
            .output()
            .unwrap();
        let text = String::from_utf8_lossy(&output.stderr);
        assert!(output.status.success(), "{text}");
        assert!(text.contains("error: The recording could not be finished"), "{text}");
        assert!(text.contains("dropped.parquet") && !text.contains("closed.parquet"), "{text}");
    }

    #[test]
    fn values_are_found_and_changed_and_mistakes_are_said() {
        let mut document = open();
        let found = document.search("front_left SPEED");
        let paths: Vec<&str> = found.iter().map(|value| &*document.values[*value].path).collect();
        assert!(paths.contains(&"rotor/front_left/speed"), "{paths:?}");
        assert_eq!(document.search("").len(), document.values.len());
        assert_eq!(document.search("no such thing"), Vec::<usize>::new());
        // The values of the chosen part come first of all.
        let rotor = document.parts.iter().position(|part| part.path == "rotor/front_left");
        document.choose(rotor);
        let own = document.search("");
        assert_ne!(own.len(), 0);
        assert!(
            own.iter().all(|value| document.values[*value].path.starts_with("rotor/front_left/"))
        );

        let mass = find(&document, "body/chassis/mass");
        document.change(mass, "2.5");
        wait(&mut document, |document| document.row(mass).unwrap().text == "2.500");
        assert_eq!(document.exact_text(mass).unwrap(), "2.5");
        assert_eq!(document.row(mass).unwrap().info.unit, "kg");
        document.change(mass, "-1");
        wait(&mut document, |document| document.problem().is_some());
        assert!(document.problem().unwrap().contains("mass"), "{:?}", document.problem());
        assert_eq!(document.row(mass).unwrap().text, "2.500");
        document.dismiss();
        wait(&mut document, |document| document.problem().is_none());
        // What a person sees in the box is what it was.
        let attitude = find(&document, "body/chassis/position");
        document.change(attitude, "0.1 0 1");
        wait(&mut document, |document| document.exact_text(attitude).unwrap() == "0.1 0 1");
    }

    #[test]
    fn a_path_or_pattern_changes_values_and_says_so() {
        let mut document = open();
        let set = |document: &mut Document, text: &str| {
            document.set(Change::from_text(text).unwrap());
        };
        set(&mut document, "actuator/*/control=2.5");
        wait(&mut document, |document| document.done().is_some());
        assert_eq!(document.done(), Some("Set actuator/*/control to 2.5"));
        for name in ["m1", "m4"] {
            let value = document.find(&format!("actuator/{name}/control")).unwrap();
            assert_eq!(document.exact_text(value).unwrap(), "2.5");
        }
        set(&mut document, "air/wnd=1 2 3");
        wait(&mut document, |document| document.problem().is_some());
        assert_eq!(document.done(), None);
        assert_eq!(document.find("air/wnd"), None);
    }

    #[test]
    fn contacts_are_those_of_the_moment_that_is_shown() {
        let mut document = open();
        assert_eq!(document.contacts(), Ok(vec![]));
        document.steps(500);
        wait(&mut document, |document| document.timeline().shown().steps() == 500);
        let contacts = document.contacts().unwrap();
        assert!(contacts.len() >= 3 && contacts.iter().all(|contact| contact.bodies == [0, 1]));
        let force: f64 = contacts.iter().map(|contact| contact.force.z).sum();
        assert!((force - 1.2 * 9.81).abs() < 0.2, "{force}");
        document.timeline_mut().look_at(0.1);
        assert_eq!(document.contacts(), Ok(vec![]));
    }

    /// The third scenario of the specification, with sticks that nobody holds.
    #[test]
    fn sticks_fly_the_running_vehicle_in_the_direction_in_which_it_looks() {
        let mut document = open();
        let attitude = find(&document, "body/chassis/attitude");
        document.change(attitude, "0.7071067811865476 0 0 0.7071067811865476");
        for level in Level::ALL {
            document.fly(level);
            document.run_or_pause();
            document.steer(Sticks { forward: 0.3, ..Sticks::default() });
            wait(&mut document, |document| document.timeline().end() > 0.5);
            let at = ["x", "y"]
                .map(|axis| document.number(&format!("body/chassis/position/{axis}")).unwrap());
            assert!(at[1] > 0.02 && at[0].abs() < 0.2 * at[1], "{level:?} {at:?}");
            assert_eq!(document.flying().unwrap().level, level.name());
            assert_eq!(document.orbit().follows, Some(1));
            document.reset();
            wait(&mut document, |document| document.timeline().end() == 0.0);
        }
        document.stop_flying();
        wait(&mut document, |document| document.flying().is_none());
    }

    #[test]
    fn an_autopilot_hovers_until_it_lets_go() {
        let mut document = open();
        assert!(document.can_hover() && document.course().is_none());
        document.set_course(Course { up: 1.0, ..Course::default() });
        document.hover();
        document.set_course(Course { ahead: 0.5, ..Course::default() });
        assert_eq!(document.orbit().follows, Some(1));
        document.steps(1000);
        wait(&mut document, |document| document.timeline().shown().steps() == 1000);
        let height = document.number("body/chassis/position/z").unwrap();
        let speed = document.number("body/chassis/velocity/x").unwrap();
        assert!((height - 1.0).abs() < 0.2 && (speed - 0.5).abs() < 0.05, "{height} {speed}");
        // As with hands, a reset does not end it.
        document.reset();
        wait(&mut document, |document| document.timeline().end() == 0.0);
        let autopilot = document.flying().unwrap().autopilot.unwrap();
        assert_eq!((Some(autopilot.course), autopilot.course.ahead), (document.course(), 0.5));
        document.stop_flying();
        assert_eq!(document.course(), None);
        wait(&mut document, |document| document.flying().is_none());

        // One that cannot fly says why, and then nobody flies.
        let ball = "<mujoco><worldbody><body name='b'><freejoint/><geom size='.1'/></body>\
                    </worldbody></mujoco>";
        let session = Session::load(&LoadRequest::text(ball)).unwrap();
        let mut document = Document::new(session, String::new(), || {}).unwrap();
        assert!(!document.can_hover());
        document.hover();
        wait(&mut document, |document| document.problem().is_some());
        assert!(
            document.problem().unwrap().contains("cannot be flown"),
            "{:?}",
            document.problem()
        );
        assert_eq!((document.course(), document.level()), (None, None));
    }

    #[test]
    fn a_click_chooses_a_body_and_the_camera_follows_it() {
        if !rustaerial_render::can_test() {
            return;
        }
        let mut document = open();
        document.set_size([64, 48]);
        document.update(0.0);
        let mut picture = None;
        let started = Instant::now();
        while picture.is_none() && started.elapsed() < Duration::from_secs(20) {
            picture = document.take_picture();
            std::thread::sleep(Duration::from_millis(5));
        }
        let picture = picture.unwrap().unwrap();
        let seen = document.position(1).unwrap();
        let place = picture.camera.project(seen, [64, 48]).unwrap();
        document.choose_at(
            picture.moment.as_ref().unwrap(),
            &picture.camera,
            [64, 48],
            [place.x, place.y],
        );
        assert_eq!(document.chosen(), Some(1));
        document.follow_chosen();
        assert_eq!(document.orbit().follows, Some(1));
        document.follow_chosen();
        assert_eq!(document.orbit().follows, None);
        document.choose_at(picture.moment.as_ref().unwrap(), &picture.camera, [64, 48], [0.0, 0.0]);
        assert_eq!(document.chosen(), None);
        document.choose(Some(10_000));
        assert_eq!(document.chosen(), None);
    }

    #[test]
    fn numbers_are_short_and_readable() {
        for (number, text) in [
            (0.0, "0"),
            (-0.0123456, "-0.012"),
            (9.80665, "9.807"),
            (312.456, "312.46"),
            (12345.6, "12346"),
            (1.0e-7, "1.000e-7"),
            (f64::NAN, "none"),
        ] {
            assert_eq!(number_text(number), text);
        }
        assert_eq!(super::text(&Data::Vector(vec![1.0, 2.5])), "1.000  2.500");
        assert_eq!(super::text(&Data::Flag(true)), "true");
    }
}
