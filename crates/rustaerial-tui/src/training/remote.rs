//! An environment of a training as an open model, so that it has the same panels and the same
//! 3D view as a model that is simulated here.

use std::sync::Arc;
use std::sync::mpsc::{Receiver, TryRecvError, channel};
use std::thread::Builder;
use std::time::{Duration, UNIX_EPOCH};

use rustaerial_live::Document;
use rustaerial_session::{Change, Data, Elsewhere, Inlet, LoadRequest, Session};
use rustaerial_watch::{State, Training};

use crate::flight::contacts::Contacts;
use crate::flight::plots::Plots;
use crate::flight::status::shown_body;
use crate::scene::Scene;
use crate::screen::Bell;

/// The model of a training, with the state that came last.
pub struct Remote {
    training: Arc<Training>,
    bell: Bell,
    stage: Stage,
    /// The state that is shown.
    state: Option<Arc<State>>,
    /// Counts the episodes that were seen, of any environment.
    episode: u64,
    /// What people should know about the model.
    warning: Option<String>,
}

enum Stage {
    Loading(Receiver<Result<(Session, Option<String>), String>>),
    Open(Box<Open>),
    Impossible(String),
}

/// What the panels need.
pub struct Open {
    pub document: Document,
    inlet: Inlet,
    pub scene: Scene,
    pub plots: Plots,
    pub contacts: Contacts,
}

impl Remote {
    /// Begins to read the model, which can take a while.
    pub fn new(training: Arc<Training>, bell: Bell) -> Self {
        let (loaded, loading) = channel();
        let (theirs, ours) = (Arc::clone(&training), bell.clone());
        let thread = Builder::new().name("model".into()).spawn(move || {
            // If nobody wants it any more, it is dropped.
            let _ = loaded.send(load(&theirs));
            ours.ring();
        });
        let stage = match thread {
            Ok(_) => Stage::Loading(loading),
            Err(error) => Stage::Impossible(error.to_string()),
        };
        Self { training, bell, stage, state: None, episode: 0, warning: None }
    }

    /// Whether the environments of this training have the same model. A training can go on with
    /// others.
    pub fn is_for(&self, training: &Training) -> bool {
        let key = |training: &Training| {
            let Training { model, model_changed, contact, .. } = training;
            (model.clone(), *model_changed, contact.clone(), training.timestep.to_bits())
        };
        key(&self.training) == key(training)
    }

    /// Shows this state, if it is another one than the last.
    pub fn update(&mut self, state: Option<&Arc<State>>, elapsed: Duration) {
        if let Stage::Loading(loading) = &self.stage {
            self.stage = match loading.try_recv() {
                Err(TryRecvError::Empty) => return,
                Err(TryRecvError::Disconnected) => {
                    Stage::Impossible("The model could not be read.".into())
                }
                Ok(Err(problem)) => Stage::Impossible(problem),
                Ok(Ok((session, warning))) => {
                    self.warning = warning;
                    match Open::new(session, &self.bell) {
                        Ok(open) => Stage::Open(Box::new(open)),
                        Err(problem) => Stage::Impossible(problem),
                    }
                }
            };
        }
        let Stage::Open(open) = &mut self.stage else { return };
        if let Some(state) = state
            && !self.state.as_ref().is_some_and(|shown| Arc::ptr_eq(shown, state))
        {
            let run = |state: &State| (state.env, state.episode);
            if self.state.as_deref().map(run) != Some(run(state)) {
                self.episode += 1;
            }
            let numbers = state.quantities().map(|(what, numbers)| (what, numbers.to_vec()));
            open.inlet.put(Elsewhere {
                episode: self.episode,
                steps: state.steps,
                numbers: numbers.collect(),
            });
            // It makes no step, but takes the state.
            open.document.step();
            self.state = Some(Arc::clone(state));
        }
        open.document.update(elapsed.as_secs_f64());
    }

    /// The panels, or why there are none yet.
    pub fn open(&mut self) -> Result<&mut Open, &str> {
        match &mut self.stage {
            Stage::Open(open) if self.state.is_some() => Ok(open),
            Stage::Open(_) => Err("Waiting for the state of this environment."),
            Stage::Loading(_) => Err("Reading the model."),
            Stage::Impossible(problem) => Err(problem),
        }
    }

    /// What people should read about it now.
    pub fn message(&self) -> Option<&str> {
        let problem = match &self.stage {
            Stage::Open(open) => open.document.problem(),
            _ => None,
        };
        problem.or(self.warning.as_deref())
    }

    /// Hides the message. Returns whether there was one.
    pub fn hide(&mut self) -> bool {
        let is_shown = self.message().is_some();
        match &mut self.stage {
            Stage::Open(open) if open.document.problem().is_some() => open.document.dismiss(),
            _ => self.warning = None,
        }
        is_shown
    }

    pub fn is_moving(&self) -> bool {
        matches!(&self.stage, Stage::Open(open)
            if open.document.is_reading() || open.scene.is_moving())
    }
}

impl Open {
    fn new(mut session: Session, bell: &Bell) -> Result<Self, String> {
        let inlet = session.follow();
        let bell = bell.clone();
        let document = Document::new(session, String::new(), move || bell.ring());
        let mut document = document.map_err(|error| error.to_string())?;
        // The height, and below it how fast it is.
        let plots = Plots::new(&mut document);
        let body = shown_body(&document).and_then(|body| document.parts().get(body));
        if let Some(path) = body.map(|part| format!("{}/velocity", part.path))
            && let Some(info) = document.find(&path).and_then(|value| document.info(value))
        {
            let info = info.clone();
            document.plots.add(&info);
        }
        Ok(Self { document, inlet, scene: Scene::default(), plots, contacts: Contacts::default() })
    }
}

/// Reads the model as the training has it. Also says what may be different.
fn load(training: &Training) -> Result<(Session, Option<String>), String> {
    let Some(path) = training.model.as_deref() else {
        return Err("This training has no model file that can be shown.".into());
    };
    if !path.is_absolute() {
        // From here it could be another file.
        return Err(format!("The training did not say where its model {} is.", path.display()));
    }
    let changes = vec![
        Change {
            path: "contact/mode".into(),
            to: Data::Text(training.contact.clone()),
            copy: None,
        },
        Change::new("simulation/timestep", training.timestep),
    ];
    let session = Session::load(&LoadRequest { changes, ..LoadRequest::file(path) })
        .map_err(|error| error.to_string())?;
    let changed = std::fs::metadata(path).and_then(|file| file.modified()).ok();
    let changed = changed.and_then(|time| Some(time.duration_since(UNIX_EPOCH).ok()?.as_secs()));
    let warning = (training.model_changed.is_some() && changed != training.model_changed)
        .then(|| "The model file was changed since the training began.".into());
    Ok((session, warning))
}
