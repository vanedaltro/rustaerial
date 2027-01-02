//! What the app is asked to show.

use std::path::PathBuf;

use rustaerial_live::{Document, OpenRequest, Recording};
use rustaerial_session::{Analysis, LoadRequest, ModelSource, SavedStart, SessionError};

use crate::TuiError;
use crate::flight::Flight;
use crate::screen::{Bell, Screen};
use crate::training::Trainings;

/// What to show.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum Source {
    /// A model, or a recording with the model that it was made with.
    Files {
        /// Its files, in any order.
        files: Vec<PathBuf>,
        /// How the model starts. The model in here is not used.
        start: Box<LoadRequest>,
    },
    /// The trainings that run on this machine and let others watch. With a name, that one is
    /// shown as soon as it is there: a part of its title, the number of its process, or its
    /// socket.
    Trainings(Option<String>),
}

impl Source {
    /// Reads it. It takes as long as it takes, and the terminal is still as it was.
    pub(crate) fn open(&self, bell: &Bell) -> Result<Box<dyn Screen>, TuiError> {
        let (files, start) = match self {
            Self::Files { files, start } => (files, start),
            Self::Trainings(name) => return Ok(Box::new(Trainings::new(name.clone(), bell)?)),
        };
        let request = |text: &str| TuiError::Session(SessionError::Request(text.into()));
        let tell = {
            let bell = bell.clone();
            move || bell.ring()
        };
        let document = match OpenRequest::from_paths(files).map_err(|error| request(&error))? {
            OpenRequest::Model(model) => {
                let model = ModelSource::File(model);
                Document::load(&LoadRequest { model, ..LoadRequest::clone(start) }, tell)?
            }
            OpenRequest::Start(model, saved) => {
                let model = ModelSource::File(model);
                let mut request = LoadRequest { model, ..LoadRequest::clone(start) };
                SavedStart::read(&saved, &Analysis::default())?.put_into(&mut request)?;
                Document::load(&request, tell)?
            }
            OpenRequest::Recording(recording, Some(model)) => {
                let model_of_start = start.model.clone();
                if **start != (LoadRequest { model: model_of_start, ..LoadRequest::file("") }) {
                    return Err(request(
                        "A recording is shown as it was made, so it takes no --set or another start.",
                    ));
                }
                let read = Recording::read(&model, &recording)?;
                let mut document = Document::open(&model, tell)?;
                document.show_recording(read);
                document
            }
            OpenRequest::Recording(_, None) => {
                return Err(request("A recording needs its model as well. Name both files."));
            }
            OpenRequest::Import(file)
                if file.extension().is_some_and(|end| end.eq_ignore_ascii_case("toml")) =>
            {
                return Err(request(
                    "This is no model. If it is a task, name its model file, or watch its training \
                     with --training. If it has the settings of an import, make a model with \
                     `rustaerial import`.",
                ));
            }
            OpenRequest::Import(_) => {
                return Err(request(
                    "This is a CAD file. Make a model of it with `rustaerial import` first.",
                ));
            }
        };
        Ok(Box::new(Flight::new(document)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_cannot_be_shown_is_explained() {
        let open = |paths: &[&str]| {
            let files = paths.iter().map(PathBuf::from).collect();
            let source = Source::Files { files, start: Box::new(LoadRequest::file("")) };
            source.open(&Bell::default()).err().map(|error| error.to_string()).unwrap()
        };
        assert!(open(&["flight.csv"]).contains("needs its model"));
        assert!(open(&["drone.step"]).contains("rustaerial import"));
        assert!(open(&["../../examples/hover.toml"]).contains("If it is a task, name its model"));
        assert!(open(&["missing.json", "missing.xml"]).contains("missing.json"));
        assert!(open(&["missing.xml"]).contains("missing.xml"));
        assert!(open(&[]).contains("no file"));
    }
}
