//! Starts that are kept in files.

use std::collections::HashSet;
use std::io::Read;
use std::path::{Path, PathBuf};

use rustaerial::State;
use rustaerial::model::{BatchState, Quantity, StateError};
use serde::{Deserialize, Serialize};

use super::{Analysis, FileRequest};
use crate::values::{Selected, Source, reserve};
use crate::{Access, Change, LoadRequest, Session, SessionError, When};

/// The format of the files, which changes if older programs could not read them.
const FORMAT: u32 = 1;
/// No start of a sensible model is larger.
const MOST_BYTES: u64 = 64 << 20;

/// A start of a model: everything that is different from its file. As JSON it is a file for
/// `--start` of the command line.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedStart {
    /// The version of this format.
    pub rustaerial_start: u32,
    /// The name of the model, to notice another one.
    pub model: String,
    /// The [keyframe](LoadRequest::keyframe) from which it counts.
    #[serde(default)]
    pub keyframe: Option<String>,
    /// What is different: first parameters, then the state.
    pub changes: Vec<Change>,
}

impl SavedStart {
    /// Reads one from a file.
    ///
    /// # Errors
    ///
    /// When there is no such file, or it is something else.
    pub fn read(path: &Path, analysis: &Analysis<'_>) -> Result<Self, SessionError> {
        let failed = |problem: String| FileRequest::refuse(path, &problem);
        let file = analysis.files.open(path, Access::Read).map_err(|e| failed(e.to_string()))?;
        let bytes = file.metadata().map_err(|error| failed(error.to_string()))?.len();
        // The text and what is read of it.
        reserve(analysis.files, bytes.min(MOST_BYTES).saturating_mul(4))?;
        let mut text = String::new();
        file.take(MOST_BYTES + 1)
            .read_to_string(&mut text)
            .map_err(|error| failed(error.to_string()))?;
        if text.len() as u64 > MOST_BYTES {
            return Err(failed("it is too large for a start".into()));
        }
        let start: Self = serde_json::from_str(&text)
            .map_err(|error| failed(format!("it is no start that `trim` has saved: {error}")))?;
        if start.rustaerial_start != FORMAT {
            return Err(failed(format!(
                "it has version {} of the format, and this program reads {FORMAT}",
                start.rustaerial_start
            )));
        }
        Ok(start)
    }

    /// Writes it into a file, completely or not at all.
    ///
    /// # Errors
    ///
    /// When the file is there already and may not be replaced, or cannot be written.
    pub fn write(
        &self,
        file: &FileRequest,
        analysis: &Analysis<'_>,
    ) -> Result<PathBuf, SessionError> {
        if file.ending() != "json" {
            return Err(FileRequest::refuse(
                &file.path,
                "a start goes into a file that ends with .json",
            ));
        }
        let mut text = serde_json::to_string_pretty(self)
            .map_err(|error| FileRequest::refuse(&file.path, &error.to_string()))?;
        text.push('\n');
        file.write(text.as_bytes(), &[], analysis.files)
    }

    /// Lets a model begin here. Other changes of the request count more.
    ///
    /// # Errors
    ///
    /// When the request has a keyframe, which is a start too.
    pub fn put_into(&self, request: &mut LoadRequest) -> Result<(), SessionError> {
        if request.keyframe.is_some() && request.keyframe != self.keyframe {
            return Err(SessionError::Request(
                "a saved start and a keyframe are two different starts; take one of them".into(),
            ));
        }
        request.keyframe.clone_from(&self.keyframe);
        request.changes.splice(0..0, self.changes.iter().cloned());
        Ok(())
    }
}

impl Session {
    /// Goes back to the start, and lets all copies begin at this one from now on.
    ///
    /// # Errors
    ///
    /// As for [`reset`](Self::reset) and [`change`](Self::change), and when it belongs to a model
    /// with another name or to another keyframe.
    pub fn begin(
        &mut self,
        start: &SavedStart,
        analysis: &Analysis<'_>,
    ) -> Result<(), SessionError> {
        let own = self.start.keyframe.as_ref().map(|(name, _)| name);
        if start.model != self.scene().name || start.keyframe.as_ref() != own {
            return Err(SessionError::Request(format!(
                "this start belongs to the model '{}'{}, and here is '{}'",
                start.model,
                start.keyframe.as_ref().map_or(String::new(), |name| format!(" with '{name}'")),
                self.scene().name
            )));
        }
        self.reset_and_change_with(&start.changes, analysis.files)
    }

    /// Everything in which this state and the present parameters differ from the file.
    pub(super) fn start_at(&self, state: &State<f64>) -> Result<SavedStart, SessionError> {
        let engine = |error: StateError| SessionError::Engine(error.to_string());
        let model = self.simulation.model();
        let of_file = self.start.of_file().simulation(model)?;
        let mut now = BatchState::<f64>::with_width(model, 1, 1).map_err(engine)?;
        now.store(0, state).map_err(engine)?;
        let (Some(before), Some(now)) = (of_file.states().copy(0), now.copy(0)) else {
            return Err(SessionError::Engine("no such copy".into()));
        };
        let has_changed = !std::sync::Arc::ptr_eq(&self.loaded, &self.builder);
        let mut builders = has_changed.then(|| ((*self.loaded).clone(), (*self.builder).clone()));
        let (mut parameters, mut states) = (Vec::new(), Vec::new());
        let mut seen = HashSet::new();
        for (value, entry) in self.values.entries().iter().enumerate() {
            // A start at another time is still this one.
            let is_time = self.values.slots(Selected { value, component: None });
            let is_time = is_time.is_some_and(|slots| slots.quantity == Quantity::Time);
            if entry.info.change == When::Never || is_time {
                continue;
            }
            let selected = Selected { value, component: None };
            let change = |to| Change { path: entry.info.path.clone(), to, copy: None };
            if let Some((before, now)) = &mut builders {
                let to = self.values.read_parameter(selected, now);
                if to != self.values.read_parameter(selected, before) {
                    parameters.push(change(to));
                }
            }
            let slots = match entry.source {
                Source::State { slots, .. } => slots,
                // Other units would change the last digits. Each number has a name without.
                Source::Scaled { slots, scale } if scale.is_none() => slots,
                _ => continue,
            };
            let (mut old, mut new) = (Vec::new(), Vec::new());
            slots.read(&before, |number| old.push(number.to_bits()));
            slots.read(&now, |number| new.push(number));
            let is_same = old.iter().zip(&new).all(|(old, new)| *old == new.to_bits());
            // A number can have two names.
            if !is_same && seen.insert((slots.quantity, slots.first)) {
                states.push(change(slots.data(&new)));
            }
        }
        parameters.append(&mut states);
        Ok(SavedStart {
            rustaerial_start: FORMAT,
            model: self.scene().name.clone(),
            keyframe: self.start.keyframe.as_ref().map(|(name, _)| name.clone()),
            changes: parameters,
        })
    }
}
