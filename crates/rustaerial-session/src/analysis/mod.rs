//! Steady states, linear models and sweeps of the model that a session holds.

mod linear;
mod start;
mod sweep;
mod trim;

use std::path::{Path, PathBuf};
use std::sync::Arc;

use rustaerial::State;
use rustaerial::analysis::{Evaluator, TrimError};
use rustaerial::format::Disk;
use serde::{Deserialize, Serialize};

pub use linear::{LinearSummary, LinearizeRequest, Mode, Signal};
pub use start::SavedStart;
pub use sweep::{Stretch, SweepPoint, SweepSummary, axis_from_text};
pub use trim::{Left, Number, TrimSummary, Trimmed, wanted_from_text};

use crate::record::belongs_to_model;
use crate::{Session, SessionError, Storage};

/// What an analysis may use. A program for a person takes the default.
#[derive(Clone)]
pub struct Analysis<'a> {
    /// The files, and who limits the memory.
    pub files: &'a dyn Storage,
    /// Whether to end. It is asked often, from several threads. Once it is true, it stays so.
    pub must_stop: Arc<dyn Fn() -> bool + Send + Sync>,
}

impl Default for Analysis<'_> {
    fn default() -> Self {
        Self { files: &Disk, must_stop: Arc::new(|| false) }
    }
}

/// Where a result goes.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FileRequest {
    /// The file.
    pub path: PathBuf,
    /// Whether an existing file is replaced.
    #[serde(default)]
    pub overwrite: bool,
}

impl FileRequest {
    /// Its ending in small letters.
    fn ending(&self) -> String {
        self.path.extension().and_then(|ending| ending.to_str()).unwrap_or_default().to_lowercase()
    }

    /// Writes all or nothing. `model` are the files that stay as they are.
    fn write(
        &self,
        content: &[u8],
        model: &[PathBuf],
        files: &dyn Storage,
    ) -> Result<PathBuf, SessionError> {
        if let Some(problem) = belongs_to_model(model, &self.path, files) {
            return Err(Self::refuse(&self.path, &problem));
        }
        crate::convert::write(&[(&self.path, content)], !self.overwrite, files)?;
        Ok(self.path.clone())
    }

    fn refuse(path: &Path, problem: &str) -> SessionError {
        SessionError::File { path: path.to_owned(), problem: problem.to_owned() }
    }
}

// Not as `From`, which would make it part of the public interface.
fn failed(error: &TrimError) -> SessionError {
    SessionError::Request(error.to_string())
}

impl Session {
    /// What computes accelerations for this model, and the present state of a copy.
    fn evaluator(
        &self,
        copy: usize,
        analysis: &Analysis<'_>,
    ) -> Result<(Evaluator<f64>, State<f64>), SessionError> {
        self.check_copy(copy)?;
        let model = self.simulation.model();
        let mut state = State::new(model);
        let states = self.simulation.states();
        states.load(copy, &mut state).map_err(|error| SessionError::Engine(error.to_string()))?;
        let mut evaluator = Evaluator::new(Arc::clone(model)).with_names(self.builder.aircraft());
        let must_stop = Arc::clone(&analysis.must_stop);
        evaluator.stop_when(move || must_stop());
        Ok((evaluator, state))
    }
}
