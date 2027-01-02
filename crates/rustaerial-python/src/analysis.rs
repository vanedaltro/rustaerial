//! Steady flights, linear models and sweeps of a simulation. Requests and results are JSON.

use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{RecvTimeoutError, channel};
use std::thread;

use pyo3::prelude::*;
use rustaerial_session::{Analysis, FileRequest, Session, SessionError};
use serde::Serialize;
use serde::de::DeserializeOwned;

use crate::errors::{EngineError, RequestError, from_session, to_json};
use crate::simulation::{LOOK, Simulation};

/// What `trim` gives.
#[derive(Serialize)]
struct Trimmed {
    trim: rustaerial_session::TrimSummary,
    file: Option<PathBuf>,
}

fn request<T: DeserializeOwned>(text: &str) -> PyResult<T> {
    serde_json::from_str(text).map_err(|error| RequestError::new_err(error.to_string()))
}

impl Simulation {
    /// Works on another thread, because only this one hears of Ctrl-C. That ends the work.
    fn analyse<R: Send>(
        &self,
        py: Python<'_>,
        work: impl FnOnce(&mut Session, &Analysis<'_>) -> Result<R, SessionError> + Send,
    ) -> PyResult<R> {
        let mut session = self.0.lock()?;
        let session = &mut *session;
        let must_stop = Arc::new(AtomicBool::new(false));
        let asked = Arc::clone(&must_stop);
        let (result, interrupted) = py.detach(|| {
            thread::scope(|scope| {
                let (done, is_done) = channel::<()>();
                let working = scope.spawn(move || {
                    // Goes away at the end, also after a panic.
                    let _done = done;
                    let must_stop = Arc::new(move || asked.load(Ordering::Relaxed));
                    work(session, &Analysis { must_stop, ..Analysis::default() })
                });
                let mut interrupted = None;
                while is_done.recv_timeout(LOOK) == Err(RecvTimeoutError::Timeout) {
                    #[allow(
                        clippy::redundant_closure_for_method_calls,
                        reason = "the method is not general enough"
                    )]
                    let looked_for = Python::attach(|py| py.check_signals());
                    if interrupted.is_none()
                        && let Err(error) = looked_for
                    {
                        must_stop.store(true, Ordering::Relaxed);
                        interrupted = Some(error);
                    }
                }
                (working.join(), interrupted)
            })
        });
        if let Some(error) = interrupted {
            return Err(error);
        }
        let result = result.map_err(|_| EngineError::new_err("the analysis has failed"))?;
        result.map_err(|error| from_session(&error))
    }
}

/// See `Simulation::trim`.
pub fn trim(
    simulation: &Simulation,
    py: Python<'_>,
    request: &str,
    begin: bool,
    file: Option<FileRequest>,
) -> PyResult<String> {
    let request = self::request(request)?;
    let trimmed = simulation.analyse(py, move |session, analysis| {
        let trimmed = session.trim(&request, analysis)?;
        let is_steady = trimmed.summary.is_steady;
        let file = file.filter(|_| is_steady);
        let file = file.map(|file| trimmed.start.write(&file, analysis)).transpose()?;
        if begin && is_steady {
            session.begin(&trimmed.start, analysis)?;
        }
        Ok(Trimmed { trim: trimmed.summary, file })
    })?;
    to_json(&trimmed)
}

/// See `Simulation::linearize`.
pub fn linearize(simulation: &Simulation, py: Python<'_>, request: &str) -> PyResult<String> {
    let request = self::request(request)?;
    let linear =
        simulation.analyse(py, move |session, analysis| session.linearize(&request, analysis))?;
    to_json(&linear)
}

/// See `Simulation::sweep`.
pub fn sweep(
    simulation: &Simulation,
    py: Python<'_>,
    request: &str,
    file: Option<FileRequest>,
) -> PyResult<String> {
    let request = self::request(request)?;
    let sweep = simulation
        .analyse(py, move |session, analysis| session.sweep(&request, file.as_ref(), analysis))?;
    to_json(&sweep)
}
