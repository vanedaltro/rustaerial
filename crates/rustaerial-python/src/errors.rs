//! Which mistake becomes which exception. The classes are in `_errors.py`, where each also is
//! one of the usual exceptions of Python.

use std::mem;
use std::sync::{Mutex, MutexGuard, TryLockError};

use pyo3::prelude::*;
use rustaerial::env::EnvError;
use rustaerial_session::{Problem, SessionError};
use serde::Serialize;

mod classes {
    use pyo3::import_exception;

    import_exception!(rustaerial._errors, EngineError);
    import_exception!(rustaerial._errors, ModelError);
    import_exception!(rustaerial._errors, RecordingError);
    import_exception!(rustaerial._errors, RequestError);
    import_exception!(rustaerial._errors, TaskError);
    import_exception!(rustaerial._errors, UnknownValueError);
}

pub use classes::{EngineError, RequestError};
use classes::{ModelError, RecordingError, TaskError, UnknownValueError};

pub fn from_env(error: &EnvError) -> PyErr {
    let text = error.to_string();
    match error {
        EnvError::Task { .. } => TaskError::new_err(text),
        EnvError::Model(_) => ModelError::new_err(text),
        EnvError::Batch(_) => RequestError::new_err(text),
        EnvError::Engine(_) | EnvError::OwnTerm { .. } | EnvError::NeedsReset => {
            EngineError::new_err(text)
        }
    }
}

pub fn from_session(error: &SessionError) -> PyErr {
    let text = error.to_string();
    match error {
        SessionError::Model(problems) => match to_json(problems) {
            Ok(problems) => ModelError::new_err((text, problems)),
            Err(error) => error,
        },
        SessionError::UnknownValue { .. } => UnknownValueError::new_err(text),
        SessionError::Value { .. } | SessionError::Request(_) => RequestError::new_err(text),
        SessionError::Recording { .. } | SessionError::File { .. } => RecordingError::new_err(text),
        SessionError::Graphics(_) | SessionError::Engine(_) => EngineError::new_err(text),
    }
}

pub fn from_model(problems: &[Problem]) -> PyErr {
    from_session(&SessionError::Model(problems.to_vec()))
}

pub fn to_json(value: &impl Serialize) -> PyResult<String> {
    serde_json::to_string(value).map_err(|error| EngineError::new_err(error.to_string()))
}

/// Something that one Python thread at a time can use.
///
/// Its threads do not survive a fork of the process, and a call would then wait for them for
/// ever. So it remembers the process.
pub struct Exclusive<T> {
    /// There until the end.
    inner: Option<Mutex<T>>,
    process: u32,
}

impl<T> Exclusive<T> {
    pub fn new(inner: T) -> Self {
        Self { inner: Some(Mutex::new(inner)), process: std::process::id() }
    }

    /// Never waits, because the other thread may need Python's lock to finish, or may be this
    /// one: a term or a signal handler that calls its own simulator.
    pub fn lock(&self) -> PyResult<MutexGuard<'_, T>> {
        let Some(inner) = self.inner.as_ref().filter(|_| !self.is_forked()) else {
            return Err(EngineError::new_err(
                "this was made before the process was forked, and its threads did not come \
                 along; make a new one here, or start processes with 'spawn'",
            ));
        };
        inner.try_lock().map_err(|error| {
            EngineError::new_err(match error {
                TryLockError::WouldBlock => {
                    "another call is still running: only one thread at a time can use this, and \
                     a term cannot use the environments that call it"
                }
                TryLockError::Poisoned(_) => "an earlier call panicked; make a new one",
            })
        })
    }
}

impl<T> Exclusive<T> {
    /// Whether it belongs to the process from which this one was forked.
    pub fn is_forked(&self) -> bool {
        self.process != std::process::id()
    }
}

impl<T> Drop for Exclusive<T> {
    /// To say goodbye to threads that are not there would wait for ever or crash. The parent
    /// frees its own copy, and that of this process goes when it ends.
    fn drop(&mut self) {
        if self.is_forked() {
            mem::forget(self.inner.take());
        }
    }
}
