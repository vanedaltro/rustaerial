//! A model without a task: load, step, read and change named values, record.

use std::collections::BTreeMap;
use std::ops::ControlFlow;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use pyo3::prelude::*;
use pyo3::types::PyBool;
use rustaerial_session::{
    Analysis, Change, Data, FileRequest, Length, LoadRequest, ModelSource, RecordRate,
    RecordRequest, SavedStart, Session, Speed,
};

use crate::analysis;
use crate::errors::{Exclusive, RequestError, from_session, to_json};

/// How often a run looks for Ctrl-C.
pub(crate) const LOOK: Duration = Duration::from_millis(50);

/// A model that is simulated.
#[pyclass(frozen, module = "rustaerial._engine")]
pub struct Simulation(pub(crate) Exclusive<Session>);

impl Simulation {
    fn with<R>(
        &self,
        work: impl FnOnce(&mut Session) -> Result<R, rustaerial_session::SessionError>,
    ) -> PyResult<R> {
        let mut session = self.0.lock()?;
        work(&mut session).map_err(|error| from_session(&error))
    }
}

/// The content of a value from Python.
struct Given(Data);

impl<'py> FromPyObject<'_, 'py> for Given {
    type Error = PyErr;

    fn extract(value: Borrowed<'_, 'py, PyAny>) -> PyResult<Self> {
        if value.is_none() {
            return Ok(Self(Data::Nothing));
        }
        if let Ok(flag) = value.cast::<PyBool>() {
            return Ok(Self(Data::Flag(flag.is_true())));
        }
        // The first that fits.
        let data = value.extract().map(Data::Integer);
        let data = data.or_else(|_| value.extract().map(Data::Number));
        let data = data.or_else(|_| value.extract().map(Data::Text));
        let data = data.or_else(|_| value.extract().map(Data::Vector));
        let data: Result<_, PyErr> = data.or_else(|_| value.extract().map(Data::Table));
        data.map(Self).map_err(|_| {
            let shown = value.repr().map_or_else(|_| "this".into(), |text| text.to_string());
            RequestError::new_err(format!(
                "a value is a number, a list of numbers, a text, True, False or None, not {shown}"
            ))
        })
    }
}

fn shown(py: Python<'_>, data: Data) -> PyResult<Py<PyAny>> {
    Ok(match data {
        Data::Flag(flag) => flag.into_pyobject(py)?.to_owned().into_any().unbind(),
        Data::Integer(number) => number.into_pyobject(py)?.into_any().unbind(),
        Data::Number(number) => number.into_pyobject(py)?.into_any().unbind(),
        Data::Vector(numbers) => numbers.into_pyobject(py)?.into_any().unbind(),
        Data::Table(pairs) => pairs.into_pyobject(py)?.into_any().unbind(),
        Data::Text(text) => text.into_pyobject(py)?.into_any().unbind(),
        Data::Nothing => py.None(),
    })
}

fn all(changes: Vec<(String, Given)>, copy: Option<usize>) -> Vec<Change> {
    changes.into_iter().map(|(path, Given(to))| Change { path, to, copy }).collect()
}

#[pymethods]
impl Simulation {
    /// `model` is a path, or the text of a model that would be at `text_path`.
    #[new]
    #[allow(clippy::too_many_arguments, reason = "the class in Python gives them names")]
    fn new(
        py: Python<'_>,
        model: String,
        text_path: Option<String>,
        changes: Vec<(String, Given)>,
        copies: usize,
        threads: Option<usize>,
        seed: u64,
        keyframe: Option<String>,
        settle_rotors: bool,
        strict: bool,
        start: Option<PathBuf>,
    ) -> PyResult<Self> {
        let model = match text_path {
            Some(path) => ModelSource::Text { text: model, path },
            None => ModelSource::File(PathBuf::from(model)),
        };
        let changes = all(changes, None);
        let mut request =
            LoadRequest { model, strict, copies, threads, seed, keyframe, changes, settle_rotors };
        let session = py.detach(|| {
            if let Some(path) = start {
                SavedStart::read(&path, &Analysis::default())?.put_into(&mut request)?;
            }
            Session::load(&request)
        });
        Ok(Self(Exclusive::new(session.map_err(|error| from_session(&error))?)))
    }

    /// Runs for some steps or seconds and gives the summary as JSON. Other Python threads run
    /// meanwhile, and Ctrl-C ends it after a whole step.
    fn run(
        &self,
        py: Python<'_>,
        steps: Option<u64>,
        seconds: f64,
        speed: Option<f64>,
    ) -> PyResult<String> {
        let length = steps.map_or(Length::Seconds(seconds), Length::Steps);
        let speed = speed.map_or(Speed::Fast, Speed::RealTime);
        let mut interrupted = None;
        let mut looked = Instant::now();
        let mut watch = |_: &Session| {
            if looked.elapsed() < LOOK {
                return ControlFlow::Continue(());
            }
            looked = Instant::now();
            #[allow(
                clippy::redundant_closure_for_method_calls,
                reason = "the method is not general enough"
            )]
            let looked_for = Python::attach(|py| py.check_signals());
            match looked_for {
                Ok(()) => ControlFlow::Continue(()),
                Err(error) => {
                    interrupted = Some(error);
                    ControlFlow::Break(())
                }
            }
        };
        let summary =
            py.detach(|| self.with(|session| session.run_watched(length, speed, &mut watch)));
        match interrupted {
            Some(error) => Err(error),
            None => to_json(&summary?),
        }
    }

    fn time(&self) -> PyResult<f64> {
        self.with(|session| Ok(session.time()))
    }

    fn info(&self) -> PyResult<String> {
        to_json(&self.with(|session| Ok(session.info()))?)
    }

    fn warnings(&self) -> PyResult<Vec<String>> {
        self.with(|session| Ok(session.warnings().iter().map(ToString::to_string).collect()))
    }

    fn read(&self, py: Python<'_>, path: &str, copy: usize) -> PyResult<Py<PyAny>> {
        shown(py, self.with(|session| session.read(path, copy))?)
    }

    fn read_all(
        &self,
        py: Python<'_>,
        pattern: &str,
        copy: usize,
    ) -> PyResult<BTreeMap<String, Py<PyAny>>> {
        let readings = self.with(|session| session.read_all(pattern, copy))?;
        readings.into_iter().map(|r| Ok((r.info.path, shown(py, r.data)?))).collect()
    }

    /// The same value of all copies.
    fn read_copies(&self, py: Python<'_>, path: &str) -> PyResult<Vec<Py<PyAny>>> {
        let all = self.with(|session| {
            (0..session.info().copies)
                .map(|copy| session.read(path, copy))
                .collect::<Result<Vec<_>, _>>()
        })?;
        all.into_iter().map(|data| shown(py, data)).collect()
    }

    fn change(
        &self,
        py: Python<'_>,
        changes: Vec<(String, Given)>,
        copy: Option<usize>,
    ) -> PyResult<()> {
        let changes = all(changes, copy);
        py.detach(|| self.with(|session| session.change(&changes)))
    }

    fn attach(&self, py: Python<'_>, equality: &str, copy: Option<usize>) -> PyResult<()> {
        py.detach(|| self.with(|session| session.attach(equality, copy)))
    }

    fn release(&self, py: Python<'_>, equality: &str, copy: Option<usize>) -> PyResult<()> {
        py.detach(|| self.with(|session| session.release(equality, copy)))
    }

    /// The descriptions of the values that have all these words, as JSON.
    fn search(&self, text: &str) -> PyResult<String> {
        let session = self.0.lock()?;
        to_json(&session.search(text))
    }

    fn reset(&self) -> PyResult<()> {
        self.with(Session::reset)
    }

    /// Finds a steady flight. With `begin`, all copies go there, and with `file` the start is
    /// written, both only if the flight is steady.
    fn trim(
        &self,
        py: Python<'_>,
        request: &str,
        begin: bool,
        file: Option<PathBuf>,
        overwrite: bool,
    ) -> PyResult<String> {
        let file = file.map(|path| FileRequest { path, overwrite });
        analysis::trim(self, py, request, begin, file)
    }

    /// The linear model around a steady flight or the present state.
    fn linearize(&self, py: Python<'_>, request: &str) -> PyResult<String> {
        analysis::linearize(self, py, request)
    }

    /// The steady flights over a grid.
    fn sweep(
        &self,
        py: Python<'_>,
        request: &str,
        file: Option<PathBuf>,
        overwrite: bool,
    ) -> PyResult<String> {
        let file = file.map(|path| FileRequest { path, overwrite });
        analysis::sweep(self, py, request, file)
    }

    fn set_threads(&self, threads: Option<usize>) -> PyResult<()> {
        self.with(|session| session.set_threads(threads))
    }

    fn contacts(&self, copy: usize) -> PyResult<String> {
        to_json(&self.with(|session| session.contacts(copy))?)
    }

    fn first_touch(&self, copy: usize) -> PyResult<String> {
        to_json(&self.with(|session| session.first_touch(copy))?)
    }

    fn start_recording(
        &self,
        path: PathBuf,
        values: Vec<String>,
        hertz: Option<f64>,
        every: u64,
        copies: Option<Vec<usize>>,
        overwrite: bool,
    ) -> PyResult<()> {
        let rate = hertz.map_or(RecordRate::EverySteps(every), RecordRate::Hertz);
        let request = RecordRequest { path, format: None, values, rate, copies, overwrite };
        self.with(|session| session.start_recording(&request))
    }

    fn finish_recording(&self) -> PyResult<String> {
        to_json(&self.with(Session::finish_recording)?)
    }
}
