//! Learning environments, and their terms written in Python.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};

use pyo3::buffer::{Element, PyBuffer};
use pyo3::exceptions::PyException;
use pyo3::prelude::*;
use rustaerial::Loader;
use rustaerial::env::{
    BatchOptions, EnvBatch, EnvError, Field, OwnInput, OwnKind, OwnTerm, Registry, ResetMode,
    SavedBatch, Task, TermSpec, Value,
};
use rustaerial::math::Real;
use rustaerial_session::Problem;

use crate::broadcast::{Broadcast, Shown};
use crate::errors::{EngineError, RequestError, from_env, from_model};
use crate::memory::{Flag, Memory, Number, SharedBatch};

/// Reads a task and gives it back as JSON, with the settings that do not belong to a term.
#[pyfunction]
pub fn read_task(text: &str, is_toml: bool) -> PyResult<String> {
    let task = if is_toml { Task::from_toml(text) } else { Task::from_json(text) };
    task.and_then(|task| task.to_json()).map_err(|error| from_env(&error))
}

/// Many environments of one task.
#[pyclass(frozen, module = "rustaerial._engine")]
pub struct Batch {
    engine: Engine,
    /// What a term raised.
    raised: Raised,
    shown: Shown,
}

type Raised = Arc<Mutex<Option<PyErr>>>;

enum Engine {
    Single(Arc<SharedBatch<f32>>),
    Double(Arc<SharedBatch<f64>>),
}

/// The same for both sizes of numbers.
macro_rules! with {
    ($engine:expr, $batch:ident => $result:expr) => {
        match $engine {
            Engine::Single($batch) => $result,
            Engine::Double($batch) => $result,
        }
    };
}

/// A state to come back to, from `Batch.save`.
#[pyclass(frozen, module = "rustaerial._engine")]
pub struct Saved(SavedNumbers);

enum SavedNumbers {
    Single(SavedBatch<f32>),
    Double(SavedBatch<f64>),
}

/// The kind of numbers.
trait Precision: Real + Number + Element {
    fn engine(batch: EnvBatch<Self>) -> Engine;
}

impl Precision for f32 {
    fn engine(batch: EnvBatch<Self>) -> Engine {
        Engine::Single(Arc::new(SharedBatch::new(batch)))
    }
}

impl Precision for f64 {
    fn engine(batch: EnvBatch<Self>) -> Engine {
        Engine::Double(Arc::new(SharedBatch::new(batch)))
    }
}

/// A term as `_terms.py` gives it: its name, `observation`, `reward` or `end`, the names and
/// units of its numbers, its inputs as JSON, and the function that calculates it.
type PythonTerm = (String, String, Vec<(String, String)>, String, Py<PyAny>);

/// A number of an array: name, unit, scale, lowest and highest.
type PythonField = (String, String, f64, Option<f64>, Option<f64>);

/// An array: name, type of number, shape and memory.
type PythonArray = (&'static str, &'static str, Vec<usize>, Memory);

#[pymethods]
impl Batch {
    /// `task` is JSON, with the full path of the model. Also gives the warnings of the model.
    #[new]
    #[allow(clippy::too_many_arguments, reason = "the class in Python gives them names")]
    fn new(
        py: Python<'_>,
        task: &str,
        envs: usize,
        threads: Option<usize>,
        seed: u64,
        reset: &str,
        is_double: bool,
        terms: Vec<PythonTerm>,
    ) -> PyResult<Self> {
        let task = Task::from_json(task).map_err(|error| from_env(&error))?;
        let reset = match reset {
            "same_step" => ResetMode::SameStep,
            "next_step" => ResetMode::NextStep,
            "disabled" => ResetMode::Manual,
            other => {
                return Err(RequestError::new_err(format!(
                    "'autoreset' must be 'same_step', 'next_step' or 'disabled', not '{other}'"
                )));
            }
        };
        let options = BatchOptions { envs, threads, seed, reset };
        let raised = Raised::default();
        let engine = if is_double {
            make::<f64>(py, &task, &options, terms, &raised)
        } else {
            make::<f32>(py, &task, &options, terms, &raised)
        }?;
        Ok(Self { engine, raised, shown: Shown::default() })
    }

    /// All arrays.
    fn arrays(&self) -> PyResult<Vec<PythonArray>> {
        with!(&self.engine, batch => {
            let (envs, agents) = batch.call(|batch| (batch.envs(), batch.agents()))?;
            Ok(batch.memories().map(|(array, memory)| {
                let agents = array.is_per_agent.then_some(agents);
                let shape = [envs].into_iter().chain(agents).chain(array.width).collect();
                (array.name, array.number, shape, memory)
            }).collect())
        })
    }

    /// The names of the agents, reward terms, end terms and reasons.
    fn names(&self) -> PyResult<[Vec<String>; 4]> {
        with!(&self.engine, batch => batch.call(|batch| {
            let layout = batch.layout().clone();
            [layout.agents, layout.rewards, layout.ends, layout.reasons]
        }))
    }

    /// What the numbers of observations, actions and commands mean.
    fn fields(&self) -> PyResult<[Vec<PythonField>; 3]> {
        fn all(fields: &[Field]) -> Vec<PythonField> {
            let field = |field: &Field| {
                let [low, high] = field.range.map_or([None; 2], |range| range.map(Some));
                (field.name.clone(), field.unit.clone(), field.scale, low, high)
            };
            fields.iter().map(field).collect()
        }
        with!(&self.engine, batch => batch.call(|batch| {
            let layout = batch.layout();
            [all(&layout.observations), all(&layout.actions), all(&layout.commands)]
        }))
    }

    /// The task with all settings, as JSON.
    fn task(&self) -> PyResult<String> {
        with!(&self.engine, batch => batch.call(|batch| batch.task().to_json()))?
            .map_err(|error| from_env(&error))
    }

    /// How many threads work, and how many seconds an action lasts.
    fn info(&self) -> PyResult<(usize, f64)> {
        with!(&self.engine, batch => batch.call(|b| (b.threads(), b.setup().action_time)))
    }

    /// Lets every environment carry out its action. Other Python threads run meanwhile.
    fn step(&self, py: Python<'_>) -> PyResult<()> {
        let done = py.detach(|| {
            with!(&self.engine, batch => batch.call(|batch| {
                batch.step().inspect(|()| self.shown.note(batch))
            }))
        });
        self.check(py, done)
    }

    /// Lets the watchers of a broadcast see these environments from now on.
    fn show_on(&self, py: Python<'_>, broadcast: &Broadcast) -> PyResult<()> {
        py.detach(
            || with!(&self.engine, batch => batch.call(|batch| self.shown.show(broadcast, batch)))?,
        )
    }

    fn reset(&self, py: Python<'_>, seed: Option<u64>) -> PyResult<()> {
        let done = py.detach(|| with!(&self.engine, batch => batch.call(|b| b.reset(seed))));
        self.check(py, done)
    }

    #[allow(clippy::needless_pass_by_value, reason = "they come from Python")]
    fn reset_some(
        &self,
        py: Python<'_>,
        chosen: Vec<bool>,
        seeds: Option<Vec<u64>>,
    ) -> PyResult<()> {
        let done = py.detach(|| {
            with!(&self.engine, batch => batch.call(|b| b.reset_some(&chosen, seeds.as_deref())))
        });
        self.check(py, done)
    }

    fn save(&self, py: Python<'_>) -> PyResult<Saved> {
        let saved = py.detach(|| {
            Ok(match &self.engine {
                Engine::Single(batch) => {
                    batch.call(|batch| batch.save())?.map(SavedNumbers::Single)
                }
                Engine::Double(batch) => {
                    batch.call(|batch| batch.save())?.map(SavedNumbers::Double)
                }
            })
        });
        saved.and_then(|saved| saved.map(Saved).map_err(|error| from_env(&error)))
    }

    fn restore(&self, py: Python<'_>, saved: &Saved) -> PyResult<()> {
        let done = py.detach(|| match (&self.engine, &saved.0) {
            (Engine::Single(batch), SavedNumbers::Single(saved)) => {
                batch.call(|b| b.restore(saved))
            }
            (Engine::Double(batch), SavedNumbers::Double(saved)) => {
                batch.call(|b| b.restore(saved))
            }
            _ => Err(RequestError::new_err("the saved batch has another 'dtype'")),
        });
        self.check(py, done)
    }
}

impl Batch {
    fn check(&self, py: Python<'_>, done: PyResult<Result<(), EnvError>>) -> PyResult<()> {
        done?.map_err(|error| explain(py, &error, &self.raised))
    }
}

/// The exception for an error. If a term raised one, it is the cause.
fn explain(py: Python<'_>, error: &EnvError, raised: &Raised) -> PyErr {
    let raised = raised.lock().ok().and_then(|mut raised| raised.take());
    let Some(cause) = raised else { return from_env(error) };
    if !cause.is_instance_of::<PyException>(py) {
        // Such as Ctrl-C, which is no mistake of the term.
        return cause;
    }
    let error = from_env(error);
    error.set_cause(py, Some(cause));
    error
}

fn make<T: Precision>(
    py: Python<'_>,
    task: &Task,
    options: &BatchOptions,
    terms: Vec<PythonTerm>,
    raised: &Raised,
) -> PyResult<Engine> {
    let mut registry = Registry::<T>::default();
    for term in terms {
        registry.own.push(own_term(term, raised)?);
    }
    let loaded = py.detach(|| Loader::new().load_file(PathBuf::from(&task.model)));
    let problems = |report: &rustaerial::format::Report| {
        report.messages().iter().map(Problem::from).collect::<Vec<_>>()
    };
    let loaded = loaded.map_err(|error| from_model(&problems(&error.report)))?;
    for warning in problems(&loaded.warnings) {
        py.import("rustaerial._errors")?.call_method1("warn_of_model", (warning.text,))?;
    }
    let batch = py.detach(|| EnvBatch::new(task, &loaded.builder, options, registry));
    Ok(T::engine(batch.map_err(|error| explain(py, &error, raised))?))
}

fn own_term<T: Precision>(term: PythonTerm, raised: &Raised) -> PyResult<OwnTerm<T>> {
    let (name, kind, fields, inputs, function) = term;
    let kind = match kind.as_str() {
        "observation" => {
            OwnKind::Observation(fields.iter().map(|(name, unit)| Field::new(name, unit)).collect())
        }
        "reward" => OwnKind::Reward,
        _ => OwnKind::End,
    };
    let raised = Arc::clone(raised);
    let run = move |input: &OwnInput<'_, T>, out: &mut [T]| {
        Python::attach(|py| {
            call(py, &function, input, out).map_err(|error| {
                let text = error.to_string();
                if let Ok(mut raised) = raised.lock() {
                    *raised = Some(error);
                }
                text
            })
        })
    };
    Ok(OwnTerm { inputs: term_specs(&name, &inputs)?, name, kind, run: Box::new(run) })
}

fn term_specs(term: &str, inputs: &str) -> PyResult<Vec<TermSpec>> {
    let wrong =
        |problem: &str| from_env(&EnvError::task(&format!("own term '{term}', input"), problem));
    let inputs: Vec<BTreeMap<String, Value>> =
        serde_json::from_str(inputs).map_err(|error| wrong(&error.to_string()))?;
    let spec = |mut settings: BTreeMap<String, Value>| {
        let mut text = |key| match settings.remove(key) {
            Some(Value::Text(text)) => Ok(Some(text)),
            None => Ok(None),
            Some(other) => Err(wrong(&format!("'{key}' must be a text, not {other}"))),
        };
        let term = text("term")?.ok_or_else(|| wrong("'term' is missing"))?;
        let name = text("name")?.unwrap_or_default();
        Ok(TermSpec { term, name, settings })
    };
    inputs.into_iter().map(spec).collect()
}

/// Calls the function of a term. It gets copies: it may keep them, and they are small next to
/// what a call into Python takes.
fn call<T: Precision>(
    py: Python<'_>,
    function: &Py<PyAny>,
    input: &OwnInput<'_, T>,
    out: &mut [T],
) -> PyResult<()> {
    let columns: Vec<_> =
        input.columns.iter().map(|(name, at)| (name.as_str(), at.start, at.end)).collect();
    let started = input.started.map(|started| {
        Memory::of(started.iter().map(|flag| Flag::from(*flag)).collect::<Vec<_>>())
    });
    let table = Memory::of(input.table.to_vec());
    let shape = (input.envs, input.agents, input.width);
    let result = function.call1(py, (table, T::NAME, shape, columns, started))?;
    let result = PyBuffer::<T>::get(result.bind(py))?;
    if result.item_count() != out.len() {
        return Err(EngineError::new_err("a term gave an array of another size"));
    }
    result.copy_to_slice(py, out)
}
