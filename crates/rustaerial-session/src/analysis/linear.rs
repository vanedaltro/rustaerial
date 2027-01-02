//! Linear models.

use std::path::PathBuf;

use rustaerial::analysis::linear::{LinearModel, Matrix};
use rustaerial::analysis::request::{LinearRequest, TrimRequest};
use serde::{Deserialize, Serialize};

use super::trim::TrimSummary;
use super::{Analysis, FileRequest, failed};
use crate::values::reserve;
use crate::{Session, SessionError};

/// A linear model has at most this many states.
const MOST_STATES: usize = 600;
/// A column whose two sides differ by more than this share is at a corner of the forces.
const CORNER: f64 = 0.05;

/// Which linear model is asked for.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct LinearizeRequest {
    /// The steady state around which it is. Without one, it is around the present state of copy 0.
    pub trim: Option<TrimRequest>,
    /// Its states, inputs, outputs and steps.
    pub linear: LinearRequest,
    /// The time from step to step in seconds of a model in discrete time, for inputs that stay the
    /// same in between. Not together with [`LinearRequest::steps`].
    pub sampled: Option<f64>,
    /// A file for it: `.npz` for `NumPy`, `.mat` for MATLAB, Octave and `SciPy`.
    pub output: Option<FileRequest>,
}

/// A state, input or output.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Signal {
    /// Its name.
    pub name: String,
    /// Its unit, empty if it has none.
    pub unit: String,
    /// Its value where the model is.
    pub value: f64,
}

/// A way in which the vehicle moves by itself.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Mode {
    /// The real and the imaginary part of its eigenvalue.
    pub value: [f64; 2],
    /// How fast it grows, in 1/s. Below zero if it dies out. One with the eigenvalue 0 of a model
    /// in steps is gone after a single step: then this is minus infinity and `frequency` infinity,
    /// which JSON has as null.
    pub growth: f64,
    /// How fast it swings, in rad/s.
    pub swing: f64,
    /// Its natural frequency in rad/s.
    pub frequency: f64,
    /// Its share of the critical damping.
    pub damping: f64,
}

/// A linear model: `x' = a x + b u` and `y = c x + d u`, where `x`, `u` and `y` count from the
/// values of their [`Signal`]s. With a `timestep`, `x'` is the next `x` instead of its rate.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct LinearSummary {
    /// The time from step to step in seconds, or nothing in continuous time.
    pub timestep: Option<f64>,
    /// The states.
    pub states: Vec<Signal>,
    /// The inputs.
    pub inputs: Vec<Signal>,
    /// The outputs.
    pub outputs: Vec<Signal>,
    /// The matrix A, row after row.
    pub a: Vec<Vec<f64>>,
    /// The matrix B.
    pub b: Vec<Vec<f64>>,
    /// The matrix C.
    pub c: Vec<Vec<f64>>,
    /// The matrix D.
    pub d: Vec<Vec<f64>>,
    /// How fast each state changes there, which is zero in a steady state.
    pub drift: Vec<f64>,
    /// Its modes, the slowest first.
    pub modes: Vec<Mode>,
    /// An estimate of the largest error, as a share of the largest number of its column.
    pub error: f64,
    /// The states and inputs at a corner of the forces, such as that of a table. For these, no
    /// linear model is right.
    pub corners: Vec<String>,
    /// The steady state, if one was asked for.
    pub trim: Option<TrimSummary>,
    /// The file that was written.
    pub file: Option<PathBuf>,
}

impl Session {
    /// The linear model around a steady state or the present one. The session stays as it is.
    ///
    /// # Errors
    ///
    /// When the request does not fit the model, there is no such steady state, the file cannot
    /// be written, or it was told to stop.
    pub fn linearize(
        &self,
        request: &LinearizeRequest,
        analysis: &Analysis<'_>,
    ) -> Result<LinearSummary, SessionError> {
        if request.sampled.is_some() && request.linear.steps > 0 {
            return Err(SessionError::Request(
                "a linear model goes over steps of the simulation or over a time of its own, not \
                 both"
                    .into(),
            ));
        }
        let ending = request.output.as_ref().map(|file| (file, file.ending()));
        if let Some((file, _)) = ending.as_ref().filter(|(_, end)| end != "npz" && end != "mat") {
            let problem = "a linear model goes into a file that ends with .npz or .mat";
            return Err(FileRequest::refuse(&file.path, problem));
        }
        let (evaluator, mut state) = self.evaluator(0, analysis)?;
        let model = self.simulation.model();
        let count = 2 * state.velocities.len()
            + state.activations.len()
            + state.rotors.len()
            + state.properties.len();
        let size = count.min(MOST_STATES) + model.actuators().len() + request.linear.inputs.len();
        // Four matrices, and the same again for the file and the answer.
        reserve(analysis.files, (size as u64).saturating_pow(2).saturating_mul(8 * 8))?;
        let found = match &request.trim {
            Some(trim) => {
                let (trim, found) = self.find(trim, analysis)?;
                if !found.is_steady() {
                    return Err(SessionError::Request(found.to_string()));
                }
                state.clone_from(&found.state);
                Some((trim, found))
            }
            None => None,
        };
        let trim = found.as_ref().map(|(trim, _)| trim);
        let linear = request.linear.run(&evaluator, trim, &state);
        let linear = linear.and_then(|linear| match request.sampled {
            Some(step) => linear.sampled(step),
            None => Ok(linear),
        });
        let mut linear = linear.map_err(|error| failed(&error))?;
        for signal in linear.inputs.iter_mut().chain(&mut linear.outputs) {
            if signal.unit.is_empty() {
                signal.unit = self.unit_of(&signal.name);
            }
        }
        let file = match ending {
            Some((file, ending)) => {
                let content = if ending == "mat" { linear.to_mat() } else { linear.to_npz() };
                Some(file.write(&content, &self.files_read, analysis.files)?)
            }
            None => None,
        };
        let summary = found.map(|(trim, found)| self.summary(&trim, &found)).transpose()?;
        LinearSummary::new(&linear, summary, file)
    }
}

impl LinearSummary {
    fn new(
        linear: &LinearModel,
        trim: Option<TrimSummary>,
        file: Option<PathBuf>,
    ) -> Result<Self, SessionError> {
        let signals = |signals: &[rustaerial::analysis::linear::Signal]| {
            let signal = |signal: &rustaerial::analysis::linear::Signal| Signal {
                name: signal.name.clone(),
                unit: signal.unit.clone(),
                value: signal.value,
            };
            signals.iter().map(signal).collect::<Vec<_>>()
        };
        let rows =
            |matrix: &Matrix| (0..matrix.rows()).map(|row| matrix.row(row).to_vec()).collect();
        let modes = linear.modes().map_err(|error| failed(&error))?;
        let names = linear.states.iter().chain(&linear.inputs).map(|signal| &signal.name);
        let corners = names.zip(&linear.checks).filter(|(_, check)| check.corner > CORNER);
        Ok(Self {
            timestep: linear.timestep,
            states: signals(&linear.states),
            inputs: signals(&linear.inputs),
            outputs: signals(&linear.outputs),
            a: rows(&linear.a),
            b: rows(&linear.b),
            c: rows(&linear.c),
            d: rows(&linear.d),
            drift: linear.drift.clone(),
            modes: modes
                .into_iter()
                .map(|mode| Mode {
                    value: mode.value,
                    growth: mode.growth,
                    swing: mode.swing,
                    frequency: mode.frequency,
                    damping: mode.damping,
                })
                .collect(),
            error: linear.checks.iter().fold(0.0, |most: f64, check| most.max(check.error)),
            corners: corners.map(|(name, _)| name.clone()).collect(),
            trim,
            file,
        })
    }
}
