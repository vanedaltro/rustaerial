//! Compares forces and motion with what the scripts store that use `tests/data/forces.py`.

use std::collections::BTreeMap;
use std::sync::Arc;

use rustaerial_dynamics::{Workspace, forward, step};
use rustaerial_format::Loader;
use rustaerial_model::{Model, Stages, State};
use serde_json::Value;

/// A stored case, with the model of its XML at its start.
pub struct Case {
    pub title: String,
    pub model: Arc<Model<f64>>,
    pub state: State<f64>,
    pub expected: Value,
}

pub fn numbers(value: &Value) -> Vec<f64> {
    match value {
        Value::Array(values) => values.iter().flat_map(numbers).collect(),
        _ => vec![value.as_f64().unwrap()],
    }
}

/// How far two lists of numbers are apart, relative to the size of the numbers.
pub fn difference(ours: &[f64], theirs: &[f64]) -> f64 {
    assert_eq!(ours.len(), theirs.len());
    let largest = theirs.iter().fold(1.0, |most: f64, value| most.max(value.abs()));
    let differences = ours.iter().zip(theirs).map(|(a, b)| (a - b).abs() / largest);
    // Not a number counts as far apart.
    differences.fold(0.0, |most, own| if most.is_nan() || own <= most { most } else { own })
}

/// All cases of a file. Loading them must give no warning.
pub fn cases(text: &str) -> Vec<Case> {
    let all: BTreeMap<String, Value> = serde_json::from_str(text).unwrap();
    let start = |(title, expected): (String, Value)| {
        let loaded = Loader::new().load_text(expected["xml"].as_str().unwrap(), "case.xml");
        let loaded = loaded.unwrap_or_else(|error| panic!("{title}: {error}"));
        let warnings: Vec<_> = loaded.warnings.messages().iter().map(ToString::to_string).collect();
        assert!(warnings.is_empty(), "{title}: {warnings:?}");
        let mut state = State::new(&loaded.model);
        let start = |name: &str| numbers(&expected["start"][name]);
        state.positions = start("positions");
        state.velocities = start("velocities");
        state.controls = start("controls");
        state.activations = start("activations");
        Case { title, model: Arc::new(loaded.model), state, expected }
    };
    all.into_iter().map(start).collect()
}

impl Case {
    fn check(&self, name: &str, ours: &[f64], theirs: &Value, tolerance: f64) {
        let theirs = numbers(theirs);
        let difference = difference(ours, &theirs);
        let title = &self.title;
        assert!(difference < tolerance, "{title}: {name} {difference:e}\n{ours:?}\n{theirs:?}");
    }

    /// The forces and accelerations at the start are those of MuJoCo.
    pub fn check_forces(&self) {
        let Self { model, state, expected, title } = self;
        let mut workspace = Workspace::new(model);
        forward(model, &Stages::new(), state, &mut workspace).unwrap();
        let theirs = &expected["constraint_forces"];
        if workspace.constraint_forces().is_empty() {
            assert!(numbers(theirs).iter().all(|force| *force == 0.0), "{title}");
        } else {
            self.check("forces", workspace.constraint_forces(), theirs, 1e-8);
        }
        self.check("accelerations", workspace.accelerations(), &expected["accelerations"], 1e-8);
        let tendons = 0..model.tendons().len();
        let lengths: Vec<_> =
            tendons.map(|number| workspace.tendon(number).unwrap().length).collect();
        self.check("tendon lengths", &lengths, &expected["tendon_lengths"], 1e-10);
    }

    /// The state after some steps is that of MuJoCo.
    pub fn check_motion(&self) {
        let Self { model, expected, title, .. } = self;
        let mut state = self.state.clone();
        let mut workspace = Workspace::new(model);
        let switches = expected["switches"].as_array().unwrap();
        for number in 0..expected["steps"].as_u64().unwrap() {
            for switch in switches.iter().filter(|switch| switch[0] == number) {
                let equality: usize = serde_json::from_value(switch[1].clone()).unwrap();
                state.equalities[equality] = switch[2].as_bool().unwrap();
            }
            step(model, &Stages::new(), &mut state, &mut workspace).unwrap();
            // The tolerance is zero, so rounding ends the search. That is a success.
            let report = workspace.solver();
            assert!(report.has_converged, "{title}, step {number}: {report:?}");
        }
        for (name, ours) in [
            ("positions", &state.positions),
            ("velocities", &state.velocities),
            ("activations", &state.activations),
            ("sensors", &state.sensor_values),
        ] {
            self.check(name, ours, &expected["end"][name], 1e-6);
        }
    }
}
