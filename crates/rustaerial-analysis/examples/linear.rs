//! Trims aircraft in straight flight and gives their linear models. Reads a line of JSON for each
//! from its input, such as
//!
//! ```json
//! {"file": "sailplane.xml", "height": 500, "speed": 25,
//!  "controls": {"fcs/elevator-pos-rad": [0, -0.5, 0.5]}}
//! ```
//!
//! and answers with a line each: the flight that it found, and the matrices. The aircraft glides
//! without sideslip, with a free climb angle, angle of attack and bank. `controls` are values of
//! the aircraft with their start and limits. They are the inputs of the linear model too. `"set"`
//! changes other values before. The states have SI units, and the three that no force depends on
//! are left out: two places, and the heading.
//!
//! With a folder after the name of the program, it also writes `linear.npz` and `linear.mat`
//! there, with the last model.
//!
//! `conformance/references/linear_with_jsbsim.py` compares the answers with JSBSim.

use std::collections::BTreeMap;
use std::env::args_os;
use std::error::Error;
use std::io::{BufRead, stdin};
use std::path::PathBuf;
use std::sync::Arc;

use rustaerial_analysis::linear::{Input, Linearization, Linearizer, Matrix, Output, Signal};
use rustaerial_analysis::{Control, Flight, Measure, Number, Trim, Trimmer};
use rustaerial_format::load_file;
use rustaerial_model::State;
use serde::Deserialize;
use serde_json::{Map, Value, json};

/// Nothing depends on these in air that is the same everywhere at a height.
const WITHOUT: [&str; 3] = ["way ahead", "way to the left", "turn to the left"];

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Question {
    file: String,
    height: f64,
    speed: f64,
    controls: BTreeMap<String, [f64; 3]>,
    #[serde(default)]
    set: BTreeMap<String, f64>,
}

fn main() {
    let folder = args_os().nth(1).map(PathBuf::from);
    for line in stdin().lock().lines() {
        let answer = line.map_err(Into::into).and_then(|line| answer(&line, folder.as_ref()));
        println!("{}", answer.unwrap_or_else(|error| json!({"error": error.to_string()})));
    }
}

fn answer(line: &str, folder: Option<&PathBuf>) -> Result<Value, Box<dyn Error>> {
    let question: Question = serde_json::from_str(line)?;
    let loaded = load_file(&question.file)?;
    let model = Arc::new(loaded.model);
    let aircraft = loaded.builder.aircraft().first().ok_or("the file has no aircraft")?;
    let control = |name: &str| Control::property(&model, 0, aircraft, name);
    let mut trim = Trim::new(&model, 1, Flight::glide(question.speed));
    trim.controls.clear();
    let mut asked = Linearization::new(&model);
    asked.inputs.clear();
    for (name, value) in &question.set {
        trim.controls.push(control(name)?.with_value(Number::Given(*value)));
    }
    for (name, [start, lower, upper]) in &question.controls {
        let control = control(name)?.with_value(Number::free(*start, *lower, *upper));
        asked.inputs.push(Input::new(control.clone(), ""));
        trim.controls.push(control);
    }
    let mut start = State::new(&*model);
    start.positions[2] = question.height;
    let found = Trimmer::new(Arc::clone(&model), &trim)?.find(&start)?;
    asked.states.retain(|state| !WITHOUT.contains(&state.name.as_str()));
    asked.outputs = vec![
        Output::new("airspeed", "m/s", 1, Measure::Airspeed),
        Output::new("angle of attack", "rad", 1, Measure::AngleOfAttack),
        Output::new("sideslip", "rad", 1, Measure::Sideslip),
        Output::new("roll", "rad", 1, Measure::Roll),
        Output::new("pitch", "rad", 1, Measure::Pitch),
    ];
    let linear = Linearizer::new(Arc::clone(&model), &asked)?.at(&found.state)?;
    if let Some(folder) = folder {
        std::fs::write(folder.join("linear.npz"), linear.to_npz())?;
        std::fs::write(folder.join("linear.mat"), linear.to_mat())?;
    }
    let values = found.unknowns.iter().map(|value| (value.name.clone(), json!(value.value)));
    let names = |signals: &[Signal]| -> Vec<_> {
        signals.iter().map(|signal| signal.name.clone()).collect()
    };
    let rows = |matrix: &Matrix| -> Vec<_> {
        (0..matrix.rows()).map(|row| matrix.row(row).to_vec()).collect()
    };
    Ok(json!({
        "is steady": found.is_steady(),
        "text": found.to_string(),
        "gravity": model.options().gravity.norm(),
        "values": values.collect::<Map<_, _>>(),
        "states": names(&linear.states),
        "inputs": names(&linear.inputs),
        "outputs": names(&linear.outputs),
        "a": rows(&linear.a),
        "b": rows(&linear.b),
        "c": rows(&linear.c),
        "d": rows(&linear.d),
        "eigenvalues": linear.modes()?.iter().map(|mode| mode.value).collect::<Vec<_>>(),
        "drift": linear.drift,
        "errors": linear.checks.iter().map(|check| check.error).collect::<Vec<_>>(),
        "corners": linear.checks.iter().map(|check| check.corner).collect::<Vec<_>>(),
    }))
}
