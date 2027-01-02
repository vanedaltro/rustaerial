//! Loads aircraft, and prints their values after some steps. Reads a line of JSON for each
//! from its input, such as
//!
//! ```json
//! {"file": "brick.xml", "set": {"position/h-sl-ft": 1000}, "steps": 1, "read": ["aero/qbar-psf"]}
//! ```
//!
//! and answers with a line each. Without `read` it gives the paths and units of all values,
//! and which can be changed.
//! `"start": "reset00"` begins with these initial conditions. `"samples": 9` reads the values 9
//! more times, each after as many steps again, and gives a list of `rows`.
//! `"points": [{"aero/x": 1}, {"aero/x": 2}]` begins anew for each of them, changes those
//! values too, and gives `rows` with what is read after `steps`.
//! `"track": [{"in/a": 1}, {"in/a": 2}]` makes a step for each of them, changes those values before
//! it, and gives `rows` with what is read after it.
//! `{"file": "brick.xml", "later": ["fcs/x"]}` asks which change brings names of JSBSim that
//! have no value yet.
//! `conformance/references/with_jsbsim.py` compares the answers with JSBSim.

use std::collections::BTreeMap;
use std::io::{BufRead, stdin};

use rustaerial::format::{Disk, load_file};
use rustaerial::model::aircraft::{AircraftSpec, Missing};
use rustaerial_session::{Change, Data, LoadRequest, Session, SessionError, When};
use serde::Deserialize;
use serde_json::{Map, Value, json};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Question {
    file: String,
    start: Option<String>,
    #[serde(default)]
    samples: u64,
    #[serde(default)]
    later: Vec<String>,
    #[serde(default)]
    set: BTreeMap<String, Data>,
    #[serde(default)]
    steps: u64,
    #[serde(default)]
    points: Vec<BTreeMap<String, Data>>,
    #[serde(default)]
    track: Vec<BTreeMap<String, Data>>,
    read: Option<Vec<String>>,
}

fn main() {
    for line in stdin().lock().lines() {
        let line = line.expect("the input is text");
        let question = serde_json::from_str(&line).map_err(|error| error.to_string());
        let answer =
            question.and_then(|question| answer(question).map_err(|error| error.to_string()));
        println!("{}", answer.unwrap_or_else(|error| json!({ "error": error })));
    }
}

fn answer(question: Question) -> Result<Value, SessionError> {
    if !question.later.is_empty() {
        let loaded = load_file(&question.file).expect("it was loaded before");
        let AircraftSpec { mut properties, ground, .. } = loaded.builder.aircraft()[0].clone();
        let names = question.later.into_iter();
        let changes = names.map(|name| {
            let change = match properties.find(&name, &ground.contacts) {
                Err(Missing::Later(change)) => Some(change),
                Err(Missing::Unknown) => None,
                Ok(_) => Some("a function uses it"),
            };
            (name, json!(change))
        });
        return Ok(json!({ "later": Map::from_iter(changes) }));
    }
    let changes = changes_of(question.set);
    let request =
        LoadRequest { changes, keyframe: question.start, ..LoadRequest::file(question.file) };
    let mut session = Session::load(&request)?;
    if !question.points.is_empty() {
        let paths = question.read.unwrap_or_default();
        let mut rows = Vec::new();
        for point in question.points {
            session.reset_and_change_with(&changes_of(point), &Disk)?;
            if question.steps > 0 {
                session.step(question.steps)?;
            }
            rows.push(read(&session, &paths));
        }
        return Ok(json!({ "rows": rows }));
    }
    let mut failed = question.steps > 0 && !session.step(question.steps)?.failures.is_empty();
    let warnings: Vec<_> = session.warnings().iter().map(ToString::to_string).collect();
    let Some(paths) = &question.read else {
        let values = session.values().map(|info| (info.path.clone(), json!(info.unit)));
        let values = Map::from_iter(values);
        let writable = session.values().filter(|info| info.change != When::Never);
        let writable: Vec<_> = writable.map(|info| &info.path).collect();
        return Ok(json!({
            "warnings": warnings, "failed": failed, "values": values, "writable": writable
        }));
    };
    let values = read(&session, paths);
    let mut rows = Vec::new();
    for _ in 0..question.samples {
        failed |= !session.step(question.steps)?.failures.is_empty();
        rows.push(read(&session, paths));
    }
    for values in question.track {
        session.change(&changes_of(values))?;
        failed |= !session.step(1)?.failures.is_empty();
        rows.push(read(&session, paths));
    }
    Ok(json!({ "warnings": warnings, "failed": failed, "values": values, "rows": rows }))
}

fn changes_of(values: BTreeMap<String, Data>) -> Vec<Change> {
    values.into_iter().map(|(path, to)| Change { path, to, copy: None }).collect()
}

fn read(session: &Session, paths: &[String]) -> Map<String, Value> {
    let read = |path: &String| {
        let value = match session.read(path, 0) {
            Ok(Data::Number(number)) => json!(number),
            Ok(Data::Vector(numbers)) => json!(numbers),
            _ => Value::Null,
        };
        (path.clone(), value)
    };
    paths.iter().map(read).collect()
}
