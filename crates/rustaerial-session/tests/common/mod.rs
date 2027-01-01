// Each test program uses only some of it.
#![allow(dead_code)]

pub mod systems;

use std::path::PathBuf;

use rustaerial_session::{Change, Data, LoadRequest, Session};

pub const EVERYTHING: &str = include_str!("../data/everything.xml");

pub fn quadrotor() -> PathBuf {
    PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml"))
}

/// The example, with control values that are different for each rotor, so that it turns.
pub fn flying() -> LoadRequest {
    let controls = ["m1", "m2", "m3", "m4"].into_iter().zip([2.9, 2.95, 3.0, 2.97]);
    LoadRequest {
        changes: controls
            .map(|(name, thrust)| Change::new(format!("actuator/{name}/control"), thrust))
            .collect(),
        settle_rotors: true,
        ..LoadRequest::file(quadrotor())
    }
}

pub fn load(request: &LoadRequest) -> Session {
    Session::load(request).unwrap_or_else(|error| panic!("{error}"))
}

pub fn set(path: &str, to: &str, copy: Option<usize>) -> Change {
    Change { path: path.into(), to: Data::from_text(to), copy }
}

pub fn number(session: &Session, path: &str, copy: usize) -> f64 {
    match session.read(path, copy) {
        Ok(Data::Number(number)) => number,
        other => panic!("{path}: {other:?}"),
    }
}
