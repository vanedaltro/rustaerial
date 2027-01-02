//! Aircraft that have nothing but a control system.

use std::path::Path;

use rustaerial_session::{Change, LoadRequest, Session};
use tempfile::tempdir;

use super::{load, number};

/// More than a block of 8, so that one is not full.
pub const COPIES: usize = 11;

pub fn in_aircraft(controls: &str) -> String {
    format!(
        "<fdm_config name='a'><metrics/><ground_reactions/>
        <mass_balance><ixx>1</ixx><iyy>1</iyy><izz>1</izz><emptywt>1</emptywt></mass_balance>
        {controls}</fdm_config>"
    )
}

pub fn aircraft(controls: &str, copies: usize) -> Session {
    let folder = tempdir().unwrap();
    let path = folder.path().join("a.xml");
    std::fs::write(&path, in_aircraft(controls)).unwrap();
    let session = load(&LoadRequest { copies, ..LoadRequest::file(&path) });
    assert!(session.warnings().is_empty(), "{:?}", session.warnings());
    session
}

/// Something between -2 and 2 that changes its mind now and then.
fn signal(name: &str, input: u32, flight: u32, step: u32) -> f64 {
    let [input, flight, step] = [input, flight, step / 7].map(f64::from);
    let value = 2.0 * (1.7 * input + 0.9 * flight + 2.3 * step + 0.4).sin();
    if name.contains("switch") {
        f64::from(u8::from(value > 1.0))
    } else if name.contains("positive") {
        value.abs() + 0.1
    } else if name.contains("whole") {
        value.round()
    } else {
        value
    }
}

/// Flies 90 steps, and gives all outputs of all copies after each. The first copy gets the
/// signals of the flight `first`.
fn fly(session: &mut Session, inputs: &[String], outputs: &[String], first: u32) -> Vec<f64> {
    let copies = session.info().copies;
    let mut seen = Vec::new();
    for step in 0..90 {
        let mut changes = Vec::new();
        for (copy, flight) in (0..copies).zip(first..) {
            for (number, name) in (0..).zip(inputs) {
                let value = signal(name, number, flight, step);
                changes.push(Change { copy: Some(copy), ..Change::new(name.clone(), value) });
            }
        }
        session.change(&changes).unwrap();
        session.step(1).unwrap();
        for copy in 0..copies {
            seen.extend(outputs.iter().map(|name| number(session, name, copy)));
        }
    }
    seen
}

/// Flies the control systems of `conformance/jsbsim/controls` whose files are chosen. Each copy
/// has to do what it does alone, and everything has to begin anew after a reset.
pub fn systems_work_in_copies(is_chosen: impl Fn(&str) -> bool) {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../conformance/jsbsim/controls");
    let mut count = 0;
    for path in std::fs::read_dir(folder).unwrap().map(|entry| entry.unwrap().path()) {
        let name = path.file_name().unwrap().to_str().unwrap();
        if !is_chosen(name) {
            continue;
        }
        count += 1;
        let text = std::fs::read_to_string(&path).unwrap();
        let (_, section) = text.split_once("?>").unwrap();
        let mut all = aircraft(section, COPIES);
        let names = |start: &[&str]| -> Vec<String> {
            let names = all.values().map(|value| value.path.clone());
            names.filter(|name| start.iter().any(|start| name.starts_with(start))).collect()
        };
        let (inputs, outputs) = (names(&["in/"]), names(&["out/", "own/"]));
        assert!(!inputs.is_empty() && !outputs.is_empty(), "{name}");
        let first = fly(&mut all, &inputs, &outputs, 0);
        all.reset().unwrap();
        assert_eq!(fly(&mut all, &inputs, &outputs, 0), first, "{name} after a reset");
        for (copy, flight) in [(0, 0), (7, 7), (COPIES - 1, 10)] {
            let alone = fly(&mut aircraft(section, 1), &inputs, &outputs, flight);
            let same = first.chunks(outputs.len()).skip(copy).step_by(COPIES).flatten();
            assert!(same.eq(&alone), "{name}: copy {copy}");
        }
    }
    assert!(count >= 5, "files with control systems are missing");
}
