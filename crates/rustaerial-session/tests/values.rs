//! Names, search, reading and changing.

mod common;

use std::cell::Cell;
use std::collections::HashSet;
use std::io;

use common::{EVERYTHING, flying, load, number, quadrotor, set};
use rustaerial_session::{
    Data, Disk, Files, Length, LoadRequest, ModelSource, Session, SessionError, TableRequest,
    ValueKind, When,
};

#[test]
fn every_value_of_the_example_has_path_unit_and_description() {
    let session = load(&LoadRequest::file(quadrotor()));
    let mut paths = HashSet::new();
    for info in session.values() {
        assert!(paths.insert(&info.path), "{} appears twice", info.path);
        assert!(!info.description.is_empty(), "{}", info.path);
        let data = session.read(&info.path, 0).unwrap();
        // Only what is not a number, or belongs to a general actuator, has no unit.
        let is_general = info.path.ends_with("/gain")
            || (info.path.starts_with("actuator/") && info.path.ends_with("/bias"))
            || info.path == "earth/magnetic_field";
        if info.path.ends_with("/memory") {
            // Many numbers of different kinds.
            assert!(info.unit.is_empty() && data.numbers().unwrap().len() > 1);
            continue;
        }
        let is_number = data.numbers().is_some() && !is_general;
        assert_eq!(!info.unit.is_empty(), is_number || data == Data::Nothing, "{info:?}");
        if let Some(numbers) = data.numbers() {
            assert_eq!(numbers.len(), info.components.len().max(1), "{}", info.path);
        }
        for component in info.components {
            session.read(&format!("{}/{component}", info.path), 0).unwrap();
        }
    }
    for (path, unit, data) in [
        ("body/chassis/position", "m", Data::Vector(vec![0.0, 0.0, 1.0])),
        ("body/chassis/position/z", "m", Data::Number(1.0)),
        ("body/chassis/mass", "kg", Data::Number(1.2)),
        ("rotor/front_left/speed", "rad/s", Data::Number(0.0)),
        ("rotor/front_left/spin", "", Data::Text("cw".into())),
        ("rotor/front_left/actuator", "", Data::Text("actuator/m1".into())),
        ("rotor/front_left/battery", "", Data::Text("battery/pack".into())),
        ("rotor/front_left/motor_current_limit", "A", Data::Nothing),
        ("actuator/m1/control", "N", Data::Number(0.0)),
        ("actuator/m1/control_range", "N", Data::Vector(vec![0.0, 8.0])),
        ("battery/pack/voltage", "V", Data::Number(4.0 * 4.2)),
        ("battery/pack/charge_left", "1", Data::Number(1.0)),
        ("drag/@0/coefficient", "1", Data::Number(1.1)),
        ("simulation/timestep", "s", Data::Number(0.002)),
        ("simulation/integrator", "", Data::Text("rk4".into())),
        ("simulation/steps", "1", Data::Integer(0)),
        ("air/density", "kg/m3", Data::Number(1.225)),
    ] {
        assert_eq!(session.read(path, 0).unwrap(), data, "{path}");
        let info = session.values().find(|info| path.starts_with(&info.path)).unwrap();
        assert_eq!(info.unit, unit, "{path}");
    }
}

#[test]
fn a_search_finds_all_values_of_a_battery() {
    let session = load(&LoadRequest::file(quadrotor()));
    let found = session.search("Battery");
    let all = session.values().filter(|info| info.path.starts_with("battery/pack/"));
    for info in all {
        assert!(found.contains(&info), "{}", info.path);
        assert_ne!(info.unit, "");
    }
    let paths = |text| session.search(text).iter().map(|info| &info.path).collect::<Vec<_>>();
    assert_eq!(paths("front_left SPEED rad/s/V"), ["rotor/front_left/motor_speed_constant"]);
    assert_eq!(paths("no such thing").len(), 0);
    assert_eq!(paths("").len(), session.values().len());
}

#[test]
fn difficult_names_have_paths_of_their_own() {
    let session = load(&LoadRequest::text(EVERYTHING));
    let texts = |path| match session.read(path, 0) {
        Ok(Data::Text(text)) => text,
        other => panic!("{path}: {other:?}"),
    };
    // The same name for a body, a joint, an actuator and a battery.
    number(&session, "body/arm/mass", 0);
    number(&session, "joint/arm/damping", 0);
    number(&session, "actuator/arm/control", 0);
    number(&session, "battery/arm/voltage", 0);
    // A slash in a name, and elements without one, which have their number in the model.
    number(&session, "rotor/left%2Ffront/speed", 0);
    number(&session, "body/@2/mass", 0);
    assert_eq!(texts("joint/@0/kind"), "free");
    assert_eq!(texts("joint/@2/kind"), "hinge");
    assert_eq!(texts("actuator/@1/target"), "joint/slide");
    assert_eq!(texts("actuator/between/reference"), "body/arm");
    // Units follow from what an actuator does.
    for (actuator, unit) in [
        ("arm", "N"),
        ("@1", "m"),
        ("exact", "N*m"),
        ("integrator", "m/s"),
        ("between", ""),
        ("own", "N"),
    ] {
        let path = format!("actuator/{actuator}/control");
        let info = session.values().find(|info| info.path == path).unwrap();
        assert_eq!(info.unit, unit, "{path}");
    }
}

#[test]
fn a_wrong_path_is_an_error_with_a_suggestion() {
    let session = load(&LoadRequest::file(quadrotor()));
    let error = session.read("body/chasis/mass", 0).unwrap_err();
    let text = "there is no value 'body/chasis/mass'; did you mean 'body/chassis/mass'?";
    assert_eq!(error.to_string(), text);
    for path in ["", "/", "body", "body/chassis", "body/chassis/position/w", "*"] {
        assert!(matches!(session.read(path, 0), Err(SessionError::UnknownValue { .. })), "{path}");
    }
    assert!(session.read("body/chassis/mass", 1).is_err());
}

#[test]
fn bodies_on_joints_move_as_in_mujoco() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/arm.xml");
    let request = LoadRequest { keyframe: Some("moving".into()), ..LoadRequest::file(path) };
    let session = load(&request);
    let expected: std::collections::BTreeMap<String, Vec<f64>> =
        serde_json::from_str(include_str!("data/arm.json")).unwrap();
    assert_eq!(expected.len(), 4);
    for (name, numbers) in expected {
        let found = session.read(&format!("body/hand/{name}"), 0).unwrap().numbers().unwrap();
        for (found, expected) in found.iter().zip(&numbers) {
            assert!((found - expected).abs() < 1e-12, "{name}: {found} {expected}");
        }
        // They follow from the joints.
        let info = session.values().find(|info| info.path == format!("body/hand/{name}"));
        assert_eq!(info.unwrap().kind, ValueKind::Derived);
        assert_eq!(info.unwrap().change, When::Never);
    }
}

/// The example with other texts in its file.
fn edited(replace: &[(&str, &str)]) -> ModelSource {
    let mut text = std::fs::read_to_string(quadrotor()).unwrap();
    for (old, new) in replace {
        assert!(text.contains(old), "{old}");
        text = text.replace(old, new);
    }
    ModelSource::Text { text, path: String::new() }
}

#[test]
fn a_changed_parameter_flies_like_a_changed_file() {
    let before = std::fs::read(quadrotor()).unwrap();
    let request = flying();
    for (changes, replace) in [
        (vec![("body/chassis/mass", "1.5")], vec![("mass=\"1.2\"", "mass=\"1.5\"")]),
        (
            vec![("body/chassis/inertia", "0.02 0.03 0.04"), ("simulation/gravity/z", "-3.7")],
            vec![
                ("0.01 0.01 0.02", "0.02 0.03 0.04"),
                ("integrator=\"RK4\"", "integrator=\"RK4\" gravity=\"0 0 -3.7\""),
            ],
        ),
        (
            vec![("simulation/timestep", "0.004"), ("simulation/integrator", "euler")],
            vec![("0.002", "0.004"), ("RK4", "Euler")],
        ),
        // Speeds of rotors, voltages and the like must follow.
        (
            vec![
                ("rotor/*/thrust_coefficient", "0.09"),
                ("rotor/*/diameter", "0.3"),
                ("battery/pack/full_voltage", "21"),
                ("battery/pack/empty_voltage", "16"),
            ],
            vec![
                ("ct=\"0.11\"", "ct=\"0.09\""),
                ("diameter=\"0.24\"", "diameter=\"0.3\""),
                ("cells=\"4\"", "cells=\"5\""),
            ],
        ),
        (vec![("body/chassis/offset", "0 0 7")], vec![("pos=\"0 0 1\"", "pos=\"0 0 7\"")]),
        (vec![("actuator/m*/control_range", "0 2.92")], vec![("0 8", "0 2.92")]),
        (vec![("drag/@0/area/z", "0.5")], vec![("0.012 0.012 0.035", "0.012 0.012 0.5")]),
    ] {
        let mut changed = request.clone();
        let changes: Vec<_> = changes.iter().map(|(path, to)| set(path, to, None)).collect();
        changed.changes.extend(changes.clone());
        let mut in_file = load(&LoadRequest { model: edited(&replace), ..request.clone() });
        let mut at_load = load(&changed);
        let mut later = load(&request);
        later.change(&changes).unwrap();
        assert_eq!(at_load.model(), in_file.model());
        for session in [&mut in_file, &mut at_load, &mut later] {
            session.step(300).unwrap();
        }
        assert_eq!(at_load.states(), in_file.states(), "{replace:?}");
        assert_eq!(later.states(), in_file.states(), "{replace:?}");
        // It is still there after a reset.
        later.reset().unwrap();
        later.step(300).unwrap();
        assert_eq!(later.states(), in_file.states(), "{replace:?}");
    }
    assert_eq!(std::fs::read(quadrotor()).unwrap(), before);
}

#[test]
fn a_parameter_can_change_during_a_run() {
    let mut session = load(&flying());
    session.step(100).unwrap();
    let before = session.states().clone();
    // The state stays, and only what follows is different.
    session.change(&[set("air/wind", "5 0 0", None)]).unwrap();
    assert_eq!(session.states(), &before);
    let mut without = load(&flying());
    without.step(200).unwrap();
    session.step(100).unwrap();
    assert_eq!(session.info().steps, 200);
    let speed = |session: &Session| number(session, "body/chassis/velocity/x", 0);
    assert!(speed(&session) > speed(&without) + 0.01);

    session.change(&[set("body/chassis/mass", "2", None)]).unwrap();
    assert_eq!(number(&session, "body/chassis/mass", 0), 2.0);
    let velocity = session.read("body/chassis/velocity", 0).unwrap();
    session.change(&[set("body/chassis/mass", "3", None)]).unwrap();
    assert_eq!(session.read("body/chassis/velocity", 0).unwrap(), velocity);
    session.reset().unwrap();
    assert_eq!(number(&session, "body/chassis/mass", 0), 3.0);
    assert_eq!(session.read("air/wind/x", 0).unwrap(), Data::Number(5.0));
}

#[test]
fn values_of_the_start_stay_and_later_ones_last_until_the_reset() {
    let mut session = load(&LoadRequest { copies: 2, ..flying() });
    session
        .change(&[
            set("body/chassis/position", "1 2 3", None),
            set("body/chassis/position/z", "9", Some(1)),
            set("body/chassis/mass", "1.4", Some(1)),
            set("battery/pack/charge_used", "2700", None),
            // Any length is good enough.
            set("body/chassis/attitude", "2 0 0 0", None),
        ])
        .unwrap();
    let check = |session: &Session| {
        assert_eq!(number(session, "body/chassis/position/z", 0), 3.0);
        assert_eq!(number(session, "body/chassis/position/z", 1), 9.0);
        assert_eq!(number(session, "body/chassis/mass", 0), 1.2);
        assert_eq!(number(session, "body/chassis/mass", 1), 1.4);
        assert_eq!(number(session, "body/chassis/attitude/w", 0), 1.0);
        // Half full, and the rotors turn already.
        assert_eq!(number(session, "battery/pack/charge_left", 0), 0.5);
        let voltage = number(session, "battery/pack/voltage", 0);
        assert!((14.0..14.8).contains(&voltage), "{voltage}");
    };
    check(&session);
    session.step(50).unwrap();
    session.change(&[set("body/chassis/position/z", "50", None)]).unwrap();
    session.change(&[set("rotor/front_left/effectiveness", "0", Some(0))]).unwrap();
    session.step(50).unwrap();
    session.reset().unwrap();
    check(&session);
    assert_eq!(number(&session, "rotor/front_left/effectiveness", 0), 1.0);
    // Now it is the start again, so this belongs to it.
    session.change(&[set("body/chassis/position/z", "4", None)]).unwrap();
    session.step(1).unwrap();
    session.reset().unwrap();
    assert_eq!(number(&session, "body/chassis/position/z", 1), 4.0);
}

#[test]
fn a_battery_that_is_not_full_has_its_voltage_from_the_start() {
    let changes = vec![set("battery/pack/charge_used", "2700", None)];
    let session = load(&LoadRequest { changes, ..LoadRequest::file(quadrotor()) });
    // Half way between 4 cells of 4.2 V and of 3.2 V.
    assert!((number(&session, "battery/pack/voltage", 0) - 14.8).abs() < 1e-12);
}

#[test]
fn wrong_changes_change_nothing() {
    let mut session = load(&LoadRequest { copies: 2, ..flying() });
    session.step(3).unwrap();
    let before = session.states().clone();
    let good = set("body/chassis/position/x", "5", None);
    for (path, to, copy, expected) in [
        ("body/chassis/mass", "0", None, "needs mass"),
        ("body/chassis/mass", "0", Some(1), "needs mass"),
        ("body/chassis/mass", "-1", Some(1), "negative"),
        ("body/chassis/mass", "nan", None, "finite"),
        ("body/chassis/mass", "1 2", None, "single number"),
        ("body/chassis/mass", "heavy", None, "single number"),
        ("body/chassis/inertia", "1 1 9", None, "sum of the other two"),
        ("body/chassis/inertia/z", "9", Some(0), "sum of the other two"),
        ("body/chassis/position", "1 2", None, "3 numbers"),
        ("body/chassis/attitude", "0 0 0 0", None, "must not be zero"),
        ("body/chassis/attitude/w", "1", None, "together"),
        ("body/chassis/offset", "0 0 2", None, "before the first step"),
        ("body/chassis/mass", "2", Some(2), "there is no copy 2"),
        ("air/density", "1", Some(1), "same for all copies"),
        ("air/density", "-1", None, "not negative"),
        ("rotor/front_left/speed", "-1", None, "negative"),
        ("rotor/front_left/effectiveness", "1.5", None, "from 0 to 1"),
        ("rotor/front_left/motor_resistance", "0", None, "above zero"),
        ("rotor/front_left/battery", "battery/other", None, "structure"),
        ("actuator/m1/control_range", "8 0", None, "smaller to a larger"),
        ("battery/pack/current", "1", None, "only be read"),
        ("simulation/timestep", "0.001", None, "before the first step"),
        ("simulation/seed", "1", None, "before the first step"),
        ("simulation/actuation", "1", None, "true or false"),
        ("rotor/none/speed", "1", None, "there is no value"),
    ] {
        let changes = [good.clone(), set(path, to, copy)];
        let error = session.change(&changes).unwrap_err().to_string();
        assert!(error.contains(expected), "{path}={to}: {error}");
        assert_eq!(session.states(), &before, "{path}");
    }
    session.reset().unwrap();
    for (path, to) in [("simulation/timestep", "0"), ("simulation/integrator", "verlet")] {
        assert!(session.change(&[set(path, to, None)]).is_err(), "{path}");
    }
}

#[test]
fn patterns_change_and_read_several_values() {
    let mut session = load(&LoadRequest::file(quadrotor()));
    session.change(&[set("rotor/front_*/effectiveness", "0.5", None)]).unwrap();
    let readings = session.read_all("rotor/*/effectiveness", 0).unwrap();
    let numbers: Vec<_> = readings.iter().map(|reading| reading.data.clone()).collect();
    assert_eq!(numbers, [0.5, 1.0, 1.0, 0.5].map(Data::Number));
    // One component of a vector is not the whole vector.
    session.change(&[set("body/*/position/z", "4", None)]).unwrap();
    let position = session.read("body/chassis/position", 0).unwrap();
    assert_eq!(position, Data::Vector(vec![0.0, 0.0, 4.0]));
    let readings = session.read_all("body/chassis/position", 0).unwrap();
    assert_eq!((readings.len(), &readings[0].data), (1, &position));
    assert_eq!(session.read_all("*", 0).unwrap().len(), session.values().len());
    let json = serde_json::to_value(&readings[0]).unwrap();
    assert_eq!(json["path"], "body/chassis/position");
    assert_eq!(json["data"], serde_json::json!([0.0, 0.0, 4.0]));
}

#[test]
fn a_later_change_of_all_copies_counts_for_a_copy_with_its_own_values() {
    let center = "body/chassis/center_of_mass";
    let one = set(center, "0.01 0.02 0.03", Some(1));
    let all = set("body/chassis/center_of_mass/x", "0.05", None);
    let expected = Data::Vector(vec![0.05, 0.02, 0.03]);
    let copies = |changes| LoadRequest { copies: 2, changes, ..LoadRequest::file(quadrotor()) };
    // Together, one after the other, and with a step between them.
    let mut together = load(&copies(vec![one.clone(), all.clone()]));
    let mut apart = load(&copies(vec![one.clone()]));
    apart.change(std::slice::from_ref(&all)).unwrap();
    let mut later = load(&copies(vec![one]));
    later.step(1).unwrap();
    later.change(&[all]).unwrap();
    for session in [&mut together, &mut apart, &mut later] {
        assert_eq!(session.read(center, 1).unwrap(), expected);
        session.reset().unwrap();
        assert_eq!(session.read(center, 1).unwrap(), expected);
        assert_eq!(number(session, "body/chassis/center_of_mass/x", 0), 0.05);
    }
    // The same for a value with a single number.
    let mass = |to, copy| set("body/chassis/mass", to, copy);
    let session = load(&copies(vec![mass("2", Some(1)), mass("3", None)]));
    assert_eq!(number(&session, "body/chassis/mass", 1), 3.0);
    let session = load(&copies(vec![mass("3", None), mass("2", Some(1))]));
    assert_eq!(number(&session, "body/chassis/mass", 1), 2.0);
}

/// Allows this many questions, and this much memory.
struct Few {
    questions: Cell<u64>,
    memory: Cell<u64>,
}

impl Few {
    fn new(questions: u64, memory: u64) -> Self {
        Self { questions: Cell::new(questions), memory: Cell::new(memory) }
    }
}

impl Files for Few {
    fn read(&self, _: &str) -> io::Result<Vec<u8>> {
        Err(io::ErrorKind::NotFound.into())
    }

    fn reserve(&self, bytes: u64) -> io::Result<()> {
        let left = |all: &Cell<u64>, taken| all.get().checked_sub(taken).map(|left| all.set(left));
        let is_enough = left(&self.questions, 1).is_some() && left(&self.memory, bytes).is_some();
        if is_enough { Ok(()) } else { Err(io::Error::other("it is enough")) }
    }
}

/// Whenever somebody says that it is enough, the operation ends soon and nothing has changed.
#[test]
fn long_work_can_be_ended() {
    let mut session = load(&LoadRequest { copies: 3, ..flying() });
    let count = session.values().len() as u64;
    let asked = |work: &mut dyn FnMut(&Few) -> Result<(), SessionError>| {
        let few = Few::new(u64::MAX, u64::MAX);
        work(&few).unwrap();
        u64::MAX - few.questions.get()
    };
    let patterns = ["body/*/position/z", "*"].map(str::to_owned).to_vec();
    let table =
        TableRequest { values: patterns, rate: None, length: Length::Steps(1), memory: 1 << 24 };
    let changes = [set("body/*/position", "1 2 3", Some(1)), set("body/*/mass", "2", Some(2))];
    let start = session.states().clone();
    let search = |files: &Few| session.search_with("speed of the", files).map(drop);
    let find = |files: &Few| session.find_all_with("*", files).map(drop);
    assert!(asked(&mut { search }) >= count && asked(&mut { find }) >= count / 64);
    for few in [0, 1, count / 128] {
        assert!(search(&Few::new(few, 0)).is_err() && find(&Few::new(few, 0)).is_err());
    }
    let questions = asked(&mut |files| {
        let mut other = load(&LoadRequest { copies: 3, ..flying() });
        other.change_with(&changes, files)
    });
    assert!(questions > 2 * count / 64, "{questions}");
    for few in 0..questions {
        let error = session.change_with(&changes, &Few::new(few, u64::MAX)).unwrap_err();
        assert!(error.to_string().contains("it is enough"), "{error}");
        assert_eq!(session.states(), &start);
    }
    for few in [0, 1, count] {
        assert!(session.start_table_with(&table, &Few::new(few, 0)).is_err());
        assert!(!session.is_recording());
    }
}

/// Somebody can move a copy again and again before the start.
#[test]
fn repeated_changes_of_one_copy_need_no_more_memory() {
    let mut session = load(&LoadRequest { copies: 2, ..flying() });
    let changes = |height: &str| {
        vec![
            set("body/chassis/position", "1 2 3", Some(1)),
            set("body/chassis/position/z", height, Some(1)),
        ]
    };
    session.change(&changes("4")).unwrap();
    let bytes = session.change_bytes();
    for height in 5..100 {
        session.change(&changes(&height.to_string())).unwrap();
    }
    assert_eq!(session.change_bytes(), bytes);
    session.step(1).unwrap();
    session.reset().unwrap();
    assert_eq!(number(&session, "body/chassis/position/z", 1), 99.0);
    // What they need is asked for before.
    let error = session.change_with(&changes("4"), &Few::new(u64::MAX, bytes - 1)).unwrap_err();
    assert!(error.to_string().contains("it is enough"), "{error}");
    session.change_with(&changes("4"), &Few::new(u64::MAX, 2 * bytes)).unwrap();
}

#[test]
fn a_reset_with_a_wrong_change_leaves_everything_where_it_was() {
    let mut session = load(&flying());
    session.step(50).unwrap();
    let (states, info) = (session.states().clone(), session.info());
    let wrong = [set("body/chassis/mass", "2", None), set("body/chassis/position", "1", None)];
    assert!(session.reset_and_change_with(&wrong, &Disk).is_err());
    assert_eq!((session.states(), session.info()), (&states, info));
    // It goes on as if nobody had asked.
    let mut other = load(&flying());
    other.step(100).unwrap();
    session.step(50).unwrap();
    assert_eq!(session.states(), other.states());

    session.reset_and_change_with(&[set("simulation/seed", "7", None)], &Disk).unwrap();
    assert_eq!((session.info().seed, session.time()), (7, 0.0));
}
