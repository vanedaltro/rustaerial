//! Every number of the engine has a name. The other tests are in `tests/` and use only
//! what everybody can use.

use std::collections::HashMap;

use rustaerial::State;
use rustaerial::model::{Quantity, RandomKey};

use crate::values::fields::{ElementPaths, Owner, fields};
use crate::values::{Source, for_copies};
use crate::{Change, Data, LoadRequest, Session, ValueKind, When};

const EVERYTHING: &str = include_str!("../tests/data/everything.xml");
/// An aircraft, which is a whole model of its own.
const AIRCRAFT: &str =
    concat!(env!("CARGO_MANIFEST_DIR"), "/../../conformance/jsbsim/aircraft/brick/brick.xml");

fn everything(copies: usize) -> Session {
    let session = Session::load(&LoadRequest { copies, ..LoadRequest::text(EVERYTHING) });
    session.unwrap_or_else(|error| panic!("{error}"))
}

#[test]
fn every_number_of_the_state_has_a_name() {
    let aircraft = LoadRequest { copies: 2, ..LoadRequest::file(AIRCRAFT) };
    let sessions = vec![everything(2), Session::load(&aircraft).unwrap()];
    for quantity in Quantity::ALL {
        let is_there = sessions.iter().any(|session| quantity.size(session.model()) > 0);
        assert!(is_there, "no model has {quantity:?}");
    }
    sessions.into_iter().for_each(find_every_number);
}

fn find_every_number(mut session: Session) {
    let model = std::sync::Arc::clone(session.model());
    // A new field of the state stops this from compiling. All but these are in the
    // quantities.
    let State {
        time: _,
        time_carry: _,
        steps: _,
        key: RandomKey { seed: _, copy: _ },
        positions: _,
        velocities: _,
        activations: _,
        controls: _,
        equalities: _,
        held_places: _,
        joint_forces: _,
        body_forces: _,
        masses: _,
        rotors: _,
        batteries: _,
        warm_start: _,
        record: _,
        sensor_values: _,
        sensor_memory: _,
        sensor_faults: _,
        variation: _,
        properties: _,
        air: _,
    } = State::new(&model);
    for path in ["simulation/steps", "simulation/seed", "simulation/copy"] {
        session.read(path, 0).unwrap();
    }
    // Every number of the second copy becomes another one, which must appear somewhere.
    let mut expected = HashMap::new();
    let mut next = 1000.0;
    for_copies(session.simulation.states_mut(), Some(1), |copy| {
        for quantity in Quantity::ALL {
            let size = quantity.size(&model);
            // The world has a place for a force and a mass, but nothing reads them.
            let of_world = match quantity {
                Quantity::BodyForces | Quantity::Masses => size / model.bodies().len(),
                _ => 0,
            };
            for (index, number) in copy.quantity_mut(quantity).iter_mut().enumerate() {
                // The kind of a fault is a word, and only sensors with axes use more than one
                // number of its bias.
                let is_of_fault = quantity == Quantity::SensorFaults;
                if is_of_fault && index % 4 == 0 {
                    *number = 2.0;
                    continue;
                }
                // It is only true or false, which the end of this test looks at.
                if quantity == Quantity::Equalities {
                    *number = 1.0 - *number;
                    continue;
                }
                let is_running = |gust: &rustaerial::model::air::Gust<f64>| {
                    index == gust.place() + rustaerial::model::air::GustMemory::RUNS
                };
                if quantity == Quantity::Air && model.air().gusts.iter().any(is_running) {
                    *number = 1.0 - *number;
                    continue;
                }
                let has_axes = |sensor: usize| {
                    use rustaerial::model::SensorForm::{Distances, Numbers};
                    !matches!(model.sensors()[sensor].kind.info().form, Numbers | Distances)
                };
                *number = next;
                // Joints and tendons have no places.
                let has_places = |equality: usize| {
                    use rustaerial::model::EqualityKind::{Connect, Weld};
                    matches!(model.equalities()[equality].kind, Connect(_) | Weld { .. })
                };
                // An aircraft also keeps results of the step before, which only a step uses.
                let is_memory = |aircraft: &rustaerial::model::aircraft::Aircraft<f64>| {
                    let end = aircraft.loads.iter().filter_map(|load| load.remembered).min();
                    let named = aircraft.stored..end.unwrap_or(aircraft.numbers.end);
                    aircraft.numbers.contains(&index) && !named.contains(&index)
                };
                // What a controller learned has no name either.
                let is_learned = model.controllers().iter().any(|it| it.memory().contains(&index));
                let is_unused = (is_of_fault && index % 4 > 1 && !has_axes(index / 4))
                    || (quantity == Quantity::HeldPlaces && !has_places(index / 7))
                    || (quantity == Quantity::Properties
                        && (is_learned || model.aircraft().iter().any(is_memory)))
                    || (quantity == Quantity::Air && model.air().is_memory(index));
                if index >= of_world && !is_unused {
                    expected.insert(next.to_bits(), (quantity, index));
                }
                next += 1.0;
            }
        }
    });
    for reading in session.read_all("*", 1).unwrap() {
        for number in reading.data.numbers().unwrap_or_default() {
            expected.remove(&number.to_bits());
        }
    }
    assert!(expected.is_empty(), "without a name: {:?}", expected.values());
    // A pattern that finds nothing is an error, and an aircraft has no equalities.
    let equalities = session.read_all("equality/*/active", 1);
    let equalities = if model.equalities().is_empty() {
        assert!(equalities.is_err());
        Vec::new()
    } else {
        equalities.unwrap()
    };
    assert_eq!(equalities.len(), model.equalities().len());
    for (equality, active) in model.equalities().iter().zip(equalities) {
        assert_eq!(active.data, Data::Flag(!equality.is_active));
    }
    if model.sensors().is_empty() {
        return;
    }
    let faults = session.read_all("sensor/*/fault", 1).unwrap();
    assert_eq!(faults.len(), model.sensors().len());
    assert!(faults.iter().all(|fault| fault.data == Data::Text("dropped".into())));
}

#[test]
fn every_part_of_a_description_has_parameters() {
    let session = everything(1);
    // The names of the fields of a builder are only known from its text.
    let text = format!("{:#?}", session.builder);
    let parts: Vec<&str> = text
        .lines()
        .filter(|line| line.starts_with("    ") && !line.starts_with("     "))
        .filter_map(|line| line.trim().split_once(':').map(|(name, _)| name))
        .collect();
    // Exclusions, meshes and height fields have no numbers of their own that could change.
    let known = [
        "options",
        "air",
        "bodies",
        "actuators",
        "rotors",
        "batteries",
        "drags",
        "shapes",
        "pairs",
        "exclusions",
        "meshes",
        "height_fields",
        "sensors",
        "equalities",
        "tendons",
        "aircraft",
        "controllers",
    ];
    assert_eq!(parts, known, "a new part needs a place in `Owner` and `Values::new`");
    // The function `fields` is complete, because it takes each part apart without
    // `..`. What is left is that each part of this model is in the list.
    let has = |session: &Session, wanted: fn(&Owner) -> bool| {
        let entries = session.values.entries().iter();
        entries
            .filter(|entry| match &entry.source {
                Source::Parameter(owner, _) | Source::State { parameter: Some((owner, _)), .. } => {
                    wanted(owner)
                }
                _ => false,
            })
            .count()
    };
    let is_body = |owner: &Owner| matches!(owner, Owner::Body(_));
    assert_eq!(has(&session, is_body), 4 * 6);
    for wanted in [
        (|owner| matches!(owner, Owner::Options)) as fn(&Owner) -> bool,
        |owner| matches!(owner, Owner::Air(_)),
        |owner| matches!(owner, Owner::Joint(..)),
        |owner| matches!(owner, Owner::Ellipsoid(..)),
        |owner| matches!(owner, Owner::Actuator(_)),
        |owner| matches!(owner, Owner::Rotor(_)),
        |owner| matches!(owner, Owner::Battery(_)),
        |owner| matches!(owner, Owner::Drag(_)),
        |owner| matches!(owner, Owner::Shape(_)),
        |owner| matches!(owner, Owner::Pair(_)),
        |owner| matches!(owner, Owner::Sensor(_)),
        |owner| matches!(owner, Owner::Tendon(_)),
        |owner| matches!(owner, Owner::Equality(_)),
    ] {
        assert!(has(&session, wanted) > 0);
    }
    let paths = ElementPaths::default();
    assert!(fields(&mut (*session.builder).clone(), Owner::Rotor(99), &paths).is_empty());
}

/// One or two of each list of words.
const OTHER_WORDS: [&str; 18] = [
    "euler",
    "rk4",
    "cw",
    "ccw",
    "thrust",
    "speed",
    "off",
    "detect",
    "elliptic",
    "pyramidal",
    "min",
    "geometric",
    "series",
    "average",
    "hold",
    "linear",
    "frozen",
    "biased",
];

/// Another content of the same kind that makes sense.
fn others(data: &Data) -> Vec<Data> {
    let changed = |number: &f64| number * 1.01 + 1e-4;
    match data {
        Data::Flag(flag) => vec![Data::Flag(!flag)],
        Data::Integer(number) => vec![Data::Integer(number + 1)],
        // The second is for dates, and for times that must not be above zero.
        Data::Number(number) => {
            vec![Data::Number(changed(number)), Data::Number(number - 1e-4)]
        }
        Data::Vector(numbers) => vec![Data::Vector(numbers.iter().map(changed).collect())],
        Data::Table(_) => vec![Data::Number(0.1)],
        // One of them fits, and is not the present one.
        Data::Text(text) => OTHER_WORDS
            .into_iter()
            .filter(|word| word != text)
            .map(|word| Data::Text(word.into()))
            .collect(),
        // A range, a limit or a count.
        Data::Nothing => {
            vec![Data::Vector(vec![-0.5, 0.5]), Data::Number(30.0), Data::Integer(1)]
        }
    }
}

fn change(path: &str, to: Data, copy: Option<usize>) -> [Change; 1] {
    [Change { path: path.into(), to, copy }]
}

#[test]
fn every_parameter_changes_the_compiled_model() {
    assert!(change_each_parameter(everything(1), "") > 100);
    // These replace the values of all shapes, which then change nothing.
    let text = EVERYTHING
        .replace("<worldbody>", "<option><flag override=\"enable\"/></option><worldbody>");
    let session = Session::load(&LoadRequest::text(&text)).unwrap();
    assert_eq!(change_each_parameter(session, "contact/all/"), 4);
}

/// Changes every parameter with this beginning. Returns how many there are.
fn change_each_parameter(mut session: Session, beginning: &str) -> usize {
    let parameters: Vec<_> = session
        .values()
        .filter(|info| info.kind == ValueKind::Parameter && info.change != When::Never)
        .filter(|info| info.path != "simulation/seed" && info.path.starts_with(beginning))
        .map(|info| info.path.clone())
        .collect();
    let count = parameters.len();
    for path in parameters {
        let before = (session.read(&path, 0).unwrap(), std::sync::Arc::clone(session.model()));
        let accepted = others(&before.0)
            .into_iter()
            .find(|data| session.change(&change(&path, data.clone(), None)).is_ok());
        // The gear says which way this rotor turns.
        if path == "rotor/left%2Ffront/spin" {
            assert_eq!(accepted, None);
            continue;
        }
        assert!(accepted.is_some(), "{path} takes nothing");
        assert_ne!(session.read(&path, 0).unwrap(), before.0, "{path}");
        assert!(**session.model() != *before.1, "{path} changes nothing");
        // And back. Attitudes can differ in the last digit.
        session.change(&change(&path, before.0, None)).unwrap();
    }
    count
}

#[test]
fn every_state_and_input_changes_for_one_copy_and_for_all() {
    for steps in [0, 1] {
        let mut session = everything(3);
        session.step(steps).unwrap();
        let states: Vec<_> = session
            .values()
            .filter(|info| info.is_per_copy && info.change == When::Always)
            .map(|info| info.path.clone())
            .collect();
        for path in states {
            let read = |session: &Session, copy| session.read(&path, copy).unwrap();
            // Turbulence is different in each copy.
            let (old, last) = (read(&session, 0), read(&session, 2));
            let is_share = |path: &str| {
                let ends = ["effectiveness", "turbulence/gain", "turbulence/rhythm"];
                ends.iter().any(|end| path.ends_with(end))
            };
            let new = if is_share(&path) {
                Data::Number(0.5)
            } else if path.ends_with("/fault") {
                Data::Text("frozen".into())
            } else {
                others(&old).remove(0)
            };
            session.change(&change(&path, new, Some(1))).unwrap();
            let new = read(&session, 1);
            assert_ne!(new, old, "{path}");
            assert_eq!([read(&session, 0), read(&session, 2)], [old, last], "{path}");
            session.change(&change(&path, new.clone(), None)).unwrap();
            for copy in 0..3 {
                assert_eq!(read(&session, copy), new, "{path}");
            }
        }
    }
}

#[test]
fn a_change_can_be_for_one_copy() {
    let all = Change::for_copies("rotor/a:b/speed=5").unwrap();
    assert_eq!((all.path.as_str(), all.copy), ("rotor/a:b/speed", None));
    let one = Change::for_copies("12:body/a/position=0 0 1").unwrap();
    assert_eq!((one.path.as_str(), one.copy), ("body/a/position", Some(12)));
    assert_eq!(one.to, Data::Vector(vec![0.0, 0.0, 1.0]));
    assert!(Change::for_copies("12:body/a/position").is_err());
}
