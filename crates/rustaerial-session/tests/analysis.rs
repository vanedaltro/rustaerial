//! Trims, linear models and sweeps, and starts that are kept in files.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use rustaerial_session::{
    Analysis, AxisRequest, Change, Data, FileRequest, Kind, Length, LinearRequest,
    LinearizeRequest, LoadRequest, SavedStart, Session, Speed, SweepRequest, TrimRequest, Wanted,
    axis_from_text, wanted_from_text,
};
use tempfile::tempdir;

fn example(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples").join(name)
}

fn load(name: &str) -> Session {
    Session::load(&LoadRequest::file(example(name))).unwrap()
}

fn request(numbers: &[&str]) -> TrimRequest {
    let numbers = numbers.iter().map(|text| wanted_from_text(text).unwrap());
    TrimRequest { numbers: numbers.collect(), ..TrimRequest::default() }
}

fn number(session: &Session, path: &str) -> f64 {
    session.read(path, 0).unwrap().numbers().unwrap()[0]
}

fn state(session: &Session) -> Vec<(String, Data)> {
    let read = |reading: rustaerial_session::Reading| (reading.info.path, reading.data);
    session.read_all("*", 0).unwrap().into_iter().map(read).collect()
}

fn file(path: PathBuf) -> FileRequest {
    FileRequest { path, overwrite: false }
}

/// The largest difference between two lists of values.
#[track_caller]
fn assert_near(one: &[(String, Data)], other: &[(String, Data)], most: f64) {
    for ((path, one), (_, other)) in one.iter().zip(other) {
        match (one.numbers(), other.numbers()) {
            (Some(one), Some(other)) => {
                for (one, other) in one.iter().zip(&other) {
                    let error = (one - other).abs() / (1.0 + one.abs());
                    assert!(error <= most, "{path}: {one} and {other}");
                }
            }
            _ => assert_eq!(one, other, "{path}"),
        }
    }
}

#[test]
fn a_trimmed_vehicle_stays_as_it_is() {
    let analysis = Analysis::default();
    for (model, numbers) in [
        ("quadrotor.xml", &["speed=8"][..]),
        ("tilt_rotor.xml", &["speed=14", "tilt_servo=0..1.6"]),
        ("waypoint_drone.xml", &[]),
        (
            "aircraft/courier/courier.xml",
            &[
                "height=100",
                "speed=16",
                "sideslip=-0.2..0.2",
                "hold/pitch-rad=-1..1",
                "hold/roll-rad=-1..1",
                "hold/speed-fps=0..100",
                "hold/throttle/initial-integrator-value=0..1",
            ],
        ),
    ] {
        let mut session = load(model);
        let trimmed = session.trim(&request(numbers), &analysis).unwrap();
        assert!(trimmed.summary.is_steady, "{model}: {}", trimmed.summary.message);
        session.begin(&trimmed.start, &analysis).unwrap();
        let body = session.model().body_name(1).to_owned();
        let motion = ["attitude/w", "attitude/x", "attitude/y", "velocity/x", "velocity/z"]
            .map(|value| format!("body/{body}/{value}"));
        let before = motion.each_ref().map(|path| number(&session, path));
        session.run(Length::Seconds(2.0), Speed::Fast).unwrap();
        for (path, before) in motion.iter().zip(before) {
            let now = number(&session, path);
            assert!((now - before).abs() < 1e-3, "{model}, {path}: {before} became {now}");
        }
    }
}

#[test]
fn a_start_in_a_file_is_the_same_start() {
    let folder = tempdir().unwrap();
    let analysis = Analysis::default();
    for (model, changes, asked) in [
        ("tilt_rotor.xml", vec![Change::new("body/hull/mass", 1.9)], request(&["speed=7"])),
        (
            "aircraft/courier/courier.xml",
            vec![Change::new("simulation/timestep", 0.005)],
            request(&["height=50", "speed=16", "hold/pitch-rad=-1..1", "hold/speed-fps=0..100"]),
        ),
    ] {
        let load = LoadRequest { changes, ..LoadRequest::file(example(model)) };
        let mut session = Session::load(&load).unwrap();
        // The start may also be found in the middle of a run.
        session.step(3).unwrap();
        let start = session.trim(&asked, &analysis).unwrap().start;
        session.begin(&start, &analysis).unwrap();
        let path = folder.path().join(Path::new(model).with_extension("json").file_name().unwrap());
        start.write(&file(path.clone()), &analysis).unwrap();
        let read = SavedStart::read(&path, &analysis).unwrap();
        assert_eq!(read, start);

        // It has the changes of the parameters too, and counts for all copies.
        let mut load = LoadRequest { copies: 2, ..LoadRequest::file(example(model)) };
        read.put_into(&mut load).unwrap();
        let mut other = Session::load(&load).unwrap();
        for _ in 0..2 {
            assert_near(&state(&session), &state(&other), 0.0);
            session.step(50).unwrap();
            other.step(50).unwrap();
        }
        // Own changes count more.
        load.changes.push(Change::new("air/density_factor", 0.5));
        assert!((number(&Session::load(&load).unwrap(), "air/density_factor") - 0.5).abs() < 1e-12);
    }
}

#[test]
fn a_start_has_all_that_an_autopilot_remembers() {
    // The filters of the courier have no names of their own. Without what they remember, the
    // flight would go on in another way.
    let mut session = load("aircraft/courier/courier.xml");
    let analysis = Analysis::default();
    session
        .change(&[
            Change::new("body/courier/position/z", 80.0),
            Change::new("body/courier/velocity/x", 15.0),
        ])
        .unwrap();
    session.step(700).unwrap();
    let values = session.read_all("aircraft/courier/control_memory", 0).unwrap();
    assert!(values[0].data.numbers().unwrap().iter().any(|number| *number != 0.0));
    let changes: Vec<_> = session
        .read_all("*", 0)
        .unwrap()
        .into_iter()
        .filter(|reading| {
            reading.info.path.starts_with("aircraft/") || reading.info.path.starts_with("body/")
        })
        .filter(|reading| reading.info.change == rustaerial_session::When::Always)
        .filter(|reading| reading.info.kind != rustaerial_session::ValueKind::Derived)
        .map(|reading| Change { path: reading.info.path, to: reading.data, copy: None })
        .collect();
    let mut other = load("aircraft/courier/courier.xml");
    other.change(&changes).unwrap();
    drop(analysis);
    session.step(200).unwrap();
    other.step(200).unwrap();
    let only = |session: &Session| {
        let mut state = state(session);
        state.retain(|(path, _)| !path.starts_with("simulation/") && !path.ends_with("/time"));
        state
    };
    assert_near(&only(&session), &only(&other), 1e-9);
}

#[test]
fn wrong_starts_are_refused() {
    let folder = tempdir().unwrap();
    let analysis = Analysis::default();
    let path = folder.path().join("start.json");
    let refuse = |text: &str| {
        fs::write(&path, text).unwrap();
        SavedStart::read(&path, &analysis).unwrap_err().to_string()
    };
    assert!(refuse("{}").contains("no start that `trim` has saved"));
    assert!(refuse(r#"{"rustaerial_start": 9, "model": "", "changes": []}"#).contains("version 9"));
    let mut drone = load("quadrotor.xml");
    let start = drone.trim(&TrimRequest::default(), &analysis).unwrap().start;
    let text = start.write(&file(path.clone()), &analysis).unwrap_err().to_string();
    assert!(text.contains("exists already"), "{text}");
    let mut other = load("tilt_rotor.xml");
    let text = other.begin(&start, &analysis).unwrap_err().to_string();
    assert!(text.contains("'quadrotor'") && text.contains("'tilt_rotor'"), "{text}");
    let mut both = LoadRequest { keyframe: Some("@0".into()), ..LoadRequest::file("") };
    assert!(start.put_into(&mut both).is_err());
    drone.begin(&start, &analysis).unwrap();
}

#[test]
fn results_have_units_and_say_what_is_in_the_way() {
    let session = load("tilt_rotor.xml");
    let analysis = Analysis::default();
    let all = session.trim(&request(&["speed=7", "tilt=0..1.5", "turn rate=0.2"]), &analysis);
    let summary = all.unwrap().summary;
    assert!(summary.is_steady, "{}", summary.message);
    let unit = |name: &str| {
        let number = summary.numbers.iter().chain(&summary.flight);
        number.into_iter().find(|number| number.name == name).map(|number| &*number.unit)
    };
    for (name, expected) in [
        ("bank", "rad"),
        ("turn rate", "rad/s"),
        ("height", "m"),
        ("front_left", "N"),
        ("joint tilt", "rad"),
        ("force on joint tilt", "N*m"),
    ] {
        assert_eq!(unit(name), Some(expected), "{name}: {summary:?}");
    }
    let of_joint = summary.left.iter().find(|left| left.name == "acceleration of joint tilt");
    assert_eq!(of_joint.unwrap().unit, "rad/s^2");
    let flight = |name| summary.flight.iter().find(|number| number.name == name).unwrap().value;
    assert!((flight("turn rate") - 0.2).abs() < 1e-12 && flight("bank") < -0.1);

    let fast = session.trim(&request(&["speed=60"]), &analysis).unwrap().summary;
    assert!(!fast.is_steady && fast.limiting.is_some());
    assert!(fast.message.contains("there is no steady state"), "{}", fast.message);
    let linear = LinearizeRequest { trim: Some(request(&["speed=60"])), ..Default::default() };
    let text = session.linearize(&linear, &analysis).unwrap_err().to_string();
    assert!(text.contains("there is no steady state"), "{text}");
}

#[test]
fn a_linear_model_goes_into_files() {
    let folder = tempdir().unwrap();
    let analysis = Analysis::default();
    let session = load("quadrotor.xml");
    let ask = |ending: &str, sampled, steps| {
        let request = LinearizeRequest {
            trim: Some(request(&["speed=5"])),
            linear: LinearRequest { steps, ..LinearRequest::default() },
            sampled,
            output: Some(file(folder.path().join(ending))),
        };
        session.linearize(&request, &analysis)
    };
    let linear = ask("a.npz", None, 0).unwrap();
    assert_eq!((linear.a.len(), linear.b[0].len()), (linear.states.len(), 4));
    assert_eq!((&*linear.inputs[0].name, &*linear.inputs[0].unit), ("m1", "N"));
    assert!(linear.trim.as_ref().unwrap().is_steady && linear.error < 1e-5);
    assert_eq!(
        linear.modes.iter().filter(|mode| mode.swing > 0.0).count() * 2
            + linear.modes.iter().filter(|mode| mode.swing == 0.0).count(),
        linear.states.len()
    );
    assert!(fs::read(folder.path().join("a.npz")).unwrap().starts_with(b"PK"));
    let linear = ask("a.mat", Some(0.01), 0).unwrap();
    assert_eq!(linear.timestep, Some(0.01));
    // The name of the first matrix comes after five whole numbers.
    assert!(fs::read(folder.path().join("a.mat")).unwrap()[20..].starts_with(b"A\0"));
    // The rotors get to their speed within one step.
    let linear = ask("c.mat", None, 1).unwrap();
    let gone = linear.modes.iter().filter(|mode| mode.growth == f64::NEG_INFINITY);
    assert_eq!(gone.count(), 4, "{:?}", linear.modes);
    assert!(ask("a.txt", None, 0).unwrap_err().to_string().contains(".npz or .mat"));
    assert!(ask("b.npz", Some(0.01), 5).unwrap_err().to_string().contains("not both"));
    assert!(!folder.path().join("b.npz").exists());
}

#[test]
fn a_sweep_goes_into_a_table() {
    let folder = tempdir().unwrap();
    let session = load("tilt_rotor.xml");
    let axis = |name: &str, values: Vec<f64>| AxisRequest { name: name.into(), values };
    let request_of_speed = request(&["speed=7"]);
    let request = SweepRequest {
        trim: request(&["tilt_servo=0..1.6"]),
        axes: vec![axis("bank", vec![0.0, 0.2]), axis("speed", vec![2.0, 8.0, 14.0, 200.0])],
    };
    let output = file(folder.path().join("map.csv"));
    let sweep = session.sweep(&request, Some(&output), &Analysis::default()).unwrap();
    assert_eq!((sweep.points.len(), sweep.steady), (8, 6));
    assert_eq!(sweep.units, ["rad", "m/s"]);
    let stretches = sweep.possible.iter().map(|stretch| (stretch.at[0], stretch.from, stretch.to));
    assert_eq!(stretches.collect::<Vec<_>>(), [(0.0, 2.0, 14.0), (0.2, 2.0, 14.0)]);
    let text = fs::read_to_string(output.path).unwrap();
    let lines: Vec<_> = text.lines().collect();
    assert_eq!(lines.len(), 9);
    assert!(lines[0].starts_with("bank [rad],speed [m/s],result,power [W],"), "{}", lines[0]);
    assert!(lines[1].starts_with("0,2,steady,") && lines[4].starts_with("0,200,"), "{text}");
    let columns = lines[0].split(',').count();
    assert!(lines.iter().all(|line| line.split(',').count() == columns), "{text}");

    // A joint has a unit under its short name too.
    let tilts = SweepRequest { trim: request_of_speed, axes: vec![axis("tilt", vec![0.0, 0.3])] };
    let sweep = session.sweep(&tilts, None, &Analysis::default()).unwrap();
    assert_eq!((sweep.units, sweep.steady), (vec!["rad".to_owned()], 2));
}

#[test]
fn an_analysis_ends_when_it_is_told_to() {
    let session = load("tilt_rotor.xml");
    let analysis = Analysis { must_stop: Arc::new(|| true), ..Analysis::default() };
    let axes = vec![AxisRequest { name: "speed".into(), values: vec![0.0, 1.0] }];
    let sweep = SweepRequest { axes, ..SweepRequest::default() };
    for error in [
        session.trim(&TrimRequest::default(), &analysis).unwrap_err(),
        session.linearize(&LinearizeRequest::default(), &analysis).unwrap_err(),
        session.sweep(&sweep, None, &analysis).unwrap_err(),
    ] {
        assert!(error.to_string().contains("stop"), "{error}");
    }
}

#[test]
fn numbers_are_typed_with_limits_and_degrees() {
    let read = |text: &str| wanted_from_text(text).unwrap();
    assert_eq!(read("speed=7"), ("speed".into(), Wanted::Given(7.0)));
    assert_eq!(
        read(" climb angle = -0.1 .. 2e-1 "),
        ("climb angle".into(), Wanted::Between(-0.1, 0.2))
    );
    let (_, Wanted::Between(lower, upper)) = read("bank=-90..90deg") else { panic!() };
    assert!((upper - std::f64::consts::FRAC_PI_2).abs() < 1e-15 && lower == -upper);
    for text in ["speed", "=3", "speed=fast", "speed=1..", "speed=nan", "speed=1..inf"] {
        assert!(wanted_from_text(text).unwrap_err().to_string().contains("name=number"), "{text}");
    }
}

#[test]
fn axes_are_typed_with_a_count_or_as_a_list() {
    let values = |text: &str| axis_from_text(text).unwrap().values;
    assert_eq!(values("speed=0..3:4"), [0.0, 1.0, 2.0, 3.0]);
    assert_eq!(values("speed=5..0:2"), [5.0, 0.0]);
    assert_eq!(values("speed = 1, -2.5"), [1.0, -2.5]);
    assert!((values("bank=0..90:2deg")[1] - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
    let wrong = ["speed", "=1,2", "speed=0..3", "speed=0..3:0", "speed=0..3:9999999", "speed=1,,2"];
    for text in wrong {
        assert!(axis_from_text(text).unwrap_err().to_string().contains("name=first"), "{text}");
    }
}

#[test]
fn an_aircraft_glides_without_its_engine() {
    let session = load("aircraft/courier/courier.xml");
    let mut asked = request(&[
        "height=100",
        "speed=16",
        "hold/pitch-is-on=0",
        "hold/roll-is-on=0",
        "hold/yaw-is-on=0",
        "hold/speed-is-on=0",
        "fcs/throttle-pos-norm=0",
        "fcs/elevator-pos-rad=-0.4..0.4",
        "fcs/left-aileron-pos-rad=-0.3..0.3",
        "fcs/rudder-pos-rad=-0.3..0.3",
    ]);
    asked.kind = Kind::Glide;
    let glide = session.trim(&asked, &Analysis::default()).unwrap().summary;
    assert!(glide.is_steady, "{}", glide.message);
    let climb = glide.flight.iter().find(|number| number.name == "climb angle").unwrap();
    assert!(climb.value < -0.03, "{climb:?}");
}
