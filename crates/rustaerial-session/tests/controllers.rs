//! Controllers that a model has for its vehicles with rotors.

mod common;

use common::{load, number, set};
use rustaerial_session::{FlyRequest, LoadRequest, Session};
use tempfile::tempdir;

const EXAMPLES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");

/// An example with this controller, or without one for an empty text.
fn flown(file: &str, controller: &str, copies: usize) -> Session {
    let text = std::fs::read_to_string(format!("{EXAMPLES}/{file}")).unwrap();
    let text = text.replace("</aerial>", &format!("{controller}</aerial>"));
    let folder = tempdir().unwrap();
    let path = folder.path().join("a.xml");
    std::fs::write(&path, text).unwrap();
    load(&LoadRequest { copies, ..LoadRequest::file(path) })
}

/// How each copy moves after this many steps: its velocity and its turn rates.
fn motion(session: &Session, body: &str, copy: usize) -> [f64; 6] {
    let parts = ["velocity/x", "velocity/y", "velocity/z"];
    let turns = ["angular_velocity/x", "angular_velocity/y", "angular_velocity/z"];
    let all: Vec<f64> = parts
        .iter()
        .chain(&turns)
        .map(|part| number(session, &format!("body/{body}/{part}"), copy))
        .collect();
    all.try_into().unwrap()
}

/// The hexarotor with a mixer and nothing else: each command does only what it says.
#[test]
fn six_rotors_are_mixed_from_their_places_alone() {
    let mixer = "<controller name='mix' body='chassis' level='mixer'/>";
    let mut session = flown("hexarotor.xml", mixer, 5);
    // It carries itself, and each copy is told one thing more. Nothing is so strong that a rotor
    // comes to its limit.
    let weight = 2.4 * 9.81;
    session.change(&[set("controller/mix/thrust", &weight.to_string(), None)]).unwrap();
    // Until the speeds of the rotors stay as they are, which takes a fifth of a second.
    let more = [(1, "thrust", weight + 2.0), (2, "torque_x", 0.02), (3, "torque_y", 0.02)];
    for (copy, name, value) in more.into_iter().chain([(4, "torque_z", 0.02)]) {
        let path = format!("controller/mix/{name}");
        session.change(&[set(&path, &value.to_string(), Some(copy))]).unwrap();
    }
    session.step(150).unwrap();
    let before: Vec<_> = (0..5).map(|copy| motion(&session, "chassis", copy)).collect();
    session.step(25).unwrap();
    // The accelerations of thrust and turns, without those that all have.
    let gains: Vec<[f64; 4]> = (0..5)
        .map(|copy| {
            let after = motion(&session, "chassis", copy);
            [2, 3, 4, 5].map(|part| (after[part] - before[copy][part]) / 0.05)
        })
        .collect();
    // Their expected sizes: 2 N on 2.4 kg, and 0.02 N m on the inertia.
    let expected = [2.0 / 2.4, 0.02 / 0.04, 0.02 / 0.04, 0.02 / 0.07];
    for copy in 1..5 {
        for part in 0..4 {
            let share = (gains[copy][part] - gains[0][part]) / expected[part];
            let wanted = f64::from(u8::from(part + 1 == copy));
            assert!((share - wanted).abs() < 0.01, "copy {copy}, part {part}: {share}");
        }
    }
}

/// The level, the commands, and then a value with what it shall be, how near, and after how many
/// steps.
type Level = (&'static str, &'static [(&'static str, f64)], &'static str, f64, f64, u64);

#[test]
fn each_level_reaches_what_it_is_told() {
    let cases: [Level; 5] = [
        ("rates", &[("roll_rate", 2.0)], "angular_velocity/x", 2.0, 0.1, 150),
        ("rates", &[("yaw_rate", 0.5)], "angular_velocity/z", 0.5, 0.025, 1500),
        ("velocity", &[("velocity_x", 1.5)], "velocity/x", 1.5, 0.03, 2500),
        ("position", &[("x", 1.0), ("y", -2.0), ("z", 3.0)], "position/y", -2.0, 0.02, 7500),
        ("position", &[("z", 3.0), ("heading", 1.0)], "position/z", 3.0, 0.02, 7500),
    ];
    for file in ["quadrotor.xml", "hexarotor.xml"] {
        let body = "chassis";
        for (level, commands, path, wanted, most, steps) in cases {
            let element = format!("<controller name='it' body='{body}' level='{level}'/>");
            let mut session = flown(file, &element, 1);
            let changes: Vec<_> = commands
                .iter()
                .map(|(name, value)| {
                    set(&format!("controller/it/{name}"), &value.to_string(), None)
                })
                .collect();
            session.change(&changes).unwrap();
            // High enough to fall until the rotors turn.
            session.change(&[set(&format!("body/{body}/position/z"), "20", None)]).unwrap();
            session.step(steps).unwrap();
            let found = number(&session, &format!("body/{body}/{path}"), 0);
            assert!((found - wanted).abs() < most, "{file} {level} {path}: {found}");
        }
    }
}

/// The attitude is that of the text of the command: to the right, and nose down.
#[test]
fn an_attitude_is_held() {
    let controller = "<controller name='it' body='chassis' level='attitude'/>";
    let mut session = flown("quadrotor.xml", controller, 2);
    session.change(&[set("body/chassis/position/z", "200", None)]).unwrap();
    session.change(&[set("controller/it/roll", "0.2", Some(0))]).unwrap();
    session.change(&[set("controller/it/pitch", "0.2", Some(1))]).unwrap();
    session.step(1000).unwrap();
    // To the right is towards minus y, and nose down leads forward.
    assert!(motion(&session, "chassis", 0)[1] < -2.0);
    assert!(motion(&session, "chassis", 1)[0] > 2.0);
    for (copy, path) in [(0, "attitude/x"), (1, "attitude/y")] {
        let half = number(&session, &format!("body/chassis/{path}"), copy);
        assert!((half - 0.1_f64.sin()).abs() < 0.005, "{half}");
    }
}

/// It can be switched off, and then the control values are those that somebody sets.
#[test]
fn control_values_from_outside_replace_a_controller() {
    let mut session = flown("waypoint_drone.xml", "", 2);
    session.step(1000).unwrap();
    let hover = number(&session, "actuator/m1/control", 1);
    assert!((hover - 1.2 * 9.81 / 4.0).abs() < 0.1, "{hover}");
    session.change(&[set("controller/pilot/execute", "0", Some(1))]).unwrap();
    session.change(&[set("actuator/m1/control", "1", Some(1))]).unwrap();
    session.step(5).unwrap();
    assert_eq!(number(&session, "actuator/m1/control", 1), 1.0);
    assert!(number(&session, "actuator/m1/control", 0) > 2.0);
}

/// Somebody who flies by hand does so also if the model has a controller, which would hold its
/// place otherwise.
#[test]
fn hands_come_before_the_controller_of_the_model() {
    let mut session = flown("waypoint_drone.xml", "", 1);
    session.fly(&FlyRequest::new("velocity")).unwrap();
    session.steer(&[0.5, 0.0, 0.0, 0.0]).unwrap();
    session.step(2000).unwrap();
    assert!(number(&session, "body/drone/velocity/x", 0) > 0.8);
    assert_eq!(number(&session, "controller/pilot/execute", 0), 0.0);
    session.reset().unwrap();
    assert_eq!(number(&session, "controller/pilot/execute", 0), 1.0);
    assert!(session.hover_control().unwrap().is_some());
}

/// A copy does the same alone and among others, also after a reset and a restored moment.
#[test]
fn copies_with_controllers_are_alike() {
    let places = |copy: u32| f64::from(copy) * 0.1;
    let run = |session: &mut Session, first: u32| -> Vec<[f64; 6]> {
        for copy in 0..u32::try_from(session.info().copies).unwrap() {
            let to = places(copy + first).to_string();
            let copy = usize::try_from(copy).unwrap();
            session.change(&[set("controller/pilot/x", &to, Some(copy))]).unwrap();
        }
        session.step(400).unwrap();
        (0..session.info().copies).map(|copy| motion(session, "drone", copy)).collect()
    };
    let mut all = flown("waypoint_drone.xml", "", 11);
    let first = run(&mut all, 0);
    all.reset().unwrap();
    assert_eq!(run(&mut all, 0), first);
    for copy in [0_u32, 7, 10] {
        let alone = run(&mut flown("waypoint_drone.xml", "", 1), copy);
        assert_eq!(alone[0], first[usize::try_from(copy).unwrap()]);
    }
}
