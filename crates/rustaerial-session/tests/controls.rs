//! Control systems of aircraft in a session: what can be read, changed and replaced.
//! `conformance/references/controls_with_jsbsim.py` compares them with JSBSim step by step.

mod common;

use std::path::PathBuf;

use common::systems::aircraft;
use common::{load, number, set};
use rustaerial_session::{LoadRequest, Session};

fn mule(copies: usize) -> Session {
    let path =
        concat!(env!("CARGO_MANIFEST_DIR"), "/../../conformance/jsbsim/aircraft/mule/mule.xml");
    let session = load(&LoadRequest { copies, ..LoadRequest::file(PathBuf::from(path)) });
    assert!(session.warnings().is_empty(), "{:?}", session.warnings());
    session
}

const ANGLE: &str = "fcs/elevator-pos-rad";

#[test]
fn the_stick_moves_the_elevator_as_fast_as_its_servo_can() {
    let mut session = mule(2);
    session.change(&[set("fcs/elevator-cmd-norm", "1", Some(1))]).unwrap();
    // Nothing ran yet. In the first step the servo begins where it shall be, and then it follows
    // with 1.2 rad/s.
    assert_eq!(number(&session, ANGLE, 1), 0.0);
    session.step(1).unwrap();
    assert!((number(&session, ANGLE, 1) - 0.35).abs() < 1e-12);
    session.change(&[set("fcs/elevator-cmd-norm", "-1", Some(1))]).unwrap();
    session.step(12).unwrap();
    assert!((number(&session, ANGLE, 1) - 0.23).abs() < 1e-12);
    session.step(120).unwrap();
    assert!((number(&session, ANGLE, 1) + 0.35).abs() < 1e-12);
    assert_eq!(number(&session, ANGLE, 0), 0.0);
    // Its nose goes up, and that of the other copy stays nearly where it was.
    assert!(
        number(&session, "attitude/theta-deg", 1) > number(&session, "attitude/theta-deg", 0) + 1.0
    );
}

#[test]
fn an_actuator_that_is_stuck_does_not_move() {
    let mut session = mule(1);
    session.change(&[set("fcs/elevator-cmd-norm", "0.5", None)]).unwrap();
    session.step(5).unwrap();
    let stuck = number(&session, ANGLE, 0);
    assert!((stuck - 0.175).abs() < 1e-12);
    session
        .change(&[
            set("fcs/elevator-servo/malfunction/fail_stuck", "1", None),
            set("fcs/elevator-cmd-norm", "-1", None),
        ])
        .unwrap();
    for _ in 0..50 {
        session.step(1).unwrap();
        assert_eq!(number(&session, ANGLE, 0), stuck);
    }
}

/// A channel at a quarter of the rate runs in every fourth step, and the others in each.
#[test]
fn a_slow_channel_runs_at_every_fourth_step() {
    let mut session = aircraft(
        "<flight_control><property>own/a</property>
          <channel name='fast'><summer name='own/fast'><input>own/a</input></summer></channel>
          <channel name='slow' execrate='4'><summer name='own/slow'><input>own/a</input></summer>
            <summer name='own/runs'><input>own/runs</input><bias>1</bias></summer></channel>
        </flight_control>",
        1,
    );
    session.step(1).unwrap();
    let (mut changes, runs) = (Vec::new(), number(&session, "own/runs", 0));
    for step in 1..=40 {
        let before = number(&session, "own/slow", 0);
        session.change(&[set("own/a", &step.to_string(), None)]).unwrap();
        session.step(1).unwrap();
        assert_eq!(number(&session, "own/fast", 0), f64::from(step));
        let now = number(&session, "own/slow", 0);
        if now != before {
            assert_eq!(now, f64::from(step));
            changes.push(step);
        }
    }
    assert_eq!(changes.len(), 10);
    assert!(changes.windows(2).all(|pair| pair[1] - pair[0] == 4), "{changes:?}");
    assert_eq!(number(&session, "own/runs", 0), runs + 10.0);
}

/// A channel whose file has no switch gets one of ours, by its name.
#[test]
fn every_channel_has_a_switch() {
    let mut session = mule(2);
    session.change(&[set("channel/pitch/execute", "0", Some(1))]).unwrap();
    session.change(&[set("fcs/elevator-cmd-norm", "0.5", None)]).unwrap();
    session.change(&[set(ANGLE, "-0.1", Some(1))]).unwrap();
    session.step(30).unwrap();
    assert!((number(&session, ANGLE, 0) - 0.175).abs() < 1e-12);
    assert_eq!(number(&session, ANGLE, 1), -0.1);
    // The channel `order` is in another section, and goes on.
    let runs = |copy| number(&session, "ap/runs", copy);
    assert!(runs(1) > 30.0 && runs(0) == runs(1));
}

/// What a policy has to do to take the place of a channel: switch it off, and write what it wrote.
#[test]
fn a_channel_can_be_replaced() {
    let mut session = aircraft(
        "<flight_control>
          <property value='1'>own/is-on</property><property value='2'>own/a</property>
          <channel name='one' execute='own/is-on'><summer name='own/order'><input>own/a</input></summer></channel>
          <channel name='two'><pure_gain name='own/b'><input>own/order</input><gain>10</gain></pure_gain></channel>
        </flight_control>",
        1,
    );
    session.step(3).unwrap();
    assert_eq!(number(&session, "own/b", 0), 20.0);
    session.change(&[set("own/is-on", "0", None), set("own/order", "5", None)]).unwrap();
    session.step(3).unwrap();
    assert_eq!((number(&session, "own/order", 0), number(&session, "own/b", 0)), (5.0, 50.0));
    session.reset().unwrap();
    session.step(1).unwrap();
    assert_eq!(number(&session, "own/b", 0), 20.0);
}
