//! Loading, running, pausing, resetting.

mod common;

use std::ops::ControlFlow;
use std::sync::Arc;
use std::time::Instant;

use common::{EVERYTHING, flying, load, number, quadrotor, set};
use rustaerial::{Simulation, State};
use rustaerial_session::{Data, Length, LoadRequest, RunEnd, Session, SessionError, Speed};

#[test]
fn a_session_flies_like_the_engine_alone() {
    let mut session = load(&flying());
    session.run(Length::Seconds(2.0), Speed::Fast).unwrap();

    let model = Arc::new(rustaerial::load_file(quadrotor()).unwrap().model);
    let mut state = State::new(&model);
    state.controls.copy_from_slice(&[2.9, 2.95, 3.0, 2.97]);
    let mut simulation = Simulation::new(model, 1).unwrap();
    simulation.states_mut().store(0, &state).unwrap();
    simulation.settle_rotors().unwrap();
    simulation.step(1000).unwrap();
    assert_eq!(session.states(), simulation.states());
}

#[test]
fn pauses_steps_speeds_and_threads_do_not_change_the_result() {
    let request = |threads| LoadRequest {
        copies: 20,
        threads,
        keyframe: Some("up".into()),
        changes: vec![
            set("body/arm/velocity/x", "3", Some(7)),
            set("body/arm/mass", "1.3", Some(19)),
        ],
        ..LoadRequest::text(EVERYTHING)
    };
    let mut reference = load(&request(Some(1)));
    let summary = reference.run(Length::Steps(400), Speed::Fast).unwrap();
    assert_eq!((summary.end, summary.steps, summary.threads), (RunEnd::Completed, 400, 1));
    assert_eq!(summary.failures, []);
    assert_ne!(number(&reference, "body/arm/position/x", 7), 0.0);

    for threads in [None, Some(1), Some(3), Some(8)] {
        let mut session = load(&request(threads));
        // Paused at every chance, and continued.
        let mut left = 200;
        while left > 0 {
            let pause = &mut |_: &Session| ControlFlow::Break(());
            let summary = session.run_watched(Length::Steps(left), Speed::Fast, pause).unwrap();
            assert_eq!(summary.steps + summary.steps_left, left);
            let end = if summary.steps_left == 0 { RunEnd::Completed } else { RunEnd::Paused };
            assert_eq!(summary.end, end);
            left = summary.steps_left;
        }
        session.step(1).unwrap();
        session.step(0).unwrap();
        session.run(Length::Seconds(0.1), Speed::RealTime(4.0)).unwrap();
        session.run(Length::Steps(99), Speed::Fast).unwrap();
        assert_eq!(session.states(), reference.states(), "{threads:?}");

        // From the start again.
        session.reset().unwrap();
        assert_eq!((session.info().steps, session.time()), (0, 0.0));
        session.step(400).unwrap();
        assert_eq!(session.states(), reference.states(), "{threads:?}");
    }
}

#[test]
fn a_run_goes_as_far_as_asked() {
    let mut session = load(&flying());
    let mut run = |length| session.run(length, Speed::Fast);
    assert_eq!(run(Length::Seconds(5.0)).unwrap().steps, 2500);
    let summary = run(Length::Seconds(0.003)).unwrap();
    assert_eq!((summary.steps, summary.time), (2, 5.004));
    assert_eq!(run(Length::Seconds(0.0)).unwrap().steps, 0);
    for seconds in [-1.0, f64::NAN, f64::INFINITY, 1e300] {
        assert!(run(Length::Seconds(seconds)).is_err(), "{seconds}");
    }
    assert!(run(Length::Steps(u64::MAX)).is_err());
    for speed in [0.0, -1.0, f64::NAN] {
        assert!(session.run(Length::Steps(1), Speed::RealTime(speed)).is_err());
    }
    assert_eq!(session.info().steps, 2502);
}

#[test]
fn a_check_refuses_what_a_run_would_refuse() {
    let mut session = load(&flying());
    for (length, speed) in [
        (Length::Seconds(-1.0), Speed::Fast),
        (Length::Seconds(1e300), Speed::Fast),
        (Length::Steps(1), Speed::RealTime(0.0)),
    ] {
        let error = session.check_run(length, speed).unwrap_err();
        assert_eq!(session.run(length, speed).unwrap_err(), error);
    }
    session.check_run(Length::Steps(5), Speed::Fast).unwrap();
    assert_eq!(session.info().steps, 0);
}

#[test]
fn a_rotor_with_a_speed_of_its_own_does_not_settle() {
    let mut session = load(&flying());
    let speed = |session: &Session, name| number(session, &format!("rotor/{name}/speed"), 0);
    let settled = speed(&session, "rear_left");
    assert!(speed(&session, "front_left") > 100.0);
    session.change(&[set("rotor/front_left/speed", "0", None)]).unwrap();
    for _ in 0..2 {
        assert_eq!(speed(&session, "front_left"), 0.0);
        assert_eq!(speed(&session, "rear_left"), settled);
        session.step(5).unwrap();
        session.reset().unwrap();
    }
}

/// Only waits, so it says little about a busy machine. The test below is exact.
#[test]
fn a_run_in_real_time_is_not_faster() {
    let mut session = load(&flying());
    let started = Instant::now();
    let summary = session.run(Length::Seconds(0.4), Speed::RealTime(2.0)).unwrap();
    assert!(started.elapsed().as_secs_f64() >= 0.2);
    assert!((0.2..5.0).contains(&summary.wall_time), "{}", summary.wall_time);
    // A very slow run can be paused at any time.
    let started = Instant::now();
    let mut calls = 0;
    let pause = &mut |_: &Session| {
        calls += 1;
        if calls < 5 { ControlFlow::Continue(()) } else { ControlFlow::Break(()) }
    };
    let summary = session.run_watched(Length::Steps(10), Speed::RealTime(1e-6), pause).unwrap();
    assert_eq!((summary.end, summary.steps), (RunEnd::Paused, 1));
    assert!(started.elapsed().as_secs_f64() < 5.0);
}

#[test]
#[ignore = "takes 10 s and needs an idle machine"]
fn ten_seconds_in_real_time_take_ten_seconds() {
    let mut session = load(&flying());
    let started = Instant::now();
    session.run(Length::Seconds(10.0), Speed::RealTime(1.0)).unwrap();
    let time = started.elapsed().as_secs_f64();
    println!("{time} s");
    assert!((time - 10.0).abs() < 0.1, "{time} s");
}

#[test]
fn a_copy_that_fails_stops_alone_and_a_reset_brings_it_back() {
    let request = LoadRequest { copies: 3, ..flying() };
    let mut reference = load(&request);
    reference.step(500).unwrap();
    let mut session = load(&request);
    session.step(100).unwrap();
    session.change(&[set("body/chassis/velocity/x", "1e200", Some(1))]).unwrap();
    let summary = session.run(Length::Steps(400), Speed::Fast).unwrap();
    assert_eq!((summary.end, summary.steps), (RunEnd::Completed, 400));
    let [failure] = &summary.failures[..] else { panic!("{:?}", summary.failures) };
    assert_eq!(failure.copy, 1);
    assert!((failure.time - 0.2).abs() < 0.01, "{}", failure.time);
    for copy in [0, 2] {
        let position = |session: &Session| session.read("body/chassis/position", copy).unwrap();
        assert_eq!(position(&session), position(&reference));
    }
    session.reset().unwrap();
    assert_eq!(session.step(500).unwrap().failures, []);
    assert_eq!(session.states(), reference.states());
}

#[test]
fn a_run_ends_when_every_copy_failed() {
    let mut session = load(&flying());
    session.step(100).unwrap();
    session.change(&[set("body/chassis/velocity/x", "1e200", None)]).unwrap();
    let summary = session.run(Length::Steps(1_000_000), Speed::Fast).unwrap();
    assert_eq!(summary.end, RunEnd::Failed);
    // The last valid state, however long it took until somebody noticed.
    assert_eq!(summary.time, summary.failures[0].time);
    assert_eq!(summary.steps + summary.steps_left, 1_000_000);
    assert!(summary.steps < 10);
    assert_eq!(session.step(5).unwrap().steps, 0);
}

#[test]
fn a_keyframe_gives_the_start() {
    let request = |keyframe: &str| LoadRequest {
        keyframe: Some(keyframe.into()),
        ..LoadRequest::text(EVERYTHING)
    };
    let session = load(&request("up"));
    assert_eq!(session.info().keyframes, ["up", "@1"]);
    assert_eq!(number(&session, "body/arm/position/z", 0), 5.0);
    assert_eq!(number(&session, "joint/slide/position", 0), 0.01);
    assert_eq!(number(&session, "actuator/own/control", 0), 2.0);
    // Time begins where the keyframe says.
    let mut session = load(&request("@1"));
    assert_eq!(session.step(10).unwrap().time, 2.01);
    assert!((number(&session, "simulation/time", 0) - 2.01).abs() < 1e-12);
    let error = Session::load(&request("down")).err().unwrap();
    let text = "there is no keyframe 'down': the model has up, @1";
    assert_eq!(error, SessionError::Request(text.into()));
}

#[test]
fn mistakes_in_a_model_have_a_place() {
    let text = "<mujoco>\n<worldbody>\n<body nam=\"a\"/></worldbody></mujoco>";
    let Err(SessionError::Model(problems)) = Session::load(&LoadRequest::text(text)) else {
        panic!("it was loaded");
    };
    let problem = &problems[0];
    assert!(problem.is_error);
    assert_eq!((problem.line, problem.element.as_str()), (3, "body"));
    assert_eq!(problem.suggestion.as_deref(), Some("name"));
    assert_eq!(serde_json::to_value(problem).unwrap()["line"], 3);

    // MuJoCo itself only stores this attribute.
    let text = "<mujoco><sensor>\n<clock noise=\"1\"/></sensor></mujoco>";
    let warnings = load(&LoadRequest::text(text)).warnings().to_vec();
    assert_eq!(warnings.len(), 1, "{warnings:?}");
    assert_eq!((warnings[0].is_error, warnings[0].line), (false, 2));
    let strict = LoadRequest { strict: true, ..LoadRequest::text(text) };
    assert!(matches!(Session::load(&strict), Err(SessionError::Model(_))));
    let missing = Session::load(&LoadRequest::file("no such file.xml"));
    assert!(matches!(missing, Err(SessionError::Model(_))));
    for request in [
        LoadRequest { copies: 0, ..LoadRequest::file(quadrotor()) },
        LoadRequest { copies: usize::MAX, ..LoadRequest::file(quadrotor()) },
        LoadRequest { threads: Some(0), ..LoadRequest::file(quadrotor()) },
    ] {
        assert!(Session::load(&request).is_err());
    }
}

#[test]
fn requests_and_answers_are_plain_data() {
    let json = serde_json::json!({
        "model": { "file": quadrotor() },
        "seed": 7,
        "changes": [
            { "path": "body/chassis/mass", "to": 2 },
            { "path": "body/chassis/position", "to": [0, 0, 3.5], "copy": 0 },
            { "path": "rotor/front_left/motor_current_limit", "to": null },
        ],
    });
    let request: LoadRequest = serde_json::from_value(json).unwrap();
    let mut session = load(&request);
    assert_eq!(session.read("simulation/seed", 0).unwrap(), Data::Integer(7));
    assert_eq!(number(&session, "body/chassis/position/z", 0), 3.5);
    let summary = serde_json::to_value(session.step(5).unwrap()).unwrap();
    assert_eq!((&summary["end"], &summary["steps"]), (&"completed".into(), &5.into()));
    let info = serde_json::to_value(session.info()).unwrap();
    assert_eq!((&info["model"], &info["mass"]), (&"quadrotor".into(), &2.0.into()));
    let length: Length = serde_json::from_str("{\"seconds\": 5}").unwrap();
    assert_eq!(length, Length::Seconds(5.0));
}

/// Sessions of the apps live on another thread than the screen.
#[test]
fn a_session_can_move_to_another_thread() {
    let mut session = load(&flying());
    let time = std::thread::spawn(move || session.step(5).unwrap().time).join().unwrap();
    assert_eq!(time, 0.01);
}
