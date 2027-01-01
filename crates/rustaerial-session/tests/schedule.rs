//! Values that change during a run, above all the wind.

mod common;

use common::{EVERYTHING, flying, load, number, quadrotor, set};
use rustaerial_session::{
    LaterChange, Length, LoadRequest, RecordRate, RecordRequest, RunEnd, Session, Speed,
};

fn later(texts: &[&str]) -> Vec<LaterChange> {
    texts.iter().map(|text| LaterChange::from_text(text).unwrap()).collect()
}

fn state(session: &Session) -> Vec<f64> {
    let copy = session.states().copy(0).unwrap();
    copy.positions().iter().chain(copy.velocities().iter()).collect()
}

/// The flight is that of two runs with a change between, to the last bit, and a recording has
/// each row once.
#[test]
fn the_wind_can_change_during_a_run() {
    let folder = concat!(env!("CARGO_TARGET_TMPDIR"), "/schedule");
    std::fs::create_dir_all(folder).unwrap();
    let record = |session: &mut Session, name: &str| {
        let request = RecordRequest {
            path: format!("{folder}/{name}.csv").into(),
            format: None,
            values: vec!["air/wind".into(), "body/chassis/velocity".into()],
            rate: RecordRate::Hertz(50.0),
            copies: None,
            overwrite: true,
        };
        session.start_recording(&request).unwrap();
    };
    let mut once = load(&flying());
    record(&mut once, "once");
    let changes = later(&["0.5 air/wind=0 0 0", "0.2 air/wind=3 0 0", " 0.2  air/wind/y=-1"]);
    let summary = once.run_scheduled(Length::Seconds(1.0), Speed::Fast, &changes).unwrap();
    assert_eq!((summary.end, summary.steps, summary.steps_left), (RunEnd::Completed, 500, 0));
    assert!((summary.simulated_time - 1.0).abs() < 1e-12);

    let mut parts = load(&flying());
    record(&mut parts, "parts");
    for (steps, wind) in [(100, "3 -1 0"), (150, "0 0 0")] {
        parts.step(steps).unwrap();
        parts.change(&[set("air/wind", wind, None)]).unwrap();
    }
    parts.step(250).unwrap();
    assert_eq!(state(&once), state(&parts));
    let mut calm = load(&flying());
    calm.step(500).unwrap();
    assert_ne!(state(&once), state(&calm));

    let rows = [&mut once, &mut parts].map(|session| session.finish_recording().unwrap().rows);
    assert_eq!(rows, [51, 51]);
    let [a, b] = ["once", "parts"]
        .map(|name| std::fs::read_to_string(format!("{folder}/{name}.csv")).unwrap());
    assert_eq!(a, b);
}

/// A gust, the turbulence, the weather and the wind of one copy, all in flight.
#[test]
fn every_part_of_the_air_can_change_during_a_run() {
    let mut session = load(&LoadRequest { copies: 2, ..LoadRequest::text(EVERYTHING) });
    let names: Vec<String> = session.values().map(|info| info.path.clone()).collect();
    let gust = names.iter().find(|name| name.starts_with("gust/") && name.ends_with("/running"));
    let gust = gust.expect("the model has a gust");
    let changes = later(&[
        "0 1:air/added_wind=1 2 0",
        &format!("0.01 {gust}=true"),
        "0.01 1:air/turbulence/wind_speed=12",
        "0.02 air/turbulence/type=5",
    ]);
    session.run_scheduled(Length::Seconds(0.03), Speed::Fast, &changes).unwrap();
    assert!((number(&session, "air/added_wind/y", 1) - 2.0).abs() < 1e-12);
    assert!(number(&session, "air/added_wind/y", 0).abs() < 1e-12);
    assert!((number(&session, "air/turbulence/wind_speed", 1) - 12.0).abs() < 1e-12);
    assert!((number(&session, "air/turbulence/type", 0) - 5.0).abs() < 1e-12);
    let time = gust.replace("/running", "/time");
    assert!(number(&session, &time, 0) > 0.0);
}

/// Nothing is flown or written when a change cannot work.
#[test]
fn a_change_that_cannot_work_is_refused_before_the_first_step() {
    let mut session = load(&LoadRequest::file(quadrotor()));
    for (text, problem) in [
        ("1 air/wind=1 0 0", "not in the run"),
        ("-1 air/wind=1 0 0", "zero or more"),
        ("nan air/wind=1 0 0", "zero or more"),
        ("0.1 air/wnid=1 0 0", "air/wind"),
        ("0.1 3:body/chassis/velocity/x=1", "copy"),
        ("0.1 body/chassis/velocity/x=fast", "velocity"),
        ("0.1 simulation/timestep=0.001", "before the first step"),
        ("0.1 sensor/gyro/value=0 0 0", "only be read"),
    ] {
        let changes = later(&[text]);
        let error = session.run_scheduled(Length::Seconds(1.0), Speed::Fast, &changes);
        let error = error.expect_err(text).to_string();
        assert!(error.contains(problem), "{text}: {error}");
        assert!(session.time() == 0.0, "{text}");
    }
    for text in ["", "2", "air/wind=1 0 0", "2 air/wind"] {
        let error = LaterChange::from_text(text).unwrap_err().to_string();
        assert!(error.contains("is not of the form"), "{error}");
    }
}

/// When all copies fail, the changes after that do not come.
#[test]
fn a_failure_ends_the_run() {
    let mut session = load(&LoadRequest::file(quadrotor()));
    let changes = later(&["0.1 body/chassis/velocity/x=1e200", "0.5 body/chassis/velocity/x=0"]);
    let summary = session.run_scheduled(Length::Seconds(1.0), Speed::Fast, &changes).unwrap();
    assert_eq!(summary.end, RunEnd::Failed);
    assert_eq!((summary.failures.len(), summary.steps + summary.steps_left), (1, 500));
    assert!(session.time() < 0.2);
}
