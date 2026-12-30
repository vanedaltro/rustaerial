//! What sensors show, how their errors change, and how they fail.

mod common;

use common::{flying, load, number, quadrotor, set};
use rustaerial_session::{
    Data, Length, LoadRequest, RecordRate, RecordRequest, Session, Speed, ValueKind, When,
};

fn run(session: &mut Session, seconds: f64) {
    session.run(Length::Seconds(seconds), Speed::Fast).unwrap();
}

/// The example without the errors of its inertial sensors.
fn exact() -> LoadRequest {
    let mut request = flying();
    for errors in ["bias_deviation", "noise_density", "resolution"] {
        for name in ["accel", "gyro"] {
            let to = if errors == "resolution" { "0" } else { "0 0 0" };
            request.changes.push(set(&format!("sensor/{name}/{errors}"), to, None));
        }
    }
    request
}

#[test]
fn readings_have_names_units_and_descriptions() {
    let mut session = load(&exact());
    let found = session.search("barometer");
    let paths: Vec<_> = found.iter().map(|info| info.path.as_str()).collect();
    assert_eq!(paths, ["sensor/baro/value"]);
    for (path, unit) in [
        ("sensor/accel/value", "m/s2"),
        ("sensor/gyro/value", "rad/s"),
        ("sensor/baro/value", "Pa"),
        ("sensor/gyro/noise_density", "rad/s/sqrt(Hz)"),
        ("sensor/gyro/drift", "rad/s/sqrt(s)"),
        ("sensor/baro/age", "s"),
    ] {
        let info = session.values().find(|info| info.path == path).unwrap();
        assert_eq!(info.unit, unit, "{path}");
    }
    let info = session.values().find(|info| info.path == "sensor/accel/value").unwrap();
    let expected = (ValueKind::State, When::Never, true);
    assert_eq!((info.kind, info.change, info.is_per_copy), expected);

    // Nothing was measured before the first step, and then what was true at its start.
    let read = |session: &Session, path| session.read(path, 0).unwrap();
    assert_eq!(read(&session, "sensor/accel/value"), Data::Vector(vec![0.0; 3]));
    assert_eq!(number(&session, "sensor/accel/samples", 0), 0.0);
    session.step(1).unwrap();
    assert_eq!(number(&session, "sensor/accel/samples", 0), 1.0);
    assert_eq!(number(&session, "sensor/accel/age", 0), 0.002);
    // The rotors carry 11.82 N, and the drone has 1.2 kg.
    let up = number(&session, "sensor/accel/value/z", 0);
    assert!((up - 11.82 / 1.2).abs() < 1e-3, "{up}");
    let pressure = number(&session, "sensor/baro/value", 0);
    assert!((pressure - (101_325.0 - 12.0)).abs() < 0.1, "{pressure}");
    assert_eq!(session.info().sensors, 3);
}

/// A satellite receiver with 10 readings per second that are 0.1 s late, on a body that
/// moves with 1 m/s.
fn receiver(copies: usize) -> Session {
    let text = "<mujoco><option timestep='0.01' gravity='0 0 0'/><aerial version='1'>\
        <gps_position name='gps' site='s'/><gps_velocity name='speed' site='s'/>\
        <sensor_errors sensor='gps' rate='10 Hz' delay='100 ms'/></aerial><worldbody>\
        <body name='drone'><freejoint/><inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/>\
        <site name='s'/></body></worldbody></mujoco>";
    let changes = vec![set("body/drone/velocity", "1 0 0", None)];
    load(&LoadRequest { copies, changes, ..LoadRequest::text(text) })
}

#[test]
fn a_gps_that_fails_for_five_seconds_shows_no_new_position() {
    let mut session = receiver(2);
    let x = |session: &Session, copy| number(session, "sensor/gps/value/x", copy);
    let samples = |session: &Session, copy| number(session, "sensor/gps/samples", copy);
    run(&mut session, 2.0);
    let (last, count) = (x(&session, 0), samples(&session, 0));
    // The step that ends now began at 1.99 s, when the reading of 1.8 s was the last one
    // that had arrived.
    assert!((last - 1.8).abs() < 1e-9 && count == 19.0, "{last} {count}");

    session.change(&[set("sensor/gps/fault", "dropped", Some(0))]).unwrap();
    for _ in 0..500 {
        session.step(1).unwrap();
        assert_eq!((x(&session, 0), samples(&session, 0)), (last, count));
    }
    // It knows how old its reading is, and the other copy goes on.
    assert!((number(&session, "sensor/gps/age", 0) - 5.2).abs() < 1e-9);
    assert!((x(&session, 1) - 6.8).abs() < 1e-9);

    // The first new position is one that was measured after the failure.
    session.change(&[set("sensor/gps/fault", "none", Some(0))]).unwrap();
    let mut steps = 0;
    while samples(&session, 0) == count {
        session.step(1).unwrap();
        steps += 1;
        assert!(steps <= 21, "nothing comes back");
    }
    assert!(x(&session, 0) >= 7.0 - 1e-9, "{}", x(&session, 0));
    run(&mut session, 1.0);
    assert_eq!(x(&session, 0), x(&session, 1));
    // The failure is no part of the start.
    session.reset().unwrap();
    assert_eq!(session.read("sensor/gps/fault", 0).unwrap(), Data::Text("none".into()));
}

#[test]
fn a_sensor_can_freeze_or_get_a_larger_bias() {
    let mut session = receiver(1);
    let x = |session: &Session| number(session, "sensor/speed/value/x", 0);
    run(&mut session, 1.0);
    let bias = [set("sensor/speed/fault_bias", "0.5 0 0", None)];
    session.change(&bias).unwrap();
    session.step(1).unwrap();
    assert_eq!(x(&session), 1.0);
    session.change(&[set("sensor/speed/fault", "biased", None)]).unwrap();
    session.step(1).unwrap();
    assert_eq!(x(&session), 1.5);

    session.change(&[set("sensor/speed/fault", "none", None)]).unwrap();
    session.step(1).unwrap();
    session.change(&[set("sensor/speed/fault", "frozen", None)]).unwrap();
    session.change(&[set("body/drone/velocity/x", "3", None)]).unwrap();
    let samples = number(&session, "sensor/speed/samples", 0);
    session.step(10).unwrap();
    // It still sends, but always the same.
    assert_eq!((x(&session), number(&session, "sensor/speed/samples", 0)), (1.0, samples + 10.0));
}

#[test]
fn errors_are_parameters() {
    let mut session = load(&LoadRequest { copies: 2, ..exact() });
    let gyro = |session: &Session, copy| number(session, "sensor/gyro/value/x", copy);
    session.step(100).unwrap();
    let truth = gyro(&session, 0);
    assert_eq!(gyro(&session, 1), truth);
    // Noise during a flight, which is different for each copy.
    session.change(&[set("sensor/gyro/noise", "0.1 0.1 0.1", None)]).unwrap();
    session.step(1).unwrap();
    assert!((gyro(&session, 0) - gyro(&session, 1)).abs() > 1e-3);
    session.change(&[set("sensor/gyro/noise", "0 0 0", None)]).unwrap();
    // A bias for one copy.
    session.change(&[set("sensor/gyro/present_bias/x", "5", Some(1))]).unwrap();
    session.step(1).unwrap();
    assert!((gyro(&session, 1) - gyro(&session, 0) - 5.0).abs() < 1e-9);
    // What decides how much a copy remembers can only change at the start.
    let delay = [set("sensor/gyro/delay", "0.02", None)];
    let error = session.change(&delay).unwrap_err().to_string();
    assert!(error.contains("before the first step"), "{error}");
    session.reset().unwrap();
    session.change(&delay).unwrap();
    session.step(100).unwrap();
    assert!((number(&session, "sensor/gyro/age", 0) - 0.022).abs() < 1e-12);
    let wrong = session.change(&[set("sensor/gyro/noise/x", "-1", None)]).unwrap_err();
    assert!(wrong.to_string().contains("sensor"), "{wrong}");
}

/// A setting of one sensor can move the memory of those behind it.
#[test]
fn a_bias_of_the_start_stays_with_its_sensor() {
    let bias = set("sensor/gyro/present_bias", "0.1 0.2 0.3", Some(1));
    let more = set("sensor/accel/instability", "0.01 0.01 0.01", None);
    for changes in [vec![bias.clone(), more.clone()], vec![more.clone(), bias.clone()]] {
        let together = load(&LoadRequest { copies: 2, changes, ..LoadRequest::file(quadrotor()) });
        let mut apart = load(&LoadRequest { copies: 2, ..LoadRequest::file(quadrotor()) });
        apart.change(std::slice::from_ref(&bias)).unwrap();
        apart.change(std::slice::from_ref(&more)).unwrap();
        for session in [&together, &apart] {
            let read = |path, copy| session.read(path, copy).unwrap();
            let expected = Data::Vector(vec![0.1, 0.2, 0.3]);
            assert_eq!(read("sensor/gyro/present_bias", 1), expected);
            assert_eq!(read("sensor/gyro/present_bias", 0), Data::Vector(vec![0.0; 3]));
            assert_eq!(read("sensor/accel/present_bias", 1), Data::Vector(vec![0.0; 3]));
        }
    }
}

/// All readings of a flight as they are in its recording.
fn recorded(session: &mut Session, folder: &std::path::Path, name: &str) -> String {
    let request = RecordRequest {
        path: folder.join(name),
        format: None,
        values: vec!["sensor/*/value".into(), "sensor/*/samples".into()],
        rate: RecordRate::EverySteps(1),
        copies: None,
        overwrite: false,
    };
    session.start_recording(&request).unwrap();
    session.step(200).unwrap();
    session.finish_recording().unwrap();
    std::fs::read_to_string(folder.join(name)).unwrap()
}

#[test]
fn a_flight_with_the_same_seed_has_the_same_readings() {
    let folder = tempfile::tempdir().unwrap();
    let request = LoadRequest { copies: 3, seed: 5, ..flying() };
    let mut session = load(&request);
    let first = recorded(&mut session, folder.path(), "first.csv");
    let header = first.lines().next().unwrap();
    assert!(header.starts_with(
        "time [s],copy,sensor/accel/value/x [m/s2],sensor/accel/value/y [m/s2],\
         sensor/accel/value/z [m/s2],sensor/gyro/value/x [rad/s]"
    ));
    assert_eq!(header.split(',').count(), 2 + 7 + 3);

    session.reset().unwrap();
    assert_eq!(recorded(&mut session, folder.path(), "reset.csv"), first);
    let mut threads = load(&LoadRequest { threads: Some(3), ..request.clone() });
    assert_eq!(recorded(&mut threads, folder.path(), "again.csv"), first);
    let mut other = load(&LoadRequest { seed: 6, ..request });
    assert_ne!(recorded(&mut other, folder.path(), "other.csv"), first);
}
