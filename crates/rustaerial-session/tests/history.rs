//! Earlier moments of a run, and flying by hand.

mod common;

use std::ops::ControlFlow;

use common::{flying, load, quadrotor};
use rustaerial_session::{
    Change, Data, FlyRequest, Length, LoadRequest, Reader, RecordRate, RecordRequest, Session,
    Speed,
};

const MEGABYTE: usize = 1 << 20;

#[test]
fn earlier_moments_have_all_values_as_they_were() {
    let mut session = load(&flying());
    let history = session.keep_history(16 * MEGABYTE);
    let mut other = load(&flying());
    session.run(Length::Seconds(1.0), Speed::Fast).unwrap();
    let mut moments = Vec::new();
    assert!(!history.update(&mut moments, &mut 99));
    // One every 10 ms, and the start.
    assert_eq!(moments.len(), 101);
    let mut reader = Reader::new(&moments[0]).unwrap();
    for (index, moment) in moments.iter().enumerate() {
        assert_eq!(moment.steps(), 5 * index as u64);
        assert_eq!(moment.time(), other.time());
        for reading in other.read_all("*", 0).unwrap() {
            let path = &reading.info.path;
            assert_eq!(reader.read(moment, path).unwrap(), reading.data, "{path}");
        }
        other.step(5).unwrap();
    }
    assert!(reader.read(&moments[0], "body/chasis/mass").is_err());
}

/// Parameters are part of a moment too, and so is what follows from them.
#[test]
fn a_change_does_not_reach_earlier_moments() {
    let mut session = load(&flying());
    let history = session.keep_history(MEGABYTE);
    session.step(10).unwrap();
    session.change(&[Change::new("body/chassis/mass", 2.0)]).unwrap();
    session.change(&[Change::new("body/chassis/position/z", 5.0)]).unwrap();
    let mut moments = Vec::new();
    history.update(&mut moments, &mut 0);
    // The changes came between two steps, so the last of them counts for this one.
    assert_eq!(moments.iter().map(|moment| moment.steps()).collect::<Vec<_>>(), [0, 5, 10]);
    let mut reader = Reader::new(&moments[2]).unwrap();
    let mut read = |at: usize, path| reader.number(&moments[at], path).unwrap();
    assert_eq!((read(1, "body/chassis/mass"), read(2, "body/chassis/mass")), (1.2, 2.0));
    assert!(read(1, "body/chassis/position/z") < 2.0);
    assert_eq!(read(2, "body/chassis/position/z"), 5.0);
}

#[test]
fn a_long_run_needs_no_more_memory_and_stays_whole() {
    let mut session = load(&flying());
    let history = session.keep_history(MEGABYTE);
    let (mut moments, mut edition) = (Vec::new(), 0);
    let mut most = 0;
    for _ in 0..60 {
        session.run(Length::Seconds(1.0), Speed::Fast).unwrap();
        history.update(&mut moments, &mut edition);
        most = most.max(moments.len());
        assert_eq!(moments[0].steps(), 0);
        assert!(session.time() - moments.last().unwrap().time() <= 0.32);
        // Never a gap, and never out of order.
        let gaps = moments.windows(2).map(|pair| pair[1].steps() - pair[0].steps());
        let allowed = 5 << history.thinned();
        assert!(gaps.clone().all(|gap| gap > 0 && gap <= allowed), "{:?}", gaps.max());
    }
    assert!(history.thinned() >= 1 && most > 64, "{} {most}", history.thinned());
    session.reset().unwrap();
    assert!(!history.update(&mut moments, &mut edition));
    assert_eq!((moments.len(), history.thinned()), (1, 0));
}

/// The requirement: looking at a run, and keeping its past, changes nothing.
#[test]
fn a_history_does_not_change_a_recording() {
    let folder = tempfile::tempdir().unwrap();
    let record = |name: &str, with_history: bool| {
        let path = folder.path().join(name);
        let mut session = load(&flying());
        let _history = with_history.then(|| session.keep_history(MEGABYTE));
        let request = RecordRequest {
            path: path.clone(),
            format: None,
            values: vec!["*".into()],
            rate: RecordRate::EverySteps(7),
            copies: None,
            overwrite: false,
        };
        session.start_recording(&request).unwrap();
        session
            .run_watched(Length::Seconds(3.0), Speed::Fast, &mut |_| ControlFlow::Continue(()))
            .unwrap();
        session.finish_recording().unwrap();
        std::fs::read(path).unwrap()
    };
    assert!(record("with.csv", true) == record("without.csv", false));
}

fn hovering(level: &str) -> Session {
    let mut session = load(&LoadRequest { settle_rotors: true, ..LoadRequest::file(quadrotor()) });
    session.change(&[Change::new("actuator/*/control", 1.2 * 9.81 / 4.0)]).unwrap();
    session.fly(&FlyRequest::new(level)).unwrap();
    session
}

#[test]
fn hands_off_means_hovering() {
    for level in ["attitude", "velocity"] {
        let mut session = hovering(level);
        session.run(Length::Seconds(2.0), Speed::Fast).unwrap();
        let height = common::number(&session, "body/chassis/position/z", 0);
        assert!((height - 1.0).abs() < 0.05, "{level}: {height}");
    }
}

#[test]
fn steering_moves_the_vehicle_and_follows_a_changed_model() {
    let mut session = hovering("velocity");
    // Up and forward by a third of the greatest speed, which is 3 m/s and 2 m/s.
    session.steer(&[0.333_333, 0.0, 0.5, 0.0]).unwrap();
    session.run(Length::Seconds(3.0), Speed::Fast).unwrap();
    let speed = |session: &Session, axis: &str| {
        common::number(session, &format!("body/chassis/velocity/{axis}"), 0)
    };
    assert!((speed(&session, "x") - 1.0).abs() < 0.05, "{}", speed(&session, "x"));
    assert!((speed(&session, "z") - 1.0).abs() < 0.05, "{}", speed(&session, "z"));
    // The controller learns of the new mass, and goes on with what it was told.
    session
        .change(&[Change { path: "body/chassis/mass".into(), to: Data::Number(1.6), copy: None }])
        .unwrap();
    session.run(Length::Seconds(3.0), Speed::Fast).unwrap();
    assert!((speed(&session, "z") - 1.0).abs() < 0.05, "{}", speed(&session, "z"));
    // Too heavy to fly: the change is refused as a whole.
    let error = session.change(&[Change::new("body/chassis/mass", 50.0)]).unwrap_err();
    assert!(error.to_string().contains("its rotors lift"), "{error}");
    assert_eq!(common::number(&session, "body/chassis/mass", 0), 1.6);
    let flying = session.flying().unwrap();
    assert_eq!((flying.vehicle.as_str(), flying.body), ("chassis", 1));
    assert_eq!(flying.fields[3], "heading_rate");
    session.stop_flying();
    assert_eq!(session.flying(), None);
    assert!(session.steer(&[0.0; 4]).is_err());
}

#[test]
fn what_cannot_be_flown_is_explained() {
    let mut session = load(&LoadRequest::file(quadrotor()));
    let mut fly = |level: &str, vehicle: Option<&str>| {
        let request = FlyRequest { level: level.into(), vehicle: vehicle.map(str::to_owned) };
        session.fly(&request).unwrap_err().to_string()
    };
    assert!(fly("rate", None).contains("did you mean 'rates'"), "{}", fly("rate", None));
    assert!(fly("rates", Some("chasis")).contains("'chassis'"));
    let ball = "<mujoco><worldbody><body name='b'><freejoint/><geom size='.1'/></body></worldbody>\
                </mujoco>";
    let mut session = load(&LoadRequest::text(ball));
    assert!(session.fly(&FlyRequest::new("rates")).is_err());
    session.step(1).unwrap();
    let mut session = hovering("rates");
    assert!(session.steer(&[0.0; 3]).is_err());
    assert!(session.steer(&[f64::NAN; 4]).is_err());
    // Beyond the range is the end of the range.
    session.steer(&[7.0, 0.0, 0.0, 0.0]).unwrap();
    assert_eq!(session.flying().unwrap().action[0], 1.0);
}
