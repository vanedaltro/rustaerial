//! Taking a load where it is, and dropping it, by name.

use rustaerial_session::{Change, Data, Length, LoadRequest, Session, SessionError, Speed};

/// A carrier with a hook, and a load beside it that the hook has never held. The joint is for
/// an equality without places.
const MODEL: &str = r#"<mujoco><option gravity="0 0 0"/><worldbody>
  <body name="carrier" pos="0 0 1"><freejoint/>
    <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.02 0.015"/></body>
  <body name="load"><freejoint/>
    <inertial pos="0 0 0" mass="0.25" diaginertia="0.002 0.004 0.003"/></body>
  <body name="wheel" pos="5 0 0"><joint name="axle"/><geom size="0.1"/></body>
</worldbody><equality>
  <weld name="hook" body1="carrier" body2="load" active="false"/>
  <joint name="brake" joint1="axle"/>
</equality></mujoco>"#;

fn load(copies: usize) -> Session {
    Session::load(&LoadRequest { copies, ..LoadRequest::text(MODEL) }).unwrap()
}

fn run(session: &mut Session, length: Length) {
    session.run(length, Speed::Fast).unwrap();
}

fn change(session: &mut Session, path: &str, to: &[f64], copy: Option<usize>) {
    let to = Data::Vector(to.to_vec());
    session.change(&[Change { path: path.into(), to, copy }]).unwrap();
}

fn numbers(session: &Session, path: &str, copy: usize) -> Vec<f64> {
    session.read(path, copy).unwrap().numbers().unwrap()
}

/// How far the load is from the carrier along x, and the momentum along x.
fn look(session: &Session, copy: usize) -> [f64; 2] {
    let along = |path: &str| numbers(session, path, copy)[0];
    let apart = along("body/load/position") - along("body/carrier/position");
    [apart, along("body/carrier/velocity") + 0.25 * along("body/load/velocity")]
}

#[test]
fn a_load_is_taken_where_it_is_and_dropped() {
    let mut session = load(1);
    change(&mut session, "body/load/position", &[0.3, 0.0, 1.0], None);
    change(&mut session, "body/load/velocity", &[0.4, 0.0, 0.0], None);
    run(&mut session, Length::Steps(10));
    let before = look(&session, 0);
    session.attach("equality/hook", None).unwrap();
    assert_eq!(look(&session, 0), before);
    assert_eq!(session.read("equality/hook/active", 0).unwrap(), Data::Flag(true));
    run(&mut session, Length::Seconds(1.0));
    let held = look(&session, 0);
    // It slides on by some millimetres, because the hook is not rigid. The momentum is exact.
    assert!((held[0] - before[0]).abs() < 0.01, "{before:?} {held:?}");
    assert!((held[1] - before[1]).abs() < 1e-9 * before[1], "{before:?} {held:?}");
    let speed = numbers(&session, "body/load/velocity", 0)[0];
    session.release("equality/hook", None).unwrap();
    assert_eq!(session.read("equality/hook/active", 0).unwrap(), Data::Flag(false));
    change(&mut session, "body/carrier/applied_force", &[1.0, 0.0, 0.0], None);
    run(&mut session, Length::Seconds(1.0));
    // The load flies on alone.
    let later = numbers(&session, "body/load/velocity", 0)[0];
    assert!((later - speed).abs() < 1e-12, "{speed} {later}");
    assert!(look(&session, 0)[0] < held[0] - 0.4);
}

#[test]
fn copies_take_their_loads_at_their_own_places() {
    let mut session = load(3);
    for (copy, x) in [(0, 0.2), (1, 0.3), (2, 0.4)] {
        change(&mut session, "body/load/position", &[x, 0.0, 1.0], Some(copy));
    }
    run(&mut session, Length::Steps(1));
    session.attach("equality/hook", Some(1)).unwrap();
    let active = |session: &Session| {
        [0, 1, 2].map(|copy| session.read("equality/hook/active", copy).unwrap())
    };
    assert_eq!(active(&session), [false, true, false].map(Data::Flag));
    session.attach("equality/hook", None).unwrap();
    assert_eq!(active(&session), [true; 3].map(Data::Flag));
    run(&mut session, Length::Steps(100));
    for (copy, x) in [(0, 0.2), (1, 0.3), (2, 0.4)] {
        assert!((look(&session, copy)[0] - x).abs() < 1e-12, "{copy}");
        // What the carrier holds, as the load sees it.
        let place = numbers(&session, "equality/hook/held_position", copy);
        assert!((place[0] + x).abs() < 1e-12, "{copy}: {place:?}");
    }
    session.release("equality/hook", Some(2)).unwrap();
    assert_eq!(active(&session), [true, true, false].map(Data::Flag));
    // A reset brings the model back: it holds nothing, and its own place.
    session.reset().unwrap();
    assert_eq!(active(&session), [false; 3].map(Data::Flag));
    assert_eq!(numbers(&session, "equality/hook/held_position", 1), [0.0; 3]);
}

/// Before the first step, it belongs to the start like every change.
#[test]
fn what_is_attached_before_the_first_step_is_attached_after_a_reset() {
    let mut session = load(2);
    change(&mut session, "body/load/position", &[0.2, 0.0, 1.0], None);
    session.attach("equality/hook", None).unwrap();
    run(&mut session, Length::Steps(20));
    let first = [0, 1].map(|copy| numbers(&session, "body/load/position", copy));
    session.reset().unwrap();
    for copy in [0, 1] {
        assert_eq!(session.read("equality/hook/active", copy).unwrap(), Data::Flag(true));
    }
    run(&mut session, Length::Steps(20));
    assert_eq!([0, 1].map(|copy| numbers(&session, "body/load/position", copy)), first);
}

#[test]
fn what_cannot_be_attached_is_explained() {
    let mut session = load(1);
    let mut problem = |equality: &str, copy| {
        let error = session.attach(equality, copy).unwrap_err();
        assert_eq!(session.read("equality/hook/active", 0).unwrap(), Data::Flag(false));
        error
    };
    let error = problem("equality/hok", None);
    assert!(matches!(error, SessionError::UnknownValue { .. }), "{error}");
    assert!(error.to_string().contains("equality/hook"), "{error}");
    let error = problem("equality/brake", None).to_string();
    assert!(error.contains("equality/brake") && error.contains("only those of two"), "{error}");
    let error = problem("equality/hook", Some(1)).to_string();
    assert!(error.contains("there is no copy 1"), "{error}");
    assert!(session.release("body/load", None).is_err());
}
