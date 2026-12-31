//! An autopilot instead of a person who flies.

mod common;

use std::path::PathBuf;

use common::{load, number, quadrotor};
use rustaerial_session::{Change, Course, Data, FlyRequest, Length, LoadRequest, Session, Speed};

/// The examples, with the name of their vehicle.
const EXAMPLES: [(&str, &str); 4] = [
    ("quadrotor.xml", "chassis"),
    ("race.xml", "drone_chassis"),
    ("race_drone.xml", "chassis"),
    ("hexarotor.xml", "chassis"),
];

fn example(name: &str) -> Session {
    let folder = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    load(&LoadRequest::file(folder.join(name)))
}

fn run(session: &mut Session, seconds: f64) {
    session.run(Length::Seconds(seconds), Speed::Fast).unwrap();
}

/// `position` or another motion of the vehicle.
fn motion(session: &Session, vehicle: &str, what: &str) -> [f64; 3] {
    ["x", "y", "z"].map(|axis| number(session, &format!("body/{vehicle}/{what}/{axis}"), 0))
}

/// Runs, and returns how far it went away from where it was, at most.
fn drift(session: &mut Session, vehicle: &str, seconds: f64) -> f64 {
    let start = motion(session, vehicle, "position");
    let mut most = 0.0_f64;
    let mut left = seconds;
    while left > 0.0 {
        run(session, 0.1);
        left -= 0.1;
        let at = motion(session, vehicle, "position");
        most = most.max((0..3).map(|axis| (at[axis] - start[axis]).powi(2)).sum::<f64>().sqrt());
    }
    most
}

/// The rotors of the examples stand still at the start.
#[test]
fn it_catches_a_vehicle_at_the_start_and_holds_it() {
    for (name, vehicle) in EXAMPLES {
        let mut session = example(name);
        let start = motion(&session, vehicle, "position")[2];
        session.hover(None).unwrap();
        run(&mut session, 3.0);
        let height = motion(&session, vehicle, "position")[2];
        assert!((height - start).abs() < 0.25, "{name}: {height} of {start}");
        let far = drift(&mut session, vehicle, 10.0);
        assert!(far < 0.05, "{name}: {far}");
    }
}

#[test]
fn it_takes_off_from_the_ground() {
    for (name, vehicle) in EXAMPLES {
        let mut session = example(name);
        run(&mut session, 3.0);
        let ground = motion(&session, vehicle, "position")[2];
        assert!(ground < 0.2, "{name}: {ground}");
        session.hover(None).unwrap();
        run(&mut session, 0.5);
        assert!(session.flying().unwrap().autopilot.unwrap().is_taking_off, "{name}");
        run(&mut session, 5.5);
        assert!(!session.flying().unwrap().autopilot.unwrap().is_taking_off, "{name}");
        let height = motion(&session, vehicle, "position")[2] - ground;
        assert!((height - 1.0).abs() < 0.25, "{name}: {height}");
        let far = drift(&mut session, vehicle, 10.0);
        assert!(far < 0.05, "{name}: {far}");
    }
}

/// Too late to catch it, so it hits the ground while the autopilot flies.
#[test]
fn it_takes_off_after_a_fall_that_it_could_not_stop() {
    for (name, vehicle) in EXAMPLES {
        for fallen in [0.3, 0.38, 0.42, 0.44, 0.46, 0.6] {
            let mut session = example(name);
            run(&mut session, fallen);
            session.hover(None).unwrap();
            run(&mut session, 8.0);
            let height = motion(&session, vehicle, "position")[2];
            assert!(height > 0.2, "{name} after {fallen} s: {height}");
            let far = drift(&mut session, vehicle, 5.0);
            assert!(far < 0.05, "{name} after {fallen} s: {far}");
        }
    }
}

#[test]
fn a_course_is_seen_from_the_vehicle() {
    for (name, vehicle) in EXAMPLES {
        let mut session = example(name);
        // It looks along y of the world, so its left is -x. High above all gates.
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let to = |what: &str, to| Change { path: format!("body/{vehicle}/{what}"), to, copy: None };
        session
            .change(&[
                to("attitude", Data::Vector(vec![half, 0.0, 0.0, half])),
                to("position", Data::Vector(vec![0.0, 0.0, 20.0])),
            ])
            .unwrap();
        session.hover(None).unwrap();
        run(&mut session, 2.0);
        let still = Course::default();
        for (course, wanted) in [
            (Course { ahead: 1.0, ..still }, [0.0, 1.0, 0.0]),
            (Course { ahead: -0.5, left: 0.5, ..still }, [-0.5, -0.5, 0.0]),
            (Course { up: 0.5, ..still }, [0.0, 0.0, 0.5]),
            (Course { up: -1.0, left: -2.0, ..still }, [2.0, 0.0, -1.0]),
            (still, [0.0; 3]),
        ] {
            session.set_course(course).unwrap();
            run(&mut session, 4.0);
            let speed = motion(&session, vehicle, "velocity");
            let is_right = (0..3).all(|axis| (speed[axis] - wanted[axis]).abs() < 0.05);
            assert!(is_right, "{name}: {course:?} gave {speed:?}");
        }
        // While it turns, ahead stays where it looks, so it flies a circle.
        session.set_course(Course { ahead: 1.0, turn: 1.0, ..still }).unwrap();
        run(&mut session, 4.0);
        let turning = motion(&session, vehicle, "angular_velocity")[2];
        assert!((turning - 1.0).abs() < 0.05, "{name}: {turning}");
        let start = motion(&session, vehicle, "position");
        run(&mut session, std::f64::consts::TAU);
        let end = motion(&session, vehicle, "position");
        let gap = (end[0] - start[0]).hypot(end[1] - start[1]);
        assert!(gap < 0.2, "{name}: {gap}");
    }
}

/// The same numbers as those of the level that a person flies with.
#[test]
fn most_is_what_the_level_gives() {
    let velocity = |steer: &dyn Fn(&mut Session)| {
        let mut session = example("quadrotor.xml");
        steer(&mut session);
        session.step(1500).unwrap();
        [motion(&session, "chassis", "velocity"), motion(&session, "chassis", "angular_velocity")]
    };
    let sticks = velocity(&|session| {
        session.fly(&FlyRequest::new("velocity")).unwrap();
        session.steer(&[0.0, 0.0, 1.0, 1.0]).unwrap();
    });
    let autopilot = velocity(&|session| {
        session.hover(None).unwrap();
        session
            .set_course(Course { up: 99.0, turn: Course::MOST.turn, ..Course::default() })
            .unwrap();
    });
    assert_eq!(sticks, autopilot);
    assert!((sticks[0][2] - 2.0).abs() < 0.05 && (sticks[1][2] - 2.0).abs() < 0.05, "{sticks:?}");
}

#[test]
fn it_goes_on_after_a_reset_and_a_change() {
    let mut session = example("quadrotor.xml");
    let course = Course { up: 0.5, ..Course::default() };
    assert!(session.set_course(course).is_err());
    session.hover(None).unwrap();
    session.set_course(course).unwrap();
    assert!(session.set_course(Course { left: f64::NAN, ..course }).is_err());
    run(&mut session, 2.0);
    session.change(&[Change::new("body/chassis/mass", 1.5)]).unwrap();
    run(&mut session, 3.0);
    let climb = motion(&session, "chassis", "velocity")[2];
    assert!((climb - 0.5).abs() < 0.05, "{climb}");
    session.reset().unwrap();
    let autopilot = session.flying().unwrap().autopilot.unwrap();
    assert_eq!((autopilot.course, autopilot.is_taking_off), (course, false));
    session.stop_flying();
    assert_eq!(session.flying(), None);
}

#[test]
fn what_cannot_hover_says_why() {
    let ball = "<mujoco><worldbody><body name='b'><freejoint/><geom size='.1'/></body></worldbody>\
                </mujoco>";
    let mut session = load(&LoadRequest::text(ball));
    assert!(!session.can_hover());
    let error = session.hover(None).unwrap_err().to_string();
    assert!(error.contains("cannot be flown"), "{error}");
    let mut session = load(&LoadRequest::file(quadrotor()));
    assert!(session.can_hover());
    assert!(session.hover(Some("chasis")).is_err());
    // On its back.
    session
        .change(&[
            Change {
                path: "body/chassis/attitude".into(),
                to: Data::Vector(vec![0.0, 1.0, 0.0, 0.0]),
                copy: None,
            },
            Change::new("body/chassis/position/z", 0.1),
        ])
        .unwrap();
    run(&mut session, 2.0);
    let error = session.hover(None).unwrap_err().to_string();
    assert!(error.contains("on its side or its back"), "{error}");
    assert_eq!(session.flying(), None);
    session.follow();
    assert!(!session.can_hover());
    assert!(session.hover(None).unwrap_err().to_string().contains("only be watched"));
}
