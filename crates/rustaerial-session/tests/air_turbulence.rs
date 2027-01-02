//! Turbulence and gusts by their names: ours, and those of JSBSim.

mod common;

use common::{load, number, set};
use rustaerial_session::{Change, Data, LoadRequest, Session};

const FOOT: f64 = 0.3048;

fn kite(elements: &str) -> Session {
    let text = format!(
        "<mujoco><option gravity='0 0 0' timestep='0.01'/><aerial version='1'>\
         <place latitude='0' longitude='0' heading='0'/><wind velocity='10 0 0'>{elements}</wind>\
         <aircraft name='kite' body='kite'><metrics><wingarea unit='M2'>1</wingarea>\
         <wingspan unit='M'>3</wingspan></metrics></aircraft></aerial>\
         <worldbody><body name='kite' pos='0 0 50'><freejoint/>\
         <inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/></body></worldbody></mujoco>"
    );
    load(&LoadRequest { copies: 2, ..LoadRequest::text(text) })
}

fn vector(session: &Session, path: &str, copy: usize) -> Vec<f64> {
    session.read(path, copy).unwrap().numbers().unwrap_or_default().clone()
}

fn close(found: f64, expected: f64) {
    assert!((found - expected).abs() < 1e-9, "{found} instead of {expected}");
}

#[test]
fn turbulence_has_names_for_what_it_is_and_does() {
    let mut session = kite("<turbulence wind_speed='5'/>");
    assert_eq!(number(&session, "air/turbulence/type", 0), 3.0);
    assert_eq!(number(&session, "air/turbulence/wind_speed", 0), 5.0);
    assert_eq!(number(&session, "air/turbulence/severity", 0), 3.0);
    assert_eq!(number(&session, "body/kite/turbulence/span", 0), 3.0);
    // The feet of JSBSim are another unit of the same number.
    let name = "atmosphere/turbulence/milspec/windspeed_at_20ft_AGL-fps";
    close(number(&session, name, 0), 5.0 / FOOT);
    session.change(&[Change::new(name, 20.0)]).unwrap();
    close(number(&session, "air/turbulence/wind_speed", 1), 20.0 * FOOT);

    session.step(5).unwrap();
    let velocity = vector(&session, "body/kite/turbulence/velocity", 0);
    assert!(velocity.iter().all(|part| *part != 0.0), "{velocity:?}");
    assert_ne!(velocity, vector(&session, "body/kite/turbulence/velocity", 1));
    // North, east and down. With this heading, x points to the north.
    for (axis, sign, part) in [("north", 1.0, 0), ("east", -1.0, 1), ("down", -1.0, 2)] {
        let turbulence = number(&session, &format!("atmosphere/turb-{axis}-fps"), 0);
        close(turbulence * FOOT, sign * velocity[part]);
        let total = number(&session, &format!("atmosphere/total-wind-{axis}-fps"), 0);
        let steady = if part == 0 { 10.0 } else { 0.0 };
        close(total * FOOT, steady + sign * velocity[part]);
        close(vector(&session, "body/kite/wind", 0)[part], sign * total * FOOT);
    }
    // The air turns, so the aircraft turns the other way through it.
    for axis in ["p", "q", "r"] {
        let turning = number(&session, &format!("atmosphere/{axis}-turb-rad_sec"), 0);
        assert_ne!(turning, 0.0);
        let body = number(&session, &format!("velocities/{axis}-rad_sec"), 0);
        close(number(&session, &format!("velocities/{axis}-aero-rad_sec"), 0), body - turning);
    }

    // One copy can be calm, and it is from the next step on.
    session.change(&[set("air/turbulence/type", "0", Some(1))]).unwrap();
    session.step(1).unwrap();
    assert_eq!(vector(&session, "body/kite/turbulence/velocity", 1), [0.0; 3]);
    assert_ne!(vector(&session, "body/kite/turbulence/velocity", 0), [0.0; 3]);
}

#[test]
fn a_seed_gives_the_same_turbulence_again() {
    let fly = |seed: &str| {
        let mut session = kite("<turbulence model='von_karman' wind_speed='5'/>");
        session.change(&[set("simulation/seed", seed, None)]).unwrap();
        session.step(50).unwrap();
        vector(&session, "body/kite/turbulence/velocity", 1)
    };
    assert_eq!(fly("3"), fly("3"));
    assert_ne!(fly("3"), fly("4"));
}

#[test]
fn a_gust_can_be_started_by_its_name() {
    let mut session = kite(
        "<gust name='push' velocity='0 2 0' rise='0.1' begin='waits'/>\
         <gust velocity='0 0 3' start='0.1' rise='0' hold='1'/>",
    );
    session.step(5).unwrap();
    assert_eq!(session.read("gust/push/running", 0), Ok(Data::Flag(false)));
    assert_eq!(vector(&session, "body/kite/wind", 0), [10.0, 0.0, 0.0]);
    session.change(&[set("gust/push/running", "true", Some(1))]).unwrap();
    session.step(6).unwrap();
    // A half of it after a half of the time, and only in this copy.
    close(vector(&session, "body/kite/wind", 1)[1], 1.0);
    close(vector(&session, "body/kite/wind", 0)[1], 0.0);
    // The other one has started alone.
    close(vector(&session, "body/kite/wind", 0)[2], 3.0);
    assert_eq!(session.read("gust/push/running", 1), Ok(Data::Flag(true)));
    session.step(20).unwrap();
    assert_eq!(session.read("gust/push/running", 1), Ok(Data::Flag(false)));

    // JSBSim's names are those of the first gust.
    for (name, to) in [
        ("frame", 3.0),
        ("magnitude-ft_sec", 10.0),
        ("X-velocity-ft_sec", 0.0),
        ("Y-velocity-ft_sec", 1.0),
        ("Z-velocity-ft_sec", 0.0),
        ("startup-duration-sec", 0.0),
        ("steady-duration-sec", 1.0),
        ("start", 1.0),
    ] {
        session.change(&[Change::new(format!("atmosphere/cosine-gust/{name}"), to)]).unwrap();
    }
    session.step(1).unwrap();
    close(number(&session, "atmosphere/total-wind-east-fps", 0), 10.0);
}

/// Numbers for every vehicle cost time, so a model has them only if it asks for them.
#[test]
fn without_the_elements_the_names_are_refused() {
    let mut session = kite("");
    for path in ["atmosphere/turb-type", "atmosphere/cosine-gust/start", "air/turbulence/type"] {
        let error = session.change(&[Change::new(path, 1.0)]).unwrap_err().to_string();
        assert!(error.contains(path), "{error}");
    }
    assert_eq!(number(&session, "atmosphere/turb-north-fps", 0), 0.0);
    // JSBSim says the same for an aircraft without orders: a model whose severity is zero.
    assert_eq!(number(&session, "atmosphere/turb-type", 0), 3.0);
    assert_eq!(number(&session, "atmosphere/turbulence/milspec/severity", 0), 0.0);
}
