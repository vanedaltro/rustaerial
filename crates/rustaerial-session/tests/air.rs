//! Wind that depends on the height and air that depends on the altitude, by their names.

mod common;

use common::{number, set};
use rustaerial_session::{Change, Data, LoadRequest, Session, When};

/// A drone whose rotor is half a metre above its middle, which begins at a height of 2 m.
fn drone(air: &str) -> String {
    format!(
        "<mujoco><option gravity='0 0 0'/><aerial version='1'>{air}\
         <rotor name='top' site='hub' spin='cw' diameter='0.3' ct='0.1' cp='0.05'/>\
         <drag body='drone' area='0.02 0.02 0.02' cd='1'/></aerial>\
         <worldbody><body name='post' pos='3 0 0'/><body name='drone' pos='0 0 2'><freejoint/>\
         <inertial pos='0 0 0' mass='1' diaginertia='0.01 0.01 0.01'/>\
         <site name='hub' pos='0 0 0.5'/></body></worldbody></mujoco>"
    )
}

fn load(air: &str) -> Session {
    Session::load(&LoadRequest { copies: 2, ..LoadRequest::text(drone(air)) }).unwrap()
}

fn vector(session: &Session, path: &str, copy: usize) -> Vec<f64> {
    session.read(path, copy).unwrap().numbers().unwrap_or_default().clone()
}

fn close(found: &[f64], expected: [f64; 3]) {
    let is_close = found.iter().zip(expected).all(|(a, b)| (a - b).abs() < 1e-12);
    assert!(is_close && found.len() == 3, "{found:?} instead of {expected:?}");
}

const LOG: &str = "<wind velocity='5 0 0 m/s' profile='logarithmic' roughness='0.03 m'/>";

/// The scenario of the specification: 5 m/s at 10 m, and the closed form at 2 m.
#[test]
fn the_wind_at_a_rotor_has_a_name() {
    let mut session = load(LOG);
    let factor = |height: f64| (height / 0.03).ln() / (10.0_f64 / 0.03).ln();
    close(&vector(&session, "body/drone/wind", 0), [5.0 * factor(2.0), 0.0, 0.0]);
    close(&vector(&session, "rotor/top/wind", 0), [5.0 * factor(2.5), 0.0, 0.0]);
    close(&[number(&session, "rotor/top/wind/x", 0), 0.0, 0.0], [5.0 * factor(2.5), 0.0, 0.0]);
    assert_eq!(session.read("air/profile", 0), Ok(Data::Text("logarithmic".into())));
    // What cannot move has no such value.
    assert!(session.read("body/post/wind", 0).is_err());

    // The wind of a single copy follows the profile as well.
    session.change(&[set("air/added_wind", "0 2 0", Some(1))]).unwrap();
    close(&vector(&session, "rotor/top/wind", 0), [5.0 * factor(2.5), 0.0, 0.0]);
    close(&vector(&session, "rotor/top/wind", 1), [5.0 * factor(2.5), 2.0 * factor(2.5), 0.0]);

    // The numbers of a profile can change during a run, and its kind cannot.
    session.step(3).unwrap();
    session.change(&[Change::new("body/drone/position/z", 1.5)]).unwrap();
    session.change(&[Change::new("air/reference_height", 2.0)]).unwrap();
    close(&vector(&session, "rotor/top/wind", 0), [5.0, 0.0, 0.0]);
    let error = session.change(&[Change::new("air/roughness", 3.0)]).unwrap_err();
    assert!(error.to_string().contains("above the roughness"), "{error}");
    close(&vector(&session, "rotor/top/wind", 0), [5.0, 0.0, 0.0]);
    let info = session.values().find(|info| info.path == "air/profile").unwrap();
    assert_eq!(info.change, When::Never);
}

#[test]
fn the_same_wind_everywhere_has_only_its_old_names() {
    let session = load("<wind velocity='5 0 0 m/s'/>");
    assert!(session.read("rotor/top/wind", 0).is_err());
    assert!(session.read("rotor/top/air_density", 0).is_err());
    close(&vector(&session, "air/wind", 0), [5.0, 0.0, 0.0]);
    assert_eq!(session.read("air/atmosphere", 0), Ok(Data::Text("none".into())));
}

#[test]
fn the_density_at_a_rotor_has_a_name() {
    let place = "<place latitude='0' longitude='0' altitude='1497.5 m'/><atmosphere/>";
    let mut session = load(place);
    // The printed table for 1,500 m.
    assert!((number(&session, "rotor/top/air_density", 0) - 1.0581).abs() < 5e-5);
    assert!(number(&session, "body/drone/air_density", 0) > 1.0581);
    session.change(&[set("air/density_factor", "1.1", Some(1))]).unwrap();
    let share =
        number(&session, "rotor/top/air_density", 1) / number(&session, "rotor/top/air_density", 0);
    assert!((share - 1.1).abs() < 1e-14);
}

/// The names of JSBSim tell the steady wind from all wind at the aircraft.
#[test]
fn an_aircraft_has_the_wind_at_its_centre_of_mass() {
    let text = "<mujoco><aerial version='1'><place latitude='0' longitude='0' heading='0'/>\
        <wind velocity='10 0 0' profile='power' height='100 m' exponent='0.5'/>\
        <aircraft name='kite' body='kite'><metrics><wingarea unit='M2'>1</wingarea></metrics>\
        </aircraft></aerial><worldbody><body name='kite' pos='0 0 25'><freejoint/>\
        <inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/></body></worldbody></mujoco>";
    let mut session = Session::load(&LoadRequest::text(text)).unwrap();
    let feet = |session: &Session, path: &str| number(session, path, 0) * 0.3048;
    let close = |found: f64, expected: f64| {
        assert!((found - expected).abs() < 1e-12, "{found} instead of {expected}");
    };
    close(feet(&session, "atmosphere/wind-north-fps"), 10.0);
    close(feet(&session, "atmosphere/total-wind-north-fps"), 5.0);
    close(number(&session, "aircraft/kite/local_wind_north", 0), 5.0);
    close(number(&session, "aircraft/kite/air_velocity/x", 0), -5.0);
    // Who sets the steady wind reads it back.
    session.change(&[Change::new("atmosphere/wind-north-fps", 40.0)]).unwrap();
    close(number(&session, "atmosphere/wind-north-fps", 0), 40.0);
    close(number(&session, "atmosphere/total-wind-north-fps", 0), 20.0);
}
