//! Controllers of the model in air that moves.

mod common;

use std::path::Path;

use common::{number, set};
use rustaerial::model::Stages;
use rustaerial::sim::multirotor::{Airframe, Vehicle, actuated_bodies};
use rustaerial::sim::with_model_stages;
use rustaerial_session::{LoadRequest, Session};
use tempfile::tempdir;

const STORM: &str = "<wind velocity='3 0 0 m/s'><turbulence wind_speed='15 m/s'/>\
    <gust name='front' velocity='0 6 0 m/s' rise='0.1 s' hold='1 s'/>\
    <downburst name='storm' position='5 0 0 m' radius='30 m' speed='8 m/s'/></wind>";

/// Less thrust and load in air that comes from the front.
const TABLES: &str = "<table name='C_THRUST' file='p.txt'/><table name='C_POWER' file='p.txt'/>";

/// An example with more in its aerial block. If it has `throttles`, its motors turn as fast as the
/// wind lets them.
fn load(name: &str, more: &str, throttles: bool) -> Session {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples").join(name);
    let text = std::fs::read_to_string(path).unwrap();
    let mut text = text.replacen("<drag ", &format!("{more}<drag "), 1);
    if throttles {
        text = text.replace("<rotor diameter", "<rotor command='throttle' diameter");
        text = text.replace("ct=\"0.11\" cp=\"0.045\"", "");
        text = text.replace("</rotor>", &format!("{TABLES}</rotor>"));
        text = text.replace("ctrlrange=\"0 10\"", "ctrlrange=\"0 1\"");
    }
    let folder = tempdir().unwrap();
    let path = folder.path().join("a.xml");
    std::fs::write(&path, text).unwrap();
    std::fs::write(folder.path().join("p.txt"), "J CT CP\n-1 0.2 0.08\n0 0.11 0.045\n1 0 0.01\n")
        .unwrap();
    common::load(&LoadRequest::file(path))
}

/// What a controller knows about its vehicle does not depend on a gust that blows while it is
/// measured.
#[test]
fn the_rotors_are_measured_in_still_air() {
    let frame = |more: &str| {
        let session = load("hexarotor.xml", more, true);
        let model = session.model();
        let vehicle = Vehicle::new(model, 1, &actuated_bodies(model)).unwrap();
        Airframe::new(model, &with_model_stages(model, Stages::new()), &vehicle, None).unwrap()
    };
    let (still, storm) = (frame(""), frame(STORM));
    assert!(still.lag > 0.0);
    assert_eq!((still.lag, still.most_thrust), (storm.lag, storm.most_thrust));
}

#[test]
fn a_place_is_held_in_a_storm_and_high_up() {
    let high = "<place latitude='0 deg' longitude='0 deg' altitude='2500 m'/><atmosphere/>";
    for (more, most) in [(STORM, 1.0), (high, 0.02)] {
        let mut session = load("waypoint_drone.xml", more, false);
        session.step(2_000).unwrap();
        session.change(&[set("controller/pilot/z", "4", None)]).unwrap();
        session.step(8_000).unwrap();
        let place =
            ["x", "y", "z"].map(|axis| number(&session, &format!("body/drone/position/{axis}"), 0));
        let error = place.iter().zip([0.0, 0.0, 4.0]).map(|(is, to)| (is - to).abs());
        assert!(error.fold(0.0, f64::max) < most, "{more}: {place:?}");
    }
}
