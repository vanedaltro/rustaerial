//! Controllers of vehicles whose rotors are tilted.

mod common;

use std::fmt::Write as _;

use common::{number, set};
use rustaerial::format::Loader;
use rustaerial_session::{LoadRequest, Session};
use tempfile::tempdir;

/// Rotors on a ring, each tilted about its arm by this angle in rad, so that its thrust turns the
/// vehicle about z: above zero against the torque of the air.
fn ring(count: usize, tilt: f64, controller: &str) -> String {
    let (mut sites, mut motors, mut rotors) = (String::new(), String::new(), String::new());
    for number in 0..count {
        // The half step leaves none on an axis.
        #[expect(clippy::cast_precision_loss, reason = "a few rotors")]
        let angle = (number as f64 + 0.5) * std::f64::consts::TAU / count as f64;
        let (spin, sign) = if number % 2 == 0 { ("cw", 1.0) } else { ("ccw", -1.0) };
        let (sin, cos) = angle.sin_cos();
        // The arm is the axis. Thrust against its side turns the vehicle.
        let side = -sign * tilt.sin();
        let (x, y, z) = (-sin * side, cos * side, tilt.cos());
        write!(
            sites,
            "<site name='s{number}' pos='{} {} 0' zaxis='{x} {y} {z}'/>",
            0.2 * cos,
            0.2 * sin
        )
        .unwrap();
        write!(
            motors,
            "<motor name='m{number}' site='s{number}' gear='0 0 1 0 0 {}' ctrlrange='0 8'/>",
            0.0156 * sign
        )
        .unwrap();
        write!(rotors, "<rotor name='r{number}' actuator='m{number}' spin='{spin}'/>").unwrap();
    }
    format!(
        "<mujoco><option timestep='0.002'/><custom><text name='rustaerial'><![CDATA[
<aerial version='1'><default><rotor diameter='0.24' inertia='4e-5' ct='0.11' cp='0.045'>
<motor time_constant='0.04'/></rotor></default>{rotors}{controller}</aerial>]]></text></custom>
<worldbody><body name='drone' pos='0 0 50'><freejoint/>
<inertial pos='0 0 0' mass='1.2' diaginertia='0.01 0.01 0.02'/>{sites}</body></worldbody>
<actuator>{motors}</actuator></mujoco>"
    )
}

fn load(text: &str) -> Session {
    let folder = tempdir().unwrap();
    let path = folder.path().join("a.xml");
    std::fs::write(&path, text).unwrap();
    common::load(&LoadRequest::file(path))
}

fn controller(level: &str, more: &str) -> String {
    format!("<controller name='it' body='drone' level='{level}' {more}/>")
}

/// At 0.078 rad, the thrust turns as much as the air, the other way.
#[test]
fn a_turn_is_held_however_the_rotors_are_tilted() {
    for count in [4, 6, 8] {
        for tilt in [-0.15, 0.0, 0.05, 0.1, 0.15, 0.3, 0.6] {
            let mut session = load(&ring(count, tilt, &controller("rates", "")));
            session.step(400).unwrap();
            session.change(&[set("controller/it/yaw_rate", "0.5", None)]).unwrap();
            let rates: Vec<f64> = (0..60)
                .map(|_| {
                    session.step(100).unwrap();
                    number(&session, "body/drone/angular_velocity/z", 0)
                })
                .collect();
            let text = format!("{count} rotors, {tilt} rad: {rates:?}");
            assert!(rates.iter().all(|rate| (-0.5..0.6).contains(rate)), "{text}");
            assert!(rates[55..].iter().all(|rate| (rate - 0.5).abs() < 0.01), "{text}");
        }
    }
}

#[test]
fn a_place_is_reached_with_rotors_that_turn_against_the_air() {
    for (count, tilt) in [(4, 0.1), (6, 0.1), (8, 0.15), (6, 0.5)] {
        let mut session = load(&ring(count, tilt, &controller("position", "")));
        session.step(1000).unwrap();
        for (name, to) in [("x", "2"), ("heading", "1")] {
            session.change(&[set(&format!("controller/it/{name}"), to, None)]).unwrap();
        }
        session.step(15_000).unwrap();
        let text = format!("{count} rotors, {tilt} rad");
        let x = number(&session, "body/drone/position/x", 0);
        assert!((x - 2.0).abs() < 0.01, "{text}: {x}");
        let heading = 2.0 * number(&session, "body/drone/attitude/z", 0).asin();
        assert!((heading - 1.0).abs() < 0.1, "{text}: {heading}");
    }
}

#[test]
fn what_cannot_be_held_is_refused() {
    let load = |tilt: f64, controller: &str| {
        Loader::new().load_text(&ring(6, tilt, controller), "a.xml").map(|_| ())
    };
    let error = load(0.08, &controller("rates", "")).unwrap_err().to_string();
    assert!(error.contains("they can hardly turn it at all"), "{error}");
    load(0.08, &controller("mixer", "")).unwrap();
    let error = load(0.1, &controller("rates", "yaw_gain='3'")).unwrap_err().to_string();
    assert!(error.contains("yaw_gain above 0."), "{error}");
    load(0.1, &controller("rates", "yaw_gain='0.2'")).unwrap();
    load(-0.1, &controller("rates", "yaw_gain='3'")).unwrap();
}
