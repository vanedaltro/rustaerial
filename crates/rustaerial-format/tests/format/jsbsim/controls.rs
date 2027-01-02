//! Control systems. `conformance/references/controls_with_jsbsim.py` compares what they compute.

use std::cell::Cell;
use std::io;
use std::path::Path;

use rustaerial_format::{Files, Form, Loader, Memory};
use rustaerial_model::aircraft::Missing;

use super::{HERE, aircraft};
use crate::fuzz::control_systems;

#[test]
fn components_can_use_names_that_come_later() {
    let text = aircraft(
        "<flight_control><channel name='all'><summer name='first'><input>ap/hold</input>
            <input>fcs/own-output</input></summer><pid name='Pitch Sum'><input>fcs/first</input>
            <output>fcs/own-output</output></pid></channel></flight_control>
        <system><channel name='b'><pid name='ap/hold'><input>fcs/pitch-sum</input></pid></channel>
        </system>",
    );
    let loaded = Loader::new().load_text(&text, "a.xml").unwrap();
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings.messages());
    let mut properties = loaded.builder.aircraft()[0].properties.clone();
    for name in ["fcs/pitch-sum", "fcs/own-output", "ap/hold", "ap/hold/initial-integrator-value"] {
        assert!(properties.find(name, &[]).is_ok(), "{name}");
    }
    assert_eq!(properties.find("ap/other", &[]), Err(Missing::Unknown));
}

/// Each is also the same after a conversion to our own format.
#[test]
fn what_is_compared_with_jsbsim_has_no_warnings() {
    for (name, text) in control_systems(&Path::new(HERE).join("../..")) {
        let files = Memory::new().with(&name, text);
        let loaded = Loader::new().with_files(&files).load_file(&name).unwrap();
        assert!(loaded.warnings.is_empty(), "{name}: {:?}", loaded.warnings.messages());
        let (file, warnings) =
            Loader::new().with_files(&files).convert_aircraft(&name, "b.xml", Form::Plain).unwrap();
        assert!(warnings.is_empty(), "{name}: {:?}", warnings.messages());
        let converted = Loader::new().load_text(&file.text, "b.xml").unwrap();
        assert_eq!(converted.model.aircraft(), loaded.model.aircraft(), "{name}");
    }
}

/// The parts of a delay are memory too, and a short text can ask for many.
#[test]
fn a_long_delay_needs_memory_that_is_there() {
    struct Small(Memory, Cell<u64>);
    impl Files for Small {
        fn read(&self, path: &str) -> io::Result<Vec<u8>> {
            self.0.read(path)
        }
        fn exists(&self, path: &str) -> bool {
            self.0.exists(path)
        }
        fn reserve(&self, bytes: u64) -> io::Result<()> {
            let left = self.1.get().checked_sub(bytes);
            self.1.set(left.ok_or_else(|| io::Error::other("there is not enough memory"))?);
            Ok(())
        }
    }
    let load = |frames: u32| {
        let text = format!(
            "<flight_control><channel name='c'><actuator name='a'>
            <input>fcs/elevator-cmd-norm</input><delay type='frames'>{frames}</delay>
            </actuator></channel></flight_control>"
        );
        let files = Small(Memory::new().with("a.xml", aircraft(&text)), Cell::new(10_000_000));
        Loader::new().with_files(&files).load_file("a.xml").map(|_| ())
    };
    load(100).unwrap();
    let error = load(900_000).unwrap_err().to_string();
    assert!(error.contains("<delay>: there is not enough memory"), "{error}");
}

/// Also where nobody limits the memory. One number more than a million is too much, in one delay
/// or in all.
#[test]
fn delays_have_a_limit_of_their_own() {
    let load = |delays: &[&str]| {
        let delays = delays.iter().enumerate().map(|(number, delay)| {
            format!(
                "<actuator name='a{number}'><input>fcs/elevator-cmd-norm</input>{delay}</actuator>\n"
            )
        });
        let controls = delays.collect::<String>();
        let text =
            format!("<flight_control><channel name='c'>\n{controls}</channel></flight_control>");
        Loader::new().load_text(&aircraft(&text), "a.xml").map(|_| ())
    };
    let half = "<delay type='frames'>500000</delay>";
    load(&[half, half]).unwrap();
    for (delays, line) in [
        (&["<delay type='frames'>1000001</delay>"][..], 3),
        // 5,000 s at 120 Hz are 600,000 steps.
        (&[half, "<delay>5000</delay>", "<delay type='frames'>1</delay>"], 4),
    ] {
        let error = load(delays).unwrap_err().to_string();
        assert!(error.contains(&format!("a.xml:{line}:")), "{error}");
        assert!(error.contains("numbers, and at most 1000000 are possible"), "{error}");
        assert_eq!(error.matches("at most 1000000").count(), 1, "{error}");
    }
}

/// The command of the pilot turns a wheel until a control system does.
#[test]
fn a_control_system_can_steer_a_wheel() {
    let wheel = "<contact type='BOGEY' name='nose'><location/><spring_coeff>1</spring_coeff>
        <max_steer unit='DEG'>20</max_steer></contact>";
    let steering = |controls: &str| {
        let text = format!("<fdm_config name='a'><metrics/><ground_reactions>{wheel}</ground_reactions>
            <mass_balance><ixx>1</ixx><iyy>1</iyy><izz>1</izz><emptywt>1</emptywt></mass_balance>{controls}</fdm_config>");
        let loaded = Loader::new().load_text(&text, "a.xml").unwrap();
        assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings.messages());
        let aircraft = loaded.builder.aircraft()[0].clone();
        let register = aircraft.ground.contacts[0].steering.unwrap();
        let orders = aircraft
            .properties
            .stored()
            .iter()
            .filter(|stored| stored.name.contains("steer-order"));
        (register, orders.count())
    };
    let (_, orders) = steering("");
    assert_eq!(orders, 0);
    let (_, orders) = steering(
        "<flight_control><channel name='c'><pure_gain name='g'><input>fcs/rudder-cmd-norm</input>
        <gain>12</gain><output>fcs/steer-pos-deg</output></pure_gain></channel></flight_control>",
    );
    assert_eq!(orders, 1);
}
