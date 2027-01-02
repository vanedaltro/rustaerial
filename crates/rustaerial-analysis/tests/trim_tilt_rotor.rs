//! Steady flight of a tilt-rotor: two rotors on an arm that turns, two that always push up, and a
//! wing that carries all the weight at [`TRANSITION`].

use std::sync::Arc;

use rustaerial_analysis::{
    Control, Flight, Found, JointRule, Measure, Number, Outcome, Preference, Trim, Trimmer,
};
use rustaerial_format::Loader;
use rustaerial_model::{Model, State};

/// Our tilt-rotor. Its wing carries 2 kg at about 14 m/s with an angle of attack of 0.2.
const MODEL: &str = include_str!("../../../examples/tilt_rotor.xml");
/// The drive of its tilt.
const SERVO: &str =
    r#"<position name="tilt_servo" joint="tilt" kp="50" kv="1" ctrlrange="-0.3 1.6"/>"#;

/// The speed at which the wing carries all the weight.
const TRANSITION: f64 = 14.0;

struct TiltRotor {
    model: Arc<Model<f64>>,
    tilt: usize,
}

impl TiltRotor {
    fn new() -> Self {
        // Something holds the tilt that is not in the model.
        assert!(MODEL.contains(SERVO));
        let text = MODEL.replacen(SERVO, "", 1);
        let loaded = Loader::new().load_text(&text, "tilt-rotor.xml").expect("it loads");
        let model = Arc::new(loaded.model);
        let tilt = model.joint_named("tilt").expect("it is there");
        Self { model, tilt }
    }

    /// From upright to straight ahead, and as cheap as possible.
    fn cheapest(&self, flight: &Flight) -> Trim {
        let mut trim = Trim::new(&self.model, 1, *flight);
        trim.joints.push((self.tilt, JointRule::Held(Number::free(0.4, -0.3, 1.6))));
        trim.preference = Preference::Least(Measure::Power);
        trim
    }

    fn find(&self, trim: &Trim) -> Found {
        let mut trimmer = Trimmer::new(Arc::clone(&self.model), trim).expect("it is possible");
        trimmer.find(&State::new(&self.model)).expect("the start is right")
    }

    /// The power with this tilt, if it can fly with it.
    fn power_at(&self, trim: &Trim, tilt: f64) -> Option<f64> {
        let mut given = trim.clone();
        given.joints[0].1 = JointRule::Held(Number::Given(tilt));
        let found = self.find(&given);
        found.is_steady().then_some(found.power)
    }
}

fn tilt_of(found: &Found) -> f64 {
    found.value("joint tilt").expect("it is free")
}

fn largest(found: &Found) -> f64 {
    found.left.iter().fold(0.0, |most, left| most.max(left.value.abs()))
}

#[test]
fn no_other_tilt_needs_less_power_at_half_the_transition_speed() {
    let aircraft = TiltRotor::new();
    let trim = aircraft.cheapest(&Flight::level(TRANSITION / 2.0));
    let least = aircraft.find(&trim);
    assert!(least.is_steady() && least.is_best, "{least}");
    assert!(largest(&least) < 1e-8);
    assert_eq!(least.freedom, 1);
    let tilt = tilt_of(&least);
    // Not at an end, where a limit would have chosen.
    assert!(tilt > 0.0 && tilt < 1.5, "{tilt}");
    // Close neighbours show the lowest place of a flat curve only if the power is exact.
    for by in [-0.1, -0.03, -0.01, 0.01, 0.03, 0.1] {
        let power = aircraft.power_at(&trim, tilt + by).expect("it flies");
        assert!(power > least.power, "{by}: {power} {}", least.power);
    }
    // Nor does any other in the whole range.
    let others = (-3..=16).filter_map(|tilt| aircraft.power_at(&trim, f64::from(tilt) / 10.0));
    let others: Vec<_> = others.collect();
    assert!(others.len() >= 5, "only {} others can fly", others.len());
    assert!(others.iter().all(|power| *power >= least.power), "{others:?} {}", least.power);
}

#[test]
fn flies_from_the_hover_to_the_wing() {
    let aircraft = TiltRotor::new();
    let speeds = [0.0, TRANSITION / 2.0, TRANSITION, 1.2 * TRANSITION];
    let found = speeds.map(|speed| {
        let found = aircraft.find(&aircraft.cheapest(&Flight::level(speed)));
        assert!(found.is_steady() && found.is_best, "{speed}: {found}");
        found
    });
    // The wing takes over, so it gets cheaper, and the rotors turn forward.
    assert!(found[2].power < 0.6 * found[0].power, "{} {}", found[2].power, found[0].power);
    assert!(tilt_of(&found[0]).abs() < 0.05, "{}", tilt_of(&found[0]));
    assert!(tilt_of(&found[2]) > 0.5, "{}", tilt_of(&found[2]));

    let speed = TRANSITION;
    for flight in [
        Flight::climb(speed, 0.2),
        Flight::climb(speed, -0.05),
        Flight::turn(speed, 0.3),
        Flight::banked_turn(speed, 0.4),
        Flight::pull_up(speed, 0.2),
    ] {
        let found = aircraft.find(&aircraft.cheapest(&flight));
        assert!(found.is_steady() && found.is_best, "{flight:?}: {found}");
        assert!(largest(&found) < 1e-8, "{flight:?}");
    }
}

#[test]
fn what_cannot_fly_says_which_limit_is_in_the_way() {
    let aircraft = TiltRotor::new();
    // Four rotors with 4 N each carry less than the 19.6 N of its weight. Those in front have the
    // arm to carry too, so they are at their end first.
    let mut trim = Trim::new(&aircraft.model, 1, Flight::hover());
    trim.joints.push((aircraft.tilt, JointRule::Held(Number::Given(0.0))));
    for control in &mut trim.controls {
        control.value = Number::free(3.0, 0.0, 4.0);
    }
    let found = aircraft.find(&trim);
    assert_eq!(found.outcome, Outcome::NotFound, "{found}");
    let mut names: Vec<_> = found.limits().iter().map(|value| value.name.as_str()).collect();
    names.sort_unstable();
    assert_eq!(names, ["front_left", "front_right"], "{found}");
    let limiting = found.limiting().expect("there is one");
    assert_eq!((limiting.limit, limiting.value), (Some(true), 4.0), "{found}");
    let up = found.left.iter().find(|left| left.name == "upward acceleration").expect("it is");
    assert!(up.value < 16.0 / 2.0 - 9.81, "{}", up.value);
}

#[test]
fn joints_of_an_arm_are_held_by_their_servos_in_every_flight() {
    // The tilt is like an arm that hangs out to the front.
    let model = Loader::new().load_text(MODEL, "arm.xml").expect("it loads").model;
    let model = Arc::new(model);
    let mut state = State::new(&model);
    for (flight, place) in [
        (Flight::hover(), 0.0),
        (Flight::level(9.0), 0.3),
        (Flight::climb(6.0, 0.3), 0.2),
        (Flight::turn(9.0, 0.4), 0.2),
        (Flight::pull_up(9.0, 0.2), 0.2),
    ] {
        let mut trim = Trim::new(&model, 1, flight);
        let servo =
            Control::actuator(&model, model.actuator_named("tilt_servo").expect("it is there"));
        let servo = servo.expect("it is one").with_value(Number::Given(place));
        trim.controls.retain(|control| control.name != "tilt_servo");
        trim.controls.push(servo);
        let mut trimmer = Trimmer::new(Arc::clone(&model), &trim).expect("it is possible");
        let found = trimmer.find(&state).expect("the start is right");
        assert!(found.is_steady(), "{flight:?}: {found}");
        assert!(largest(&found) < 1e-8, "{flight:?}");
        let angle = found.value("joint tilt").expect("it rests");
        assert!((angle - place).abs() < 0.02, "{angle} {place}");
        state.clone_from(&found.state);
    }
}
