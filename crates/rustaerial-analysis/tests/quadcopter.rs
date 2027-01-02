//! Steady flight of the example quadcopter.

use std::sync::Arc;

use rustaerial_analysis::{
    Axes, Condition, Control, Flight, Found, Measure, Number, Outcome, Trim, Trimmer,
};
use rustaerial_dynamics::{Workspace, step_accelerations};
use rustaerial_format::{Loaded, load_file};
use rustaerial_model::{Model, RotorCommand, Stages, State};
use rustaerial_sim::{Simulation, with_parts_of};

const FILE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
const MASS: f64 = 1.2;

fn load() -> Loaded {
    load_file(FILE).expect("the example loads")
}

fn find(model: &Arc<Model<f64>>, trim: &Trim) -> Found {
    let mut trimmer = Trimmer::new(Arc::clone(model), trim).expect("the trim is possible");
    trimmer.find(&State::new(model)).expect("the start is right")
}

/// The largest of these sizes.
fn largest<'a>(values: impl IntoIterator<Item = &'a f64>) -> f64 {
    values.into_iter().fold(0.0, |most, value| most.max(value.abs()))
}

#[test]
fn hovers_without_acceleration() {
    let model = Arc::new(load().model);
    let found = find(&model, &Trim::new(&model, 1, Flight::hover()));
    assert!(found.is_steady(), "{found}");
    // As the simulation computes them at the start of a step, by the crate of the engine.
    let stages = with_parts_of(&model, Stages::new());
    let mut workspace = Workspace::new(&model);
    step_accelerations(&model, &stages, &found.state, &mut workspace).expect("it fits");
    let most = largest(workspace.accelerations());
    assert!(most < 1e-8, "{most}");
    // Each rotor carries a quarter, and the command is the thrust.
    assert_eq!(model.rotors()[0].command, RotorCommand::Thrust);
    let weight = MASS * model.options().gravity.norm();
    for name in ["m1", "m2", "m3", "m4"] {
        let thrust = found.value(name).expect("it is free");
        assert!((thrust - weight / 4.0).abs() < 1e-8, "{name}: {thrust}");
    }
    assert!(found.power > 50.0 && found.power < 300.0, "{}", found.power);
    assert!((found.state.positions[2] - 1.0).abs() < 1e-12);
}

#[test]
fn a_simulation_stays_in_the_hover_in_both_precisions() {
    let loaded = load();
    let model = Arc::new(loaded.model);
    let found = find(&model, &Trim::new(&model, 1, Flight::hover()));
    let mut simulation = Simulation::new(Arc::clone(&model), 3).expect("there is memory");
    found.start(&mut simulation).expect("it is the same model");
    simulation.step(500).expect("it steps");
    let state = simulation.states().copy(2).expect("there are three");
    // The battery runs down in this second, which takes a little thrust away from no rotor: speed
    // controllers hold the thrust.
    for (index, start) in found.state.positions.iter().enumerate() {
        let now = state.positions().get(index).expect("it has as many");
        assert!((now - start).abs() < 1e-6, "position {index}: {now}");
    }

    let small = Arc::new(loaded.builder.build::<f32>().expect("it builds"));
    let mut simulation = Simulation::new(small, 1).expect("there is memory");
    found.start(&mut simulation).expect("it is the same model");
    simulation.step(500).expect("it steps");
    let state = simulation.states().copy(0).expect("there is one");
    let height = state.positions().get(2).expect("it has as many");
    assert!((height - 1.0).abs() < 1e-3, "{height}");
}

#[test]
fn leans_against_wind_and_into_a_cruise() {
    let mut loaded = load();
    loaded.builder.options.wind = rustaerial_math::Vec3::new(-6.0, 2.0, 0.0);
    let model = Arc::new(loaded.builder.build::<f64>().expect("it builds"));
    let hover = find(&model, &Trim::new(&model, 1, Flight::hover()));
    assert!(hover.is_steady(), "{hover}");
    assert!(largest(&hover.state.velocities) < 1e-12);
    // Nose down against the wind from the front, and to the right against that from the right.
    assert!(hover.value("angle of attack").is_some_and(|angle| angle < -0.01), "{hover:?}");
    assert!(hover.value("bank").is_some_and(|angle| angle > 0.001), "{hover:?}");

    for flight in [
        Flight::level(10.0),
        Flight::climb(8.0, 0.3),
        Flight::climb(5.0, -0.2),
        Flight::turn(8.0, 0.5),
        Flight::banked_turn(8.0, 0.4),
        Flight::pull_up(8.0, 0.3),
    ] {
        let found = find(&model, &Trim::new(&model, 1, flight));
        assert!(found.is_steady(), "{flight:?}: {found}");
        assert!(largest(found.left.iter().map(|left| &left.value)) < 1e-8);
    }
}

#[test]
fn a_turn_has_the_bank_of_its_rate() {
    let model = Arc::new(load().model);
    let found = find(&model, &Trim::new(&model, 1, Flight::turn(8.0, 0.5)));
    // Without sideslip, thrust and drag are in the plane of the vehicle, so only its bank can
    // push to the side. To the left is negative.
    let bank = found.value("bank").expect("it is free");
    let gravity = model.options().gravity.norm();
    let simple = -(8.0 * 0.5 / gravity).atan();
    assert!((bank - simple).abs() < 0.02, "{bank} instead of {simple}");
    // After a quarter of the circle, height and speed are the same.
    let mut simulation = Simulation::new(Arc::clone(&model), 1).expect("there is memory");
    found.start(&mut simulation).expect("it is the same model");
    let steps = 1571;
    simulation.step(steps).expect("it steps");
    let now = simulation.states().copy(0).expect("there is one");
    let at = |place: usize| now.positions().get(place).expect("it has as many");
    #[expect(clippy::cast_precision_loss, reason = "a small number")]
    let angle = 0.5 * steps as f64 * model.options().timestep;
    let radius = 8.0 / 0.5;
    assert!((at(0) - radius * angle.sin()).abs() < 1e-3, "{}", at(0));
    assert!((at(1) - radius * (1.0 - angle.cos())).abs() < 1e-3, "{}", at(1));
    assert!((at(2) - 1.0).abs() < 1e-3, "{}", at(2));
}

#[test]
fn names_the_limit_that_is_in_the_way() {
    let mut loaded = load();
    loaded.builder.actuators_mut()[1].control_range =
        Some(rustaerial_model::Range { lower: 0.0, upper: 2.0 });
    let model = Arc::new(loaded.builder.build::<f64>().expect("it builds"));
    let found = find(&model, &Trim::new(&model, 1, Flight::hover()));
    assert_eq!(found.outcome, Outcome::NotFound);
    let limits = found.limits();
    assert_eq!((limits[0].name.as_str(), limits[0].limit), ("m2", Some(true)), "{found}");
    assert!(found.to_string().contains("the m2 at its upper limit of 2.000"), "{found}");
    assert!(largest(found.left.iter().map(|left| &left.value)) > 1e-3);
}

#[test]
fn a_floor_does_not_count_as_hover() {
    let model = Arc::new(load().model);
    // So low that the body lies on the floor, without thrust.
    let mut trim = Trim::new(&model, 1, Flight::hover());
    trim.flight.height = Number::free(0.02, 0.0, 0.1);
    for control in &mut trim.controls {
        control.value = Number::Given(0.0);
    }
    let found = find(&model, &trim);
    assert_eq!(found.outcome, Outcome::Touching, "{found}");
    // As a start on the ground it is what was asked for.
    let trim = Trim::on_ground(1, 0.02, trim.controls);
    let found = find(&model, &trim);
    assert!(found.is_steady(), "{found}");
    let height = found.value("height").expect("it is free");
    assert!(height > 0.015 && height < 0.0201, "{height}");
}

#[test]
fn a_condition_takes_the_place_of_a_given_number() {
    let model = Arc::new(load().model);
    let mut trim = Trim::new(&model, 1, Flight::level(0.0));
    trim.flight.speed = Number::free(5.0, 0.0, 20.0);
    trim.conditions.push(Condition { measure: Measure::Pitch, value: -0.1, scale: 1.0 });
    let found = find(&model, &trim);
    assert!(found.is_steady(), "{found}");
    assert!((found.value("angle of attack").expect("it is free") + 0.1).abs() < 1e-8);
    assert!(found.value("speed").is_some_and(|speed| speed > 5.0), "{found:?}");
}

#[test]
fn wrong_questions_are_answered_with_what_to_do() {
    let model = Arc::new(load().model);
    let ask = |change: fn(&mut Trim)| {
        let mut trim = Trim::new(&model, 1, Flight::hover());
        change(&mut trim);
        Trimmer::new(Arc::clone(&model), &trim).expect_err("it is wrong").to_string()
    };
    assert!(ask(|trim| trim.body = 0).contains("no free joint"));
    // Also where the search would only get there, or where the speed is found.
    for speed in [Number::Given(-3.0), Number::free(1.0, -1.0, 5.0)] {
        let mut trim = Trim::new(&model, 1, Flight::hover());
        trim.flight.speed = speed;
        let refused = Trimmer::new(Arc::clone(&model), &trim).expect_err("it is below zero");
        assert!(refused.to_string().contains("never negative"), "{refused}");
    }
    assert!(ask(|trim| trim.body = 99).contains("no free joint"));
    assert!(ask(|trim| trim.flight.speed = Number::Given(f64::NAN)).contains("'speed'"));
    assert!(ask(|trim| trim.flight.bank = Number::free(0.0, 1.0, -1.0)).contains("'bank'"));
    assert!(ask(|trim| trim.controls[0].places[0].index = 99).contains("'m1'"));
    assert!(ask(|trim| trim.axes = Axes { up: false, ..NOTHING }).contains("0 equations"));
    assert!(ask(|trim| trim.search.tolerance = 0.0).contains("tolerance"));
    assert!(Control::actuator(&model, 4).is_err());
    let mut trimmer =
        Trimmer::new(Arc::clone(&model), &Trim::new(&model, 1, Flight::hover())).expect("right");
    let mut start = State::new(&*model);
    start.masses[1].mass = f64::NAN;
    assert!(trimmer.find(&start).is_err());
}

const NOTHING: Axes =
    Axes { forward: false, left: false, up: false, roll: false, pitch: false, yaw: false };
