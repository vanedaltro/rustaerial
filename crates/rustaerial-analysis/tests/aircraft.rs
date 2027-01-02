//! Steady flight of aircraft with the elements of JSBSim.

use std::path::Path;
use std::sync::Arc;

use rustaerial_analysis::{
    Axes, Control, Evaluator, Flight, Found, Measure, Number, Outcome, Trim, Trimmer,
};
use rustaerial_format::{Loaded, Loader, load_file};
use rustaerial_model::{Model, State};
use rustaerial_sim::Simulation;

fn load(path: &str) -> Loaded {
    load_file(Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").join(path)).expect("it loads")
}

#[test]
fn a_sailplane_glides_straight() {
    let loaded = load("examples/aircraft/sailplane/sailplane.xml");
    let model = Arc::new(loaded.model);
    let spec = &loaded.builder.aircraft()[0];
    let mut trim = Trim::new(&model, 1, Flight::glide(25.0));
    for name in ["fcs/elevator-pos-rad", "fcs/left-aileron-pos-rad", "fcs/rudder-pos-rad"] {
        trim.controls.push(Control::property(&model, 0, spec, name).expect("it is there"));
    }
    let mut start = State::new(&*model);
    start.positions[2] = 500.0;
    let mut trimmer = Trimmer::new(Arc::clone(&model), &trim).expect("the trim is possible");
    let found = trimmer.find(&start).expect("the start is right");
    assert!(found.is_steady(), "{found}");
    let climb = found.value("climb angle").expect("it is free");
    // The best glide of such an aircraft is near 1 in 35.
    assert!(climb < -1.0 / 50.0 && climb > -1.0 / 20.0, "{climb}");

    // The path of a minute is straight, apart from the air that gets denser.
    let mut simulation = Simulation::new(Arc::clone(&model), 1).expect("there is memory");
    found.start(&mut simulation).expect("it is the same model");
    let seconds = 10.0;
    #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "small")]
    simulation.step((seconds / model.options().timestep).round() as usize).expect("it steps");
    let mut state = State::new(&*model);
    simulation.states().load(0, &mut state).expect("there is one");
    let mut evaluator = Evaluator::new(Arc::clone(&model));
    evaluator.accelerations(&state).expect("it fits");
    let speed = evaluator.measure(&state, 1, &Measure::Airspeed);
    let fallen = 500.0 - evaluator.measure(&state, 1, &Measure::Height);
    // Its 7.5 m bring 7e-4 more density, at which it glides 0.009 m/s slower. Like every change, this
    // one overshoots, to twice that at most.
    assert!((speed - 25.0).abs() < 0.018, "{speed}");
    assert!((fallen + seconds * 25.0 * climb.sin()).abs() < 0.05, "{fallen}");
}

#[test]
fn too_slow_a_flight_says_what_is_missing() {
    let loaded = load("examples/aircraft/sailplane/sailplane.xml");
    let model = Arc::new(loaded.model);
    let spec = &loaded.builder.aircraft()[0];
    let mut trim = Trim::new(&model, 1, Flight::glide(8.0));
    // Banked upright it would need no lift, because nothing looks at what is to the side.
    trim.flight.bank = Number::Given(0.0);
    trim.flight.climb = Number::free(-0.1, -0.3, 0.3);
    let elevator = Control::property(&model, 0, spec, "fcs/elevator-pos-rad");
    trim.controls.push(elevator.expect("it is there"));
    trim.axes = Axes::LONGITUDINAL;
    let mut trimmer = Trimmer::new(Arc::clone(&model), &trim).expect("the trim is possible");
    let mut start = State::new(&*model);
    start.positions[2] = 500.0;
    let found = trimmer.find(&start).expect("the start is right");
    assert_eq!(found.outcome, Outcome::NotFound, "{found}");
    assert!(found.to_string().starts_with("there is no steady state"), "{found}");
    // The wing gives the most that it can, and the elevator would help with its lift.
    assert!(found.limiting().is_some(), "{found}");
}

/// Every kind of component that remembers something, between the command and the elevator.
const SYSTEM: &str = r#"
  <flight_control name="all that remember">
    <property value="0"> in/order </property>
    <channel name="slow" execrate="5">
      <lag_filter name="a/slow-lag"> <input> in/order </input> <c1> 0.02 </c1> </lag_filter>
    </channel>
    <channel name="elevator">
      <lag_filter name="a/lag"> <input> a/slow-lag </input> <c1> 40 </c1> </lag_filter>
      <lead_lag_filter name="a/lead">
        <input> a/lag </input> <c1> 1 </c1> <c2> 2 </c2> <c3> 3 </c3> <c4> 2 </c4>
      </lead_lag_filter>
      <second_order_filter name="a/second">
        <input> a/lead </input>
        <c1> 0 </c1> <c2> 0 </c2> <c3> 9 </c3> <c4> 1 </c4> <c5> 0.6 </c5> <c6> 9 </c6>
      </second_order_filter>
      <washout_filter name="a/washout"> <input> a/second </input> <c1> 0.5 </c1> </washout_filter>
      <summer name="a/sum"> <input> a/second </input> <input> a/washout </input> </summer>
      <pid name="a/pid">
        <input> a/sum </input> <kp> 1 </kp> <kd> 0.1 </kd>
      </pid>
      <kinematic name="a/travel">
        <input> a/pid </input>
        <traverse>
          <setting> <position> -1 </position> <time> 0 </time> </setting>
          <setting> <position> 1 </position> <time> 8 </time> </setting>
        </traverse>
      </kinematic>
      <actuator name="a/servo">
        <input> a/travel </input> <lag> 20 </lag> <rate_limit> 0.5 </rate_limit>
        <delay type="time"> 0.25 </delay>
        <output> fcs/elevator-pos-rad </output>
      </actuator>
    </channel>
  </flight_control>
  <aerodynamics>"#;

/// Flies on for some seconds, and returns the largest change of the velocities and of the numbers
/// of aircraft from the named place on.
fn change_in_flight(
    model: &Arc<Model<f64>>,
    found: &rustaerial_analysis::Found,
    seconds: f64,
) -> [f64; 2] {
    let mut simulation = Simulation::new(Arc::clone(model), 1).expect("there is memory");
    found.start(&mut simulation).expect("it is the same model");
    #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "small")]
    simulation.step((seconds / model.options().timestep).round() as usize).expect("it steps");
    assert_eq!(simulation.failures().count(), 0);
    let mut state = State::new(&**model);
    simulation.states().load(0, &mut state).expect("there is one");
    let largest = |now: &[f64], start: &[f64]| {
        now.iter().zip(start).fold(0.0, |most: f64, (now, start)| most.max((now - start).abs()))
    };
    let aircraft = &model.aircraft()[0];
    let named = aircraft.stored..aircraft.stored + aircraft.stored_count;
    [
        largest(&state.velocities, &found.state.velocities),
        largest(&state.properties[named.clone()], &found.state.properties[named]),
    ]
}

#[test]
fn control_systems_are_at_their_end() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/aircraft/sailplane/sailplane.xml");
    let text = std::fs::read_to_string(&path).expect("it is there");
    let text = text.replacen("<aerodynamics>", SYSTEM, 1);
    let loaded = Loader::new().load_text(&text, "sailplane.xml").expect("it loads");
    let model = Arc::new(loaded.model);
    let spec = &loaded.builder.aircraft()[0];
    let order = Control::property(&model, 0, spec, "in/order").expect("it is there");
    let mut state = State::new(&*model);
    state.positions[2] = 500.0;
    state.velocities[0] = 25.0;
    let place = order.places[0].index;
    state.properties[place] = 0.3;
    let mut evaluator = Evaluator::new(Arc::clone(&model));
    assert!(evaluator.settle(&mut state, true).expect("it fits"), "{:?}", evaluator.restless());
    let value = |state: &State<f64>, name: &str| {
        let measure = Measure::property(0, spec, name).expect("it is there");
        evaluator.measure(state, 1, &measure)
    };
    // All pass their input on in the end, but the washout, whose end is zero.
    assert!(value(&state, "a/washout").abs() < 1e-11);
    for name in ["a/slow-lag", "a/lag", "a/second", "a/travel", "fcs/elevator-pos-rad"] {
        let value = value(&state, name);
        assert!((value - 0.3).abs() < 1e-11, "{name}: {value}");
    }

    // The steady glide needs an order, and nothing moves in the system when the flight begins.
    let mut trim = Trim::new(&model, 1, Flight::glide(25.0));
    trim.axes = Axes::LONGITUDINAL;
    trim.flight.bank = Number::Given(0.0);
    trim.controls.push(order);
    let mut trimmer = Trimmer::new(Arc::clone(&model), &trim).expect("the trim is possible");
    let found = trimmer.find(&state).expect("the start is right");
    assert!(found.is_steady(), "{found}");
    let [velocity, numbers] = change_in_flight(&model, &found, 2.0);
    // Two seconds bring 1.5e-4 more density, half of which is the share of the speed.
    assert!(velocity < 25.0 * 1.5e-4, "{velocity}");
    assert!(numbers < 1e-10, "{numbers}");
}

#[test]
fn an_aircraft_with_an_autopilot_is_steady_with_and_without_it() {
    let loaded = load("examples/aircraft/courier/courier.xml");
    let model = Arc::new(loaded.model);
    let spec = &loaded.builder.aircraft()[0];
    let property = |name: &str| Control::property(&model, 0, spec, name).expect("it is there");
    let mut start = State::new(&*model);
    start.positions[2] = 100.0;
    // With its channels switched off, surfaces and throttle are free.
    let mut trim = Trim::new(&model, 1, Flight::level(16.0));
    for name in ["hold/pitch-is-on", "hold/roll-is-on", "hold/yaw-is-on", "hold/speed-is-on"] {
        trim.controls.push(property(name).with_value(Number::Given(0.0)));
    }
    let surfaces = ["fcs/elevator-pos-rad", "fcs/left-aileron-pos-rad", "fcs/rudder-pos-rad"];
    trim.controls.extend(surfaces.map(property));
    trim.controls.push(property("fcs/throttle-cmd-norm"));
    let evaluator = Evaluator::new(Arc::clone(&model)).with_names(loaded.builder.aircraft());
    let mut trimmer =
        Trimmer::with_evaluator(evaluator.clone(), &trim).expect("the trim is possible");
    let found = trimmer.find(&start).expect("the start is right");
    assert!(found.is_steady(), "{found}");
    // The integrals of what is off stay where they were, and are no part of the answer.
    let integrals: Vec<_> =
        evaluator.integrals().iter().map(|at| found.state.properties[*at]).collect();
    assert_eq!(integrals, [0.0; 2]);
    let names = |found: &Found| {
        let unknowns = found.unknowns.iter().map(|value| value.name.clone());
        let all = unknowns.chain(found.left.iter().map(|left| left.name.clone()));
        all.filter(|name| name.contains("integrator")).collect::<Vec<_>>()
    };
    assert!(names(&found).is_empty(), "{found:?}");
    // Level flight stays what it is, with a motor that turns already.
    let [velocity, numbers] = change_in_flight(&model, &found, 5.0);
    assert!(velocity < 1e-6 && numbers < 1e-6, "{velocity} {numbers}");
    assert!(found.power > 10.0, "{}", found.power);

    // The same by its autopilot, whose integrals find their places. What it is told to hold has to
    // be what the flight has.
    let mut trim = Trim::new(&model, 1, Flight::level(16.0));
    trim.flight.sideslip = Number::free(0.0, -0.2, 0.2);
    trim.controls.push(property("hold/pitch-rad").with_value(Number::free(0.05, -1.0, 1.0)));
    trim.controls.push(property("hold/roll-rad").with_value(Number::free(0.0, -1.0, 1.0)));
    trim.controls.push(property("hold/speed-fps").with_value(Number::free(50.0, 0.0, 100.0)));
    // Near zero the motor is too slow to push, and a little more changes nothing. So the search
    // needs a start from which it can feel the throttle.
    let throttle = property("hold/throttle/initial-integrator-value");
    trim.controls.push(throttle.with_value(Number::free(0.5, 0.0, 1.0)));
    let mut trimmer = Trimmer::with_evaluator(evaluator, &trim).expect("the trim is possible");
    let found = trimmer.find(&start).expect("the start is right");
    assert!(found.is_steady(), "{found}");
    assert!(names(&found).contains(&"hold/pitch-order/initial-integrator-value".to_owned()));
    let [velocity, _] = change_in_flight(&model, &found, 5.0);
    assert!(velocity < 1e-6, "{velocity}");
}

#[test]
fn what_goes_on_changing_is_reported() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/aircraft/sailplane/sailplane.xml");
    let text = std::fs::read_to_string(&path).expect("it is there");
    let system = r#"<system name="count"><channel name="count">
        <summer name="count/runs"> <input> count/runs </input> <bias> 1 </bias> </summer>
      </channel></system> <aerodynamics>"#;
    let text = text.replacen("<aerodynamics>", system, 1);
    let loaded = Loader::new().load_text(&text, "sailplane.xml").expect("it loads");
    let model = Arc::new(loaded.model);
    let spec = &loaded.builder.aircraft()[0];
    let mut trim = Trim::new(&model, 1, Flight::glide(25.0));
    trim.axes = Axes::LONGITUDINAL;
    let elevator = Control::property(&model, 0, spec, "fcs/elevator-pos-rad");
    trim.controls.push(elevator.expect("it is there"));
    let evaluator = Evaluator::new(Arc::clone(&model)).with_names(loaded.builder.aircraft());
    let mut trimmer = Trimmer::with_evaluator(evaluator, &trim).expect("the trim is possible");
    let mut start = State::new(&*model);
    start.positions[2] = 500.0;
    let found = trimmer.find(&start).expect("the start is right");
    assert_eq!(found.outcome, Outcome::Restless, "{found}");
    assert!(found.restless.contains(&"count/runs".to_owned()), "{found}");
}
