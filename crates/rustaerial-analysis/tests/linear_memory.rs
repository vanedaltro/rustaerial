//! Linear models of aircraft whose control systems remember something, beside the simulation.

use std::f64::consts::TAU;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use rustaerial_analysis::linear::{
    Coordinate, Input, LinearModel, Linearization, Linearizer, Output, StateOf,
};
use rustaerial_analysis::{
    Axes, Control, Evaluator, Flight, Found, Measure, Number, Trim, Trimmer,
};
use rustaerial_format::{Loaded, Loader, load_file};
use rustaerial_model::{Model, State};
use rustaerial_sim::Simulation;

fn example(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../../examples/aircraft/{name}/{name}.xml"))
}

/// An aircraft in a steady flight.
struct Flying {
    model: Arc<Model<f64>>,
    loaded: Loaded,
    found: Found,
}

impl Flying {
    /// The courier at 16 m/s, whose autopilot holds attitude and speed if it is on.
    fn courier(is_on: bool) -> Self {
        let loaded = load_file(example("courier")).expect("it loads");
        let model = Arc::new(loaded.model.clone());
        let property = |name: &str| {
            Control::property(&model, 0, &loaded.builder.aircraft()[0], name).expect("it is there")
        };
        let free = |name: &str, start: f64, lower: f64, upper: f64| {
            property(name).with_value(Number::free(start, lower, upper))
        };
        let mut trim = Trim::new(&model, 1, Flight::level(16.0));
        if is_on {
            trim.flight.sideslip = Number::free(0.0, -0.2, 0.2);
            trim.controls.extend([
                free("hold/pitch-rad", 0.05, -1.0, 1.0),
                free("hold/roll-rad", 0.0, -1.0, 1.0),
                free("hold/speed-fps", 50.0, 0.0, 100.0),
                free("hold/throttle/initial-integrator-value", 0.5, 0.0, 1.0),
            ]);
        } else {
            for part in ["pitch", "roll", "yaw", "speed"] {
                let switch = property(&format!("hold/{part}-is-on"));
                trim.controls.push(switch.with_value(Number::Given(0.0)));
            }
            trim.controls.extend(
                [
                    "fcs/elevator-pos-rad",
                    "fcs/left-aileron-pos-rad",
                    "fcs/rudder-pos-rad",
                    "fcs/throttle-cmd-norm",
                ]
                .map(property),
            );
        }
        let found = find(&model, &trim, 100.0);
        Self { model, loaded, found }
    }

    /// The sailplane at 25 m/s, with a control system that moves its elevator.
    fn sailplane(system: &str) -> Self {
        let text = std::fs::read_to_string(example("sailplane")).expect("it is there");
        let text = text.replacen("<aerodynamics>", &format!("{system}<aerodynamics>"), 1);
        let loaded = Loader::new().load_text(&text, "sailplane.xml").expect("it loads");
        let model = Arc::new(loaded.model.clone());
        let order = Control::property(&model, 0, &loaded.builder.aircraft()[0], "in/order");
        let mut trim = Trim::new(&model, 1, Flight::glide(25.0));
        trim.axes = Axes::LONGITUDINAL;
        trim.flight.bank = Number::Given(0.0);
        trim.controls.push(order.expect("it is there"));
        let found = find(&model, &trim, 500.0);
        Self { model, loaded, found }
    }

    fn property(&self, name: &str) -> Control {
        let spec = &self.loaded.builder.aircraft()[0];
        Control::property(&self.model, 0, spec, name).expect("it is there")
    }

    /// The motion without what nothing depends on, and what these numbers do to it.
    fn asked(&self, inputs: &[&str]) -> Linearization {
        let mut asked = Linearization::new(&self.model);
        let without = ["way ahead", "way to the left", "turn to the left"];
        asked.states.retain(|state| !without.contains(&state.name.as_str()));
        asked.inputs = inputs.iter().map(|name| Input::new(self.property(name), "")).collect();
        asked.outputs = vec![
            Output::new("airspeed", "m/s", 1, Measure::Airspeed),
            Output::new("pitch", "rad", 1, Measure::Pitch),
            Output::new("height", "m", 1, Measure::Height),
        ];
        asked
    }

    /// The model over so many steps, with everything that is remembered.
    fn over_steps(&self, asked: &Linearization, steps: usize) -> LinearModel {
        let mut linearizer = Linearizer::new(Arc::clone(&self.model), asked).expect("it fits");
        linearizer
            .add_memory(self.loaded.builder.aircraft(), &self.found.state, steps)
            .expect("it has a model");
        linearizer.over_steps(&self.found.state, steps).expect("it has a model")
    }

    /// The outputs after each of `rounds` times `steps` steps of the simulation, when an input
    /// changes by this much: half the difference of more and less of it.
    fn flown(&self, asked: &Linearization, change: f64, steps: usize, rounds: usize) -> Vec<f64> {
        let mut evaluator = Evaluator::new(Arc::clone(&self.model));
        let mut fly = |change: f64| {
            let mut simulation = Simulation::new(Arc::clone(&self.model), 1).expect("it fits");
            let mut state = self.found.state.clone();
            let control = &asked.inputs[0].control;
            let place = control.places[0].index;
            let value = state.properties[place] / control.places[0].factor;
            control.write(&mut state, value + change);
            simulation.states_mut().store(0, &state).expect("it fits");
            let mut seen = Vec::new();
            for _ in 0..rounds {
                simulation.step(steps).expect("it steps");
                simulation.states().load(0, &mut state).expect("it is there");
                evaluator.accelerations(&state).expect("it fits");
                for measure in [Measure::Airspeed, Measure::Pitch, Measure::Height] {
                    seen.push(evaluator.measure(&state, 1, &measure));
                }
            }
            seen
        };
        let (more, less) = (fly(change), fly(-change));
        more.iter().zip(less).map(|(more, less)| (more - less) / 2.0).collect()
    }
}

fn find(model: &Arc<Model<f64>>, trim: &Trim, height: f64) -> Found {
    let mut start = State::new(&**model);
    start.positions[2] = height;
    let mut trimmer = Trimmer::new(Arc::clone(model), trim).expect("the trim is possible");
    let found = trimmer.find(&start).expect("the start is right");
    assert!(found.is_steady(), "{found}");
    found
}

/// The same outputs by the linear model.
fn predicted(linear: &LinearModel, change: f64, rounds: usize) -> Vec<f64> {
    let states = linear.states.len();
    let mut now = vec![0.0; states];
    let mut seen = Vec::new();
    let sum = |row: &[f64], x: &[f64]| row.iter().zip(x).map(|(a, x)| a * x).sum::<f64>();
    for _ in 0..rounds {
        now = (0..states)
            .map(|row| sum(linear.a.row(row), &now) + linear.b[(row, 0)] * change)
            .collect();
        seen.extend((0..linear.outputs.len()).map(|row| sum(linear.c.row(row), &now)));
    }
    seen
}

/// The largest difference for each of the three outputs, as a share of its largest value.
fn apart(one: &[f64], other: &[f64]) -> [f64; 3] {
    std::array::from_fn(|output| {
        let values = one.iter().zip(other).skip(output).step_by(3);
        let (distance, size) = values.fold((0.0_f64, 0.0_f64), |(distance, size), (one, other)| {
            (distance.max((one - other).abs()), size.max(other.abs()))
        });
        distance / size
    })
}

#[test]
fn an_autopilot_goes_on_as_its_model_says() {
    let flying = Flying::courier(true);
    for input in ["hold/pitch-rad", "hold/speed-fps"] {
        let asked = flying.asked(&[input]);
        // The channel for the throttle runs in every fourth step.
        let linear = flying.over_steps(&asked, 4);
        let rounds = 500;
        let change = 1e-4;
        let flown = flying.flown(&asked, change, 4, rounds);
        let share = apart(&predicted(&linear, change, rounds), &flown);
        assert!(share.iter().all(|share| *share < 1e-4), "{input}: {share:?}");
    }
}

/// Every kind of component that remembers something, between the command and the elevator.
const SYSTEM: &str = r#"
  <flight_control name="all that remember">
    <property value="0"> in/order </property>
    <channel name="slow" execrate="5">
      <lag_filter name="a/slow-lag"> <input> in/order </input> <c1> 2 </c1> </lag_filter>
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
      <pid name="a/pid"> <input> a/sum </input> <kp> 1 </kp> <kd> 0.1 </kd> </pid>
      <actuator name="a/servo">
        <input> a/pid </input> <lag> 20 </lag> <rate_limit> 0.5 </rate_limit>
        <delay type="time"> 0.05 </delay>
        <output> fcs/elevator-pos-rad </output>
      </actuator>
    </channel>
  </flight_control>
"#;

#[test]
fn filters_and_delays_are_states_from_step_to_step() {
    let flying = Flying::sailplane(SYSTEM);
    let asked = flying.asked(&["in/order"]);
    let linear = flying.over_steps(&asked, 5);
    let rounds = 50;
    let flown = flying.flown(&asked, 1e-5, 5, rounds);
    let share = apart(&predicted(&linear, 1e-5, rounds), &flown);
    // The sailplane falls 1.9 m meanwhile, which brings 1.8e-4 more density than its model has.
    assert!(share.iter().all(|share| *share < 1.8e-4), "{share:?}");
}

#[test]
fn a_model_in_time_and_one_in_steps_have_the_same_modes() {
    let flying = Flying::courier(false);
    let asked = flying.asked(&["fcs/throttle-cmd-norm"]);
    let mut linearizer = Linearizer::new(Arc::clone(&flying.model), &asked).expect("it fits");
    let linear = linearizer.at(&flying.found.state).expect("it has a model");
    let modes = linear.modes().expect("it has modes");
    let in_steps = flying.over_steps(&asked, 4).modes().expect("it has modes");
    let step = flying.model.options().timestep;
    // The engine is the fastest, and the simulation moves it on in explicit steps, as JSBSim does.
    let (engine, others) = modes.split_last().expect("there are some");
    assert!((engine.growth + 46.2).abs() < 0.1, "{engine:?}");
    let after = (1.0 + engine.growth * step).powi(4);
    let nearest = |right: [f64; 2]| {
        let distance =
            in_steps.iter().map(|mode| (mode.value[0] - right[0]).hypot(mode.value[1] - right[1]));
        distance.fold(f64::INFINITY, f64::min)
    };
    assert!(nearest([after, 0.0]) < 1e-4, "{after} {in_steps:?}");
    for mode in others {
        // The steps of the engine change the others a little, by some 1e-5.
        let (size, angle) = ((mode.growth * 4.0 * step).exp(), mode.swing * 4.0 * step);
        assert!(nearest([size * angle.cos(), size * angle.sin()]) < 1e-5, "{mode:?} {in_steps:?}");
    }
}

#[test]
fn integrals_grow_with_their_gains() {
    let flying = Flying::courier(true);
    let mut asked = flying.asked(&["hold/pitch-rad", "hold/speed-fps"]);
    asked.states.extend(Coordinate::integrals(&flying.model, flying.loaded.builder.aircraft()));
    let mut linearizer = Linearizer::new(Arc::clone(&flying.model), &asked).expect("it fits");
    let linear = linearizer.at(&flying.found.state).expect("it has a model");
    let state = |name: &str| linear.states.iter().position(|state| state.name == name);
    let pitch = state("hold/pitch-order/initial-integrator-value").expect("it is there");
    let speed = state("hold/throttle/initial-integrator-value").expect("it is there");
    let near = |value: f64, right: f64| assert!((value - right).abs() < 1e-7, "{value} {right}");
    // The gains of the file, for the pitch and for the airspeed in feet.
    let tilt = state("tilt up").expect("it is there");
    near(linear.a[(pitch, tilt)], 0.8 * linear.c[(1, tilt)]);
    near(linear.b[(pitch, 0)], -0.8);
    near(linear.b[(speed, 1)], 0.02);
    for state in 0..linear.states.len() {
        near(linear.a[(speed, state)], -0.02 / 0.3048 * linear.c[(0, state)]);
    }
    assert!(linear.drift.iter().all(|rate| rate.abs() < 1e-8), "{:?}", linear.drift);
}

#[test]
fn a_state_and_an_input_are_not_the_same_number() {
    let flying = Flying::courier(true);
    let mut asked = flying.asked(&["hold/pitch-rad"]);
    let place = asked.inputs[0].control.places[0].index;
    asked.states.push(Coordinate::new("pitch to hold", "rad", StateOf::Number(place)));
    let refused = Linearizer::new(Arc::clone(&flying.model), &asked);
    let text = refused.expect_err("both are the same number").to_string();
    assert!(text.contains("'hold/pitch-rad' writes the same number"), "{text}");
}

/// A motor that gets a share of the voltage, on a rail.
const ON_A_RAIL: &str = r#"<mujoco><option timestep="0.001"/>
  <custom><text name="rustaerial"><![CDATA[<aerial version="1">
    <battery name="pack" cells="4" capacity="1.5 Ah" resistance="0"/>
    <rotor name="main" actuator="main" spin="cw" diameter="0.24" inertia="4e-5" ct="0.11"
      cp="0.045" battery="pack" command="throttle">
      <motor kv="920 rpm/V" resistance="0.12" no_load_current="0.6"/>
    </rotor>
  </aerial>]]></text></custom>
  <worldbody><body pos="0 0 1"><joint name="rail" type="slide" axis="1 0 0"/>
    <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/><site name="main"/>
  </body></worldbody>
  <actuator><motor name="main" site="main" gear="0 0 1 0 0 0.02" ctrlrange="0 1"/></actuator>
</mujoco>"#;

#[test]
fn a_motor_on_a_throttle_has_the_lag_of_its_formula() {
    let model = Loader::new().load_text(ON_A_RAIL, "rail.xml").expect("it loads").model;
    let model = Arc::new(model);
    let (speed, throttle, inertia) = (700.0, 0.5, 4e-5);
    let mut state = State::new(&*model);
    state.rotors[0].speed = speed;
    state.controls[0] = throttle;
    let asked = Linearization::new(&model);
    let linear = Linearizer::new(Arc::clone(&model), &asked).expect("it fits").at(&state);
    let linear = linear.expect("it has a model");
    let rotor = linear.states.iter().position(|state| state.name == "speed of rotor main");
    let rotor = rotor.expect("it is there");
    // V s, and N m for each (rad/s)^2.
    let constant = 60.0 / (920.0 * TAU);
    let drag = 0.045 * model.options().air_density * 0.24_f64.powi(5) / TAU.powi(3);
    let per_speed = -(constant * constant / 0.12 + 2.0 * drag * speed) / inertia;
    let found = linear.a[(rotor, rotor)];
    assert!((found / per_speed - 1.0).abs() < 1e-6, "{found} {per_speed}");
    // The rest of the torque is that of the voltage, in which the throttle is a factor.
    let without = constant * (constant * speed / 0.12 + 0.6) + drag * speed * speed;
    let per_throttle = (linear.drift[rotor] + without / inertia) / throttle;
    let found = linear.b[(rotor, 0)];
    assert!((found / per_throttle - 1.0).abs() < 1e-6, "{found} {per_throttle}");
}
