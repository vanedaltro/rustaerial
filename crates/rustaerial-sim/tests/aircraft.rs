//! Aircraft with named values: that they fly alike in all copies and threads, and that what
//! they remember from step to step is right.

mod common;

use std::sync::Arc;

use common::{INTEGRATORS, add_engine, aircraft, aircraft_with, controlled, drone, tricycle};
use rustaerial_dynamics::{Workspace, forward, start_control_systems, step};
use rustaerial_flight::{AircraftForces, standard_atmosphere};
use rustaerial_math::Real;
use rustaerial_model::aircraft::{Aircraft, EngineValue, Signal, Source, View};
use rustaerial_model::{BatchState, Integrator, Model, Quantity, StageInput, Stages, State};
use rustaerial_sim::{Simulation, with_model_stages};

/// The place of its own number in the state.
fn share_of<T: Real>(model: &Model<T>) -> usize {
    // The wing area and the reference point come first.
    model.aircraft()[0].stored + 4
}

/// A flight of this copy. All are different.
fn start<T: Real>(model: &Model<T>, copy: usize) -> State<T> {
    let mut state = State::new(model);
    let number = f64::from(u32::try_from(copy).unwrap());
    let velocity =
        [30.0 + number % 7.0, 0.1 * (number % 5.0), -1.0, 0.1, 0.02 * (number % 3.0), 0.0];
    state.velocities = velocity.map(T::from_f64).to_vec();
    state.properties[share_of(model)] = T::from_f64(0.01 + 0.001 * (number % 11.0));
    state
}

fn bits<T: Real>(state: &State<T>) -> Vec<u64> {
    let numbers = [&state.positions, &state.velocities, &state.properties];
    numbers.into_iter().flatten().map(|value| value.to_f64().to_bits()).collect()
}

fn state_of<T: Real>(model: &Model<T>, states: &BatchState<T>, copy: usize) -> State<T> {
    let mut state = State::new(model);
    states.load(copy, &mut state).unwrap();
    state
}

fn copies_equal_single_runs<T: Real>(model: fn(Integrator) -> Arc<Model<T>>) {
    for integrator in INTEGRATORS {
        let model = model(integrator);
        let mut many = Simulation::new(Arc::clone(&model), 50).unwrap().with_threads(3).unwrap();
        for copy in 0..50 {
            many.states_mut().store(copy, &start(&model, copy)).unwrap();
        }
        many.step(40).unwrap();
        assert_eq!(many.failures().count(), 0);
        for copy in 0..50 {
            let mut one = Simulation::new(Arc::clone(&model), 1).unwrap();
            one.states_mut().store(0, &start(&model, copy)).unwrap();
            // What is remembered is in the state, so a restored run goes on alike.
            one.step(15).unwrap();
            let saved = one.save();
            let mut other = Simulation::new(Arc::clone(&model), 1).unwrap();
            other.restore(&saved).unwrap();
            other.step(25).unwrap();
            let (ours, theirs) =
                (state_of(&model, other.states(), 0), state_of(&model, many.states(), copy));
            assert_eq!(bits(&ours), bits(&theirs), "{integrator:?}, copy {copy}");
        }
    }
}

#[test]
fn copies_equal_single_runs_that_stop_in_between() {
    copies_equal_single_runs::<f64>(aircraft);
    copies_equal_single_runs::<f32>(aircraft);
}

#[test]
fn copies_with_control_systems_equal_single_runs() {
    copies_equal_single_runs::<f64>(controlled);
    copies_equal_single_runs::<f32>(controlled);
}

/// The control systems run twice before the first step, and then at the end of each.
#[test]
fn channels_have_their_own_rate_and_switch() {
    let model = controlled::<f64>(Integrator::Euler);
    let [switch, runs, slow_runs] = [1, 3, 4].map(|place| share_of(&model) + place);
    let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
    simulation.states_mut().store(0, &start(&model, 1)).unwrap();
    let mut found = Vec::new();
    for step in 1..=12 {
        simulation.step(1).unwrap();
        let mut state = state_of(&model, simulation.states(), 0);
        assert_eq!(state.properties[runs], f64::from(step + 2));
        found.push(state.properties[slow_runs]);
        // It is off in the steps 6 and 7, and does not count them.
        state.properties[switch] = if (5..7).contains(&step) { 0.0 } else { 1.0 };
        simulation.states_mut().store(0, &state).unwrap();
    }
    assert_eq!(found, [2.0, 2.0, 3.0, 3.0, 3.0, 3.0, 3.0, 4.0, 4.0, 4.0, 5.0, 5.0]);

    // After a reset all begins again.
    simulation.reset(0).unwrap();
    simulation.states_mut().store(0, &start(&model, 1)).unwrap();
    simulation.step(3).unwrap();
    let state = state_of(&model, simulation.states(), 0);
    assert_eq!((state.properties[runs], state.properties[slow_runs]), (5.0, 3.0));
}

/// What the start does can be seen before the first step, and that step then does not do it again.
#[test]
fn control_systems_can_start_before_the_first_step() {
    for integrator in INTEGRATORS {
        let model = controlled::<f64>(integrator);
        let stages = with_model_stages(&model, Stages::new());
        let mut workspace = Workspace::new(&model);
        let mut usual = start(&model, 1);
        let mut started = usual.clone();
        for _ in 0..2 {
            start_control_systems(&model, &stages, &mut started, &mut workspace).unwrap();
            assert_eq!(started.properties[share_of(&model) + 3], 2.0);
        }
        assert_eq!(started.velocities, usual.velocities);
        for state in [&mut usual, &mut started] {
            step(&model, &stages, state, &mut workspace).unwrap();
        }
        assert_eq!(bits(&usual), bits(&started), "{integrator:?}");

        // It says so if it cannot, and changes nothing.
        let mut broken = start(&model, 1);
        broken.properties[share_of(&model)] = f64::NAN;
        let before = bits(&broken);
        start_control_systems(&model, &stages, &mut broken, &mut workspace).unwrap_err();
        assert_eq!(bits(&broken), before);
    }
}

/// The value of a signal in the state after `steps`.
fn read(model: &Model<f64>, state: &State<f64>, signal: Signal) -> f64 {
    read_source(model, state, Source::Signal(signal))
}

fn read_source(model: &Model<f64>, state: &State<f64>, source: Source) -> f64 {
    let stages = with_model_stages(model, Stages::new());
    let mut workspace = Workspace::new(model);
    forward(model, &stages, state, &mut workspace).unwrap();
    let input = StageInput {
        model,
        state,
        bodies: workspace.bodies(),
        rotor_accelerations: workspace.rotor_accelerations(),
    };
    let view = View::plain(source);
    let forces = AircraftForces::new(model).unwrap();
    forces.read(&input, 0, &view, workspace.aircraft(), workspace.accelerations()).unwrap()
}

/// The speed of the propeller is where its power is that of the motor, and the thrust follows from
/// the speed. Both are computed by hand here.
#[test]
fn a_propeller_gets_as_fast_as_its_motor_can_turn_it() {
    let model = aircraft_with::<f64>(Integrator::Euler, |it| add_engine(it, 0, 0.1, 0.04));
    let engine = model.aircraft()[0].engines[0];
    let [throttle, speed] =
        [engine.throttle, engine.speed].map(|place| model.aircraft()[0].stored + place);
    for part in [0.4, 1.0] {
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        let mut state = start(&model, 0);
        state.properties[throttle] = part;
        simulation.states_mut().store(0, &state).unwrap();
        simulation.step(1000).unwrap();
        let state = state_of(&model, simulation.states(), 0);
        let found = state.properties[speed];
        let density = standard_atmosphere(state.positions[2]).density;
        // The motor gives U s / R - w / (K R) - I0 as current, and torque for it.
        let torque = |speed: f64| ((11.0 * part - speed / 90.0) / 0.05 - 1.2) / 90.0;
        let air = |speed: f64| {
            0.04 * density * (speed / std::f64::consts::TAU).powi(3) * 0.28_f64.powi(5) / speed
        };
        let (mut low, mut high) = (1.0, 1000.0);
        for _ in 0..60 {
            let middle = f64::midpoint(low, high);
            if torque(middle) > air(middle) { low = middle } else { high = middle }
        }
        assert!((found / low - 1.0).abs() < 1e-3, "{found} {low}");
        let value = |value| read_source(&model, &state, Source::Engine(0, value));
        let thrust = 0.1 * density * (found / std::f64::consts::TAU).powi(2) * 0.28_f64.powi(4);
        assert!((value(EngineValue::Thrust) / thrust - 1.0).abs() < 1e-12);
        assert!((value(EngineValue::Torque) + torque(found)).abs() < 1e-12 * torque(found).abs());
        // The aircraft gets it at the nose.
        assert!((read(&model, &state, Signal::EngineForceX) / thrust - 1.0).abs() < 1e-12);
    }
}

/// A propeller that turns clockwise, as seen from behind, pulls the nose to the right when the
/// aircraft lifts it: the rotation follows the torque. Older files have the other sign.
#[test]
fn a_propeller_is_a_gyroscope() {
    for (is_clockwise, is_reversed, sign) in
        [(true, false, 1.0), (false, false, -1.0), (true, true, -1.0), (false, true, 1.0)]
    {
        let model = aircraft_with::<f64>(Integrator::Euler, |aircraft| {
            add_engine(aircraft, 0, 0.0, 0.0);
            let mut engine = aircraft.engines.iter().next().unwrap().clone();
            (engine.is_clockwise, engine.is_gyro_reversed) = (is_clockwise, is_reversed);
            engine.number = 1;
            aircraft.add_engine(engine);
        });
        let engine = model.aircraft()[0].engines[1];
        let mut state = State::new(&model);
        // The nose goes up with 2 rad/s, which is a negative turn about the axis to the left.
        state.velocities[4] = -2.0;
        state.properties[model.aircraft()[0].stored + engine.speed] = 500.0;
        let torque = read(&model, &state, Signal::EngineTorqueZ);
        // To the right is a negative turn about the axis that points up.
        let expected = -sign * 2.0 * 6e-5 * 500.0;
        assert!((torque - expected).abs() < 1e-12, "{torque} {expected}");
    }
}

#[test]
fn drag_brakes_by_what_the_air_and_the_number_of_the_copy_say() {
    let model = aircraft::<f64>(Integrator::Euler);
    let mut state = State::new(&model);
    state.velocities[0] = 30.0;
    for share in [0.0, 0.05, 0.4] {
        state.properties[share_of(&model)] = share;
        let pressure = 0.5 * standard_atmosphere(500.0).density * 900.0;
        let expected = -pressure * 2.0 * share / 40.0;
        let found = read(&model, &state, Signal::AccelerationX);
        assert!((found - expected).abs() <= 1e-13, "{found} {expected}");
    }
    // The wing area belongs to the copy too.
    state.properties[model.aircraft()[0].stored] = 4.0;
    let [drag, pressure] = [Signal::Drag, Signal::DynamicPressure].map(|s| read(&model, &state, s));
    assert!((drag - pressure * 4.0 * 0.4).abs() < 1e-10);
}

#[test]
fn late_values_are_those_of_the_step_before() {
    for integrator in INTEGRATORS {
        let model = aircraft::<f64>(integrator);
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        simulation.states_mut().store(0, &start(&model, 4)).unwrap();
        let remembered: Vec<_> =
            model.aircraft()[0].loads.iter().filter(|load| load.remembered.is_some()).collect();
        // Two signals, and the results of two functions.
        assert_eq!(remembered.len(), 4);
        for step in 0..3 {
            let before = state_of(&model, simulation.states(), 0);
            simulation.step(1).unwrap();
            let after = state_of(&model, simulation.states(), 0);
            assert_eq!(after.properties[model.aircraft()[0].numbers.start], 1.0);
            // Before the first step nothing is remembered, so its forces are computed twice.
            if step == 0 {
                continue;
            }
            for load in &remembered {
                let source = load.view.source;
                let (found, now) = (
                    after.properties[load.remembered.unwrap()],
                    read_source(&model, &before, source),
                );
                assert!(now != 0.0);
                assert_eq!(found.to_bits(), now.to_bits(), "{integrator:?}, {source:?}");
            }
        }
    }
}

#[test]
fn a_failed_copy_keeps_what_it_remembers() {
    for (integrator, model) in
        INTEGRATORS.into_iter().flat_map(|one| [(one, aircraft(one)), (one, controlled(one))])
    {
        let mut simulation = Simulation::new(Arc::clone(&model), 2).unwrap();
        for copy in 0..2 {
            simulation.states_mut().store(copy, &start(&model, copy)).unwrap();
        }
        simulation.step(5).unwrap();
        let mut broken = state_of(&model, simulation.states(), 1);
        broken.properties[share_of(&model)] = 1e300;
        simulation.states_mut().store(1, &broken).unwrap();
        simulation.step(5).unwrap();
        assert_eq!(simulation.failures().map(|failure| failure.copy).collect::<Vec<_>>(), [1]);
        let found = state_of(&model, simulation.states(), 1);
        assert_eq!(bits(&found), bits(&broken), "{integrator:?}");
    }
}

/// The constants of functions are in a workspace too, and two models can have equal sizes.
#[test]
fn a_workspace_does_not_keep_the_numbers_of_another_aircraft() {
    let of = |pull| tricycle::<f64>(Integrator::Euler, pull);
    let (weak, strong) = (of(1.0), of(900.0));
    let stages = with_model_stages(&strong, Stages::new());
    let mut simulation = Simulation::new(Arc::clone(&strong), 1).unwrap();
    let mut begin = State::new(&strong);
    begin.positions[2] = 500.0;
    begin.velocities[0] = 30.0;
    simulation.states_mut().store(0, &begin).unwrap();
    // The first step of a flight fills all registers anyway.
    simulation.step(3).unwrap();
    let state = state_of(&strong, simulation.states(), 0);

    let mut used = Workspace::new(&weak);
    forward(&weak, &with_model_stages(&weak, Stages::new()), &State::new(&weak), &mut used)
        .unwrap();
    forward(&strong, &stages, &state, &mut used).unwrap();
    let mut new = Workspace::new(&strong);
    forward(&strong, &stages, &state, &mut new).unwrap();
    assert_eq!(used.accelerations(), new.accelerations());
}

/// Rolls, slides or falls onto its tail, and no copy like another.
fn rolling<T: Real>(model: &Model<T>, copy: usize) -> State<T> {
    let mut state = State::new(model);
    let number = f64::from(u32::try_from(copy).unwrap());
    let velocity = [
        number % 9.0,
        0.5 * (number % 4.0),
        -0.2 * (number % 6.0),
        0.0,
        -0.3 * (number % 3.0),
        0.1,
    ];
    state.velocities = velocity.map(T::from_f64).to_vec();
    state
}

fn wheels_are_alike_in_all_copies<T: Real>() {
    for integrator in INTEGRATORS {
        let model = tricycle::<T>(integrator, 90.0);
        let mut many = Simulation::new(Arc::clone(&model), 21).unwrap().with_threads(3).unwrap();
        for copy in 0..21 {
            many.states_mut().store(copy, &rolling(&model, copy)).unwrap();
        }
        many.step(400).unwrap();
        assert_eq!(many.failures().count(), 0);
        for copy in 0..21 {
            let mut one = Simulation::new(Arc::clone(&model), 1).unwrap();
            one.states_mut().store(0, &rolling(&model, copy)).unwrap();
            // The friction to begin with and the angle of the nose wheel are in the state.
            one.step(150).unwrap();
            let saved = one.save();
            let mut other = Simulation::new(Arc::clone(&model), 1).unwrap();
            other.restore(&saved).unwrap();
            other.step(250).unwrap();
            let (ours, theirs) =
                (state_of(&model, other.states(), 0), state_of(&model, many.states(), copy));
            assert_eq!(bits(&ours), bits(&theirs), "{integrator:?}, copy {copy}");
        }
    }
}

#[test]
fn aircraft_on_wheels_equal_single_runs_that_stop_in_between() {
    wheels_are_alike_in_all_copies::<f64>();
    wheels_are_alike_in_all_copies::<f32>();
}

/// Stands for a minute and returns its height, and its fastest motion in the last half.
fn stand<T: Real>(integrator: Integrator) -> (f64, f64) {
    let model = tricycle::<T>(integrator, 0.0);
    let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
    simulation.step(30 * 240).unwrap();
    let mut fastest = 0.0_f64;
    for _ in 0..30 {
        simulation.step(240).unwrap();
        let state = state_of(&model, simulation.states(), 0);
        let speeds = state.velocities.iter().map(|speed| speed.to_f64().abs());
        fastest = speeds.fold(fastest, f64::max);
    }
    (state_of(&model, simulation.states(), 0).positions[2].to_f64(), fastest)
}

#[test]
fn an_aircraft_stands_still_on_its_springs() {
    // A quarter of the weight is on the nose, 1.5 m ahead of the centre of mass, and the rest
    // half a metre behind it, so the nose wheel is pressed in less than the two others.
    let weight = 300.0 * 9.81;
    let (nose, main) = (0.25 * weight / 30_000.0, 0.375 * weight / 30_000.0);
    let expected = 1.0 - (nose + 3.0 * main) / 4.0;
    for integrator in INTEGRATORS {
        let (height, fastest) = stand::<f64>(integrator);
        // The slope of the body, which this leaves out, is 0.006.
        assert!((height - expected).abs() < 1e-4, "{integrator:?}: {height} {expected}");
        assert!(fastest < 1e-9, "{integrator:?}: {fastest}");
        let (height, fastest) = stand::<f32>(integrator);
        assert!((height - expected).abs() < 1e-4, "{integrator:?}: {height} {expected}");
        assert!(fastest < 1e-4, "{integrator:?}: {fastest}");
    }
}

#[test]
fn a_parachute_slows_along_the_path() {
    let model = tricycle::<f64>(Integrator::Euler, 90.0);
    for velocity in [[30.0, 0.0, 0.0], [20.0, 7.0, -4.0], [-3.0, 1.0, 9.0]] {
        let mut state = State::new(&model);
        state.positions[2] = 500.0;
        state.velocities[..3].copy_from_slice(&velocity);
        let pull = [Signal::AccelerationX, Signal::AccelerationY, Signal::AccelerationZ]
            .map(|signal| read(&model, &state, signal));
        let speed = velocity.iter().map(|part| part * part).sum::<f64>().sqrt();
        // The body is level, so its axes are those of the world.
        for ((found, velocity), fall) in pull.into_iter().zip(velocity).zip([0.0, 0.0, 9.81]) {
            let expected = -90.0 / 300.0 * velocity / speed - fall;
            assert!((found - expected).abs() < 1e-12, "{found} {expected}");
        }
    }
}

#[test]
fn models_without_aircraft_keep_no_more_than_before() {
    let model = drone::<f64>(Integrator::Euler);
    assert!(AircraftForces::new(&model).is_none());
    assert_eq!(Quantity::Properties.size(&model), 0);
    let model = aircraft::<f64>(Integrator::Euler);
    // The wing area, the reference point, the share, and four late values.
    assert_eq!(Quantity::Properties.size(&model), Aircraft::<f64>::HEAD + 4 + 1 + 4);
    assert_eq!(model.aircraft_name(0), "glider");
    let state = State::new(&model);
    assert_eq!(read(&model, &state, Signal::Height), 500.0);
    assert_eq!(state.positions[2], 500.0);
}
