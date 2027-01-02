//! Policies that fly aircraft whose files have a control system.

use rustaerial_env::{EnvBatch, EnvError, Registry, ResetMode, Task, TermSpec, Value};
use rustaerial_format::Loader;
use rustaerial_math::Real;
use rustaerial_model::ModelBuilder;

use crate::common::{EXAMPLES, options};

fn courier() -> ModelBuilder {
    let path = format!("{EXAMPLES}/aircraft/courier/courier.xml");
    Loader::new().load_file(path).unwrap().builder
}

fn names(names: &[&str]) -> Value {
    Value::List(names.iter().map(|name| Value::from(*name)).collect())
}

fn task(action: TermSpec) -> Task {
    // The timestep and the integrator are those that JSBSim has.
    let base = "action = 'motor'\ntime_limit = 60\nsteps_per_action = 2\n\
                observation = ['attitude', 'velocity', 'turn_rate', 'last_action']\n\
                integrator = 'rk4'\ntimestep = 0.008333333333333333";
    let high = Value::List(vec![Value::from([0.0, 0.0, 120.0, 40.0])]);
    let random = vec![
        TermSpec::new("start_place").with("places", high),
        TermSpec::new("start_speed").with("speed", 14.0),
    ];
    Task { action, random, ..Task::from_toml(base).unwrap() }
}

fn batch<T: Real>(action: TermSpec, envs: usize) -> Result<EnvBatch<T>, EnvError> {
    let options = options(envs, 3, ResetMode::SameStep);
    EnvBatch::new(&task(action), &courier(), &options, Registry::default())
}

/// The policy moves the elevator instead of the pitch channel.
fn elevator() -> TermSpec {
    TermSpec::new("properties")
        .with("names", names(&["fcs/elevator-pos-rad"]))
        .with("off", names(&["hold/pitch-is-on"]))
        .with("low", -0.4)
        .with("high", 0.4)
}

/// A number of the aircraft in an environment, by its name in JSBSim.
fn value<T: Real>(batch: &EnvBatch<T>, env: usize, name: &str) -> f64 {
    let builder = courier();
    let view = builder.aircraft()[0].properties.look_up(name, &[]).unwrap();
    let rustaerial_model::aircraft::Source::Stored(place) = view.source else {
        panic!("{name} is not stored");
    };
    let stored = batch.setup().model.aircraft()[0].stored;
    let copy = batch.states().copy(env).unwrap();
    let number = copy.quantity(rustaerial_model::Quantity::Properties).get(stored + place);
    view.of(number.unwrap().to_f64())
}

/// Roll and pitch in the axes of aircraft: right wing down, and nose up.
fn angles<T: Real>(batch: &EnvBatch<T>, env: usize) -> [f64; 2] {
    let copy = batch.states().copy(env).unwrap();
    let [w, x, y, z] = [3, 4, 5, 6].map(|at| copy.positions().get(at).unwrap().to_f64());
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    [roll, -(2.0 * (w * y - z * x)).asin()]
}

/// A policy takes the place of the pitch control, and the channels for roll, yaw and speed go on.
#[test]
fn a_policy_is_the_pitch_control_and_the_other_channels_go_on() {
    let goals = [0.0, 0.1, 0.2];
    let mut batch = batch::<f64>(elevator(), goals.len()).unwrap();
    for call in 0..2400 {
        for (env, goal) in goals.iter().enumerate() {
            let [_, pitch] = angles(&batch, env);
            let rate = -batch.states().copy(env).unwrap().velocities().get(4).unwrap();
            // Up to 0.4 rad for an action of 1. The elevator goes down for a nose that is too high.
            let order = 1.5 * (pitch - goal) + 0.15 * rate;
            batch.actions_mut()[env] = (order / 0.4).clamp(-1.0, 1.0);
        }
        let given = batch.actions_mut().to_vec();
        batch.step().unwrap();
        for (env, action) in given.into_iter().enumerate() {
            // Nothing else writes the elevator.
            let found = value(&batch, env, "fcs/elevator-pos-rad");
            assert!((found - 0.4 * action).abs() < 1e-12, "call {call}: {found}");
            assert_eq!(value(&batch, env, "hold/pitch-is-on"), 0.0);
        }
    }
    for (env, goal) in goals.into_iter().enumerate() {
        let [roll, pitch] = angles(&batch, env);
        assert!((pitch - goal).abs() < 0.05, "{pitch} instead of {goal}");
        // Each other channel does its work: the wings are level, although the propeller pulls them
        // to one side, and the motor holds the speed of 50 ft/s in the climb and without one.
        assert!(roll.abs() < 0.03, "{roll}");
        assert!(value(&batch, env, "fcs/left-aileron-pos-rad") != 0.0);
        let copy = batch.states().copy(env).unwrap();
        let speed: f64 = (0..3).map(|at| copy.velocities().get(at).unwrap().powi(2)).sum();
        let speed = speed.sqrt() / 0.3048;
        assert!((speed - 50.0).abs() < 2.0, "{speed}");
    }
    let throttle = |env| value(&batch, env, "fcs/throttle-cmd-norm");
    assert!(throttle(2) > throttle(0) + 0.1, "{} {}", throttle(2), throttle(0));
}

/// Without anything that is off, a policy is the pilot who tells the control system what to do.
#[test]
fn a_policy_can_give_commands_to_the_control_system() {
    let action = TermSpec::new("properties")
        .with("names", names(&["hold/pitch-rad", "hold/roll-rad"]))
        .with("low", Value::from([-0.2, -0.5]))
        .with("high", Value::from([0.2, 0.5]));
    let mut batch = batch::<f32>(action, 9).unwrap();
    assert_eq!(batch.layout().actions.len(), 2);
    for _ in 0..600 {
        for (env, own) in batch.actions_mut().chunks_mut(2).enumerate() {
            own.copy_from_slice(&[0.5, if env == 4 { -0.8 } else { 0.8 }]);
        }
        batch.step().unwrap();
    }
    for env in 0..9 {
        let [roll, pitch] = angles(&batch, env);
        let wanted = if env == 4 { -0.4 } else { 0.4 };
        assert!((roll - wanted).abs() < 0.05 && (pitch - 0.1).abs() < 0.05, "{roll} {pitch}");
    }
}

/// What the policy sees as its last action at the start is what the numbers are there.
#[test]
fn a_policy_begins_with_the_numbers_of_the_file() {
    let action = TermSpec::new("properties")
        .with("names", names(&["hold/pitch-rad"]))
        .with("low", -0.12)
        .with("high", 0.12);
    let batch = batch::<f64>(action, 1).unwrap();
    let last = batch.observations().last().unwrap();
    assert!((last - 0.5).abs() < 1e-12, "{last}");
}

#[test]
fn mistakes_in_the_names_are_explained() {
    let new = |settings: &[(&str, Value)]| {
        let action = TermSpec::new("properties");
        let action =
            settings.iter().fold(action, |term, (name, value)| term.with(name, value.clone()));
        batch::<f64>(action, 1).err().unwrap().to_string()
    };
    let pitch = || names(&["hold/pitch-rad"]);
    let cases: [(&[(&str, Value)], &str); 8] = [
        (&[], "names"),
        (&[("names", names(&[]))], "'names' is empty, so the action would do nothing"),
        (&[("names", Value::from(3.0))], "'names' must be a list of names"),
        (
            &[("names", names(&["hold/pich-rad"]))],
            "the aircraft has no value 'hold/pich-rad'; did you mean 'hold/pitch-rad'?",
        ),
        (
            &[("names", names(&["attitude/theta-rad"]))],
            "'attitude/theta-rad' is computed, so nothing can set it",
        ),
        (&[("names", pitch()), ("off", names(&["hold/x"]))], "the aircraft has no value 'hold/x'"),
        (
            &[("names", pitch()), ("low", Value::from(1.0))],
            "'low' of 'hold/pitch-rad' must be below its 'high'",
        ),
        (
            &[("names", pitch()), ("high", Value::from([1.0, 2.0]))],
            "'high' must be a number, or a list with one for each name",
        ),
    ];
    for (settings, expected) in cases {
        let found = new(settings);
        assert!(found.contains(expected), "{found}");
    }
    let drone = Loader::new().load_file(format!("{EXAMPLES}/quadrotor.xml")).unwrap().builder;
    let options = options(1, 1, ResetMode::SameStep);
    let task = task(elevator());
    let error = EnvBatch::<f64>::new(&task, &drone, &options, Registry::default()).err().unwrap();
    let error = error.to_string();
    assert!(error.contains("vehicle 'chassis' is no aircraft with named values"), "{error}");
}
