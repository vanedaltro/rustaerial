//! Episodes that begin in a steady flight.

use std::collections::BTreeMap;

use rustaerial_env::{EnvBatch, EnvError, Registry, ResetMode, Task, TermSpec, Value};
use rustaerial_format::Loader;
use rustaerial_math::Real;
use rustaerial_model::ModelBuilder;

use crate::common::{EXAMPLES, options, pair, quadrotor, results, vehicle as vehicle_of};

fn tilt_rotor() -> ModelBuilder {
    Loader::new().load_file(format!("{EXAMPLES}/tilt_rotor.xml")).unwrap().builder
}

fn table<V: Into<Value>>(numbers: impl IntoIterator<Item = (&'static str, V)>) -> Value {
    let numbers = numbers.into_iter().map(|(name, value)| (name.to_owned(), value.into()));
    Value::Table(numbers.collect::<BTreeMap<_, _>>())
}

fn task(action: TermSpec, random: TermSpec) -> Task {
    let base = "action = 'motor'\ntime_limit = 1\nsteps_per_action = 5\n\
                observation = ['attitude', 'velocity', 'turn_rate', 'last_action']";
    Task { action, random: vec![random], ..Task::from_toml(base).unwrap() }
}

/// From a slow flight with the rotors nearly up to the cruise, with the tilt that is best.
fn cruise() -> TermSpec {
    TermSpec::new("start_trim")
        // Without the height, the air would be a little thicker than in the flight that was found.
        .with("numbers", table([("speed", [6.0, 16.0]), ("height", [20.0, 20.0])]))
        .with("find", table([("tilt_servo", [0.0, 1.6])]))
        .with("prefer", "power")
        .with("points", 6.0)
        .with("heading", [-3.0, 3.0])
}

fn batch<T: Real>(
    task: &Task,
    model: &ModelBuilder,
    threads: usize,
) -> Result<EnvBatch<T>, EnvError> {
    EnvBatch::new(task, model, &options(64, threads, ResetMode::SameStep), Registry::default())
}

/// Position, attitude and velocity of an environment.
fn motion<T: Real>(batch: &EnvBatch<T>, env: usize) -> [f64; 13] {
    let copy = batch.states().copy(env).unwrap();
    std::array::from_fn(|at| match at.checked_sub(7) {
        None => copy.positions().get(at).unwrap().to_f64(),
        Some(at) => copy.velocities().get(at).unwrap().to_f64(),
    })
}

/// What the policy sees as its last action holds the vehicle in its flight, until the episode ends
/// with its time limit.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "some whole number")]
fn flies_on<T: Real>(task: &Task, model: &ModelBuilder, most: f64) -> Vec<f64> {
    let mut batch = batch::<T>(task, model, 2).unwrap();
    let width = batch.layout().actions.len();
    let seen = batch.observations().len() / batch.envs();
    let before: Vec<_> = (0..batch.envs()).map(|env| motion(&batch, env)).collect();
    let calls = (0.5 / batch.setup().action_time).round();
    for _ in 0..calls as usize {
        let last: Vec<T> = batch
            .observations()
            .chunks(seen)
            .flat_map(|own| own[seen - width..].to_vec())
            .collect();
        batch.actions_mut().copy_from_slice(&last);
        batch.step().unwrap();
    }
    assert_eq!(batch.ended().iter().filter(|ended| **ended).count(), 0);
    let mut speeds = Vec::new();
    for (env, before) in before.iter().enumerate() {
        let after = motion(&batch, env);
        let time = f64::from(batch.actions_made()[env]) * batch.setup().action_time;
        for at in 3..13 {
            assert!((after[at] - before[at]).abs() < most, "{env}: {before:?} {after:?}");
        }
        for at in 0..3 {
            let there = before[at] + before[7 + at] * time;
            assert!((after[at] - there).abs() < most, "{env}: {before:?} {after:?}");
        }
        speeds.push(before[7].hypot(before[8]).hypot(before[9]));
    }
    speeds
}

#[test]
fn a_tilt_rotor_begins_in_the_cruise_and_stays_in_it() {
    let task = task(TermSpec::new("motor"), cruise());
    let mut speeds = flies_on::<f64>(&task, &tilt_rotor(), 1e-9);
    flies_on::<f32>(&task, &tilt_rotor(), 1e-3);
    // All six speeds come, and no other.
    speeds.sort_by(f64::total_cmp);
    speeds.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    assert_eq!(speeds.len(), 6, "{speeds:?}");
    for (speed, expected) in speeds.iter().zip([6.0, 8.0, 10.0, 12.0, 14.0, 16.0]) {
        assert!((speed - expected).abs() < 1e-6, "{speeds:?}");
    }
}

/// A glider whose policy moves the elevator. It sinks into thicker air, which is why it does not stay
/// exactly in its flight.
#[test]
fn an_aircraft_begins_in_its_glide() {
    let path = format!("{EXAMPLES}/aircraft/sailplane/sailplane.xml");
    let sailplane = Loader::new().load_file(path).unwrap().builder;
    let action = TermSpec::new("properties")
        .with("names", Value::List(vec!["fcs/elevator-pos-rad".into()]))
        .with("low", -0.4)
        .with("high", 0.4);
    let trim = TermSpec::new("start_trim")
        .with("kind", "glide")
        .with("numbers", table([("speed", [20.0, 30.0]), ("height", [500.0, 500.0])]));
    let speeds = flies_on::<f64>(&task(action, trim), &sailplane, 1e-3);
    let (least, most) = speeds.iter().fold((99.0_f64, 0.0_f64), |(a, b), s| (a.min(*s), b.max(*s)));
    assert!((least - 20.0).abs() < 1e-6 && (most - 30.0).abs() < 1e-6, "{least} {most}");
}

#[test]
fn starts_repeat_and_do_not_depend_on_the_threads() {
    let task = task(TermSpec::new("motor"), cruise());
    let model = tilt_rotor();
    let mut all: Vec<_> =
        [1, 3].map(|threads| batch::<f32>(&task, &model, threads).unwrap()).into();
    assert_eq!(results(&all[0]), results(&all[1]));
    let first = results(&all[0]);
    for batch in &mut all {
        batch.reset(Some(8)).unwrap();
    }
    assert_eq!(results(&all[0]), results(&all[1]));
    assert_ne!(results(&all[0]), first);
    all[0].reset(Some(5)).unwrap();
    assert_eq!(results(&all[0]), first);
    // The next episode of an environment begins in another flight.
    let before = motion(&all[0], 0);
    all[0].reset(None).unwrap();
    assert_ne!(motion(&all[0], 0), before);
}

/// Each vehicle has flights of its own, and terms that come later change them.
#[test]
fn several_vehicles_and_other_terms_go_together() {
    let trim = TermSpec::new("start_trim")
        .with("numbers", table([("speed", 4.0), ("height", 7.0)]))
        .with("heading", [-3.0, 3.0]);
    let mut task = task(TermSpec::new("velocity"), trim);
    task.random.insert(0, TermSpec::new("start_position"));
    let batch = batch::<f64>(&task, &pair(), 2).unwrap();
    for env in 0..batch.envs() {
        let copy = batch.states().copy(env).unwrap();
        let position = |at: usize| copy.positions().get(at).unwrap();
        let velocity = |at: usize| copy.velocities().get(at).unwrap();
        assert!((position(2) - 7.0).abs() < 1e-9 && (position(9) - 7.0).abs() < 1e-9);
        assert!(position(1) != 0.5 && position(8) != -0.5);
        for vehicle in [0, 6] {
            let speed = velocity(vehicle).hypot(velocity(vehicle + 1));
            assert!((speed - 4.0).abs() < 1e-9, "{speed}");
        }
        assert!((velocity(0) - velocity(6)).abs() > 1e-9, "both have the same heading");
    }
    // The action is the velocity that it has, as far as the action can ask for it: 3 m/s.
    let layout = batch.layout();
    let seen = layout.observations.len();
    let width = layout.actions.len();
    for (agent, own) in batch.observations().chunks(seen).enumerate() {
        let copy = batch.states().copy(agent / 2).unwrap();
        for at in 0..2 {
            let velocity = copy.velocities().get(agent % 2 * 6 + at).unwrap();
            let expected = (velocity / 3.0).clamp(-1.0, 1.0);
            assert!((own[seen - width + at] - expected).abs() < 1e-9);
        }
    }
}

/// Rotors that follow their commands through filters: the flight of one vehicle must not stop
/// those of the other.
#[test]
fn several_vehicles_keep_what_their_actuators_remember() {
    let vehicle = |name: &str, y: f64| {
        let sites = [(0.2, 0.2), (0.2, -0.2), (-0.2, 0.2), (-0.2, -0.2)];
        let site = |(at, (x, side)): (usize, &(f64, f64))| {
            format!(r#"<site name="{name}{at}" pos="{x} {side} 0"/>"#)
        };
        let sites: String = sites.iter().enumerate().map(site).collect();
        format!(
            r#"<body name="{name}" pos="0 {y} 20"><freejoint/>{sites}
               <inertial pos="0 0 0" mass="1.5" diaginertia="0.02 0.02 0.03"/></body>"#
        )
    };
    let motor = |name: &str| -> String {
        let one = |at: usize| {
            format!(
                r#"<general name="{name}{at}" site="{name}{at}" gear="0 0 1" dyntype="filter"
                   dynprm="0.05" ctrlrange="1 8"/>"#
            )
        };
        (0..4).map(one).collect()
    };
    let text = format!(
        "<mujoco><worldbody>{}{}</worldbody><actuator>{}{}</actuator></mujoco>",
        vehicle("one", 0.0),
        vehicle("two", 5.0),
        motor("one"),
        motor("two")
    );
    let trim = TermSpec::new("start_trim").with("numbers", table([("height", 20.0)]));
    let task = task(TermSpec::new("motor"), trim);
    let mut batch = batch::<f64>(&task, &vehicle_of(&text), 2).unwrap();
    let width = batch.layout().actions.len();
    let seen = batch.layout().observations.len();
    for _ in 0..20 {
        let last = batch.observations().chunks(seen).flat_map(|own| own[seen - width..].to_vec());
        let last: Vec<_> = last.collect();
        batch.actions_mut().copy_from_slice(&last);
        batch.step().unwrap();
    }
    let copy = batch.states().copy(0).unwrap();
    for at in 0..12 {
        let speed = copy.velocities().get(at).unwrap();
        assert!(speed.abs() < 1e-6, "{at}: {speed}");
    }
}

#[test]
fn the_controllers_begin_with_what_the_vehicle_does() {
    for level in ["rates", "attitude", "velocity"] {
        let trim = TermSpec::new("start_trim").with("numbers", table([("speed", 2.0)]));
        let task = task(TermSpec::new(level), trim);
        // The drag of the rotors is what they have to learn first.
        flies_on::<f64>(&task, &quadrotor(), 0.1);
    }
}

#[test]
fn mistakes_are_explained() {
    let new = |settings: &[(&str, Value)]| {
        let term = TermSpec::new("start_trim");
        let term = settings.iter().fold(term, |term, (name, value)| term.with(name, value.clone()));
        let task = task(TermSpec::new("motor"), term);
        batch::<f32>(&task, &tilt_rotor(), 1).err().unwrap().to_string()
    };
    let speed = |low: f64, high: f64| ("numbers", table([("speed", [low, high])]));
    for (settings, expected) in [
        (vec![speed(5.0, 80.0)], "vehicle 'hull': with speed "),
        (vec![("numbers", table([("speed", 80.0)]))], "there is no steady state"),
        (vec![("numbers", table([("sped", 8.0)]))], "sped"),
        (vec![("numbers", Value::from("fast"))], "'numbers' must be a table such as"),
        (vec![speed(5.0, 1.0)], "'numbers' must be a table such as"),
        (
            vec![speed(1.0, 5.0), ("find", table([("speed", [0.0, 9.0])]))],
            "'speed' is in 'numbers'",
        ),
        (
            vec![
                ("numbers", table([("tilt", [0.0, 0.3])])),
                ("find", table([("joint tilt", [0.0, 1.0])])),
            ],
            "'joint tilt' and 'tilt' are two names",
        ),
        (vec![speed(1.0, 5.0), ("points", 1.0.into())], "'points' must be"),
        (
            vec![
                ("points", 100.0.into()),
                ("numbers", table([("speed", [0.0, 1.0]), ("bank", [0.0, 0.1])])),
                ("find", table([("tilt_servo", [0.0, 1.0])])),
            ],
            "more than 1000 flights",
        ),
        (vec![("kind", "glid".into())], "did you mean 'glide'?"),
    ] {
        let found = new(&settings);
        assert!(found.contains("random 'start_trim'") && found.contains(expected), "{found}");
    }
}
