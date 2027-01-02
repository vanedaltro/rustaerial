//! What differs between episodes: how much, that it comes again, and what it costs.

use std::time::Instant;

use rustaerial_env::{EnvBatch, Registry, ResetMode, Task, TermSpec, Value};
use rustaerial_model::air::GustMemory;
use rustaerial_model::{State, StateError};

use crate::common::{
    act, average, batch, everything, options, pair, quadrotor, results, short_hover,
};

fn varied(random: Vec<TermSpec>) -> Task {
    Task { random, ..short_hover() }
}

/// The state of every environment.
fn states(batch: &EnvBatch<f64>) -> Vec<State<f64>> {
    let mut state = State::new(&batch.setup().model);
    let load = |env| {
        batch.states().copy(env).unwrap().load(&mut state);
        state.clone()
    };
    (0..batch.envs()).map(load).collect()
}

/// Checks that numbers between two limits are spread evenly: their mean, their variance, and
/// that they come near both ends.
#[track_caller]
fn even(name: &str, numbers: &[f64], [low, high]: [f64; 2]) {
    let (mean, width) = (average(numbers), high - low);
    let count = numbers.iter().map(|_| 1.0).sum::<f64>();
    let variance = numbers.iter().map(|number| (number - mean).powi(2)).sum::<f64>() / count;
    // Five standard errors.
    let error = 5.0 * (width * width / 12.0 / count).sqrt();
    assert!((mean - f64::midpoint(low, high)).abs() < error, "{name}: mean {mean}");
    assert!((variance / (width * width) * 12.0 - 1.0).abs() < 5.0 * (0.8 / count).sqrt(), "{name}");
    let slack = 20.0 * width / count;
    let least = numbers.iter().copied().fold(f64::INFINITY, f64::min);
    let most = numbers.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    assert!(low <= least + 1e-12 && least < low + slack, "{name}: least {least}");
    assert!(high >= most - 1e-12 && most > high - slack, "{name}: most {most}");
}

#[test]
fn everything_is_spread_as_the_task_says() {
    let batch = batch::<f64>(&varied(everything()), &options(8000, 4, ResetMode::SameStep));
    let batch = batch.unwrap();
    let states = states(&batch);
    let check = |name: &str, limits, of: &dyn Fn(&State<f64>) -> f64| {
        even(name, &states.iter().map(of).collect::<Vec<_>>(), limits);
    };
    let body = batch.setup().vehicles[0].bodies.start;
    check("x", [-0.5, 0.5], &|state| state.positions[0]);
    check("z", [0.5, 1.5], &|state| state.positions[2]);
    check("velocity", [-0.5, 0.5], &|state| state.velocities[1]);
    check("turn rate", [-0.5, 0.5], &|state| state.velocities[5]);
    check("mass", [1.08, 1.32], &|state| state.masses[body].mass);
    // The mean squares of the distances, for example (Ix + Iy - Iz) / 2 along z. That of this
    // drone is zero, and stays so.
    let along = |state: &State<f64>, axis: usize| {
        let moments = state.masses[body].principal.to_array();
        let sum: f64 = moments.iter().sum();
        (sum / 2.0 - moments[axis]) / state.masses[body].mass * 1.2
    };
    check("inertia", [0.008, 0.012], &|state| along(state, 0));
    assert!(states.iter().all(|state| along(state, 2).abs() < 1e-12));
    check("centre", [-0.005, 0.005], &|state| state.masses[body].center.z);
    check("thrust", [0.9, 1.1], &|state| state.variation.rotors[0].thrust);
    check("torque", [0.9, 1.1], &|state| state.variation.rotors[3].torque);
    check("speed", [0.9, 1.1], &|state| state.variation.rotors[1].speed_constant);
    check("resistance", [0.9, 1.1], &|state| state.variation.rotors[2].resistance);
    let left = |state: &State<f64>| {
        let battery = &batch.setup().model.batteries()[0];
        state.variation.batteries[0].of(battery).charge_left(&state.batteries[0])
    };
    check("charge", [0.5, 1.0], &left);
    check("voltage", [0.9, 1.1], &|state| state.variation.batteries[0].voltage);
    check("density", [0.9, 1.05], &|state| state.variation.density);
    check("drag", [0.8, 1.2], &|state| state.variation.drags[0]);
    check("wind", [0.0, 2.0], &|state| state.variation.wind.norm());
    let side = |state: &State<f64>| state.variation.wind.y.atan2(state.variation.wind.x);
    check("side of the wind", [-std::f64::consts::PI, std::f64::consts::PI], &side);
    let air = batch.setup().model.air();
    let turbulence = air.turbulence.as_ref().unwrap().settings_place();
    check("turbulence", [0.0, 8.0], &|state| state.air[turbulence + 1]);
    check("severity", [1.0, 6.0], &|state| state.air[turbulence + 2]);
    let gust = air.gusts[0].place();
    check("gust", [0.0, 5.0], &|state| state.air[gust + GustMemory::SPEED]);
    check("start of the gust", [0.0, 0.2], &|state| state.air[gust + GustMemory::START]);
    check("rise of the gust", [0.01, 0.1], &|state| state.air[gust + GustMemory::RISE]);
    let weather = air.atmosphere.weather_place().unwrap();
    check("temperature", [-15.0, 20.0], &|state| state.air[weather]);
    check("pressure", [98_000.0, 104_000.0], &|state| state.air[weather + 2]);
    // Different numbers do not go together.
    let product = |state: &State<f64>| {
        let rotors = &state.variation.rotors;
        (rotors[0].thrust - 1.0) * (rotors[1].thrust - 1.0)
    };
    let together = average(&states.iter().map(product).collect::<Vec<_>>());
    // The variance of each is 0.2^2 / 12.
    assert!(together.abs() < 5.0 * (0.04 / 12.0) / 8000.0_f64.sqrt(), "{together}");
}

#[test]
fn one_seed_gives_the_same_episodes_after_every_reset() {
    let options = options(16, 3, ResetMode::SameStep);
    let mut batch = batch::<f64>(&varied(everything()), &options).unwrap();
    let mut run = |seed| {
        batch.reset(Some(seed)).unwrap();
        // Not all results, since the last ones of an episode stay until the next is over.
        let see = |batch: &EnvBatch<f64>| {
            (batch.observations().to_vec(), batch.rewards().to_vec(), batch.ended().to_vec())
        };
        let mut seen = vec![see(&batch)];
        for call in 0..80 {
            act(&mut batch, call);
            batch.step().unwrap();
            seen.push(see(&batch));
        }
        // Whole states, with everything that differs.
        (seen, states(&batch))
    };
    let (first, second, other) = (run(3), run(3), run(4));
    // Without printing megabytes if it fails.
    let (is_same, is_other) = (first == second, first != other);
    assert!(is_same && is_other, "{is_same} {is_other}");
    // Several episodes were flown, or this would say little.
    assert!(batch.episodes().iter().all(|episode| *episode > 0));
}

#[test]
fn threads_change_nothing_whatever_is_random() {
    let task = varied(everything());
    let new = |threads| batch::<f32>(&task, &options(40, threads, ResetMode::NextStep)).unwrap();
    let (mut one, mut many) = (new(1), new(7));
    for call in 0..150 {
        for batch in [&mut one, &mut many] {
            act(batch, call);
            batch.step().unwrap();
        }
        assert_eq!(results(&one), results(&many), "call {call}");
    }
}

/// Vehicles of one environment have their own numbers, and the air is the same for both.
#[test]
fn vehicles_differ_from_each_other() {
    let options = options(50, 2, ResetMode::SameStep);
    let random = vec![TermSpec::new("mass"), TermSpec::new("battery"), TermSpec::new("motor")];
    let batch =
        EnvBatch::<f64>::new(&varied(random), &pair(), &options, Registry::default()).unwrap();
    let vehicles = &batch.setup().vehicles;
    for state in states(&batch) {
        let mass = |agent: usize| state.masses[vehicles[agent].bodies.start].mass;
        assert_ne!(mass(0), mass(1));
        let thrust = |agent: usize| state.variation.rotors[vehicles[agent].rotors[0]].thrust;
        assert_ne!(thrust(0), thrust(1));
        assert_eq!(state.batteries.len(), 2);
        assert_ne!(state.batteries[0].charge_used, state.batteries[1].charge_used);
    }
}

/// The failure comes at the drawn time, once, in one rotor, and is over with the episode.
#[test]
fn a_rotor_fails_at_its_time() {
    let mut task = varied(vec![
        TermSpec::new("rotor_failure").with("time", [0.05, 0.15]).with("health", 0.25),
    ]);
    task.time_limit = 0.2;
    task.ends.clear();
    let mut batch = batch::<f64>(&task, &options(500, 4, ResetMode::SameStep)).unwrap();
    let mut failed = vec![0; 500];
    let mut rotors = [0; 4];
    // 20 actions of 10 ms; the last one begins the next episode.
    for call in 1..=20 {
        batch.step().unwrap();
        for (env, state) in states(&batch).iter().enumerate() {
            let broken: Vec<usize> =
                (0..4).filter(|&rotor| state.rotors[rotor].effectiveness == 0.25).collect();
            assert!(broken.len() <= 1);
            match broken.first() {
                Some(rotor) if failed[env] == 0 => {
                    failed[env] = call;
                    rotors[*rotor] += 1;
                }
                // Once broken it stays so until the next episode.
                Some(_) => assert!(call < 20),
                None => assert!(failed[env] == 0 || call == 20),
            }
        }
    }
    // Before the action `n` it is (n - 1) * 10 ms. So what fails right after 50 ms is broken in
    // the seventh, and right before 150 ms in the sixteenth.
    assert!(failed.iter().all(|call| (7..=16).contains(call)), "{failed:?}");
    assert!((7..=16).all(|call| failed.contains(&call)));
    // 125 each, with a standard deviation of 9.7.
    assert!(rotors.iter().all(|count| (76..=174).contains(count)), "{rotors:?}");
}

/// An action that is 12 ms late with engine steps of 2 ms: it acts from the seventh step on,
/// which is the second of the next action.
#[test]
fn late_actions_arrive_in_their_engine_step() {
    let mut task = varied(vec![TermSpec::new("action_delay").with("delay", 0.012)]);
    (task.time_limit, task.steps_per_action) = (1.0, 5);
    let start = task.action.settings["start"].clone();
    let Value::Number(start) = start else { unreachable!() };
    let newton = |action: f64| (action + 1.0) * 4.0;
    let mut late = batch::<f64>(&task, &options(1, 1, ResetMode::SameStep)).unwrap();
    // The controls after a call are those of its last engine step.
    let mut control = |action: f64| {
        late.actions_mut().fill(action);
        late.step().unwrap();
        late.states().copy(0).unwrap().controls().get(0).unwrap()
    };
    let found = [control(0.1), control(0.2), control(0.3), control(0.4)];
    // Steps 0 to 4 have what was there before, 5 and 6 too, and the action after that.
    let expected = [start, 0.1, 0.2, 0.3].map(newton);
    assert!(found.iter().zip(expected).all(|(a, b)| (a - b).abs() < 1e-12), "{found:?}");

    // With one engine step for each action the step is seen.
    let mut task = task.clone();
    task.steps_per_action = 1;
    let mut late = batch::<f64>(&task, &options(1, 1, ResetMode::SameStep)).unwrap();
    for call in 0_u32..20 {
        let action = f64::from(call) / 100.0;
        late.actions_mut().fill(action);
        late.step().unwrap();
        let found = late.states().copy(0).unwrap().controls().get(0).unwrap();
        let expected = newton(if call < 6 { start } else { f64::from(call - 6) / 100.0 });
        assert!((found - expected).abs() < 1e-12, "{call}: {found} {expected}");
    }
}

/// Every episode has its delay, in whole steps from none to all.
#[test]
fn delays_differ_between_episodes() {
    let mut task = varied(vec![TermSpec::new("action_delay").with("delay", [0.0, 0.01])]);
    (task.time_limit, task.steps_per_action) = (1.0, 1);
    let mut batch = batch::<f64>(&task, &options(300, 2, ResetMode::SameStep)).unwrap();
    let mut arrived = vec![0; 300];
    for call in 1..=8 {
        batch.actions_mut().fill(0.5);
        batch.step().unwrap();
        for (env, arrived) in arrived.iter_mut().enumerate() {
            let control = batch.states().copy(env).unwrap().controls().get(0).unwrap();
            if *arrived == 0 && control == 6.0 {
                *arrived = call;
            }
        }
    }
    // From 0 to 5 steps late, where the first and the last are rounded from half as much.
    let count = |call: i32| arrived.iter().filter(|arrived| **arrived == call).count();
    assert_eq!(count(0), 0);
    let counts: Vec<usize> = (1..=6).map(count).collect();
    assert!(counts.iter().all(|count| (10..=100).contains(count)), "{counts:?}");
    assert_eq!(counts.iter().sum::<usize>(), 300);
}

/// Earlier values follow the present ones, and none is from the episode before.
#[test]
fn a_history_shows_the_last_values() {
    let mut task = short_hover();
    task.observations = vec![
        TermSpec::new("velocity").with("history", 3.0).with("scale", 0.5),
        TermSpec::new("turn_rate"),
    ];
    let mut batch = batch::<f64>(&task, &options(30, 2, ResetMode::SameStep)).unwrap();
    let names: Vec<&str> =
        batch.layout().observations.iter().map(|field| &field.name[..]).collect();
    assert_eq!(names[..4], ["velocity/x", "velocity/y", "velocity/z", "velocity/x@1"]);
    assert_eq!(names[8..], ["velocity/z@2", "turn_rate/x", "turn_rate/y", "turn_rate/z"]);
    let mut past: Vec<Vec<f64>> = vec![vec![0.0; 9]; 30];
    let mut starts = 0;
    for call in 0..100 {
        act(&mut batch, call);
        batch.step().unwrap();
        let finals = batch.final_observations();
        for (env, seen) in batch.observations().chunks(12).enumerate() {
            let old = past[env][..6].to_vec();
            if batch.started()[env] {
                // At rest, and so before too. The last values of the episode are kept.
                assert!(seen[..9].iter().all(|value| *value == 0.0));
                assert_eq!(finals[env * 12 + 3..][..6], old);
                starts += 1;
            } else {
                assert_eq!(seen[3..9], old);
                let copy = batch.states().copy(env).unwrap();
                assert_eq!(seen[2], copy.velocities().get(2).unwrap() * 0.5);
            }
            past[env] = seen[..9].to_vec();
        }
    }
    assert!(starts > 30);
}

/// What a copy cannot be is refused, and the message says which number.
#[test]
fn a_factor_of_zero_is_refused() {
    let mut batch = batch::<f64>(&short_hover(), &options(2, 1, ResetMode::SameStep)).unwrap();
    let mut state = states(&batch).remove(0);
    state.variation.rotors[1].thrust = 0.0;
    let result = batch.states_mut().copy_mut(0).unwrap().store(&state);
    assert_eq!(result, Err(StateError::Variation));
    state.variation.rotors[1].thrust = f64::NAN;
    let result = batch.states_mut().copy_mut(0).unwrap().store(&state);
    assert_eq!(result, Err(StateError::Variation));
}

/// Numbers are drawn once for each episode, so an action hardly takes longer. Turbulence, gusts
/// and weather are left out: they are computed in every step, as `docs/wind.md` says.
#[test]
fn variety_costs_little() {
    let new = |random: Vec<TermSpec>| {
        let mut task = varied(random);
        (task.time_limit, task.ends) = (5.0, Vec::new());
        let options = options(256, 1, ResetMode::SameStep);
        EnvBatch::<f32>::new(&task, &quadrotor(), &options, Registry::default()).unwrap()
    };
    let mut drawn = everything();
    drawn.retain(|term| !["turbulence", "gust", "weather"].contains(&&term.term[..]));
    let mut batches = [new(Vec::new()), new(drawn)];
    // In turns and the least of many, because other programs only add. Each time from the start:
    // without a pilot, drones whose motors differ or fail soon crash, and contacts take time that
    // has nothing to do with the drawn numbers. The others fly on.
    let mut least = [f64::INFINITY; 2];
    for _ in 0..25 {
        for (batch, least) in batches.iter_mut().zip(&mut least) {
            batch.reset(None).unwrap();
            let start = Instant::now();
            for _ in 0..10 {
                batch.step().unwrap();
            }
            *least = least.min(start.elapsed().as_secs_f64());
        }
    }
    let [none, all] = least;
    println!("{:.1} % more time for each action", (all / none - 1.0) * 100.0);
    // Wide, since other programs disturb this too.
    assert!(all < none * 1.5, "{none} {all}");
}
