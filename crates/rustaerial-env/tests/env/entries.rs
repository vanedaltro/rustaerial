//! Terms that a Rust program adds to the lists.

use std::panic::{AssertUnwindSafe, catch_unwind};

use rustaerial_env::{
    Command, Draw, Entry, EnvBatch, EnvError, Field, Randomise, Registry, ResetMode, Reward, Setup,
    TermSpec, View,
};
use rustaerial_math::Vec3;
use rustaerial_model::State;

use crate::common::{act, hover, options, quadrotor, results, short_hover};

/// Lets the first rotor fail at a random action. It remembers nothing: the same draw gives
/// the same action again.
struct RotorFails;

fn failing_action(draw: &Draw) -> f64 {
    draw.clone().uniform([5.0, 25.0])
}

impl Randomise<f64> for RotorFails {
    fn start(&self, _: &Setup<f64>, _: &Draw, _: &mut State<f64>) {}

    fn acts_in_flight(&self) -> bool {
        true
    }

    fn in_flight(&self, _: &Setup<f64>, draw: &Draw, actions_made: u32, state: &mut State<f64>) {
        if f64::from(actions_made) >= failing_action(draw) {
            state.rotors[0].effectiveness = 0.0;
        }
    }
}

/// Counts the actions, and draws a new number for each.
struct Counter;

impl Command<f64> for Counter {
    fn fields(&self) -> Vec<Field> {
        vec![Field::new("count", "1"), Field::new("noise", "1")]
    }

    fn start(&self, _: &View<'_, f64>, draw: &mut Draw, values: &mut [f64]) {
        assert_eq!(values, [0.0, 0.0]);
        values[1] = draw.uniform([0.0, 1.0]);
    }

    fn update(&self, view: &View<'_, f64>, draw: &mut Draw, values: &mut [f64]) {
        values[0] += 1.0;
        assert_eq!(values[0], f64::from(view.actions_made));
        values[1] = draw.uniform([0.0, 1.0]);
    }
}

/// No body can have this mass.
struct Impossible;

impl Randomise<f64> for Impossible {
    fn start(&self, _: &Setup<f64>, draw: &Draw, state: &mut State<f64>) {
        if draw.clone().uniform([0.0, 1.0]) < 0.5 {
            state.masses[1].mass = -1.0;
            state.masses[1].principal = Vec3::splat(-1.0);
        }
    }
}

/// Has a mistake that shows in the third action of an episode.
struct Panics;

impl Reward<f64> for Panics {
    fn reward(&self, view: &View<'_, f64>) -> f64 {
        assert_ne!(view.actions_made, 3, "a mistake in a term");
        1.0
    }
}

fn registry() -> Registry<f64> {
    let mut registry = Registry::default();
    registry.random.push(Entry {
        name: "rotor_fails",
        summary: "",
        make: |_, _| Ok(Box::new(RotorFails)),
    });
    registry.random.push(Entry {
        name: "impossible",
        summary: "",
        make: |_, _| Ok(Box::new(Impossible)),
    });
    registry.commands.push(Entry {
        name: "counter",
        summary: "",
        make: |_, _| Ok(Box::new(Counter)),
    });
    registry
}

#[test]
fn a_rotor_fails_in_flight_and_a_command_counts() {
    let mut task = short_hover();
    task.random.push(TermSpec::new("rotor_fails"));
    task.commands.push(TermSpec::new("counter"));
    let new = |threads| {
        let options = options(24, threads, ResetMode::SameStep);
        EnvBatch::new(&task, &quadrotor(), &options, registry()).unwrap()
    };
    let (mut batch, mut other) = (new(1), new(3));
    let mut failed = Vec::new();
    let mut healthy_starts = 0;
    let mut noise = Vec::new();
    for call in 0..100 {
        let before: Vec<f64> = (0..24).map(|env| effectiveness(&batch, env)).collect();
        for batch in [&mut batch, &mut other] {
            act(batch, call);
            batch.step().unwrap();
        }
        assert!(results(&batch) == results(&other), "call {call}");
        for (env, before) in before.into_iter().enumerate() {
            let now = effectiveness(&batch, env);
            if batch.started()[env] {
                // The next episode has its rotor again.
                assert_eq!(now, 1.0);
                healthy_starts += u32::from(before == 0.0);
            } else if now != before {
                failed.push(batch.actions_made()[env]);
            }
            assert_eq!(batch.commands()[env * 5 + 3], f64::from(batch.actions_made()[env]));
            noise.push(batch.commands()[env * 5 + 4].to_bits());
        }
    }
    failed.sort_unstable();
    assert!(failed[0] >= 5 && *failed.last().unwrap() <= 26, "{failed:?}");
    failed.dedup();
    assert!(failed.len() > 10 && healthy_starts > 10, "{failed:?} {healthy_starts}");
    let count = noise.len();
    noise.sort_unstable();
    noise.dedup();
    assert_eq!(noise.len(), count);
}

fn effectiveness(batch: &EnvBatch<f64>, env: usize) -> f64 {
    batch.states().copy(env).unwrap().rotor(0).unwrap().effectiveness
}

#[test]
fn an_impossible_start_ends_with_its_own_reason() {
    let mut task = hover();
    task.random.push(TermSpec::new("impossible"));
    let options = options(32, 1, ResetMode::Manual);
    let mut batch = EnvBatch::new(&task, &quadrotor(), &options, registry()).unwrap();
    batch.actions_mut().fill(-0.264);
    batch.step().unwrap();
    let failed = batch.ended().iter().filter(|ended| **ended).count();
    assert!((5..27).contains(&failed), "{failed}");
    for (ended, reason) in batch.ended().iter().zip(batch.reasons()) {
        assert_eq!(batch.layout().reasons[*reason as usize] == "not_finite", *ended);
    }
    assert!(batch.observations().iter().all(|number| number.is_finite()));
}

/// Python has views of the arrays, so not even a panic may free or move them.
#[test]
fn a_term_that_panics_leaves_the_arrays_in_their_place() {
    let mut task = hover();
    task.rewards = vec![TermSpec::new("panics")];
    for threads in [1, 2] {
        let mut registry = registry();
        registry.rewards.push(Entry {
            name: "panics",
            summary: "",
            make: |_, _| Ok(Box::new(Panics)),
        });
        let options = options(20, threads, ResetMode::SameStep);
        let mut batch = EnvBatch::new(&task, &quadrotor(), &options, registry).unwrap();
        let places = |batch: &EnvBatch<f64>| {
            (batch.observations().as_ptr_range(), batch.rewards().as_ptr_range())
        };
        let place = places(&batch);
        batch.step().unwrap();
        batch.step().unwrap();
        assert!(catch_unwind(AssertUnwindSafe(|| batch.step())).is_err());
        assert_eq!(places(&batch), place);
        assert_eq!(batch.step(), Err(EnvError::NeedsReset));
        batch.reset(None).unwrap();
        batch.step().unwrap();
        assert_eq!(places(&batch), place);
        assert_eq!(batch.rewards(), [1.0; 20]);
    }
}
