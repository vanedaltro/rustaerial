//! What a copy keeps of the air, with a stage that makes the simplest of all turbulence.

mod common;
#[path = "common/air.rs"]
mod walk;

use std::sync::Arc;

use common::INTEGRATORS;
use rustaerial_math::{Real, Vec3};
use rustaerial_model::{Integrator, Model, Quantity, State, StateError};
use rustaerial_sim::Simulation;
use walk::{model, stages, stormy};

fn run<T: Real>(model: &Arc<Model<T>>, copies: usize, threads: usize, seed: u64) -> Vec<State<T>> {
    let simulation = Simulation::new(Arc::clone(model), copies).unwrap();
    let mut simulation = simulation.with_threads(threads).unwrap().with_stages(stages());
    simulation.states_mut().set_seed(seed);
    for part in [7, 1, 42] {
        simulation.step(part).unwrap();
    }
    assert_eq!(simulation.failures().count(), 0);
    let mut state = State::new(model);
    (0..copies)
        .map(|copy| {
            simulation.states().copy(copy).unwrap().load(&mut state);
            state.clone()
        })
        .collect()
}

fn the_memory_depends_only_on_seed_and_copy<T: Real>() {
    for integrator in INTEGRATORS {
        let model = model::<T>(integrator);
        let all = run(&model, 11, 1, 5);
        assert_eq!(all, run(&model, 11, 3, 5), "{integrator:?}");
        // Fewer copies, and so other blocks, change nothing for those that are there.
        assert_eq!(all[..3], run(&model, 3, 2, 5), "{integrator:?}");
        // Every copy has its own, and another seed gives another one.
        assert!(all.windows(2).all(|pair| pair[0].air[1] != pair[1].air[1]));
        assert_ne!(all[0].air, run(&model, 1, 1, 6)[0].air);
        assert!(all.iter().all(|state| state.air[0] == T::TWO && state.positions[0] != T::ZERO));
    }
}

#[test]
fn the_memory_depends_only_on_seed_and_copy_in_both_precisions() {
    the_memory_depends_only_on_seed_and_copy::<f64>();
    the_memory_depends_only_on_seed_and_copy::<f32>();
}

/// A downburst, a wind field and the weather do not depend on how the work is shared either.
#[test]
fn a_storm_is_the_same_for_all_threads() {
    fn check<T: Real>() {
        for integrator in INTEGRATORS {
            let model = stormy::<T>(integrator);
            let all = run(&model, 9, 1, 5);
            assert_eq!(all, run(&model, 9, 3, 5), "{integrator:?}");
            assert_eq!(all[..2], run(&model, 2, 2, 5), "{integrator:?}");
        }
    }
    check::<f64>();
    check::<f32>();
}

/// It changes once in a step, and all parts of a step have the same value. So a step of Runge
/// and Kutta without drag is exact for the force that the step began with.
#[test]
fn the_air_stays_the_same_during_a_step() {
    let model = model::<f64>(Integrator::RungeKutta4);
    let mut workspace = rustaerial_dynamics::Workspace::new(&model);
    let mut state = State::new(&model);
    for _ in 0..20 {
        let (x, v, rate) = (state.positions[0], state.velocities[0], state.air[1] / 2.0);
        rustaerial_dynamics::step(&model, &stages(), &mut state, &mut workspace).unwrap();
        assert!((state.velocities[0] - (v + rate * 0.01)).abs() < 1e-15);
        assert!((state.positions[0] - (x + v * 0.01 + rate * 0.5e-4)).abs() < 1e-15);
        assert_ne!(state.air[1], rate * 2.0);
    }
}

/// A step that fails leaves the numbers as they were.
#[test]
fn a_failed_step_takes_the_memory_back() {
    for integrator in INTEGRATORS {
        let model = model::<f64>(integrator);
        let mut state = State::new(&model);
        state.air[0] = f64::MAX;
        state.air[1] = f64::MAX;
        let before = state.clone();
        let mut workspace = rustaerial_dynamics::Workspace::new(&model);
        // The force is the largest number, so the velocity or the next force has no number.
        let failed = (0..50).find_map(|_| {
            let before = state.clone();
            let result = rustaerial_dynamics::step(&model, &stages(), &mut state, &mut workspace);
            result.err().map(|error| (error, before))
        });
        let (error, last) = failed.expect("it grows without limit");
        assert!(matches!(error, StateError::NotFinite { .. }), "{error}");
        assert_eq!(state, last, "{integrator:?}");
        assert_eq!(before.air.len(), Quantity::Air.size(&model));
    }
}

/// The wind of a profile pushes a body at rest as the drag formula says for the wind at its height.
#[test]
fn a_body_is_pushed_by_the_wind_at_its_height() {
    for integrator in INTEGRATORS {
        let model = model::<f64>(integrator);
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        let share = (5.0_f64 / 0.1).ln() / (10.0_f64 / 0.1).ln();
        let wind = Vec3::new(share, 2.0 * share, 0.0);
        // The force is half the density times the area times speed squared.
        simulation.step(1).unwrap();
        let mut state = State::new(&model);
        simulation.states().copy(0).unwrap().load(&mut state);
        let speed = state.velocities[0].hypot(state.velocities[1]);
        let expected = 0.5 * 1.225 * 0.1 * wind.norm() * wind.norm() / 2.0 * 0.01;
        // The force falls with the relative speed, by less than this share within a step.
        assert!((speed / expected - 1.0).abs() < 2.0 * expected / wind.norm(), "{speed}");
    }
}
