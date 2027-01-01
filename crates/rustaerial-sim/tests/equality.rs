//! Bodies that are attached to each other and released while the simulation runs.

mod common;

use std::sync::Arc;

use common::{INTEGRATORS, carrier};
use rustaerial_math::{Real, Vec3};
use rustaerial_model::{Integrator, Model, State, StateError};
use rustaerial_sim::Simulation;

/// The momentum of both bodies. The first three velocities of a free joint are those of the
/// centre of mass here, in world axes.
fn momentum<T: Real>(state: &State<T>) -> Vec3<f64> {
    let own = |first: usize| {
        let [x, y, z] = std::array::from_fn(|at| state.velocities[first + at].to_f64());
        Vec3::new(x, y, z)
    };
    own(0) + own(6) * 0.3
}

fn start<T: Real>(model: &Model<T>) -> State<T> {
    let mut state = State::new(model);
    let speeds = [12.0, 0.4, -0.3, 0.2, -0.1, 0.3, 11.5, 0.0, 0.1, 0.0, 0.5, 0.0];
    state.velocities = speeds.map(T::from_f64).to_vec();
    state
}

#[test]
fn momentum_stays_when_a_load_is_attached_and_released() {
    for integrator in INTEGRATORS {
        let model = carrier::<f64>(integrator);
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        let mut state = start(&model);
        simulation.states_mut().store(0, &state).unwrap();
        let before = momentum(&state);
        let mut speeds = Vec::new();
        for is_active in [false, true, false] {
            simulation.states_mut().copy_mut(0).unwrap().set_equality(0, is_active).unwrap();
            assert_eq!(simulation.states().copy(0).unwrap().equality(0), Some(is_active));
            simulation.step(1000).unwrap();
            simulation.states().load(0, &mut state).unwrap();
            let change = (momentum(&state) - before).norm() / before.norm();
            assert!(change < 1e-9, "{integrator:?} {is_active}: {change:e}");
            speeds.push(state.velocities[0] - state.velocities[6]);
        }
        // Free bodies keep their own speeds, and a held load follows.
        assert!((speeds[0] - 0.5).abs() < 1e-9, "{speeds:?}");
        assert!((speeds[1] - 0.5).abs() > 0.1, "{speeds:?}");
    }
}

/// Copies in one block can differ in what they hold.
#[test]
fn each_copy_has_its_own_flags() {
    fn check<T: Real>() {
        let model = carrier::<T>(Integrator::ImplicitFast);
        let run = |flags: &[bool]| {
            let mut simulation = Simulation::new(Arc::clone(&model), flags.len()).unwrap();
            for (copy, &is_active) in flags.iter().enumerate() {
                let mut own = start(&model);
                own.equalities[0] = is_active;
                simulation.states_mut().store(copy, &own).unwrap();
            }
            simulation.step(200).unwrap();
            let states = simulation.states();
            let copy = |copy| {
                let mut state = State::new(&model);
                states.load(copy, &mut state).unwrap();
                (state.positions, state.velocities)
            };
            (0..flags.len()).map(copy).collect::<Vec<_>>()
        };
        let (free, held) = (run(&[false]).remove(0), run(&[true]).remove(0));
        assert_ne!(free, held);
        let flags: Vec<_> = (0..19).map(|copy| copy % 3 == 1).collect();
        for (result, is_held) in run(&flags).iter().zip(&flags) {
            assert_eq!(result, if *is_held { &held } else { &free });
        }
    }
    check::<f64>();
    check::<f32>();
}

#[test]
fn an_equality_that_is_not_there_is_an_error() {
    let model = carrier::<f64>(Integrator::Euler);
    let mut simulation = Simulation::new(model, 1).unwrap();
    let mut copy = simulation.states_mut().copy_mut(0).unwrap();
    let error = copy.set_equality(1, true);
    assert_eq!(error, Err(StateError::NoSuchEquality { equality: 1, equalities: 1 }));
    assert_eq!(simulation.states().copy(0).unwrap().equality(1), None);
}
