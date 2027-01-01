//! Turbulence and gusts in whole simulations: of drones, whose rotors they reach, in both
//! precisions, in any number of copies and with any number of threads.

mod common;
#[path = "common/wind.rs"]
mod wind;

use std::sync::Arc;

use common::INTEGRATORS;
use rustaerial_math::{Real, Vec3};
use rustaerial_model::air::{GustAxes, GustSpec, TurbulenceKind, TurbulenceMemory, TurbulenceSpec};
use rustaerial_model::{Integrator, Model, State};
use rustaerial_sim::Simulation;
use wind::drone_in;

fn run<T: Real>(model: &Arc<Model<T>>, copies: usize, threads: usize, seed: u64) -> Vec<State<T>> {
    let simulation = Simulation::new(Arc::clone(model), copies).unwrap();
    let mut simulation = simulation.with_threads(threads).unwrap();
    simulation.states_mut().set_seed(seed);
    // Two seconds, in which even the model of Culp has had its first random spike.
    for part in [7, 1, 192] {
        simulation.step(part).unwrap();
    }
    assert_eq!(simulation.failures().count(), 0);
    let mut state = State::new(model);
    let states = simulation.states();
    (0..copies)
        .map(|copy| {
            states.copy(copy).unwrap().load(&mut state);
            state.clone()
        })
        .collect()
}

fn turbulence(kind: TurbulenceKind) -> TurbulenceSpec {
    TurbulenceSpec { kind, wind_speed: 5.0, ..TurbulenceSpec::default() }
}

fn each_copy_has_its_own<T: Real>() {
    for kind in [TurbulenceKind::Dryden, TurbulenceKind::VonKarman, TurbulenceKind::Culp] {
        for integrator in INTEGRATORS {
            let gust = GustSpec { velocity: Vec3::new(1.0, 0.0, 0.0), ..GustSpec::default() };
            let model = drone_in::<T>(integrator, Some(turbulence(kind)), vec![gust]);
            let all = run(&model, 11, 1, 5);
            assert_eq!(all, run(&model, 11, 3, 5), "{kind:?} {integrator:?}");
            // Fewer copies, and so other blocks, change nothing for those that are there.
            assert_eq!(all[..3], run(&model, 3, 2, 5), "{kind:?} {integrator:?}");
            assert!(all.windows(2).all(|pair| pair[0].velocities != pair[1].velocities));
            assert_ne!(all[0].air, run(&model, 1, 1, 6)[0].air);
        }
    }
}

#[test]
fn each_copy_has_its_own_turbulence_in_both_precisions() {
    each_copy_has_its_own::<f64>();
    each_copy_has_its_own::<f32>();
}

/// The scenario of the specification: a drone without an airspeed in a wind of 5 m/s.
#[test]
fn turbulence_reaches_a_drone_that_hovers() {
    let model =
        drone_in::<f64>(Integrator::Euler, Some(turbulence(TurbulenceKind::Dryden)), Vec::new());
    let calm = drone_in::<f64>(Integrator::Euler, None, Vec::new());
    let (moved, quiet) = (run(&model, 1, 1, 1), run(&calm, 1, 1, 1));
    let first = model.air().turbulence.as_ref().unwrap().vehicle(0).start;
    let velocity = &moved[0].air[first + TurbulenceMemory::VELOCITY..][..3];
    assert!(velocity.iter().all(|number| number.is_finite() && *number != 0.0), "{velocity:?}");
    let apart = |place: usize| (moved[0].velocities[place] - quiet[0].velocities[place]).abs();
    // Along all axes, and pitch and roll too, because its rotors feel different winds.
    assert!((0..5).all(|place| apart(place) > 1e-6), "{:?}", moved[0].velocities);
}

/// A gust that is over leaves nothing behind in the wind, and who was pushed goes on.
#[test]
fn a_gust_pushes_and_ends() {
    for axes in [GustAxes::World, GustAxes::Body] {
        let gust = GustSpec {
            velocity: Vec3::new(3.0, 0.0, 0.0),
            axes,
            start: Some(0.05),
            rise: 0.1,
            hold: 0.05,
            fall: 0.1,
            ..GustSpec::default()
        };
        let model = drone_in::<f64>(Integrator::RungeKutta4, None, vec![gust]);
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        let mut state = State::new(&model);
        let mut speeds = Vec::new();
        for _ in 0..50 {
            simulation.step(1).unwrap();
            simulation.states().copy(0).unwrap().load(&mut state);
            speeds.push(state.velocities[0]);
        }
        // Steps of 0.01 s: it starts with the fifth, and is over after thirty. Then the drag slows
        // the drone down.
        assert!(speeds[..5].iter().all(|speed| *speed == 0.0), "{axes:?} {speeds:?}");
        assert!(speeds[5..29].windows(2).all(|pair| pair[1] > pair[0]), "{axes:?} {speeds:?}");
        assert!(speeds[31..].windows(2).all(|pair| pair[1] < pair[0]), "{axes:?} {speeds:?}");
    }
}

/// Who asks for none of it has none of its numbers.
#[test]
fn a_model_without_them_keeps_nothing() {
    let model = drone_in::<f64>(Integrator::Euler, None, Vec::new());
    assert!(State::new(&model).air.is_empty() && model.air().is_uniform());
}
