//! Controllers, motors, servos for attitudes and suction in many copies. The format crate
//! compares what they do with MuJoCo.

mod common;
#[path = "common/servos.rs"]
mod servos;

use std::sync::Arc;

use common::INTEGRATORS;
use rustaerial_dynamics::{Workspace, forward, step};
use rustaerial_math::{Real, Vec3};
use rustaerial_model::{Integrator, Model, Stages, State};
use rustaerial_sim::Simulation;
use servos::{moving, servos};

fn run<T: Real>(model: &Arc<Model<T>>, shifts: &[f64], threads: usize) -> Vec<State<T>> {
    let simulation = Simulation::new(Arc::clone(model), shifts.len()).unwrap();
    let mut simulation = simulation.with_threads(threads).unwrap();
    for (copy, &shift) in shifts.iter().enumerate() {
        simulation.states_mut().store(copy, &moving(model, shift)).unwrap();
    }
    simulation.step(300).unwrap();
    assert_eq!(simulation.failures().count(), 0);
    let mut state = State::new(model);
    let states = simulation.states();
    let mut own = |copy| {
        states.load(copy, &mut state).unwrap();
        state.clone()
    };
    (0..shifts.len()).map(&mut own).collect()
}

#[test]
fn copies_give_the_same_alone_and_together() {
    fn check<T: Real>() {
        for integrator in INTEGRATORS {
            let model = servos::<T>(integrator);
            let shifts: Vec<_> = (0..19).map(|copy| 0.1 * f64::from(copy)).collect();
            for (copy, own) in run(&model, &shifts, 3).iter().enumerate() {
                let alone = &run(&model, &shifts[copy..=copy], 1)[0];
                assert_eq!(own.positions, alone.positions, "{integrator:?}, {copy}");
                assert_eq!(own.velocities, alone.velocities, "{integrator:?}, {copy}");
                assert_eq!(own.activations, alone.activations, "{integrator:?}, {copy}");
            }
        }
    }
    check::<f64>();
    check::<f32>();
}

#[test]
fn both_number_types_agree() {
    for integrator in INTEGRATORS {
        let exact = &run(&servos::<f64>(integrator), &[0.0], 1)[0];
        let short = &run(&servos::<f32>(integrator), &[0.0], 1)[0];
        for (name, own, other) in [
            ("positions", &exact.positions, &short.positions),
            ("velocities", &exact.velocities, &short.velocities),
            ("activations", &exact.activations, &short.activations),
        ] {
            for (at, (own, other)) in own.iter().zip(other).enumerate() {
                let error = (own - other.to_f64()).abs() / own.abs().max(1.0);
                assert!(error < 1e-3, "{integrator:?}, {name} {at}: {own} {other}");
            }
        }
    }
}

/// All of them act between parts of the model, so they cannot move its centre of mass. The
/// other integrators are too coarse for joints to show that.
#[test]
fn no_actuator_pushes_the_whole_model() {
    let model = servos::<f64>(Integrator::RungeKutta4);
    let mut state = moving(&model, 0.0);
    let mut workspace = Workspace::new(&model);
    let momentum = |state: &State<f64>, workspace: &mut Workspace<f64>| {
        forward(&model, &Stages::new(), state, workspace).unwrap();
        let all = model.bodies().iter().zip(workspace.bodies()).skip(1);
        all.fold(Vec3::ZERO, |sum: Vec3<f64>, (body, motion)| {
            let own = motion.velocity.at_point(body.mass.center);
            sum + motion.pose.rotation * own * body.mass.mass
        })
    };
    let before = momentum(&state, &mut workspace);
    // Suction holds the part: the contact is there and pushes back.
    assert_eq!(workspace.contacts().len(), 1);
    assert!(workspace.contacts()[0].world_force().norm() > 1.0);
    for _ in 0..300 {
        step(&model, &Stages::new(), &mut state, &mut workspace).unwrap();
    }
    let change = (momentum(&state, &mut workspace) - before).norm();
    // Forces of some newtons acted for 0.6 s.
    assert!(change < 1e-7, "{change:e}");
}

/// A wrong control value stops the copy and nothing else.
#[test]
fn a_control_value_that_is_no_number_is_noticed() {
    let model = servos::<f64>(Integrator::ImplicitFast);
    for control in 0..model.control_count() {
        let mut simulation = Simulation::new(Arc::clone(&model), 2).unwrap();
        for copy in 0..2 {
            simulation.states_mut().store(copy, &moving(&model, 0.0)).unwrap();
        }
        let mut copy = simulation.states_mut().copy_mut(1).unwrap();
        *copy.controls_mut().get_mut(control).unwrap() = f64::NAN;
        simulation.step(3).unwrap();
        let failed: Vec<_> = simulation.failures().map(|failure| failure.copy).collect();
        assert_eq!(failed, [1], "control {control}");
        let other = simulation.states().copy(0).unwrap();
        assert!(other.positions().iter().all(f64::is_finite), "control {control}");
    }
}
