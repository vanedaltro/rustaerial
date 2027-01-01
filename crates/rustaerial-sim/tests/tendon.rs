//! Tendons in many copies, in both number types, and what they do to momentum. The format crate
//! compares them with MuJoCo.

mod common;
#[path = "common/ropes.rs"]
mod ropes;

use std::sync::Arc;

use common::INTEGRATORS;
use ropes::{ropes, ropes_builder, swinging};
use rustaerial_dynamics::{Workspace, forward, step};
use rustaerial_math::{Real, Vec3};
use rustaerial_model::{Integrator, Model, Stages, State};
use rustaerial_sim::Simulation;

fn run<T: Real>(
    model: &Arc<Model<T>>,
    shifts: &[f64],
    threads: usize,
    steps: usize,
) -> Vec<State<T>> {
    let simulation = Simulation::new(Arc::clone(model), shifts.len()).unwrap();
    let mut simulation = simulation.with_threads(threads).unwrap();
    for (copy, &shift) in shifts.iter().enumerate() {
        simulation.states_mut().store(copy, &swinging(model, shift)).unwrap();
    }
    simulation.step(steps).unwrap();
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
            let model = ropes::<T>(integrator);
            let shifts: Vec<_> = (0..19).map(|copy| 0.1 * f64::from(copy)).collect();
            for (copy, own) in run(&model, &shifts, 3, 300).iter().enumerate() {
                let alone = &run(&model, &shifts[copy..=copy], 1, 300)[0];
                assert_eq!(own.positions, alone.positions, "{integrator:?}, {copy}");
                assert_eq!(own.velocities, alone.velocities, "{integrator:?}, {copy}");
                assert_eq!(own.sensor_values, alone.sensor_values, "{integrator:?}, {copy}");
            }
        }
    }
    check::<f64>();
    check::<f32>();
}

/// The momentum and the angular momentum about the origin, in world axes. The centres of mass are
/// the origins of the bodies, whose inertia is the same about all axes.
fn momentum(model: &Model<f64>, state: &State<f64>) -> [Vec3<f64>; 2] {
    let mut workspace = Workspace::new(model);
    forward(model, &Stages::new(), state, &mut workspace).unwrap();
    let mut sum = [Vec3::ZERO; 2];
    for (body, motion) in model.bodies().iter().zip(workspace.bodies()).skip(1) {
        let speed = motion.pose.rotation * motion.velocity.linear * body.mass.mass;
        let spin = motion.pose.rotation * motion.velocity.angular * (0.01 * body.mass.mass);
        sum[0] += speed;
        sum[1] += motion.pose.position.cross(speed) + spin;
    }
    sum
}

/// Every force along a tendon pushes back where it begins. The integrator still changes the
/// momentum of bodies with joints, the less the shorter its steps are.
#[test]
fn momentum_stays() {
    let change = |steps: u32| {
        let mut builder = ropes_builder(Integrator::RungeKutta4);
        builder.options.timestep = 2.0 / f64::from(steps);
        let model = builder.build::<f64>().unwrap();
        let mut state = swinging(&model, 0.0);
        let mut workspace = Workspace::new(&model);
        let before = momentum(&model, &state);
        let mut is_tight = false;
        for _ in 0..steps {
            step(&model, &Stages::new(), &mut state, &mut workspace).unwrap();
            is_tight |= workspace.tendon(0).unwrap().length > 0.4;
        }
        assert!(is_tight);
        let after = momentum(&model, &state);
        [0, 1].map(|at| (after[at] - before[at]).norm())
    };
    let (long, short) = (change(1000), change(8000));
    println!("{long:?}, with shorter steps {short:?}");
    for (long, short) in long.iter().zip(short) {
        // Eight times shorter steps of an error of second order would give 64.
        assert!(short < 1e-7 && short < long / 64.0, "{long:e} {short:e}");
    }
}

#[test]
fn both_number_types_agree() {
    for integrator in INTEGRATORS {
        let exact = &run(&ropes::<f64>(integrator), &[0.0], 1, 300)[0];
        let short = &run(&ropes::<f32>(integrator), &[0.0], 1, 300)[0];
        for (name, own, other) in [
            ("positions", &exact.positions, &short.positions),
            ("velocities", &exact.velocities, &short.velocities),
        ] {
            let pairs = own.iter().zip(other);
            let most = pairs.fold(0.0, |most: f64, (a, b)| most.max((a - f64::from(*b)).abs()));
            println!("{integrator:?}: {name} {most:e}");
            assert!(most < 1e-4, "{integrator:?}: {name} {most:e}");
        }
    }
}
