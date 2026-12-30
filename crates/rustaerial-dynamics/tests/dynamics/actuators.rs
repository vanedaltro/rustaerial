//! Actuators against exact solutions and against their own accelerations. The
//! cases in `conformance/cases/actuators-*` compare them with MuJoCo.

use rustaerial_dynamics::{Mobility, Workspace, forward, step};
use rustaerial_math::{Quat, Vec3};
use rustaerial_model::{
    ActuatorSpec, BodyHandle, BodySpec, Dynamics, Integrator, JointKind, JointSpec, MassProperties,
    Model, ModelBuilder, MountSpec, Quantity, Range, Stages, State, StateError, TargetSpec,
};

use crate::balance::{drone_with_arm, set_velocities};

const INTEGRATORS: [Integrator; 3] =
    [Integrator::Euler, Integrator::ImplicitFast, Integrator::RungeKutta4];

/// A mass of 2 kg on a rail, which an actuator pushes.
fn slider(integrator: Integrator, actuator: ActuatorSpec) -> Model<f64> {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    builder.options.gravity = Vec3::ZERO;
    let mass =
        MassProperties { mass: 2.0, principal: Vec3::splat(1.0), ..MassProperties::default() };
    let joints = vec![JointSpec { kind: JointKind::Slide, ..JointSpec::default() }];
    let body = BodySpec { mass, joints, ..BodySpec::default() };
    let body = builder.add_body(BodyHandle::WORLD, body);
    let target = TargetSpec::Joint { body, joint: 0, in_parent: false };
    builder.add_actuator(ActuatorSpec { target, ..actuator });
    builder.build().unwrap()
}

/// Steps from rest with the control value 1 for a second.
fn run(model: &Model<f64>) -> State<f64> {
    let mut state = State::new(model);
    state.controls[0] = 1.0;
    let mut workspace = Workspace::new(model);
    for _ in 0..500 {
        step(model, &Stages::new(), &mut state, &mut workspace).unwrap();
    }
    state
}

#[track_caller]
fn close(ours: f64, exact: f64, tolerance: f64) {
    assert!((ours - exact).abs() < tolerance, "{ours}, not {exact}");
}

#[test]
fn activations_follow_their_exact_solutions() {
    for integrator in INTEGRATORS {
        // 500 sums, each with a rounding of 1e-16.
        let state = run(&slider(
            integrator,
            ActuatorSpec { dynamics: Dynamics::Integrator, ..ActuatorSpec::default() },
        ));
        close(state.activations[0], 1.0, 1e-13);
        if integrator == Integrator::RungeKutta4 {
            // `2 x'' = t`. Fourth order is exact for such a polynomial.
            close(state.velocities[0], 0.25, 1e-13);
            close(state.positions[0], 1.0 / 12.0, 1e-13);
        }

        let filter = |dynamics| {
            let actuator = ActuatorSpec { dynamics, ..ActuatorSpec::default() };
            run(&slider(integrator, actuator)).activations[0]
        };
        // `y' = (1 - y) / 0.2`. The step is exact for the rate at its start. With
        // Runge-Kutta, MuJoCo gives it the mean rate, which has an error of first
        // order.
        let exact = 1.0 - (-5.0_f64).exp();
        let error = (filter(Dynamics::ExactFilter(0.2)) - exact).abs();
        let expected = if integrator == Integrator::RungeKutta4 { 4e-4 } else { 1e-13 };
        assert!(error < expected, "{error}");
        // Euler's method has the error `t h / (2 T^2) exp(-t / T)` = 1.7e-4 here.
        let error = (filter(Dynamics::Filter(0.2)) - exact).abs();
        let expected = if integrator == Integrator::RungeKutta4 { 1e-9 } else { 2e-4 };
        assert!(error < expected, "{error}");
    }
}

#[test]
fn ranges_hold_for_control_activation_and_force() {
    let range = |upper: f64| Some(Range { lower: -upper, upper });
    for integrator in INTEGRATORS {
        let clamped = run(&slider(
            integrator,
            ActuatorSpec { control_range: range(0.5), ..ActuatorSpec::default() },
        ));
        close(clamped.velocities[0], 0.25, 1e-13);
        let forced = run(&slider(
            integrator,
            ActuatorSpec { force_range: range(0.25), ..ActuatorSpec::default() },
        ));
        close(forced.velocities[0], 0.125, 1e-13);
        let filled = run(&slider(
            integrator,
            ActuatorSpec {
                dynamics: Dynamics::Integrator,
                activation_range: range(0.3),
                ..ActuatorSpec::default()
            },
        ));
        assert_eq!(filled.activations[0], 0.3);
        // One that is off does nothing, but its activation stays.
        let off = run(&slider(
            integrator,
            ActuatorSpec {
                dynamics: Dynamics::Integrator,
                is_enabled: false,
                ..ActuatorSpec::default()
            },
        ));
        assert_eq!((off.velocities[0], off.positions[0]), (0.0, 0.0));
    }
}

/// The arm of the other tests, with an actuator on each kind of target.
fn arm(integrator: Integrator) -> Model<f64> {
    let mut builder = drone_with_arm(0.0);
    builder.options.integrator = integrator;
    let bodies: Vec<_> = builder.bodies().map(|(body, _)| body).collect();
    let mount = |body: usize| MountSpec {
        body: bodies[body],
        position: Vec3::new(0.1, -0.2, 0.05),
        attitude: Quat::new(0.9, 0.1, 0.3, -0.2),
    };
    let joint =
        |body: usize, in_parent| TargetSpec::Joint { body: bodies[body], joint: 0, in_parent };
    for target in [
        joint(0, false),
        joint(1, false),
        joint(2, false),
        joint(2, true),
        joint(3, false),
        TargetSpec::Site { site: mount(3), reference: None },
        TargetSpec::Site { site: mount(3), reference: Some(mount(0)) },
        TargetSpec::Site { site: mount(1), reference: Some(mount(2)) },
    ] {
        builder.add_actuator(ActuatorSpec {
            target,
            gear: [0.5, -0.3, 0.8, 0.2, 0.6, -0.4],
            dynamics: Dynamics::Filter(0.1),
            bias: [0.0, 0.0, -0.1],
            ..ActuatorSpec::default()
        });
    }
    builder.build().unwrap()
}

/// A unit force of an actuator changes the acceleration of its own length by its
/// mobility. That is measured here with the change of its velocity.
#[test]
fn mobility_is_the_acceleration_for_a_unit_force() {
    let model = arm(Integrator::Euler);
    let mut state = State::new(&model);
    state.positions[7] = 0.4;
    state.positions[8..12].copy_from_slice(&Quat::new(0.8, 0.4, -0.2, 0.4).to_array());
    let (stages, mut workspace) = (Stages::new(), Workspace::new(&model));
    let mut accelerations = |state: &State<f64>| {
        forward(&model, &stages, state, &mut workspace).unwrap();
        workspace.accelerations().to_vec()
    };
    let rest = accelerations(&state);
    let mobility = Mobility::new(&model, &state).unwrap();

    for number in 0..model.actuators().len() {
        let mut pushed = state.clone();
        pushed.activations[number] = 1.0;
        let caused: Vec<_> = accelerations(&pushed)
            .iter()
            .zip(&rest)
            .map(|(with, without)| with - without)
            .collect();
        // The velocity of the length is linear in the velocities.
        let moving = State { velocities: caused, ..state.clone() };
        let mut other = Workspace::new(&model);
        forward(&model, &stages, &moving, &mut other).unwrap();
        let expected = other.actuator(number).unwrap().velocity;
        let found = mobility.actuator(number).unwrap();
        // Rounding of a few hundred operations.
        assert!((found - expected).abs() < 1e-12 * expected.abs(), "{number}: {found} {expected}");
    }
    assert!(mobility.actuator(model.actuators().len()).is_none());

    for (number, joint) in model.joints().iter().enumerate() {
        let count = joint.kind.velocities();
        let sum: f64 = (joint.velocity..joint.velocity + count)
            .map(|velocity| {
                let mut pushed = state.clone();
                pushed.joint_forces[velocity] = 1.0;
                accelerations(&pushed)[velocity] - rest[velocity]
            })
            .sum();
        let expected = sum / [1.0, 1.0, 1.0, 3.0, 1.0, 1.0, 6.0][count];
        let found = mobility.joint(number).unwrap();
        assert!((found - expected).abs() < 1e-12 * expected, "{number}: {found} {expected}");
    }
    assert!(mobility.joint(model.joints().len()).is_none());
}

#[test]
fn a_step_that_fails_changes_no_activation() {
    for integrator in INTEGRATORS {
        let model = arm(integrator);
        let mut workspace = Workspace::new(&model);
        for (spoil, quantity) in [
            ((|state| state.controls[2] = f64::NAN) as fn(&mut State<f64>), Quantity::Controls),
            (|state| state.activations[3] = f64::INFINITY, Quantity::Activations),
            // Finite, but the result is too large.
            (|state| state.activations[1] = 1e308, Quantity::Velocities),
        ] {
            let mut state = State::new(&model);
            set_velocities(&mut state);
            state.controls.fill(0.5);
            step(&model, &Stages::new(), &mut state, &mut workspace).unwrap();
            let healthy = state.clone();
            assert!(healthy.activations.iter().all(|&activation| activation > 0.0));
            spoil(&mut state);
            let before = format!("{state:?}");
            let result = step(&model, &Stages::new(), &mut state, &mut workspace);
            assert_eq!(result, Err(StateError::NotFinite { quantity }), "{integrator:?}");
            assert_eq!(format!("{state:?}"), before);
            // Nothing of it stays in the workspace.
            let (mut again, mut fresh) = (healthy.clone(), healthy);
            step(&model, &Stages::new(), &mut again, &mut workspace).unwrap();
            step(&model, &Stages::new(), &mut fresh, &mut Workspace::new(&model)).unwrap();
            assert_eq!(again, fresh);
        }
    }
}
