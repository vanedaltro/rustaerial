//! Changing mass, bad states, and the workspace.

use rustaerial_dynamics::{Workspace, forward, step, step_accelerations};
use rustaerial_math::{Mat3, Quat, Real, SpatialForce, SpatialMatrix, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, ForceStage, Forces, Integrator, JointKind, JointSpec, MassProperties,
    Model, ModelBuilder, Quantity, StageInput, StageKind, Stages, State, StateError,
};

use crate::balance::momentum;

fn free_body(mass: MassProperties<f64>) -> Model<f64> {
    let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
    let mut builder = ModelBuilder::new();
    builder.add_body(BodyHandle::WORLD, BodySpec { mass, joints, ..BodySpec::default() });
    builder.build().unwrap()
}

/// A drone, its payload, and both together, by the parallel axis theorem.
fn drone_and_payload() -> [MassProperties<f64>; 3] {
    let drone = MassProperties {
        mass: 1.2,
        center: Vec3::new(0.0, 0.01, 0.02),
        principal: Vec3::new(0.01, 0.012, 0.02),
        attitude: Quat::IDENTITY,
    };
    let payload = MassProperties {
        mass: 0.8,
        center: Vec3::new(0.1, -0.05, -0.3),
        principal: Vec3::new(0.002, 0.003, 0.004),
        attitude: Quat::from_rotation_vector(Vec3::new(0.3, 0.2, -0.4)),
    };
    let mass = drone.mass + payload.mass;
    let center = (drone.center * drone.mass + payload.center * payload.mass) * (1.0 / mass);
    let shifted = |part: MassProperties<f64>| {
        let arm = part.center - center;
        let square = rustaerial_math::SymMat3::diagonal(Vec3::splat(arm.dot(arm)));
        part.tensor() + (square - rustaerial_math::SymMat3::outer(arm)) * part.mass
    };
    let tensor = shifted(drone) + shifted(payload);
    [drone, payload, MassProperties::from_tensor(mass, center, tensor)]
}

/// A body that flies straight goes on doing so after it loses its payload,
/// although the centre of mass is then another point.
#[test]
fn releasing_a_payload_does_not_change_the_velocity() {
    let [drone, _, both] = drone_and_payload();
    let mut model = free_body(both);
    let mut state = State::new(&model);
    state.positions[3..].copy_from_slice(&[0.8, 0.1, -0.5, 0.3]);
    state.velocities[..3].copy_from_slice(&[12.0, -3.0, 1.5]);
    let mut workspace = Workspace::new(&model);
    // Thrust holds the weight, at the centre of mass.
    let weight = |mass: f64| SpatialForce::new(Vec3::ZERO, Vec3::new(0.0, 0.0, 9.81 * mass));
    let start = state.velocities.clone();
    for number in 0..200 {
        if number == 100 {
            state.masses[1] = drone;
        }
        state.body_forces[1] = weight(state.masses[1].mass);
        step(&model, &Stages::new(), &mut state, &mut workspace).unwrap();
        for acceleration in workspace.accelerations() {
            // Weight and thrust cancel, up to some roundings of 9.81 m/s^2 and,
            // for the rotation, of 20 N at 0.3 m on 0.01 kg m^2.
            assert!(acceleration.abs() < 1e-12, "step {number}: {acceleration:e}");
        }
    }
    for (now, start) in state.velocities.iter().zip(&start) {
        // 200 steps of 2 ms with the accelerations above.
        assert!((now - start).abs() < 1e-12);
    }
    // Without thrust, it falls as before, whatever its mass.
    model = free_body(drone);
    state.body_forces[1] = SpatialForce::ZERO;
    forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
    assert!((workspace.accelerations()[2] + 9.81).abs() < 1e-12);
}

/// Also when the body turns, what stays and what leaves have the momentum of the
/// whole, so the release is not a push.
#[test]
fn releasing_a_payload_keeps_the_momentum() {
    let [drone, payload, both] = drone_and_payload();
    let model = free_body(both);
    let mut state = State::new(&model);
    state.positions[3..].copy_from_slice(&[0.8, 0.1, -0.5, 0.3]);
    state.velocities = vec![12.0, -3.0, 1.5, 4.0, -6.0, 9.0];
    let mut workspace = Workspace::new(&model);
    let mut of = |mass| {
        state.masses[1] = mass;
        forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
        (momentum(&state, &workspace), workspace.bodies()[1])
    };
    let ((whole, motion), (stays, after), (leaves, _)) = (of(both), of(drone), of(payload));
    assert_eq!(motion, after);
    let difference = whole - stays - leaves;
    // Some tens of roundings of a momentum of 25 kg m/s.
    assert!(difference.linear.norm() < 1e-13, "{difference:?}");
    assert!(difference.angular.norm() < 1e-13, "{difference:?}");
}

#[test]
fn a_state_of_another_model_is_refused() {
    let [drone, ..] = drone_and_payload();
    let model = free_body(drone);
    let empty = ModelBuilder::new().build::<f64>().unwrap();
    let mut workspace = Workspace::new(&empty);
    let good = State::new(&model);
    let check = |change: fn(&mut State<f64>), quantity, expected, found| {
        let mut state = good.clone();
        change(&mut state);
        let error = Err(StateError::WrongSize { quantity, expected, found });
        let mut workspace = Workspace::new(&model);
        assert_eq!(forward(&model, &Stages::new(), &state, &mut workspace), error);
        assert_eq!(step_accelerations(&model, &Stages::new(), &state, &mut workspace), error);
    };
    check(|state| state.positions.clear(), Quantity::Positions, 7, 0);
    check(|state| state.velocities.push(0.0), Quantity::Velocities, 6, 7);
    check(|state| state.joint_forces.clear(), Quantity::JointForces, 6, 0);
    check(|state| state.body_forces.truncate(1), Quantity::BodyForces, 12, 6);
    check(|state| state.masses.truncate(1), Quantity::Masses, 22, 11);

    // A workspace of another model is made again, and an empty world is fine.
    forward(&model, &Stages::new(), &good, &mut workspace).unwrap();
    assert_eq!(workspace.accelerations(), [0.0, 0.0, -9.81, 0.0, 0.0, 0.0]);
    forward(&empty, &Stages::new(), &State::new(&empty), &mut workspace).unwrap();
    assert_eq!((workspace.bodies().len(), workspace.accelerations().len()), (1, 0));
}

/// Nothing panics, and the result shows that something is wrong.
#[test]
fn impossible_values_give_impossible_accelerations() {
    let [drone, ..] = drone_and_payload();
    let model = free_body(drone);
    let mut workspace = Workspace::new(&model);
    let mut has_failed = |change: fn(&mut State<f64>)| {
        let mut state = State::new(&model);
        change(&mut state);
        forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
        workspace.accelerations().iter().any(|value| !value.is_finite())
    };
    assert!(has_failed(|state| state.velocities[4] = f64::NAN));
    assert!(has_failed(|state| state.joint_forces[4] = f64::INFINITY));
    assert!(has_failed(|state| state.masses[1] = MassProperties::default()));
}

/// In 32 bit the product of three such moments of inertia is zero. The 64-bit
/// steps, which other tests compare with MuJoCo, are the reference.
#[test]
fn a_body_below_a_milligram_moves_in_32_bit() {
    fn run<T: Real>(integrator: Integrator, has_arm: bool) -> Vec<f64> {
        let mass = MassProperties {
            mass: 8e-7,
            principal: Vec3::new(6.4e-14, 9.6e-14, 1.3e-13),
            ..MassProperties::default()
        };
        let mut builder = ModelBuilder::new();
        builder.options.integrator = integrator;
        // Otherwise the fall would hide the small speeds that the arm causes.
        builder.options.gravity = Vec3::ZERO;
        let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
        let body = BodySpec { mass, joints, ..BodySpec::default() };
        let body = builder.add_body(BodyHandle::WORLD, body);
        if has_arm {
            let joints = vec![JointSpec { kind: JointKind::Hinge, ..JointSpec::default() }];
            let position = Vec3::new(1e-3, 0.0, 0.0);
            builder.add_body(body, BodySpec { mass, joints, position, ..BodySpec::default() });
        }
        let model = builder.build::<T>().unwrap();
        let mut state = State::new(&model);
        for (at, value) in [(3, 3.0), (4, 5.0), (5, 2.0)] {
            state.velocities[at] = T::from_f64(value);
        }
        // Light air. Its damping takes the path of a free body with an inverse.
        let mut stages = Stages::new();
        stages.add(StageKind::Air, Drag);
        let mut workspace = Workspace::new(&model);
        for _ in 0..100 {
            step(&model, &stages, &mut state, &mut workspace).unwrap();
        }
        state.velocities.iter().map(|value| value.to_f64()).collect()
    }

    // Each of the 100 steps rounds speeds of up to 5 rad/s by at most 4 units in
    // the last place, as for the cases in `conformance`, and all errors add up.
    let tolerance = 100.0 * 4.0 * f64::from(f32::EPSILON) * 5.0;
    for integrator in [Integrator::Euler, Integrator::ImplicitFast, Integrator::RungeKutta4] {
        for has_arm in [false, true] {
            let ours = run::<f32>(integrator, has_arm);
            for (ours, expected) in ours.iter().zip(run::<f64>(integrator, has_arm)) {
                let error = (ours - expected).abs();
                assert!(error < tolerance, "{integrator:?}, arm {has_arm}: {ours} {expected}");
            }
        }
    }
}

/// Slows each body down within about a second.
struct Drag;

impl<T: Real> ForceStage<T> for Drag {
    fn apply(&self, input: &StageInput<'_, T>, forces: &mut Forces<T>) {
        let wants_damping = forces.wants_damping();
        for (number, load) in forces.bodies_mut().iter_mut().enumerate().skip(1) {
            let mass = &input.state.masses[number];
            let velocity = input.bodies[number].velocity;
            load.add_torque(-velocity.angular.component_mul(mass.principal));
            load.add_force(-velocity.linear * mass.mass, Vec3::ZERO);
            if wants_damping {
                load.damping += SpatialMatrix {
                    angular_to_torque: Mat3::diagonal(mass.principal),
                    linear_to_force: Mat3::IDENTITY * mass.mass,
                    ..SpatialMatrix::ZERO
                };
            }
        }
    }
}
