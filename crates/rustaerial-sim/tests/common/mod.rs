//! A model that uses everything the engine has.

// Each test program uses only some of it.
#![allow(dead_code)]

use std::sync::Arc;

use rustaerial_math::{Quat, Random, Real, SpatialForce, Vec3};
use rustaerial_model::{
    ActuatorSpec, BatchState, BatterySpec, BodyHandle, BodySpec, CoefficientSpec, DragSpec,
    Dynamics, EllipsoidSpec, ForceStage, Forces, Integrator, JointKind, JointSpec, MassProperties,
    Model, ModelBuilder, Motor, MountSpec, Range, RotorCommand, RotorDrive, RotorSpec, Spin,
    StageInput, StageKind, Stages, State, TargetSpec,
};

pub const INTEGRATORS: [Integrator; 3] =
    [Integrator::Euler, Integrator::ImplicitFast, Integrator::RungeKutta4];

/// A winged drone with an arm of a ball, a hinge and a slide, in wind, with
/// actuators.
pub fn drone<T: Real>(integrator: Integrator) -> Arc<Model<T>> {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    builder.options.density = 1.2;
    builder.options.viscosity = 1.8e-5;
    builder.options.wind = Vec3::new(2.0, -1.0, 0.3);
    let mut bodies = vec![BodyHandle::WORLD];
    let kinds = [JointKind::Free, JointKind::Ball, JointKind::Hinge, JointKind::Slide];
    for (kind, mass) in kinds.into_iter().zip([1.5, 0.4, 0.3, 0.2]) {
        let is_free = kind == JointKind::Free;
        let joint = JointSpec {
            kind,
            axis: Vec3::new(0.2, 1.0, 0.1),
            stiffness: if is_free { 0.0 } else { 0.5 },
            damping: if is_free { 0.0 } else { 0.02 },
            armature: if is_free { 0.0 } else { 0.001 },
            ..JointSpec::default()
        };
        let wing =
            EllipsoidSpec { semi_axes: Vec3::new(0.1, 0.5, 0.01), ..EllipsoidSpec::default() };
        let body = BodySpec {
            position: Vec3::new(0.05, 0.0, -0.2),
            mass: MassProperties {
                mass,
                center: Vec3::new(0.02, 0.01, -0.1),
                principal: Vec3::new(0.004, 0.005, 0.003) * mass,
                ..MassProperties::default()
            },
            joints: vec![joint],
            // The other bodies use the box model.
            ellipsoids: if is_free { vec![wing] } else { Vec::new() },
            ..BodySpec::default()
        };
        bodies.push(builder.add_body(bodies[bodies.len() - 1], body));
    }
    add_actuators(&mut builder, &bodies);
    add_rotors(&mut builder, &bodies);
    Arc::new(builder.build().unwrap())
}

/// One for each way in which the damping of an actuator is implicit, with every
/// kind of dynamics.
fn add_actuators(builder: &mut ModelBuilder, bodies: &[BodyHandle]) {
    let joint = |body: usize| TargetSpec::Joint { body: bodies[body], joint: 0, in_parent: false };
    let mount = |body: usize| MountSpec {
        body: bodies[body],
        position: Vec3::new(0.1, 0.02, 0.0),
        attitude: Quat::IDENTITY,
    };
    let site = |body, reference: Option<usize>| TargetSpec::Site {
        site: mount(body),
        reference: reference.map(mount),
    };
    let range = Some(Range { lower: -0.5, upper: 0.5 });
    for (target, dynamics, gain, bias) in [
        (site(1, None), Dynamics::ExactFilter(0.05), [20.0, 0.0, 0.0], [10.0, 0.0, -0.1]),
        (joint(2), Dynamics::None, [0.3, 0.0, 0.0], [0.0, -0.3, -0.01]),
        (joint(3), Dynamics::Integrator, [0.5, 0.0, 0.0], [0.0, -0.5, -0.02]),
        (joint(4), Dynamics::Filter(0.1), [2.0, 0.1, -0.1], [0.0, 0.0, -0.2]),
        (site(4, Some(1)), Dynamics::None, [1.0, 0.0, 0.0], [0.0, -1.0, -0.1]),
    ] {
        builder.add_actuator(ActuatorSpec {
            target,
            gear: [0.3, 0.1, 1.0, 0.02, 0.0, 0.01],
            dynamics,
            gain,
            bias,
            control_range: range,
            activation_range: range.filter(|_| dynamics.has_activation()),
            ..ActuatorSpec::default()
        });
    }
}

/// A rotor with a motor in the place of an actuator, one that shares its battery and
/// has a place of its own, one without a motor, and drag.
fn add_rotors(builder: &mut ModelBuilder, bodies: &[BodyHandle]) {
    let battery = builder.add_battery(BatterySpec {
        name: "pack".into(),
        full_voltage: 12.6,
        empty_voltage: 9.6,
        capacity: 3000.0,
        resistance: 0.03,
    });
    let motor = Motor {
        speed_constant: 120.0,
        resistance: 0.1,
        no_load_current: 0.5,
        current_limit: Some(20.0),
    };
    let electric = RotorDrive::Motor { motor, battery };
    let mount = |body: usize, y: f64| MountSpec {
        body: bodies[body],
        position: Vec3::new(0.1, y, 0.05),
        attitude: Quat::new(0.9, 0.1, -0.2, 0.1),
    };
    for (body, is_replacement, command, drive) in [
        (1, true, RotorCommand::Thrust, electric),
        (4, false, RotorCommand::Throttle, electric),
        (1, false, RotorCommand::Thrust, RotorDrive::Lag(0.02)),
    ] {
        let place = mount(body, if is_replacement { 0.2 } else { -0.2 });
        let actuator = builder.add_actuator(ActuatorSpec {
            target: if is_replacement {
                TargetSpec::Site { site: place, reference: None }
            } else {
                TargetSpec::Nothing
            },
            gear: [0.0, 0.0, 2.0, 0.0, 0.0, 0.03],
            dynamics: if body == 4 { Dynamics::None } else { Dynamics::Filter(0.05) },
            ..ActuatorSpec::default()
        });
        builder.add_rotor(RotorSpec {
            name: String::new(),
            actuator,
            place: (!is_replacement).then_some(place),
            spin: Spin::Clockwise,
            command,
            diameter: 0.15,
            inertia: 1e-5,
            thrust: CoefficientSpec::Table(vec![[0.0, 0.12], [0.5, 0.06], [0.9, 0.0]]),
            power: CoefficientSpec::Table(vec![[0.0, 0.05], [0.9, 0.02]]),
            drive,
        });
    }
    let area = Vec3::new(0.01, 0.02, 0.03);
    builder.add_drag(DragSpec { body: bodies[3], area, coefficient: 1.1 });
}

/// Gives every copy its own start, applied forces and masses.
pub fn scatter<T: Real>(model: &Model<T>, states: &mut BatchState<T>) {
    for copy in 0..states.copies() {
        states.store(copy, &start(model, copy)).unwrap();
    }
}

/// The start of one copy.
pub fn start<T: Real>(model: &Model<T>, copy: usize) -> State<T> {
    let mut random = Random::new(1, u32::try_from(copy).unwrap(), 0, 0);
    let mut next = |size: f64| T::from_f64((random.uniform::<f64>() - 0.5) * size);
    let mut state = State::new(model);
    let turn = Vec3::new(next(4.0), next(4.0), next(4.0));
    state.positions[3..7].copy_from_slice(&Quat::from_rotation_vector(turn).to_array());
    for value in &mut state.velocities {
        *value = next(4.0);
    }
    for value in &mut state.joint_forces[6..] {
        *value = next(0.1);
    }
    for value in state.controls.iter_mut().chain(&mut state.activations) {
        *value = next(1.5);
    }
    state.body_forces[1] =
        SpatialForce::new(Vec3::ZERO, Vec3::new(next(5.0), next(5.0), next(30.0)));
    state.masses[4].mass += next(0.2);
    for rotor in &mut state.rotors {
        rotor.speed = T::from_f64(300.0) + next(400.0);
        rotor.effectiveness = T::ONE - next(1.0).abs();
    }
    state.batteries[0].charge_used = T::from_f64(1500.0) + next(2900.0);
    state
}

/// Random gusts, different for each copy and step.
pub struct Gusts;

impl<T: Real> ForceStage<T> for Gusts {
    fn apply(&self, input: &StageInput<'_, T>, forces: &mut Forces<T>) {
        let mut random = input.state.random(0);
        let mut next = || random.uniform::<T>() - T::HALF;
        let force = Vec3::new(next(), next(), next());
        forces.bodies_mut()[1].add_force(force, Vec3::ZERO);
    }
}

pub fn gusts<T: Real>() -> Stages<T> {
    let mut stages = Stages::new();
    stages.add(StageKind::Aerodynamics, Gusts);
    stages
}
