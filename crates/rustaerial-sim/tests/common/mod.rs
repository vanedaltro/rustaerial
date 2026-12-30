//! A model that uses everything the engine has.

use std::sync::Arc;

use rustaerial_math::{Quat, Random, Real, SpatialForce, Vec3};
use rustaerial_model::{
    BatchState, BodyHandle, BodySpec, EllipsoidSpec, ForceStage, Forces, Integrator, JointKind,
    JointSpec, MassProperties, Model, ModelBuilder, StageInput, StageKind, Stages, State,
};

pub const INTEGRATORS: [Integrator; 3] =
    [Integrator::Euler, Integrator::ImplicitFast, Integrator::RungeKutta4];

/// A winged drone with an arm of a ball, a hinge and a slide, in wind.
pub fn drone<T: Real>(integrator: Integrator) -> Arc<Model<T>> {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    builder.options.density = 1.2;
    builder.options.viscosity = 1.8e-5;
    builder.options.wind = Vec3::new(2.0, -1.0, 0.3);
    let mut parent = BodyHandle::WORLD;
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
        parent = builder.add_body(parent, body);
    }
    Arc::new(builder.build().unwrap())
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
    state.body_forces[1] =
        SpatialForce::new(Vec3::ZERO, Vec3::new(next(5.0), next(5.0), next(30.0)));
    state.masses[4].mass += next(0.2);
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
