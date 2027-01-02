//! A drone in moving air.

use std::sync::Arc;

use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::air::{GustSpec, TurbulenceSpec};
use rustaerial_model::{
    ActuatorSpec, BodyHandle, BodySpec, CoefficientSpec, DragSpec, Integrator, JointKind,
    JointSpec, MassProperties, Model, ModelBuilder, MountSpec, RotorCommand, RotorDrive, RotorSpec,
    Spin,
};

/// Its four rotors carry its weight of 8 N without any command, and it has drag.
pub fn drone_in<T: Real>(
    integrator: Integrator,
    turbulence: Option<TurbulenceSpec>,
    gusts: Vec<GustSpec>,
) -> Arc<Model<T>> {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    builder.options.gravity = Vec3::new(0.0, 0.0, -8.0);
    builder.options.timestep = 0.01;
    builder.air.turbulence = turbulence;
    builder.air.gusts = gusts;
    let mass = MassProperties {
        mass: 1.0,
        principal: Vec3::new(0.01, 0.012, 0.02),
        ..MassProperties::default()
    };
    let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
    let position = Vec3::new(0.0, 0.0, 3.0);
    let spec = BodySpec { mass, joints, position, ..BodySpec::default() };
    let body = builder.add_body(BodyHandle::WORLD, spec);
    for (x, y, spin) in [
        (0.15, 0.1, Spin::Clockwise),
        (-0.15, -0.1, Spin::Clockwise),
        (0.15, -0.1, Spin::Counterclockwise),
        (-0.15, 0.1, Spin::Counterclockwise),
    ] {
        // Two newtons without any command.
        let bias = [2.0, 0.0, 0.0];
        let actuator = builder.add_actuator(ActuatorSpec { bias, ..ActuatorSpec::default() });
        builder.add_rotor(RotorSpec {
            name: String::new(),
            actuator,
            place: Some(MountSpec {
                body,
                position: Vec3::new(x, y, 0.02),
                attitude: Quat::IDENTITY,
            }),
            spin,
            command: RotorCommand::Thrust,
            diameter: 0.15,
            inertia: 1e-5,
            thrust: CoefficientSpec::Table(vec![[0.0, 0.12], [0.5, 0.06], [0.9, 0.0]]),
            power: CoefficientSpec::Table(vec![[0.0, 0.05], [0.9, 0.02]]),
            drive: RotorDrive::Lag(0.02),
        });
    }
    builder.add_drag(DragSpec { body, area: Vec3::splat(0.03), coefficient: 1.0 });
    Arc::new(builder.build().unwrap())
}
