//! Controllers that are a part of the model.

use rustaerial_dynamics::{Workspace, step};
use rustaerial_math::{Quat, SpatialForce, Vec3};
use rustaerial_model::air::TurbulenceSpec;
use rustaerial_model::{
    ActuatorSpec, BodyHandle, BodySpec, ControlLevel, ControllerSettings, ControllerSpec,
    Integrator, JointKind, JointSpec, MassProperties, Model, ModelBuilder, MountSpec, Range,
    Stages, State, StateError, TargetSpec,
};
use rustaerial_sim::with_model_stages;

/// Four actuators that push at once.
fn drone(integrator: Integrator) -> Model<f64> {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    let mass = MassProperties {
        mass: 1.0,
        principal: Vec3::new(0.01, 0.01, 0.02),
        ..MassProperties::default()
    };
    let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
    let spec = BodySpec { mass, joints, ..BodySpec::default() };
    let body = builder.add_body(BodyHandle::WORLD, spec);
    for (x, y, torque) in [(1.0, 1.0, 1.0), (-1.0, 1.0, -1.0), (-1.0, -1.0, 1.0), (1.0, -1.0, -1.0)]
    {
        let position = Vec3::new(0.15 * x, 0.15 * y, 0.0);
        let site = MountSpec { body, position, attitude: Quat::IDENTITY };
        builder.add_actuator(ActuatorSpec {
            target: TargetSpec::Site { site, reference: None },
            gear: [0.0, 0.0, 1.0, 0.0, 0.0, 0.016 * torque],
            control_range: Some(Range { lower: 0.0, upper: 8.0 }),
            ..ActuatorSpec::default()
        });
    }
    builder.add_controller(ControllerSpec {
        name: String::new(),
        body,
        level: ControlLevel::Position,
        settings: ControllerSettings::default(),
    });
    // A step changes what the copy keeps of the air too.
    builder.air.turbulence = Some(TurbulenceSpec { wind_speed: 8.0, ..TurbulenceSpec::default() });
    builder.build().unwrap()
}

/// The controller has changed control values and its memory before the step fails.
#[test]
fn a_failed_step_gives_back_what_the_controller_changed() {
    for integrator in [Integrator::Euler, Integrator::RungeKutta4] {
        let model = drone(integrator);
        let stages = with_model_stages(&model, Stages::new());
        let (mut state, mut workspace) = (State::new(&model), Workspace::new(&model));
        for _ in 0..3 {
            step(&model, &stages, &mut state, &mut workspace).unwrap();
        }
        // Somewhere else, so that the controller wants something new.
        state.positions[0] = 1.0;
        let mut good = state.clone();
        state.body_forces[1] = SpatialForce { linear: Vec3::splat(f64::MAX), ..SpatialForce::ZERO };
        state.masses[1].mass = 1e-3;
        let before = state.clone();
        let error = step(&model, &stages, &mut state, &mut workspace).unwrap_err();
        assert!(matches!(error, StateError::NotFinite { .. }), "{error}");
        assert_eq!(state.controls, before.controls, "{integrator:?}");
        assert_eq!(state, before, "{integrator:?}");
        // Without the force, the same step does change them.
        step(&model, &stages, &mut good, &mut workspace).unwrap();
        assert_ne!(good.controls, before.controls);
        assert_ne!(good.properties, before.properties);
        assert_ne!(good.air, before.air);
    }
}
