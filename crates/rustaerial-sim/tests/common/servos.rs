//! A model with every kind of actuator that has a law of its own.

use std::sync::Arc;

use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::{
    ActuatorSpec, BodyHandle, BodySpec, Bristles, DcMotor, Heat, Inputs, Integrator, JointKind,
    JointPlace, JointSpec, Law, MassProperties, Model, ModelBuilder, MountSpec, Orientation, Pid,
    Range, ShapeSpec, Solid, State, TargetSpec, TendonPathSpec, TendonSpec,
};

/// A free body that holds another one between its fingers by suction, and has an arm with a
/// hinge and a ball joint. Nothing else acts, so the momentum of all stays.
pub fn servos<T: Real>(integrator: Integrator) -> Arc<Model<T>> {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    builder.options.gravity = Vec3::ZERO;
    let mut body = |parent, kind, height, mass| {
        let mass =
            MassProperties { mass, principal: Vec3::splat(0.01 * mass), ..Default::default() };
        let axis = Vec3::new(0.0, 1.0, 0.0);
        let joints = vec![JointSpec { kind, axis, ..JointSpec::default() }];
        let position = Vec3::new(0.0, 0.0, height);
        builder.add_body(parent, BodySpec { mass, joints, position, ..BodySpec::default() })
    };
    let base = body(BodyHandle::WORLD, JointKind::Free, 0.0, 1.0);
    let arm = body(base, JointKind::Hinge, 0.3, 0.4);
    let hand = body(arm, JointKind::Ball, 0.3, 0.2);
    let part = body(BodyHandle::WORLD, JointKind::Free, -0.1995, 0.3);
    for body in [base, part] {
        let solid = Solid::Sphere { radius: 0.1 };
        builder.add_shape(ShapeSpec { body, solid, ..ShapeSpec::default() });
    }
    let joint = |body| TargetSpec::Joint { body, joint: 0, in_parent: false };
    let site = |body| MountSpec { body, position: Vec3::ZERO, attitude: Quat::IDENTITY };
    let range = |upper: f64| Some(Range { lower: -upper, upper });
    let hinge = JointPlace { body: arm, joint: 0 };
    let tendon = builder.add_tendon(TendonSpec {
        path: TendonPathSpec::Fixed(vec![(hinge, 0.5)]),
        actuator_force_range: range(0.3),
        ..TendonSpec::default()
    });
    let inputs = Inputs { position: true, velocity: true, force: true, voltage: false };
    let pid = Law::Pid(Pid {
        inputs,
        integral_gain: 2.0,
        integral_limit: 0.1,
        slew_rate: 3.0,
        velocity_range: range(5.0),
        input_force_range: range(1.0),
    });
    let motor = Law::DcMotor(DcMotor {
        inputs: Inputs { voltage: true, ..inputs },
        resistance: 0.5,
        constant: 0.2,
        controller: [1.0, 2.0, 0.1],
        slew_rate: 20.0,
        integral_limit: 0.5,
        voltage_limit: 12.0,
        electrical_time: 0.01,
        current_rate: 1e4,
        heat: Heat {
            resistance: 2.0,
            capacity: 60.0,
            coefficient: 0.004,
            reference: 25.0,
            ambient: 20.0,
        },
        cogging: [0.02, 12.0, 0.3],
        friction: Bristles {
            stiffness: 100.0,
            damping: 0.1,
            sliding: 0.01,
            static_friction: 0.02,
            speed: 0.1,
        },
    });
    let servo = |is_integrated: bool| {
        Law::Orientation(Orientation { takes_quaternion: !is_integrated, is_integrated })
    };
    let against = TargetSpec::Site { site: site(hand), reference: Some(site(base)) };
    let stiff = ([1.0, 0.0, 0.0], [0.0, -1.0, -0.1]);
    for (target, law, (gain, bias)) in [
        (joint(arm), pid, ([0.0; 3], [0.0, -2.0, -0.2])),
        (TargetSpec::Tendon(tendon), pid, ([0.0; 3], [0.0, -2.0, -0.2])),
        (TargetSpec::Tendon(tendon), motor, ([0.0; 3], [0.0; 3])),
        (joint(hand), servo(false), stiff),
        (against, servo(true), stiff),
        (TargetSpec::Body(base), Law::Affine, ([5.0, 0.0, 0.0], [0.0; 3])),
    ] {
        builder.add_actuator(ActuatorSpec { target, law, gain, bias, ..ActuatorSpec::default() });
    }
    Arc::new(builder.build().unwrap())
}

/// A state of this model in motion, with all control values. A larger `shift` makes another one.
pub fn moving<T: Real>(model: &Model<T>, shift: f64) -> State<T> {
    let mut state = State::new(model);
    let controls = [
        0.5, 0.2, 0.1, 0.3, 0.1, 0.0, 0.6, 0.1, 0.05, 2.0, 0.9, 0.1, 0.3, -0.2, 0.3, -0.2, 0.5, 1.0,
    ];
    state.controls = controls.map(|number| T::from_f64(number + 0.05 * shift)).to_vec();
    // The hinge and the ball joint.
    for (at, speed) in [(6, 0.5), (7, 0.3), (8, -0.4), (9, 0.2)] {
        state.velocities[at] = T::from_f64(speed * (1.0 + shift));
    }
    state
}
