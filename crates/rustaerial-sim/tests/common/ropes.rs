//! A model with every kind of tendon.

use std::sync::Arc;

use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::{
    ActuatorSpec, BodyHandle, BodySpec, Drum, EqualityKindSpec, EqualitySpec, FrictionLoss,
    Integrator, JointKind, JointPlace, JointSpec, Limit, MassProperties, Model, ModelBuilder,
    MountSpec, Range, SensorErrors, SensorKind, SensorSpec, SensorTargetSpec, SensorTiming,
    Softness, State, TargetSpec, TendonPathSpec, TendonPointSpec, TendonSpec,
};

/// A free body with an arm, and a free load that hangs on it. Nothing else acts, so the
/// momentum of all stays.
pub fn ropes<T: Real>(integrator: Integrator) -> Arc<Model<T>> {
    Arc::new(ropes_builder(integrator).build().unwrap())
}

/// The same, to change it.
#[allow(clippy::too_many_lines, reason = "it is only a list")]
pub fn ropes_builder(integrator: Integrator) -> ModelBuilder {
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
    let upper = body(base, JointKind::Hinge, -0.3, 0.4);
    let lower = body(upper, JointKind::Hinge, -0.3, 0.3);
    let hand = body(lower, JointKind::Ball, -0.3, 0.2);
    let load = body(BodyHandle::WORLD, JointKind::Free, -1.3, 0.3);

    let place = |body, x, z| {
        let position = Vec3::new(x, 0.01, z);
        // The axes of cylinders are then along y.
        let attitude = Quat::from_rotation_vector(Vec3::new(std::f64::consts::FRAC_PI_2, 0., 0.));
        MountSpec { body, position, attitude }
    };
    let site = |body, x, z| TendonPointSpec::Site(place(body, x, z));
    let around = |body, drum, radius, side| TendonPointSpec::Around {
        place: place(body, 0.0, 0.0),
        radius,
        drum,
        side: Some(place(body, side, 0.0)),
    };
    let hinge = |body| JointPlace { body, joint: 0 };
    let range = |lower, upper| Range { lower, upper };
    let pulley = TendonPointSpec::Pulley { divisor: 2.0 };
    let friction = |force| FrictionLoss { force, ..FrictionLoss::default() };
    let all = [
        // Hangs the load below the hand. It is tight from time to time.
        TendonSpec {
            path: TendonPathSpec::Spatial(vec![site(hand, 0.02, 0.0), site(load, 0.0, 0.05)]),
            limit: Some(Limit::new(range(0.0, 0.4))),
            ..TendonSpec::default()
        },
        // Around both elbows, one after the other, and then by a pulley to the load.
        TendonSpec {
            path: TendonPathSpec::Spatial(vec![
                site(base, 0.1, 0.0),
                around(upper, Drum::Cylinder, 0.03, 0.1),
                around(lower, Drum::Cylinder, 0.04, -0.1),
                site(lower, 0.05, -0.2),
                pulley,
                site(hand, 0.0, -0.05),
                site(load, 0.05, 0.0),
            ]),
            stiffness: 5.0,
            damping: 0.1,
            rest: Some(range(0.0, 0.7)),
            friction_loss: friction(0.05),
            ..TendonSpec::default()
        },
        TendonSpec {
            path: TendonPathSpec::Spatial(vec![
                site(lower, 0.04, 0.0),
                around(hand, Drum::Sphere, 0.03, 0.1),
                site(hand, 0.02, -0.1),
            ]),
            stiffness: 3.0,
            ..TendonSpec::default()
        },
        // These two also have inertia, along one chain and across branches.
        TendonSpec {
            path: TendonPathSpec::Spatial(vec![site(base, 0.1, 0.1), site(hand, 0.0, 0.1)]),
            armature: 0.1,
            damping: 0.2,
            ..TendonSpec::default()
        },
        TendonSpec {
            path: TendonPathSpec::Spatial(vec![site(upper, 0.1, 0.0), site(load, 0.1, 0.1)]),
            armature: 0.05,
            ..TendonSpec::default()
        },
        TendonSpec {
            path: TendonPathSpec::Fixed(vec![(hinge(upper), 1.0), (hinge(lower), -0.5)]),
            limit: Some(Limit::new(range(-0.2, 0.2))),
            friction_loss: friction(0.01),
            ..TendonSpec::default()
        },
    ];
    let count = all.len();
    for tendon in all {
        builder.add_tendon(tendon);
    }
    builder.add_equality(EqualitySpec {
        name: String::new(),
        kind: EqualityKindSpec::Tendons {
            follower: 2,
            leader: Some(5),
            polynomial: [0.0, 0.05, 0.02, 0.0, 0.0],
        },
        softness: Softness::default(),
        is_active: true,
    });
    for tendon in 0..count {
        builder.add_actuator(ActuatorSpec {
            target: TargetSpec::Tendon(tendon),
            ..ActuatorSpec::default()
        });
        for kind in [
            SensorKind::TendonLength,
            SensorKind::TendonVelocity,
            SensorKind::TendonActuatorForce,
            SensorKind::TendonLimitPosition,
            SensorKind::TendonLimitVelocity,
            SensorKind::TendonLimitForce,
        ] {
            let needs_limit = !matches!(
                kind,
                SensorKind::TendonLength
                    | SensorKind::TendonVelocity
                    | SensorKind::TendonActuatorForce
            );
            if needs_limit && builder.tendons()[tendon].limit.is_none() {
                continue;
            }
            builder.add_sensor(SensorSpec {
                name: String::new(),
                kind,
                target: SensorTargetSpec::Tendon(tendon),
                errors: SensorErrors::default(),
                timing: SensorTiming::default(),
            });
        }
    }
    let target = SensorTargetSpec::Site { site: place(hand, 0.0, 0.0), reference: None };
    builder.add_sensor(SensorSpec {
        name: String::new(),
        kind: SensorKind::Force,
        target,
        errors: SensorErrors::default(),
        timing: SensorTiming::default(),
    });
    builder
}

/// A start in which everything moves, a little different for each `shift`.
pub fn swinging<T: Real>(model: &Model<T>, shift: f64) -> State<T> {
    let mut state = State::new(model);
    for (number, speed) in (0_u32..).zip(&mut state.velocities) {
        *speed = T::from_f64(0.5 * (f64::from(number) + shift).sin());
    }
    for (number, control) in (0_u32..).zip(&mut state.controls) {
        *control = T::from_f64(0.1 * (2.0 * f64::from(number) + shift).cos());
    }
    state
}
