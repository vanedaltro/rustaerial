//! Properties that hold whatever the solver is. The comparison with MuJoCo is in
//! `tests/format/contact.rs` of the crate `rustaerial-format`.

use rustaerial_math::{Quat, Random, Real, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, Cone, ContactMode, Dimensions, FrictionLoss, Integrator, JointKind,
    JointSpec, Limit, MassProperties, Model, ModelBuilder, Range, ShapeSpec, Solid, Stages, State,
};

use crate::{Workspace, forward, step};

mod optimality;

/// A body on four balls, with an arm that has limits and friction loss.
fn lander(cone: Cone, dimensions: Dimensions) -> ModelBuilder {
    let mut builder = ModelBuilder::new();
    builder.options.constraints.cone = cone;
    builder.add_shape(ShapeSpec { dimensions, ..ShapeSpec::default() });
    let body = |mass: f64, position, joint| BodySpec {
        position,
        mass: MassProperties {
            mass,
            center: Vec3::new(0.01, 0.02, 0.0),
            principal: Vec3::new(0.01, 0.012, 0.018) * mass,
            ..MassProperties::default()
        },
        joints: vec![joint],
        ..BodySpec::default()
    };
    let free = JointSpec { kind: JointKind::Free, ..JointSpec::default() };
    let base = builder.add_body(BodyHandle::WORLD, body(1.5, Vec3::ZERO, free));
    let hinge = JointSpec {
        kind: JointKind::Hinge,
        axis: Vec3::new(0.0, 1.0, 0.0),
        limit: Some(Limit::new(Range { lower: -0.3, upper: 0.2 })),
        friction_loss: FrictionLoss { force: 0.02, ..FrictionLoss::default() },
        damping: 0.01,
        ..JointSpec::default()
    };
    builder.add_body(base, body(0.3, Vec3::new(0.05, 0.0, 0.1), hinge));
    for (x, y) in [(0.2, 0.2), (-0.2, 0.2), (-0.2, -0.2), (0.2, -0.2)] {
        builder.add_shape(ShapeSpec {
            body: base,
            position: Vec3::new(x, y, -0.1),
            solid: Solid::Sphere { radius: 0.05 },
            dimensions,
            ..ShapeSpec::default()
        });
    }
    builder
}

fn random_state<T: Real>(model: &Model<T>, case: u32) -> State<T> {
    let mut random = Random::new(9, case, 0, 0);
    let mut next = |size: f64| T::from_f64((2.0 * random.uniform::<f64>() - 1.0) * size);
    let mut state = State::new(model);
    state.positions[2] = T::from_f64(0.15) + next(0.02);
    let turn = Vec3::new(next(0.1), next(0.1), next(3.0));
    state.positions[3..7].copy_from_slice(&Quat::from_rotation_vector(turn).to_array());
    state.positions[7] = next(0.4);
    for velocity in &mut state.velocities {
        *velocity = next(1.0);
    }
    state
}

/// The equations of motion hold with the forces that the solver gives, and those fit the
/// contacts.
fn the_forces_explain_the_motion<T: Real>(tolerance: f64) {
    let (mut touching, mut sliding) = (0, 0);
    for cone in [Cone::Pyramidal, Cone::Elliptic] {
        for dimensions in [
            Dimensions::Frictionless,
            Dimensions::Sliding,
            Dimensions::Spinning,
            Dimensions::Rolling,
        ] {
            let mut builder = lander(cone, dimensions);
            let model = builder.build::<T>().unwrap();
            let options = &mut builder.options.constraints;
            options.contact = ContactMode::Off;
            (options.limits, options.friction_loss) = (false, false);
            let free = builder.build::<T>().unwrap();
            let (mut with, mut without) = (Workspace::new(&model), Workspace::new(&free));
            for case in 0..50 {
                let state = random_state(&model, case);
                forward(&model, &Stages::new(), &state, &mut with).unwrap();
                let mut pushed = State::new(&free);
                pushed.positions.clone_from(&state.positions);
                pushed.velocities.clone_from(&state.velocities);
                pushed.joint_forces.copy_from_slice(with.constraint_forces());
                forward(&free, &Stages::new(), &pushed, &mut without).unwrap();
                // The solver ends when the error of all together is small, so the largest
                // is the measure.
                let all = without.accelerations().iter();
                let size = all.fold(1.0, |most: f64, own| most.max(own.to_f64().abs()));
                for (a, b) in with.accelerations().iter().zip(without.accelerations()) {
                    assert!((*a - *b).to_f64().abs() < tolerance * size, "{a} {b}");
                }

                // Without friction loss on them, the first three forces are those of the
                // contacts alone.
                let sum = with
                    .contacts()
                    .iter()
                    .fold(Vec3::ZERO, |sum, contact| sum + contact.world_force());
                let own = Vec3::from_array([0, 1, 2].map(|i| with.constraint_forces()[i]));
                let size = 1.0 + own.norm().to_f64();
                assert!((sum - own).norm().to_f64() < tolerance * size, "{sum:?} {own:?}");

                for contact in with.contacts() {
                    let force = contact.force.map(Real::to_f64);
                    let friction = model.contact_parameters()[0].friction.map(Real::to_f64);
                    let used = force[1..].iter().zip(friction).map(|(force, mu)| force / mu);
                    let used = match cone {
                        Cone::Elliptic => used.map(|part| part * part).sum::<f64>().sqrt(),
                        Cone::Pyramidal => used.map(f64::abs).sum(),
                    };
                    assert!(force[0] >= 0.0);
                    assert!(used <= force[0] * (1.0 + tolerance) + tolerance, "{force:?}");
                    for missing in &force[dimensions.count()..] {
                        assert_eq!(*missing, 0.0);
                    }
                    touching += usize::from(force[0] > 0.0);
                    sliding += usize::from(used > 0.999 * force[0] && used > 0.0);
                }
            }
        }
    }
    assert!(touching > 300 && sliding > 50, "{touching} {sliding}");
}

#[test]
fn the_forces_explain_the_motion_in_both_precisions() {
    the_forces_explain_the_motion::<f64>(1e-9);
    the_forces_explain_the_motion::<f32>(5e-4);
}

/// After it has come to rest, the contacts carry the whole weight.
#[test]
fn a_body_at_rest_is_carried_by_its_contacts() {
    for integrator in [Integrator::Euler, Integrator::RungeKutta4, Integrator::ImplicitFast] {
        for cone in [Cone::Pyramidal, Cone::Elliptic] {
            let mut builder = lander(cone, Dimensions::Sliding);
            builder.options.integrator = integrator;
            let model = builder.build::<f64>().unwrap();
            let mut state = State::new(&model);
            state.positions[2] = 0.16;
            let mut workspace = Workspace::new(&model);
            for _ in 0..1000 {
                step(&model, &Stages::new(), &mut state, &mut workspace).unwrap();
            }
            forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
            let force: f64 = workspace.contacts().iter().map(|c| c.world_force().z).sum();
            let weight = 1.8 * 9.81;
            assert!((force / weight - 1.0).abs() < 1e-3, "{integrator:?} {cone:?}: {force}");
            assert!(state.velocities.iter().all(|velocity| velocity.abs() < 1e-3));
        }
    }
}

/// What the solver starts with changes how long it takes, but not what it finds.
#[test]
fn the_start_of_the_solver_does_not_change_the_result() {
    let model = lander(Cone::Elliptic, Dimensions::Rolling).build::<f64>().unwrap();
    let mut workspace = Workspace::new(&model);
    for case in 0..20 {
        let mut state = random_state(&model, case);
        forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
        let expected = workspace.accelerations().to_vec();
        for (warm, accurate) in state.warm_start.iter_mut().zip(&expected) {
            *warm = accurate * 1.1 + 3.0;
        }
        forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
        for (a, b) in workspace.accelerations().iter().zip(&expected) {
            assert!((a - b).abs() < 1e-8 * (1.0 + b.abs()), "{a} {b}");
        }
    }
}

/// "Touch means crash": no contact pushes, but limits and friction loss still act.
#[test]
fn contacts_that_are_only_detected_have_no_force() {
    let mut builder = lander(Cone::Pyramidal, Dimensions::Sliding);
    builder.options.constraints.contact = ContactMode::Detect;
    let model = builder.build::<f64>().unwrap();
    let mut state = State::new(&model);
    state.positions[2] = 0.14;
    state.positions[7] = 0.3;
    let mut workspace = Workspace::new(&model);
    forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
    assert_eq!(workspace.contacts().len(), 4);
    assert!(workspace.contacts().iter().all(|c| c.force == [0.0; 6] && c.is_touching(&model)));
    let forces = workspace.constraint_forces();
    assert!(forces[..6].iter().all(|force| *force == 0.0) && forces[6] < 0.0, "{forces:?}");
}

#[test]
fn results_in_32_bit_are_those_in_64() {
    for cone in [Cone::Pyramidal, Cone::Elliptic] {
        let builder = lander(cone, Dimensions::Rolling);
        let (exact, rounded) = (builder.build::<f64>().unwrap(), builder.build::<f32>().unwrap());
        let (mut a, mut b) = (Workspace::new(&exact), Workspace::new(&rounded));
        for case in 0..50 {
            forward(&exact, &Stages::new(), &random_state(&exact, case), &mut a).unwrap();
            forward(&rounded, &Stages::new(), &random_state(&rounded, case), &mut b).unwrap();
            let size = a.accelerations().iter().fold(1.0, |most: f64, own| most.max(own.abs()));
            for (a, b) in a.accelerations().iter().zip(b.accelerations()) {
                assert!((a - f64::from(*b)).abs() < 1e-4 * size, "{cone:?}, {case}: {a} {b}");
            }
        }
    }
}
