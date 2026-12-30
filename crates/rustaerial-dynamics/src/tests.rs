//! The shorter path for a single free body against the general one.

use rustaerial_math::{Mat3, Quat, Random, Real, SpatialForce, SpatialMatrix, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, ForceStage, Forces, JointKind, JointSpec, MassProperties, ModelBuilder,
    StageInput, StageKind, Stages, State,
};

use crate::Workspace;
use crate::forward::{Implicit, Moment, evaluate_on_path, is_free_body};

struct Numbers(Random);

impl Numbers {
    /// From -1 to 1.
    fn next(&mut self) -> f64 {
        2.0 * self.0.uniform::<f64>() - 1.0
    }

    fn vector(&mut self) -> Vec3<f64> {
        Vec3::new(self.next(), self.next(), self.next())
    }

    fn attitude(&mut self) -> Quat<f64> {
        Quat::from_rotation_vector(self.vector() * 3.0)
    }
}

/// Drag and a sideways force at a point away from the centre, with a derivative
/// that couples directions and is not symmetric.
struct Drag(Vec3<f64>);

impl<T: Real> ForceStage<T> for Drag {
    fn apply(&self, input: &StageInput<'_, T>, forces: &mut Forces<T>) {
        let point = self.0.cast();
        let wants_damping = forces.wants_damping();
        let load = &mut forces.bodies_mut()[1];
        // -v + side x v, as a matrix.
        let slope = Mat3::skew(Vec3::new(T::HALF, T::ONE, T::TWO)) - Mat3::IDENTITY;
        load.add_force(slope * input.bodies[1].velocity.at_point(point), point);
        if wants_damping {
            let arm = Mat3::skew(point);
            let back = arm.transpose();
            load.damping += SpatialMatrix {
                angular_to_torque: arm * -slope * back,
                linear_to_torque: arm * -slope,
                angular_to_force: -slope * back,
                linear_to_force: -slope,
            };
        }
    }
}

fn paths_agree<T: Real>() {
    let mut random = Numbers(Random::new(1, 0, 0, 0));
    let mut worst: f64 = 0.0;
    for case in 0..400 {
        // All combinations of armature, joint damping with a spring, implicit
        // treatment and a force stage.
        let some = |bit: usize, value: f64| if case >> bit & 1 == 1 { value.abs() } else { 0.0 };
        let n = |value: f64| T::from_f64(value);
        let implicit = Implicit { joints: n(some(2, 0.01)), stages: n(some(3, 0.01)) };
        let joint = JointSpec {
            kind: JointKind::Free,
            armature: some(0, random.next()),
            damping: some(1, random.next()),
            stiffness: some(1, random.next()),
            ..JointSpec::default()
        };
        let sides = random.vector() + Vec3::splat(1.2);
        let square = sides.component_mul(sides);
        let mass = MassProperties {
            mass: random.next() + 1.5,
            center: random.vector() * 0.3,
            principal: Vec3::new(square.y + square.z, square.x + square.z, square.x + square.y),
            attitude: random.attitude(),
        };
        let mut builder = ModelBuilder::new();
        builder.options.gravity = random.vector() * 10.0;
        builder.add_body(
            BodyHandle::WORLD,
            BodySpec { mass, joints: vec![joint], ..BodySpec::default() },
        );
        let model = builder.build::<T>().unwrap();
        assert!(is_free_body(&model));
        let mut state = State::new(&model);
        let position = random.vector().to_array().into_iter();
        let position = position.chain(random.attitude().to_array());
        state.positions = position.map(n).collect();
        for velocity in 0..6 {
            state.velocities[velocity] = n(5.0 * random.next());
            state.joint_forces[velocity] = n(5.0 * random.next());
        }
        state.body_forces[1] = SpatialForce::new(random.vector().cast(), random.vector().cast());
        let mut stages = Stages::new();
        if case >> 4 & 1 == 1 {
            stages.add(StageKind::Air, Drag(random.vector()));
        }
        let (mut short, mut long) = (Workspace::new(&model), Workspace::new(&model));
        evaluate_on_path(&model, &stages, &state, &mut short, implicit, Moment::Start, true);
        evaluate_on_path(&model, &stages, &state, &mut long, implicit, Moment::Start, false);
        assert_eq!(short.bodies(), long.bodies());
        let pairs = || short.accelerations().iter().zip(long.accelerations());
        let size = pairs().fold(10.0, |most: f64, (a, _)| most.max(a.to_f64().abs()));
        for (a, b) in pairs() {
            let error = (a.to_f64() - b.to_f64()).abs() / size;
            worst = worst.max(error);
            // The moments and masses of these bodies differ by up to a factor of
            // about 100, which multiplies the error of the arithmetic.
            assert!(error < 100.0 * T::EPSILON.to_f64(), "case {case}: {a} and {b}");
        }
    }
    println!("largest relative difference: {worst:.1e}");
}

#[test]
fn the_shorter_path_agrees_with_the_general_one() {
    paths_agree::<f64>();
    paths_agree::<f32>();
}
