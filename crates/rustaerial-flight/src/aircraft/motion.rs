//! How bodies accelerate that hang on others.

use rustaerial_math::{Frame, Quat, Real, SpatialMotion, Vec3};
use rustaerial_model::{Joint, JointKind, StageInput};

/// How fast the velocity of a body changes, as its own axes show it at its origin.
/// `accelerations` has one number for each velocity of the model.
///
/// Every joint between the body and the world adds its own part, which rigid bodies hand on
/// unchanged, apart from the axes: R. Featherstone, *Rigid Body Dynamics Algorithms*,
/// Springer, 2008, section 5.3.
pub(super) fn rates<T: Real>(
    input: &StageInput<'_, T>,
    body: usize,
    accelerations: &[T],
) -> SpatialMotion<T> {
    let pose = input.bodies[body].pose;
    let mut total = SpatialMotion::ZERO;
    let mut number = body;
    while number != 0 {
        let own = of_joints(input, number, accelerations);
        let around = &input.bodies[number].pose;
        let seen = Frame {
            position: around.point_to_child(pose.position),
            rotation: around.rotation.transpose() * pose.rotation,
        };
        total += seen.motion_to_child(own);
        number = input.model.bodies()[number].parent;
    }
    total
}

/// The part of the joints of one body, in its axes.
fn of_joints<T: Real>(
    input: &StageInput<'_, T>,
    number: usize,
    accelerations: &[T],
) -> SpatialMotion<T> {
    let body = &input.model.bodies()[number];
    let pose = &input.bodies[number].pose;
    let mut total = SpatialMotion::ZERO;
    // From the last joint to the first, with the velocity of the body after each of them, in
    // the axes that it has there.
    let mut velocity = input.bodies[number].velocity;
    let mut after = Frame::IDENTITY;
    for joint in input.model.joints()[body.joints.clone()].iter().rev() {
        let motion = along(joint, &input.state.velocities, pose);
        let mut change = along(joint, accelerations, pose);
        if joint.kind == JointKind::Free {
            // The velocity of its origin is along axes that do not turn.
            change.linear -= velocity.angular.cross(motion.linear);
        } else {
            change += velocity.cross(motion);
        }
        total += after.motion_to_child(change);
        let place = place(joint, &input.state.positions, input.model.reference_positions());
        velocity = place.motion_to_parent(velocity - motion);
        after = place * after;
    }
    total
}

/// The motion of a joint with these numbers, in the axes of the body after it.
fn along<T: Real>(joint: &Joint<T>, numbers: &[T], pose: &Frame<T>) -> SpatialMotion<T> {
    let numbers = numbers.get(joint.velocity..).unwrap_or(&[]);
    let at = |number: usize| numbers.get(number).copied().unwrap_or_default();
    match joint.kind {
        JointKind::Hinge | JointKind::Slide => joint.subspace() * at(0),
        JointKind::Ball => {
            let angular = Vec3::new(at(0), at(1), at(2));
            SpatialMotion::new(angular, joint.anchor.cross(angular))
        }
        JointKind::Free => SpatialMotion::new(
            Vec3::new(at(3), at(4), at(5)),
            pose.rotation.transpose_mul(Vec3::new(at(0), at(1), at(2))),
        ),
    }
}

/// The pose of a body after a joint in the one before it.
fn place<T: Real>(joint: &Joint<T>, positions: &[T], reference: &[T]) -> Frame<T> {
    let at = joint.position;
    let turn = match joint.kind {
        JointKind::Slide => {
            let position = joint.axis * (positions[at] - reference[at]);
            return Frame { position, ..Frame::IDENTITY };
        }
        JointKind::Hinge => Quat::from_axis_angle(joint.axis, positions[at] - reference[at]),
        JointKind::Ball => {
            let [w, x, y, z] = std::array::from_fn(|number| positions[at + number]);
            Quat::new(w, x, y, z).normalized()
        }
        // It is the only joint of its body.
        JointKind::Free => return Frame::IDENTITY,
    };
    let turn = Frame::new(turn, Vec3::ZERO);
    Frame { position: joint.anchor - turn.rotation * joint.anchor, ..turn }
}
