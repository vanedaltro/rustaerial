//! Where the bodies are and how they move, from the positions and velocities of
//! the joints.

use rustaerial_math::{Frame, Mat3, Quat, Real, SpatialMotion, Vec3};
use rustaerial_model::{BodyMotion, Joint, JointKind, Model, State};

use crate::Workspace;
use crate::tree::Axis;

/// The three numbers from `at`.
#[inline]
pub(crate) fn vector<T: Real>(values: &[T], at: usize) -> Vec3<T> {
    Vec3::new(values[at], values[at + 1], values[at + 2])
}

/// The attitude in the four numbers from `at`. It is normalised, because users
/// may write any length.
#[inline]
pub(crate) fn attitude<T: Real>(values: &[T], at: usize) -> Quat<T> {
    Quat::new(values[at], values[at + 1], values[at + 2], values[at + 3]).normalized()
}

/// The motion of a free body, from its 7 positions and 6 velocities.
#[inline]
pub(crate) fn free_body<T: Real>(positions: &[T], velocities: &[T]) -> BodyMotion<T> {
    let pose = Frame::new(attitude(positions, 3), vector(positions, 0));
    BodyMotion { pose, velocity: free_motion(pose.rotation, velocities) }
}

/// The motion of a free body in its own axes, from its 6 velocities.
#[inline]
pub(crate) fn free_motion<T: Real>(rotation: Mat3<T>, velocities: &[T]) -> SpatialMotion<T> {
    // The linear velocity is in world axes, the angular one in body axes.
    let linear = rotation.transpose_mul(vector(velocities, 0));
    SpatialMotion::new(vector(velocities, 3), linear)
}

/// Fills in the motion of every body, and for each link its frame, its axes and
/// the acceleration it has when no joint accelerates.
pub(crate) fn tree<T: Real>(model: &Model<T>, state: &State<T>, workspace: &mut Workspace<T>) {
    let Workspace { bodies, links, axes, .. } = workspace;
    // Gravity is the same as a world that accelerates the other way (RBDA
    // section 5.3).
    links[0].rest = SpatialMotion::new(Vec3::ZERO, -model.options().gravity);
    for (number, body) in model.bodies().iter().enumerate().skip(1) {
        let parent = bodies[body.parent];
        let mut link = Moving {
            frame: Frame::IDENTITY,
            velocity: parent.velocity,
            rest: links[body.parent].rest,
        };
        let joints = &model.joints()[body.joints.clone()];
        let axes = &mut axes[body.velocities.clone()];
        let offset = Frame::new(body.attitude, body.position);
        if let [Joint { kind: JointKind::Free, position, velocity, .. }] = joints {
            let motion = free_body(&state.positions[*position..], &state.velocities[*velocity..]);
            link.enter(&motion.pose, &mut []);
            link.velocity = motion.velocity;
            // Only the angular velocity is along axes that turn.
            let turning = SpatialMotion::new(motion.velocity.angular, Vec3::ZERO);
            link.rest += motion.velocity.cross(turning);
        } else if joints.is_empty() {
            link.enter(&offset, &mut []);
        } else {
            for (index, joint) in joints.iter().enumerate() {
                // The axes of the joints before this one move with it.
                let start = joint.velocity - body.velocities.start;
                let (before, own) = axes.split_at_mut(start);
                let own = &mut own[..joint.kind.velocities()];
                let place = joint_frame(joint, &state.positions, model.reference_positions());
                link.enter(&if index == 0 { offset * place } else { place }, before);
                set_axes(joint, own);
                let mut motion = SpatialMotion::ZERO;
                for (axis, velocity) in own.iter().zip(&state.velocities[joint.velocity..]) {
                    motion += axis.motion * *velocity;
                }
                link.velocity += motion;
                link.rest += link.velocity.cross(motion);
            }
        }
        bodies[number] = BodyMotion { pose: parent.pose * link.frame, velocity: link.velocity };
        links[number].frame = link.frame;
        links[number].rest = link.rest;
    }
}

/// A frame that goes from the parent through the joints of a body.
struct Moving<T> {
    /// Its pose in the parent.
    frame: Frame<T>,
    velocity: SpatialMotion<T>,
    /// The acceleration if no joint accelerates: that of gravity, and that of
    /// the velocities.
    rest: SpatialMotion<T>,
}

impl<T: Real> Moving<T> {
    /// Goes on to the frame with this pose in the current one.
    #[inline]
    fn enter(&mut self, next: &Frame<T>, axes: &mut [Axis<T>]) {
        self.frame = self.frame * *next;
        self.velocity = next.motion_to_child(self.velocity);
        self.rest = next.motion_to_child(self.rest);
        for axis in axes {
            axis.motion = next.motion_to_child(axis.motion);
        }
    }
}

/// The pose of a body after a ball, hinge or slide joint, in the body before it.
#[inline]
fn joint_frame<T: Real>(joint: &Joint<T>, positions: &[T], reference: &[T]) -> Frame<T> {
    let at = joint.position;
    let turn = match joint.kind {
        JointKind::Slide => {
            let position = joint.axis * (positions[at] - reference[at]);
            return Frame { position, ..Frame::IDENTITY };
        }
        JointKind::Free | JointKind::Ball => attitude(positions, at),
        JointKind::Hinge => Quat::from_axis_angle(joint.axis, positions[at] - reference[at]),
    };
    let turn = Frame::new(turn, Vec3::ZERO);
    // The anchor stays where it is.
    Frame { position: joint.anchor - turn.rotation * joint.anchor, ..turn }
}

/// The unit motions of a ball, hinge or slide joint in the frame after it.
#[inline]
fn set_axes<T: Real>(joint: &Joint<T>, axes: &mut [Axis<T>]) {
    if let [axis] = axes {
        axis.motion = joint.subspace();
        return;
    }
    let (one, zero) = (T::ONE, T::ZERO);
    let units =
        [Vec3::new(one, zero, zero), Vec3::new(zero, one, zero), Vec3::new(zero, zero, one)];
    for (axis, unit) in axes.iter_mut().zip(units) {
        axis.motion = SpatialMotion::new(unit, joint.anchor.cross(unit));
    }
}
