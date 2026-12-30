//! Bodies with a free joint: the shorter path for a model that is one free body,
//! and the solution at the root of a tree.
//!
//! The first three velocities of a free joint are those of the body origin in
//! world axes, the others turn the body about its own axes. Here both are in body
//! axes.

use rustaerial_math::{
    Mat3, Real, SpatialForce, SpatialInertia, SpatialMatrix, SpatialMotion, SymMat3, Vec3,
};
use rustaerial_model::{JointLoad, Model, State};

use crate::Workspace;
use crate::forward::Implicit;
use crate::kinematics::vector;

/// The accelerations of a model that is one free body.
#[inline]
pub(crate) fn solve<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    implicit: Implicit<T>,
) {
    let Workspace { bodies, forces, added, accelerations, .. } = workspace;
    let (body, load, mass) = (bodies[1], &forces.bodies()[1], &state.masses[1]);
    let rotation = body.pose.rotation;
    let rate = body.velocity.angular;
    let applied = load.force + effort(forces.joints(), 0, rotation);
    let is_plain = added.iter().all(|value| *value == T::ZERO) && !forces.wants_damping();
    let motion = if is_plain {
        // Newton's law at the centre of mass, Euler's equations about the
        // principal axes.
        let axes = mass.attitude.to_matrix();
        let torque = applied.angular - mass.center.cross(applied.linear);
        let turning = axes.transpose_mul(rate);
        let gyroscopic = turning.cross(mass.principal.component_mul(turning));
        let left = axes.transpose_mul(torque) - gyroscopic;
        let Vec3 { x, y, z } = mass.principal;
        let angular = axes * Vec3::new(left.x / x, left.y / y, left.z / z);
        let center = angular.cross(mass.center) + rate.cross(rate.cross(mass.center));
        SpatialMotion::new(angular, applied.linear * (T::ONE / mass.mass) - center)
    } else {
        // Gravity is added at the end: it moves everything alike, but damping
        // slows down its effect, so here it has to be among the forces.
        let inertia = mass.rigid_inertia();
        let gravity =
            SpatialMotion::new(Vec3::ZERO, rotation.transpose_mul(model.options().gravity));
        let turning = SpatialMotion::new(rate, Vec3::ZERO);
        let force = applied + inertia * gravity - turning.cross_force(inertia * turning);
        let mut extra = self::added(added, 0, rotation);
        if forces.wants_damping() {
            extra += load.damping * implicit.stages;
        }
        let turn = rate * implicit.stages;
        implicit_motion(&inertia.into(), &extra, turn, force)
    };
    write(motion, rotation, accelerations);
    if is_plain {
        let gravity = model.options().gravity.to_array();
        for (acceleration, gravity) in accelerations.iter_mut().zip(gravity) {
            *acceleration += gravity;
        }
    }
}

/// The forces along the velocities of a free joint, in body axes.
#[inline]
pub(crate) fn effort<T: Real>(
    joints: &[JointLoad<T>],
    velocity: usize,
    rotation: Mat3<T>,
) -> SpatialForce<T> {
    let force = |at: usize| joints[velocity + at].force;
    SpatialForce::new(
        Vec3::new(force(3), force(4), force(5)),
        rotation.transpose_mul(Vec3::new(force(0), force(1), force(2))),
    )
}

/// The inertia added to the velocities of a free joint, in body axes.
#[inline]
pub(crate) fn added<T: Real>(added: &[T], velocity: usize, rotation: Mat3<T>) -> SpatialMatrix<T> {
    SpatialInertia {
        angular: SymMat3::diagonal(vector(added, velocity + 3)),
        linear: SymMat3::diagonal(vector(added, velocity)).rotated(rotation.transpose()),
        ..SpatialInertia::ZERO
    }
    .into()
}

/// Writes the acceleration of a free joint, given in body axes.
#[inline]
pub(crate) fn write<T: Real>(motion: SpatialMotion<T>, rotation: Mat3<T>, to: &mut [T]) {
    let linear = (rotation * motion.linear).to_array();
    let values = linear.into_iter().chain(motion.angular.to_array());
    for (to, value) in to.iter_mut().zip(values) {
        *to = value;
    }
}

/// The acceleration of a free body under `force`, with the inertia `extra` that
/// implicit damping adds.
///
/// `turn` is the angular velocity times the step if gyroscopic forces are
/// implicit, otherwise zero. `inertia` must then be that of a rigid body.
///
/// With mass `m`, centre `c`, inertia `J` about the origin and angular velocity
/// `w`, a free body needs the force `m w x (w x c)` and the torque `w x J w` just
/// to keep its velocities. Their derivatives by `w`, times the step, join the
/// inertia. That matrix is not symmetric.
#[inline]
pub(crate) fn implicit_motion<T: Real>(
    inertia: &SpatialInertia<T>,
    extra: &SpatialMatrix<T>,
    turn: Vec3<T>,
    force: SpatialForce<T>,
) -> SpatialMotion<T> {
    let SpatialMatrix {
        angular_to_torque: mut angular,
        linear_to_torque,
        mut angular_to_force,
        linear_to_force,
    } = SpatialMatrix::from(*inertia) + *extra;
    if turn != Vec3::ZERO {
        // For a rigid body the coupling is the matrix of `m c x`.
        let Mat3 { x, y, z } = inertia.coupling;
        let moment = Vec3::new(z.y, x.z, y.x);
        let turning = Mat3::skew(turn);
        angular += turning * inertia.angular.to_mat3() - Mat3::skew(inertia.angular * turn);
        angular_to_force -= turning * inertia.coupling + Mat3::skew(turn.cross(moment));
    }
    // Eliminate the linear part, which leaves three equations.
    let inverse = linear_to_force.inverse();
    let coupling = linear_to_torque * inverse;
    let left = angular - coupling * angular_to_force;
    let angular = left.inverse() * (force.angular - coupling * force.linear);
    let linear = inverse * (force.linear - angular_to_force * angular);
    SpatialMotion { angular, linear }
}
