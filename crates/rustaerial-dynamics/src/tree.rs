//! The articulated-body algorithm (RBDA chapter 7).
//!
//! It is written here for the part of the acceleration that the joints cause.
//! The rest, from gravity and the velocities, is known beforehand and goes into
//! the forces. Inertia that implicit damping adds then acts on the right part by
//! itself: `(M + h D) a = f` needs it on the joint accelerations only.

use rustaerial_math::{Frame, Real, SpatialForce, SpatialInertia, SpatialMatrix, SpatialMotion};
use rustaerial_model::{Joint, JointKind, Model, State};

use crate::Workspace;
use crate::forward::Implicit;
use crate::free;

/// What the algorithm keeps for each body, in body axes and about its origin.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Link<T: Real> {
    /// The pose in the parent.
    pub frame: Frame<T>,
    /// The acceleration if no joint accelerates, minus gravity.
    pub rest: SpatialMotion<T>,
    /// The inertia of the body and of everything that hangs on it, as felt at
    /// this body.
    inertia: SpatialInertia<T>,
    /// What the damping of force stages adds to it, from this body and those fixed
    /// to it. Means nothing if the integrator wants no such damping.
    added: SpatialMatrix<T>,
    /// The force that is needed if no joint from the world to here accelerates.
    force: SpatialForce<T>,
    /// The acceleration that the joints cause.
    acceleration: SpatialMotion<T>,
    /// Whether something that hangs on it can move against it.
    has_moving_parts: bool,
}

/// What the algorithm keeps for each velocity of a ball, hinge or slide joint.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Axis<T> {
    /// The motion of the body for a unit velocity.
    pub motion: SpatialMotion<T>,
    /// The force that a unit acceleration needs (`U` in RBDA).
    force: SpatialForce<T>,
    /// One divided by the inertia along the axis (`D` in RBDA).
    inverse: T,
    /// The force along the axis that is left to accelerate it (`u` in RBDA).
    effort: T,
}

/// Computes the accelerations from the motions and forces in the workspace.
pub(crate) fn solve<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    implicit: Implicit<T>,
) {
    let Workspace { bodies, links, axes, forces, added, accelerations, .. } = workspace;
    let loads = forces.bodies();
    let has_damping = forces.wants_damping();
    // The world does not move.
    for (number, link) in links.iter_mut().enumerate().skip(1) {
        let inertia = state.masses[number].rigid_inertia();
        let velocity = bodies[number].velocity;
        let inertial = inertia * link.rest + velocity.cross_force(inertia * velocity);
        link.inertia = inertia.into();
        link.force = inertial - loads[number].force;
        if has_damping {
            link.added = loads[number].damping * implicit.stages;
        }
        link.has_moving_parts = false;
    }

    // From the leaves to the world: remove the joints one by one.
    for (number, body) in model.bodies().iter().enumerate().skip(1).rev() {
        let link = &mut links[number];
        let joints = &model.joints()[body.joints.clone()];
        if let [Joint { kind: JointKind::Free, velocity, .. }] = joints {
            let rotation = bodies[number].pose.rotation;
            let effort = free::effort(forces.joints(), *velocity, rotation) - link.force;
            // As in MuJoCo, only a standalone body has implicit gyroscopic forces
            // and damping that is not symmetric.
            let time = if link.has_moving_parts { T::ZERO } else { implicit.stages };
            let mut extra = free::added(added, *velocity, rotation);
            if has_damping {
                let symmetric = link.added.symmetric_part().into();
                extra += if link.has_moving_parts { symmetric } else { link.added };
            }
            let turn = bodies[number].velocity.angular * time;
            link.acceleration = free::implicit_motion(&link.inertia, &extra, turn, effort);
            continue;
        }
        // Both stay apart up to here, because a standalone free body needs its
        // inertia alone for the gyroscopic forces.
        if has_damping && !joints.is_empty() {
            link.inertia += link.added.symmetric_part();
        }
        for velocity in body.velocities.clone().rev() {
            let axis = &mut axes[velocity];
            axis.force = link.inertia * axis.motion;
            axis.inverse = T::ONE / (axis.motion.dot(axis.force) + added[velocity]);
            axis.effort = forces.joints()[velocity].force - axis.motion.dot(link.force);
            link.inertia -= SpatialInertia::outer(axis.force) * axis.inverse;
            link.force += axis.force * (axis.effort * axis.inverse);
        }
        if body.parent == 0 {
            continue;
        }
        // Parents come first, so they are in the other part.
        let (before, link) = links.split_at_mut(number);
        let (parent, link) = (&mut before[body.parent], &link[0]);
        parent.inertia += link.frame.inertia_to_parent(&link.inertia);
        parent.force += link.frame.force_to_parent(link.force);
        if has_damping && joints.is_empty() {
            parent.added += link.frame.matrix_to_parent(&link.added);
        }
        parent.has_moving_parts |= link.has_moving_parts || !joints.is_empty();
    }

    // Back from the world to the leaves.
    for (number, body) in model.bodies().iter().enumerate().skip(1) {
        if let [Joint { kind: JointKind::Free, velocity, .. }] =
            &model.joints()[body.joints.clone()]
        {
            let rotation = bodies[number].pose.rotation;
            free::write(links[number].acceleration, rotation, &mut accelerations[*velocity..]);
            continue;
        }
        let mut motion = links[number].frame.motion_to_child(links[body.parent].acceleration);
        for velocity in body.velocities.clone() {
            let axis = &axes[velocity];
            let acceleration = (axis.effort - motion.dot(axis.force)) * axis.inverse;
            motion += axis.motion * acceleration;
            accelerations[velocity] = acceleration;
        }
        links[number].acceleration = motion;
    }
}
