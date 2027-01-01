//! The articulated-body algorithm (RBDA chapter 7).
//!
//! It is written here for the part of the acceleration that the joints cause.
//! The rest, from gravity and the velocities, is known beforehand and goes into
//! the forces. Inertia that implicit damping adds then acts on the right part by
//! itself: `(M + h D) a = f` needs it on the joint accelerations only.

use rustaerial_math::{
    Frame, Mat3, Real, SpatialForce, SpatialInertia, SpatialMatrix, SpatialMotion, Vec3,
};
use rustaerial_model::{Body, BodyMotion, Joint, JointKind, Model, State};

use crate::Workspace;
use crate::actuation::Drive;
use crate::forward::Implicit;
use crate::free;
use crate::tendon::Term;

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

/// The first velocity of a body with a free joint.
fn free_velocity<T: Real>(model: &Model<T>, body: &Body<T>) -> Option<usize> {
    match model.joints()[body.joints.clone()] {
        [Joint { kind: JointKind::Free, velocity, .. }] => Some(velocity),
        _ => None,
    }
}

/// Adds to `efforts` what forces on bodies do along each velocity. `pushes` are
/// these forces in body axes; afterwards they are what each body passes on.
pub(crate) fn project<T: Real>(
    model: &Model<T>,
    bodies: &[BodyMotion<T>],
    links: &[Link<T>],
    axes: &[Axis<T>],
    pushes: &mut [SpatialForce<T>],
    efforts: &mut [T],
) {
    for (number, body) in model.bodies().iter().enumerate().skip(1).rev() {
        let push = pushes[number];
        if let Some(velocity) = free_velocity(model, body) {
            let along = free_efforts(push, bodies[number].pose.rotation);
            for (effort, along) in efforts[velocity..].iter_mut().zip(along) {
                *effort += along;
            }
            continue;
        }
        for velocity in body.velocities.clone() {
            efforts[velocity] += axes[velocity].motion.dot(push);
        }
        pushes[body.parent] += links[number].frame.force_to_parent(push);
    }
}

/// A force on a free body along the velocities of its joint.
pub(crate) fn free_efforts<T: Real>(push: SpatialForce<T>, rotation: Mat3<T>) -> [T; 6] {
    let (linear, angular) = (rotation * push.linear, push.angular);
    [linear.x, linear.y, linear.z, angular.x, angular.y, angular.z]
}

/// The opposite of [`free_efforts`].
pub(crate) fn free_push<T: Real>([a, b, c, d, e, f]: [T; 6], rotation: Mat3<T>) -> SpatialForce<T> {
    SpatialForce::new(Vec3::new(d, e, f), rotation.transpose_mul(Vec3::new(a, b, c)))
}

/// The acceleration of a free body with what hangs on it, under a force.
fn free_response<T: Real>(
    link: &Link<T>,
    added: &[T],
    velocity: usize,
    (rotation, rate): (Mat3<T>, Vec3<T>),
    push: SpatialForce<T>,
    time: T,
) -> SpatialMotion<T> {
    let mut extra = free::added(added, velocity, rotation);
    let mut turn = Vec3::ZERO;
    if time > T::ZERO {
        // The same matrix as in `solve`.
        let symmetric = link.added.symmetric_part().into();
        extra += if link.has_moving_parts { symmetric } else { link.added };
        if !link.has_moving_parts {
            turn = rate * time;
        }
    }
    free::implicit_motion(&link.inertia, &extra, turn, push)
}

/// Memory for [`Response::solve`].
#[derive(Clone, Debug)]
pub(crate) struct Response<T> {
    /// The force on each body, and its acceleration.
    pushes: Vec<SpatialForce<T>>,
    motions: Vec<SpatialMotion<T>>,
}

impl<T: Real> Response<T> {
    pub fn new(bodies: usize) -> Self {
        Self {
            pushes: vec![SpatialForce::ZERO; bodies],
            motions: vec![SpatialMotion::ZERO; bodies],
        }
    }

    /// The accelerations that forces along the velocities cause, with the inertia
    /// that [`solve`] left. `time` is that over which [`solve`] made the damping of force stages
    /// and gyroscopic forces implicit.
    #[allow(clippy::too_many_arguments, reason = "these are the parts of a workspace")]
    pub fn solve(
        &mut self,
        model: &Model<T>,
        bodies: &[BodyMotion<T>],
        links: &[Link<T>],
        axes: &[Axis<T>],
        added: &[T],
        time: T,
        efforts: &[T],
        accelerations: &mut [T],
    ) {
        let Self { pushes, motions } = self;
        pushes.fill(SpatialForce::ZERO);
        for (number, body) in model.bodies().iter().enumerate().skip(1).rev() {
            let mut push = pushes[number];
            if let Some(velocity) = free_velocity(model, body) {
                let BodyMotion { pose, velocity: own } = &bodies[number];
                let efforts = std::array::from_fn(|i| efforts[velocity + i]);
                push += free_push(efforts, pose.rotation);
                let moving = (pose.rotation, own.angular);
                motions[number] =
                    free_response(&links[number], added, velocity, moving, push, time);
                continue;
            }
            for velocity in body.velocities.clone().rev() {
                let axis = &axes[velocity];
                let effort = efforts[velocity] + axis.motion.dot(push);
                push -= axis.force * (effort * axis.inverse);
                accelerations[velocity] = effort;
            }
            pushes[body.parent] += links[number].frame.force_to_parent(push);
        }
        for (number, body) in model.bodies().iter().enumerate().skip(1) {
            if let Some(velocity) = free_velocity(model, body) {
                let rotation = bodies[number].pose.rotation;
                free::write(motions[number], rotation, &mut accelerations[velocity..]);
                continue;
            }
            let mut motion = links[number].frame.motion_to_child(motions[body.parent]);
            for velocity in body.velocities.clone() {
                let axis = &axes[velocity];
                let effort = accelerations[velocity];
                let acceleration = (effort - motion.dot(axis.force)) * axis.inverse;
                motion += axis.motion * acceleration;
                accelerations[velocity] = acceleration;
            }
            motions[number] = motion;
        }
    }
}

/// How much a unit force accelerates its own point of attack: `p^T M^-1 p` for
/// the moments `p` of a drive.
///
/// The workspace must hold the result of [`solve`] without implicit damping.
/// Each joint on the way to the world adds what the force that arrives there
/// does alone. So this looks only at these.
pub(crate) fn mobility<T: Real>(model: &Model<T>, workspace: &Workspace<T>, drive: &Drive<T>) -> T {
    let Workspace { bodies, links, axes, added, .. } = workspace;
    let velocities = drive.first..drive.first + drive.velocities;
    let own = |velocity: usize| {
        if velocities.contains(&velocity) {
            drive.on_joint[velocity - drive.first]
        } else {
            T::ZERO
        }
    };
    let mut pushes = drive.on_bodies;
    if !velocities.is_empty() {
        // Such a force acts on no body besides.
        pushes[0] = (drive.body, SpatialForce::ZERO);
    }
    let mut sum = T::ZERO;
    // The body with the largest number comes first: nothing can still arrive there.
    while let Some(number) = pushes.iter().map(|(body, _)| *body).max().filter(|body| *body != 0) {
        let mut push = SpatialForce::ZERO;
        for (body, part) in pushes.iter_mut().filter(|(body, _)| *body == number) {
            push += *part;
            (*body, *part) = (0, SpatialForce::ZERO);
        }
        let body = &model.bodies()[number];
        if let Some(velocity) = free_velocity(model, body) {
            let still = (bodies[number].pose.rotation, Vec3::ZERO);
            let motion = free_response(&links[number], added, velocity, still, push, T::ZERO);
            sum += motion.dot(push);
            continue;
        }
        for velocity in body.velocities.clone().rev() {
            let axis = &axes[velocity];
            let effort = own(velocity) + axis.motion.dot(push);
            push -= axis.force * (effort * axis.inverse);
            sum += effort * effort * axis.inverse;
        }
        // One place is free now, because this body had at least one.
        if let Some(place) = pushes.iter_mut().find(|(body, _)| *body == 0) {
            *place = (body.parent, links[number].frame.force_to_parent(push));
        }
    }
    sum
}

/// How fast the point of attack of a drive moves along it for these velocities of the joints.
pub(crate) fn speed_along<T: Real>(
    model: &Model<T>,
    workspace: &Workspace<T>,
    drive: &Drive<T>,
    velocities: &[T],
) -> T {
    let Workspace { bodies, links, axes, .. } = workspace;
    let on_joint = velocities[drive.first..][..drive.velocities].iter().zip(drive.on_joint);
    let mut sum = on_joint.fold(T::ZERO, |sum, (&velocity, along)| sum + velocity * along);
    for (mut number, mut push) in drive.on_bodies {
        while number != 0 {
            let body = &model.bodies()[number];
            if let Some(velocity) = free_velocity(model, body) {
                let efforts = free_efforts(push, bodies[number].pose.rotation);
                let own = efforts.into_iter().zip(&velocities[velocity..]);
                sum = own.fold(sum, |sum, (effort, &velocity)| sum + effort * velocity);
                break;
            }
            for velocity in body.velocities.clone() {
                sum += axes[velocity].motion.dot(push) * velocities[velocity];
            }
            push = links[number].frame.force_to_parent(push);
            number = body.parent;
        }
    }
    sum
}

/// The same as [`mobility`] for a force along many velocities. It takes memory for all bodies, so it is only
/// for the time when a model is loaded.
pub(crate) fn mobility_along<T: Real>(
    model: &Model<T>,
    workspace: &Workspace<T>,
    terms: &[Term<T>],
) -> T {
    let Workspace { bodies, links, axes, added, .. } = workspace;
    let mut own = vec![T::ZERO; model.velocity_count()];
    for term in terms {
        own[term.velocity] = term.along;
    }
    let mut pushes = vec![SpatialForce::ZERO; model.bodies().len()];
    let mut sum = T::ZERO;
    for (number, body) in model.bodies().iter().enumerate().skip(1).rev() {
        let mut push = pushes[number];
        if let Some(velocity) = free_velocity(model, body) {
            let rotation = bodies[number].pose.rotation;
            push += free_push(std::array::from_fn(|at| own[velocity + at]), rotation);
            let still = (rotation, Vec3::ZERO);
            let motion = free_response(&links[number], added, velocity, still, push, T::ZERO);
            sum += motion.dot(push);
            continue;
        }
        for velocity in body.velocities.clone().rev() {
            let axis = &axes[velocity];
            let effort = own[velocity] + axis.motion.dot(push);
            push -= axis.force * (effort * axis.inverse);
            sum += effort * effort * axis.inverse;
        }
        pushes[body.parent] += links[number].frame.force_to_parent(push);
    }
    sum
}
