//! The force that a body gets from its parent.
//!
//! Follows `mj_rnePostConstraint` in `engine_core_smooth.c` of MuJoCo 4.2.0, see
//! THIRD-PARTY.md: it is what a body and all that hangs on it need for their motion, minus
//! what comes from outside.

use rustaerial_math::{Frame, Real, SpatialForce, SpatialMotion, Vec3};
use rustaerial_model::{BodyMotion, Forces, Model, Mount, State, Target};

use super::subtree::members;
use crate::constraint::Constraints;
use crate::tendon::Tendons;
use crate::{Contact, Workspace};

/// What pushes bodies, besides their parents.
pub(super) struct Pushes<'a, T: Real> {
    pub contacts: &'a [Contact<T>],
    pub constraints: &'a Constraints<T>,
    /// The forces of propellers and the like.
    pub loads: Option<&'a Forces<T>>,
    pub tendons: &'a Tendons<T>,
    /// See [`find_tensions`].
    pub tensions: &'a [T],
}

/// The force and torque that the body of a place gets from its parent, about the place and
/// in its axes. `felt` are the results of [`accelerate_bodies`].
///
/// [`accelerate_bodies`]: super::truth::accelerate_bodies
pub(super) fn from_parent<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    bodies: &[BodyMotion<T>],
    felt: &[SpatialMotion<T>],
    &Pushes { contacts, constraints, loads, tendons, tensions }: &Pushes<'_, T>,
    site: &Mount<T>,
) -> SpatialForce<T> {
    let members = members(model, site.body);
    let place = bodies[site.body].pose * site.frame;
    // A frame of the world as seen from the place.
    let seen = |frame: &Frame<T>| Frame {
        rotation: place.rotation.transpose() * frame.rotation,
        position: place.point_to_child(frame.position),
    };
    let mut sum = SpatialForce::ZERO;
    // Nothing moves the world, and nothing pushes it.
    for number in members.clone().filter(|&number| number != 0) {
        let (mass, motion) = (&state.masses[number], &bodies[number]);
        let inertia = mass.rigid_inertia();
        let mut own =
            inertia * felt[number] + motion.velocity.cross_force(inertia * motion.velocity);
        if let Some(loads) = loads {
            own += -loads.bodies()[number].force;
        }
        // Applied forces act at the centre of mass, and have the axes of the world.
        let applied = state.body_forces[number];
        let to_body = |v: Vec3<T>| motion.pose.rotation.transpose_mul(v);
        let mut push = SpatialForce::at_point(to_body(applied.linear), mass.center);
        push.angular += to_body(applied.angular);
        sum += seen(&motion.pose).force_to_parent(own + -push);
    }
    for contact in contacts {
        let is_member = contact.bodies.map(|body| body != 0 && members.contains(&body));
        let [x, y, z, a, b, c] = contact.force;
        // Between two members it has no effect.
        if is_member[0] == is_member[1] {
            continue;
        }
        let frame = Frame { rotation: contact.frame.transpose(), position: contact.position };
        let on_second = SpatialForce::new(Vec3::new(a, b, c), Vec3::new(x, y, z));
        let push = seen(&frame).force_to_parent(on_second);
        sum += if is_member[1] { -push } else { push };
    }
    constraints.visit_holding_forces(model, state, bodies, |body, position, push| {
        if body != 0 && members.contains(&body) {
            let frame = Frame { position, ..Frame::IDENTITY };
            sum += -seen(&frame).force_to_parent(push);
        }
    });
    for (number, &tension) in tensions.iter().enumerate() {
        tendons.visit_pushes(number, tension, |body, position, force| {
            if body != 0 && members.contains(&body) {
                let frame = Frame { position, ..Frame::IDENTITY };
                sum += -seen(&frame).force_to_parent(SpatialForce::new(Vec3::ZERO, force));
            }
        });
    }
    sum
}

/// Adds up what acts along each tendon that goes through places. The others act only through the
/// axes of joints, which no load cell feels. The workspace must have the accelerations that the
/// forces cause.
#[inline(never)]
pub(super) fn find_tensions<T: Real>(model: &Model<T>, workspace: &mut Workspace<T>) {
    let Workspace { accelerations, tendons, actuation, constraints, sensors, .. } = workspace;
    let tensions = &mut sensors.tensions;
    tensions.fill(T::ZERO);
    for (actuator, drive) in model.actuators().iter().zip(&actuation.drives) {
        if let Target::Tendon(tendon) = actuator.target
            && !actuator.commands_rotor
        {
            tensions[tendon] += actuator.gear[0] * drive.force;
        }
    }
    constraints.add_tendon_forces(model, tendons, tensions);
    for (number, tendon) in model.tendons().iter().enumerate() {
        tensions[number] += tendons.motions[number].force
            + tendons.inertial_force(number, tendon.armature, accelerations);
        if !tendon.is_spatial {
            tensions[number] = T::ZERO;
        }
    }
}
