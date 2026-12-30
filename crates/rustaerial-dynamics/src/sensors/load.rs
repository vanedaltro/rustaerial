//! The force that a body gets from its parent.
//!
//! Follows `mj_rnePostConstraint` in `engine_core_smooth.c` of MuJoCo 4.2.0, see
//! THIRD-PARTY.md: it is what a body and all that hangs on it need for their motion, minus
//! what comes from outside.

use rustaerial_math::{Frame, Real, SpatialForce, SpatialMotion, Vec3};
use rustaerial_model::{BodyMotion, Forces, Model, Mount, State};

use super::subtree::members;
use crate::Contact;

/// The force and torque that the body of a place gets from its parent, about the place and
/// in its axes. `felt` are the results of [`accelerate_bodies`], and `loads` the forces of
/// propellers and the like.
///
/// [`accelerate_bodies`]: super::truth::accelerate_bodies
pub(super) fn from_parent<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    bodies: &[BodyMotion<T>],
    felt: &[SpatialMotion<T>],
    contacts: &[Contact<T>],
    loads: Option<&Forces<T>>,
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
    sum
}
