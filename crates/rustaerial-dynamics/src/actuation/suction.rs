//! Actuators that pull a body to what it touches: MuJoCo's `adhesion`.
//!
//! Adapted from the part for `mjTRN_BODY` in `mj_transmission` of MuJoCo 4.2.0, see
//! THIRD-PARTY.md.

use rustaerial_math::{Real, SpatialForce};
use rustaerial_model::{BodyMotion, ContactMode, Model};

use crate::Contact;

/// The pull of one actuator for a force of one: shared evenly by all contacts of its body, and
/// along their normals.
pub(super) struct Pull<'a, T: Real> {
    model: &'a Model<T>,
    bodies: &'a [BodyMotion<T>],
    contacts: &'a [Contact<T>],
    body: usize,
    /// One divided by the number of contacts.
    share: T,
}

/// The body at or above this one that has joints, or 0.
fn carrier<T: Real>(model: &Model<T>, mut body: usize) -> usize {
    while body != 0 && model.bodies()[body].joints.is_empty() {
        body = model.bodies()[body].parent;
    }
    body
}

impl<'a, T: Real> Pull<'a, T> {
    pub fn new(
        model: &'a Model<T>,
        bodies: &'a [BodyMotion<T>],
        contacts: &'a [Contact<T>],
        body: usize,
    ) -> Self {
        let mut pull = Self { model, bodies, contacts, body, share: T::ZERO };
        let count = pull.own().fold(T::ZERO, |count, _| count + T::ONE);
        if count > T::ZERO {
            pull.share = T::ONE / count;
        }
        pull
    }

    /// The contacts of the body with something that moves against it. Those that are near but
    /// do not touch yet count too: this is how a cup gets hold of a part.
    fn own(&self) -> impl Iterator<Item = &'a Contact<T>> + use<'a, T> {
        let Self { model, contacts, body, .. } = *self;
        let is_solved = model.options().constraints.contact == ContactMode::Solve;
        contacts.iter().filter(move |contact| {
            let [a, b] = contact.bodies;
            (a == body || b == body)
                && carrier(model, a) != carrier(model, b)
                // Without forces at contacts, nothing would hold against the pull.
                && (is_solved || !contact.is_touching(model))
        })
    }

    /// Calls `visit` with each body that is pulled, and how.
    pub fn visit(&self, mut visit: impl FnMut(usize, SpatialForce<T>)) {
        for contact in self.own() {
            let pull = contact.normal() * self.share;
            for (body, pull) in contact.bodies.into_iter().zip([pull, -pull]) {
                let pose = &self.bodies[body].pose;
                let force = pose.rotation.transpose_mul(pull);
                let point = pose.point_to_child(contact.position);
                visit(body, SpatialForce::at_point(force, point));
            }
        }
    }

    /// How fast the surfaces come closer, on average.
    pub fn speed(&self) -> T {
        let mut speed = T::ZERO;
        self.visit(|body, pull| speed += self.bodies[body].velocity.dot(pull));
        speed
    }
}
