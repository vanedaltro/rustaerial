//! Sums over a body and all that hangs on it, and over the whole model.

use std::ops::Range;

use rustaerial_math::{Real, Vec3};
use rustaerial_model::{BodyMotion, MassProperties, Model, State};

use crate::forward::displacement;
use crate::tendon::Tendons;

/// Where the centre of mass of a body is and how it moves, in the world.
fn center<T: Real>(mass: &MassProperties<T>, motion: &BodyMotion<T>) -> (Vec3<T>, Vec3<T>) {
    let velocity = motion.pose.rotation * motion.velocity.at_point(mass.center);
    (motion.pose.point_to_parent(mass.center), velocity)
}

/// The bodies from `body` on that hang on it, directly or not, with itself.
pub(super) fn members<T: Real>(model: &Model<T>, body: usize) -> Range<usize> {
    // They come right after it, each after its parent.
    let others = model.bodies()[body + 1..].iter();
    body..body + 1 + others.take_while(|other| other.parent >= body).count()
}

pub(super) struct Subtree<T> {
    members: Range<usize>,
    pub center: Vec3<T>,
    pub velocity: Vec3<T>,
}

impl<T: Real> Subtree<T> {
    pub fn new(model: &Model<T>, state: &State<T>, bodies: &[BodyMotion<T>], body: usize) -> Self {
        let members = members(model, body);
        let (mut sum, mut moment, mut momentum) = (T::ZERO, Vec3::ZERO, Vec3::ZERO);
        // From the origin of the body, so that small distances stay exact far away.
        let origin = bodies[body].pose.position;
        for (mass, motion) in state.masses[members.clone()].iter().zip(&bodies[members.clone()]) {
            let (center, velocity) = center(mass, motion);
            sum += mass.mass;
            moment += (center - origin) * mass.mass;
            momentum += velocity * mass.mass;
        }
        let least = T::from_f64(1e-15);
        if sum < least {
            // As in MuJoCo, the centre of nothing is that of the body itself.
            let (center, _) = center(&state.masses[body], &bodies[body]);
            return Self { members, center, velocity: Vec3::ZERO };
        }
        let share = T::ONE / sum;
        Self { members, center: origin + moment * share, velocity: momentum * share }
    }

    /// The angular momentum about the centre, in world axes.
    pub fn angular_momentum(&self, state: &State<T>, bodies: &[BodyMotion<T>]) -> Vec3<T> {
        let mut sum = Vec3::ZERO;
        let masses = &state.masses[self.members.clone()];
        for (mass, motion) in masses.iter().zip(&bodies[self.members.clone()]) {
            let (center, velocity) = center(mass, motion);
            let own = motion.pose.rotation * (mass.tensor() * motion.velocity.angular);
            sum += own + (center - self.center).cross((velocity - self.velocity) * mass.mass);
        }
        sum
    }
}

/// The energy of the weight above z = 0 and of the springs of joints and tendons.
pub(super) fn potential<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    bodies: &[BodyMotion<T>],
    tendons: &Tendons<T>,
) -> T {
    let mut sum = T::ZERO;
    for (mass, motion) in state.masses.iter().zip(bodies).skip(1) {
        let center = motion.pose.point_to_parent(mass.center);
        sum -= mass.mass * model.options().gravity.dot(center);
    }
    for joint in model.joints().iter().filter(|joint| joint.stiffness != T::ZERO) {
        let stretch = displacement(joint, &state.positions, model.spring_positions());
        let square = stretch.iter().fold(T::ZERO, |sum, part| sum + *part * *part);
        sum += T::HALF * joint.stiffness * square;
    }
    for (number, tendon) in model.tendons().iter().enumerate() {
        sum += tendons.energy(number, tendon.stiffness);
    }
    sum
}

/// The energy of the motion of all bodies, and of the inertia that joints and tendons have
/// themselves.
pub(super) fn kinetic<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    bodies: &[BodyMotion<T>],
    tendons: &Tendons<T>,
) -> T {
    let mut sum = T::ZERO;
    for (mass, motion) in state.masses.iter().zip(bodies).skip(1) {
        let velocity = motion.velocity.at_point(mass.center);
        let rate = motion.velocity.angular;
        sum += mass.mass * velocity.dot(velocity) + rate.dot(mass.tensor() * rate);
    }
    for joint in model.joints() {
        for speed in &state.velocities[joint.velocity..][..joint.kind.velocities()] {
            sum += joint.armature * *speed * *speed;
        }
    }
    for (tendon, motion) in model.tendons().iter().zip(&tendons.motions) {
        sum += tendon.armature * motion.velocity * motion.velocity;
    }
    sum * T::HALF
}
