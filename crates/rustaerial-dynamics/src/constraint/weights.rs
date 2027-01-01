//! How easily bodies and joints move in the reference pose. This is what the softness of
//! a constraint is relative to, MuJoCo's `body_invweight0` and `dof_invweight0`.
//!
//! Adapted from `setInvWeight0` in `engine_setconst.c` of MuJoCo 4.2.0, see
//! THIRD-PARTY.md.

use rustaerial_math::{Real, SpatialForce, Vec3};
use rustaerial_model::{EqualityKind, Model, State, Tendon};

use crate::Mobility;

#[derive(Clone, Debug)]
pub(super) struct Weights<T> {
    /// For each body, how much a unit force at its centre of mass accelerates that, on
    /// average over all directions.
    pub bodies: Vec<T>,
    /// The same for a unit torque and the acceleration of the turn. Only filled in if something
    /// holds attitudes.
    pub turns: Vec<T>,
    /// How much a unit force accelerates each velocity: for the three of a free or ball joint that belong
    /// together the average.
    pub velocities: Vec<T>,
    /// How much a unit force along each tendon changes its length. Zero for those that nothing
    /// holds. MuJoCo's `tendon_invweight0`.
    pub tendons: Vec<T>,
    /// The body that each body is fixed to in the end, or 0.
    pub carriers: Vec<usize>,
}

impl<T: Real> Weights<T> {
    pub fn none() -> Self {
        Self {
            bodies: Vec::new(),
            turns: Vec::new(),
            velocities: Vec::new(),
            tendons: Vec::new(),
            carriers: Vec::new(),
        }
    }

    pub fn new(model: &Model<T>) -> Self {
        let mut carriers = Vec::with_capacity(model.bodies().len());
        for (number, body) in model.bodies().iter().enumerate() {
            let is_own = number == 0 || !body.joints.is_empty();
            carriers.push(if is_own { number } else { carriers[body.parent] });
        }
        let mut weights = Self {
            bodies: vec![T::ZERO; model.bodies().len()],
            turns: vec![T::ZERO; model.bodies().len()],
            velocities: vec![T::ZERO; model.velocity_count()],
            tendons: vec![T::ZERO; model.tendons().len()],
            carriers,
        };
        let state = State::new(model);
        // Cannot fail, because the state is of this model.
        let Ok(mobility) = Mobility::new(model, &state) else { return weights };
        let (zero, one) = (T::ZERO, T::ONE);
        let axes =
            [Vec3::new(one, zero, zero), Vec3::new(zero, one, zero), Vec3::new(zero, zero, one)];
        let holds_attitudes =
            model.equalities().iter().any(|own| matches!(own.kind, EqualityKind::Weld { .. }));
        let third = T::from_f64(1.0 / 3.0);
        for (number, body) in model.bodies().iter().enumerate() {
            if weights.carriers[number] == 0 {
                continue;
            }
            let along =
                |axis| mobility.body(number, SpatialForce::at_point(axis, body.mass.center));
            let [x, y, z] = axes.map(along);
            weights.bodies[number] = (x + y + z) * third;
            if holds_attitudes {
                let about = |axis| mobility.body(number, SpatialForce::new(axis, Vec3::ZERO));
                let [x, y, z] = axes.map(about);
                weights.turns[number] = (x + y + z) * third;
            }
        }
        for (number, joint) in model.joints().iter().enumerate() {
            let all = joint.kind.velocities();
            let together = all.min(3);
            for first in (0..all).step_by(together) {
                let sum = (first..first + together)
                    .fold(T::ZERO, |sum, at| sum + mobility.velocity(number, at));
                let mean = sum / if together == 3 { T::from_f64(3.0) } else { T::ONE };
                weights.velocities[joint.velocity + first..][..together].fill(mean);
            }
        }
        let mut is_held: Vec<_> = model.tendons().iter().map(Tendon::has_constraints).collect();
        for equality in model.equalities() {
            if let EqualityKind::Tendons { follower, leader, .. } = equality.kind {
                [Some(follower), leader].into_iter().flatten().for_each(|own| is_held[own] = true);
            }
        }
        for (number, _) in is_held.into_iter().enumerate().filter(|(_, is_held)| *is_held) {
            weights.tendons[number] = mobility.tendon(number);
        }
        weights
    }
}
