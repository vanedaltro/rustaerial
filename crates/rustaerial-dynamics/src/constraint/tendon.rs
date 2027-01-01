//! The lines of tendons: limits, friction loss, and equalities between lengths.
//!
//! Adapted from `mj_instantiateLimit`, `mj_instantiateFriction` and `mj_instantiateEquality` in
//! `engine_core_constraint.c` of MuJoCo 4.2.0, see THIRD-PARTY.md. As there, the bend of a tendon
//! whose directions change does not count as drift.

use std::cmp::Ordering;

use rustaerial_math::Real;
use rustaerial_model::{Equality, EqualityKind, Limit, Model, Polynomial, Tendon};

use super::equality::followed;
use super::lines::{Hold, Lines, Side, Source, Term};
use super::softness::Reaction;
use super::weights::Weights;
use super::{Constraints, LimitMotion};
use crate::tendon::{Carriers, Tendons};

/// Calls `visit` for each tendon with the number of its lines and their velocities.
pub(super) fn visit_possible<T: Real>(model: &Model<T>, visit: &mut impl FnMut(usize, &[usize])) {
    let mut carriers = Carriers::new(model);
    let mut velocities = Vec::new();
    for (number, tendon) in model.tendons().iter().enumerate() {
        // Both ends of the range can be near at once.
        let lines = 2 * usize::from(tendon.limit.is_some())
            + usize::from(tendon.friction_loss.force > T::ZERO);
        if lines > 0 {
            velocities.clear();
            carriers.add_velocities(model, number, &mut velocities);
            visit(lines, &velocities);
        }
    }
    for Equality { kind, .. } in model.equalities() {
        if let EqualityKind::Tendons { follower, leader, .. } = kind {
            velocities.clear();
            for tendon in [Some(*follower), *leader].into_iter().flatten() {
                carriers.add_velocities(model, tendon, &mut velocities);
            }
            velocities.sort_unstable_by(|a, b| b.cmp(a));
            velocities.dedup();
            visit(1, &velocities);
        }
    }
}

/// Two lists of terms added up, the second one times a scale.
struct Sum<'a, T> {
    own: &'a [Term<T>],
    other: &'a [Term<T>],
    scale: T,
}

impl<T: Real> Iterator for Sum<'_, T> {
    type Item = Term<T>;

    fn next(&mut self) -> Option<Term<T>> {
        let order = match (self.own, self.other) {
            ([], []) => return None,
            ([_, ..], []) => Ordering::Greater,
            ([], [_, ..]) => Ordering::Less,
            ([own, ..], [other, ..]) => own.velocity.cmp(&other.velocity),
        };
        let mut sum = None;
        if order != Ordering::Less
            && let [own, rest @ ..] = self.own
        {
            sum = Some(*own);
            self.own = rest;
        }
        if order != Ordering::Greater
            && let [other, rest @ ..] = self.other
        {
            let before = sum.map_or(T::ZERO, |term| term.along);
            let along = before + other.along * self.scale;
            sum = Some(Term { velocity: other.velocity, along });
            self.other = rest;
        }
        sum
    }
}

/// Whether nothing changes this number. MuJoCo leaves such lines out.
fn is_still<T: Real>(terms: &[Term<T>]) -> bool {
    terms.iter().all(|term| term.along == T::ZERO)
}

/// How far a tendon is from both ends of its range, minus the margin, the lower one first.
fn distances<T: Real>(limit: &Limit<T>, length: T) -> [(Side, T); 2] {
    [
        (Side::Lower, length - limit.range.lower - limit.margin),
        (Side::Upper, limit.range.upper - length - limit.margin),
    ]
}

/// Adds the lines of friction loss and limits that act in this state.
// Most models have none, and then this should not be in the way of the rest.
#[inline(never)]
pub(super) fn add_lines<T: Real>(
    model: &Model<T>,
    tendons: &Tendons<T>,
    weights: &Weights<T>,
    lines: &mut Lines<T>,
) {
    let constrained = |tendon: &Tendon<T>| tendon.has_constraints();
    for (number, tendon) in model.tendons().iter().enumerate().filter(|own| constrained(own.1)) {
        let terms = tendons.terms(number);
        if is_still(terms) {
            continue;
        }
        let motion = &tendons.motions[number];
        let weight = weights.tendons[number];
        if tendon.friction_loss.force > T::ZERO {
            let reaction = Reaction::new(model, &tendon.friction_loss.softness, T::ZERO);
            let what = (Source::Friction(number), Hold::Slide(tendon.friction_loss.force));
            let numbers = [T::ZERO, motion.velocity, T::ZERO];
            lines.add(what, &reaction, weight, numbers, terms.iter().copied());
        }
        let Some(limit) = &tendon.limit else { continue };
        for (side, error) in distances(limit, motion.length) {
            // A length that is not a number acts too, so that the step fails.
            let is_away = error >= T::ZERO;
            if is_away {
                continue;
            }
            let reaction = Reaction::new(model, &limit.softness, error);
            let sign = side.sign();
            let terms = terms.iter().map(|term| Term { along: term.along * sign, ..*term });
            let what = (Source::Limit(number, side), Hold::Push);
            let numbers = [error, motion.velocity * sign, T::ZERO];
            lines.add(what, &reaction, weight, numbers, terms);
        }
    }
}

/// Adds the line that lets the length of a tendon follow another one, or stay as it is.
pub(super) fn follow<T: Real>(
    model: &Model<T>,
    (tendons, weights): (&Tendons<T>, &Weights<T>),
    (source, equality): (Source, &Equality<T>),
    (follower, leader, polynomial): (usize, Option<usize>, &Polynomial<T>),
    lines: &mut Lines<T>,
) {
    let speed = |tendon: usize| tendons.motions[tendon].velocity;
    let (wanted, slope) = followed(polynomial, leader.map(|leader| tendons.stretch(leader)));
    let error = tendons.stretch(follower) - wanted;
    let other = leader.map_or(&[][..], |leader| tendons.terms(leader));
    let terms = || Sum { own: tendons.terms(follower), other, scale: -slope };
    if terms().all(|term| term.along == T::ZERO) {
        return;
    }
    let other_speed = leader.map_or(T::ZERO, speed);
    let other_weight = leader.map_or(T::ZERO, |leader| weights.tendons[leader]);
    let reaction = Reaction::new(model, &equality.softness, error);
    let numbers = [error, speed(follower) - slope * other_speed, T::ZERO];
    let weight = weights.tendons[follower] + other_weight;
    lines.add((source, Hold::Equal), &reaction, weight, numbers, terms());
}

impl<T: Real> Constraints<T> {
    /// What the first end of the range of this tendon does that acts now, if one does.
    pub fn tendon_limit(
        &self,
        model: &Model<T>,
        tendons: &Tendons<T>,
        number: usize,
    ) -> Option<LimitMotion<T>> {
        let limit = model.tendons()[number].limit?;
        let line = self.lines.list.iter().find_map(|line| match line.source {
            Source::Limit(tendon, side) if tendon == number => Some((side, line.force)),
            _ => None,
        });
        let (side, force) = line?;
        let motion = &tendons.motions[number];
        let (_, position) =
            distances(&limit, motion.length).into_iter().find(|(own, _)| *own == side)?;
        Some(LimitMotion { position, velocity: motion.velocity * side.sign(), force })
    }

    /// Adds what the constraints do along each tendon. Needs the solution.
    pub fn add_tendon_forces(&self, model: &Model<T>, tendons: &Tendons<T>, forces: &mut [T]) {
        for line in &self.lines.list {
            match line.source {
                Source::Friction(tendon) => forces[tendon] += line.force,
                Source::Limit(tendon, side) => forces[tendon] += line.force * side.sign(),
                Source::Equality(number) => {
                    let EqualityKind::Tendons { follower, leader, polynomial } =
                        &model.equalities()[number].kind
                    else {
                        continue;
                    };
                    forces[*follower] += line.force;
                    if let Some(leader) = *leader {
                        let (_, slope) = followed(polynomial, Some(tendons.stretch(leader)));
                        forces[leader] -= slope * line.force;
                    }
                }
            }
        }
    }
}
