//! Constraints on single numbers that any velocities can change: equalities, and what
//! tendons need.
//!
//! [`Row`](super::cost::Row) is for a single joint and faster. A line has a list of the
//! velocities that change its number, all in one list for all lines.

use std::ops::Range;

use rustaerial_math::Real;
use rustaerial_model::Model;

use super::cost::{Response, respond};
use super::equality;
use super::jacobian::Column;
use super::softness::Reaction;
use super::tendon;
pub(super) use crate::tendon::Term;

/// What a line does with an error.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Hold<T> {
    /// Its number should be zero.
    Equal,
    /// It only pushes the number up, as a limit does.
    Push,
    /// It holds back with at most this force, as friction loss does.
    Slide(T),
}

/// What a line comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Source {
    /// An equality, with its number. Its lines follow each other.
    Equality(usize),
    /// The friction loss of the tendon with this number.
    Friction(usize),
    /// An end of the range of the tendon with this number.
    Limit(usize, Side),
}

/// An end of a range.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Side {
    Lower,
    Upper,
}

impl Side {
    /// How the distance to it changes with the number that has the range.
    pub fn sign<T: Real>(self) -> T {
        match self {
            Self::Lower => T::ONE,
            Self::Upper => -T::ONE,
        }
    }
}

/// A constraint on a single number.
#[derive(Clone, Debug)]
pub(super) struct Line<T> {
    pub source: Source,
    /// Its part of [`Lines::terms`].
    pub terms: Range<usize>,
    /// What is added to the acceleration to get the error, minus `r`.
    pub offset: T,
    /// One divided by the regularisation.
    pub stiffness: T,
    pub hold: Hold<T>,
    /// The force, once the solver is done.
    pub force: T,
}

impl<T: Real> Line<T> {
    #[inline]
    pub fn respond(&self, error: T) -> Response<T, T, T> {
        let stiffness = self.stiffness;
        match self.hold {
            Hold::Equal => Response {
                cost: T::HALF * stiffness * error * error,
                force: -stiffness * error,
                curvature: stiffness,
            },
            Hold::Push => respond(stiffness, None, error),
            Hold::Slide(most) => respond(stiffness, Some(most), error),
        }
    }
}

/// The lines that act at one moment. Its memory is enough for all that can act at once.
#[derive(Clone, Debug, Default)]
pub(super) struct Lines<T> {
    pub list: Vec<Line<T>>,
    pub terms: Vec<Term<T>>,
    /// Memory for lines that share their velocities, while they are made.
    pub columns: Vec<Column<T>>,
}

impl<T: Real> Lines<T> {
    pub fn new(size: Size) -> Self {
        Self {
            list: Vec::with_capacity(size.lines),
            terms: Vec::with_capacity(size.terms),
            columns: Vec::with_capacity(size.widest),
        }
    }

    pub fn clear(&mut self) {
        self.list.clear();
        self.terms.clear();
    }

    /// Adds a line. `terms` must begin with the largest velocity, and have none twice.
    /// `error` is how far the number is from what it should be, `speed` how fast it changes,
    /// and `drift` its acceleration if no velocity changes. `weight` says how easily it moves.
    pub fn add(
        &mut self,
        (source, hold): (Source, Hold<T>),
        reaction: &Reaction<T>,
        weight: T,
        [error, speed, drift]: [T; 3],
        terms: impl Iterator<Item = Term<T>>,
    ) {
        let first = self.terms.len();
        // Many numbers are zero, such as those of a free body for the other axes. Each that is
        // left out saves a row and a column.
        self.terms.extend(terms.filter(|term| term.along != T::ZERO));
        self.list.push(Line {
            source,
            terms: first..self.terms.len(),
            offset: reaction.damping * speed + reaction.stiffness * error + drift,
            stiffness: T::ONE / reaction.regularization(weight),
            hold,
            force: T::ZERO,
        });
    }
}

/// How much memory lines need.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) struct Size {
    pub lines: usize,
    pub terms: usize,
    /// The most terms of a line.
    pub widest: usize,
}

impl Size {
    /// Adds this many lines that have this many velocities each.
    pub fn add(&mut self, lines: usize, velocities: usize) {
        self.lines = self.lines.saturating_add(lines);
        self.terms = self.terms.saturating_add(lines.saturating_mul(velocities));
        self.widest = self.widest.max(velocities);
    }

    pub fn bytes<T>(self) -> usize {
        // With the error, its change and the curvature of each.
        let line = size_of::<Line<T>>() + 3 * size_of::<T>();
        self.lines
            .saturating_mul(line)
            .saturating_add(self.terms.saturating_mul(size_of::<Term<T>>()))
    }
}

/// Calls `visit` for everything that can ever add lines, with how many at once, and the
/// velocities that they can have, the largest first.
pub(super) fn visit_possible<T: Real>(model: &Model<T>, mut visit: impl FnMut(usize, &[usize])) {
    equality::visit_possible(model, &mut visit);
    tendon::visit_possible(model, &mut visit);
}
