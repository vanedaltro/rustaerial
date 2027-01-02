//! Ways on from where a search ends too early.
//!
//! Slopes only tell about what is near. So three things need a look from elsewhere:
//!
//! - a corner of the equations, such as the largest lift in a table, at which one unknown ends its
//!   way and stops the others with it: [`Solver::settle`];
//! - an unknown that does nothing where it is, such as a throttle that is shut, or that is at the
//!   wrong one of its limits: [`Solver::probe`];
//! - a better solution behind a worse one: [`Solver::prefer_all`].

use super::{Equations, Search, Solver, dense};

/// How far to both sides a corner is looked for, in scales. A search ends this close to one.
const BESIDE: f64 = 1e-6;
/// What a corner has to add on both sides for each scale, as a share of what is left.
const SHARP: f64 = 1e-4;
/// How often the unknowns at corners are held while the others go on.
const CORNERS: usize = 4;
/// How often all unknowns are tried somewhere else, as long as that helps.
const PASSES: usize = 3;
/// What counts as help: this share of what is left.
const HELP: f64 = 1e-3;
/// The most solutions that are kept to slide from.
const MOST_SLIDES: usize = 16;
/// At how many places each unknown is tried for a solution, and for a better one.
const PLACES: usize = 4;
const PLACES_TO_SLIDE: usize = 9;
/// How far away an unknown without a limit is tried at most, in scales from where it is.
const AWAY: f64 = 10.0;

/// Solutions from which to slide, the best first, each with its objective.
#[derive(Clone, Debug, Default)]
pub(super) struct Others {
    points: Vec<f64>,
    objectives: Vec<f64>,
}

impl Others {
    pub fn new(unknowns: usize) -> Self {
        Self {
            points: Vec::with_capacity(unknowns * (MOST_SLIDES + 1)),
            objectives: Vec::with_capacity(MOST_SLIDES + 1),
        }
    }

    /// Takes a solution if it is among the best `most`.
    fn add(&mut self, at: &[f64], objective: f64, most: usize) {
        let most = most.min(MOST_SLIDES);
        let place = self.objectives.partition_point(|other| *other <= objective);
        // From a place with the same objective the way is mostly the same.
        let is_known =
            place > 0 && objective - self.objectives[place - 1] <= 1e-9 * objective.abs();
        if place >= most || is_known {
            return;
        }
        self.objectives.insert(place, objective);
        self.objectives.truncate(most);
        let first = place * at.len();
        self.points.extend_from_slice(at);
        self.points[first..].rotate_right(at.len());
        self.points.truncate(most * at.len());
    }
}

impl Solver {
    /// Goes from the present point to one where nothing near is better, also along corners.
    pub(super) fn settle(&mut self, equations: &mut impl Equations, search: &Search) {
        self.reduce(equations, search);
        for _ in 0..CORNERS {
            let cost = self.cost();
            if self.is_solved(search.tolerance) || !self.hold_corners(equations, cost) {
                return;
            }
            self.reduce(equations, search);
            self.is_held.fill(false);
            self.reduce(equations, search);
            if self.cost() > cost * (1.0 - HELP) {
                return;
            }
        }
    }

    /// The sum of squares of what is left at the present point.
    pub(super) fn cost(&self) -> f64 {
        dense::dot(&self.left, &self.left)
    }

    /// Holds each unknown of which both more and less is worse at once. Returns whether there are
    /// some. Where nothing has a corner, one of the two is as much better as the other is worse.
    fn hold_corners(&mut self, equations: &mut impl Equations, cost: f64) -> bool {
        for unknown in 0..self.at.len() {
            let here = self.at[unknown];
            let sides = [here - BESIDE, here + BESIDE];
            let is_inside = self.lower[unknown] <= sides[0] && sides[1] <= self.upper[unknown];
            // Close to a solution any way off it is worse, also without a corner.
            let column = self.column(unknown);
            let bend = 2.0 * BESIDE * BESIDE * dense::dot(column, column);
            self.is_held[unknown] = is_inside
                && sides.into_iter().all(|side| {
                    self.next.copy_from_slice(&self.at);
                    self.next[unknown] = side;
                    self.evaluate_next(equations);
                    let beside = dense::dot(&self.next_left, &self.next_left);
                    beside - cost > SHARP * BESIDE * cost + bend
                });
        }
        self.is_held.contains(&true)
    }

    /// Whether an unknown has only one value.
    fn is_fixed(&self, unknown: usize) -> bool {
        self.lower[unknown] >= self.upper[unknown]
    }

    /// The place with this number out of `count` for an unknown: evenly from one limit to the
    /// other, or to both sides of where it is.
    fn place(&self, unknown: usize, from: f64, number: usize, count: usize) -> f64 {
        #[expect(clippy::cast_precision_loss, reason = "both are small")]
        let share = number as f64 / (count - 1) as f64;
        let (lower, upper) = (self.lower[unknown], self.upper[unknown]);
        let low = if lower.is_finite() { lower } else { from.min(upper) - AWAY };
        let high = if upper.is_finite() { upper } else { from.max(lower) + AWAY };
        if number + 1 == count { high } else { low + share * (high - low) }
    }

    /// Goes to the best point with one unknown at another place, and lets the others find what
    /// belongs to it.
    fn move_one(
        &mut self,
        equations: &mut impl Equations,
        search: &Search,
        unknown: usize,
        place: f64,
    ) {
        self.at.copy_from_slice(&self.best.0);
        self.at[unknown] = place;
        self.is_held[unknown] = true;
        self.reduce(equations, search);
        self.is_held[unknown] = false;
    }

    /// Tries the best point of a search without a solution again, with each unknown at other
    /// places. Returns whether that solved the equations.
    pub(super) fn probe(&mut self, equations: &mut impl Equations, search: &Search) -> bool {
        for _ in 0..PASSES {
            let before = self.best.2;
            for unknown in 0..self.at.len() {
                if self.is_fixed(unknown) {
                    continue;
                }
                for number in 0..PLACES {
                    let place = self.place(unknown, self.best.0[unknown], number, PLACES);
                    self.move_one(equations, search, unknown, place);
                    self.settle(equations, search);
                    if self.keep_best() && self.is_solved(search.tolerance) {
                        return true;
                    }
                }
            }
            if self.best.2 > before * (1.0 - HELP) {
                break;
            }
        }
        false
    }

    /// Keeps the present point if less is left there than at the best one.
    pub(super) fn keep_best(&mut self) -> bool {
        let cost = self.cost();
        let is_better = cost < self.best.2;
        if is_better {
            self.best.0.copy_from_slice(&self.at);
            self.best.1.copy_from_slice(&self.left);
            self.best.2 = cost;
        }
        is_better
    }

    /// Goes to the best solution from the present one, and then from others in other places, since
    /// worse ones can be in between. Returns how many directions are free at the best one, and
    /// whether nothing near it is better.
    pub(super) fn prefer_all(
        &mut self,
        equations: &mut impl Equations,
        search: &Search,
    ) -> (usize, bool) {
        let mut ending = self.prefer(equations, search);
        let free = (0..self.at.len()).filter(|unknown| !self.is_fixed(*unknown)).count();
        // Without more unknowns than equations there is nothing to choose, as a rule.
        if search.slides == 0 || (ending.0 == 0 && free <= self.left.len()) {
            return ending;
        }
        let mut others = std::mem::take(&mut self.others);
        for _ in 0..PASSES {
            let first = self.objective;
            self.top.copy_from_slice(&self.at);
            others.points.clear();
            others.objectives.clear();
            for unknown in 0..self.at.len() {
                if self.is_fixed(unknown) {
                    continue;
                }
                for number in 0..PLACES_TO_SLIDE {
                    let place = self.place(unknown, self.top[unknown], number, PLACES_TO_SLIDE);
                    self.best.0.copy_from_slice(&self.top);
                    self.move_one(equations, search, unknown, place);
                    if self.is_solved(search.tolerance) && self.objective.is_finite() {
                        others.add(&self.at, self.objective, search.slides);
                    }
                }
            }
            let mut best = first;
            for point in others.points.chunks_exact(self.at.len().max(1)) {
                self.at.copy_from_slice(point);
                self.evaluate_here(equations);
                self.find_slopes(equations, false);
                let other = self.prefer(equations, search);
                // So that rounding does not choose.
                if self.objective < best - 1e-6 * best.abs() {
                    best = self.objective;
                    self.top.copy_from_slice(&self.at);
                    ending = other;
                }
            }
            self.at.copy_from_slice(&self.top);
            self.evaluate_here(equations);
            if best >= first {
                break;
            }
        }
        self.others = others;
        ending
    }
}
