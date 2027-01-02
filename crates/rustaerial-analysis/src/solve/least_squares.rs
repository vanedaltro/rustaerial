//! The smallest sum of squares of what is left of the equations.
//!
//! The method of Levenberg and Marquardt, with limits: unknowns that are at a limit and press
//! against it stay there, and a step that would pass a limit ends on it, while the others make up
//! for that. J. J. Moré, "The Levenberg-Marquardt algorithm: implementation and theory", *Numerical
//! Analysis*, Lecture Notes in Mathematics 630, Springer 1978.

use super::{Equations, Search, Solver, dense, within};

/// How often a shorter step is tried in a round.
const TRIES: usize = 12;
/// The damping as a share of the largest slope squared: at first, and its limits.
const DAMPING: f64 = 1e-6;
const LEAST_DAMPING: f64 = 1e-15;
const MOST_DAMPING: f64 = 1e6;
/// A round has to take away this share of what is left, or else the search is over.
const PROGRESS: f64 = 1e-10;

impl Solver {
    /// Goes from the present point to one where nothing near is better.
    pub(super) fn reduce(&mut self, equations: &mut impl Equations, search: &Search) {
        self.evaluate_here(equations);
        let mut damping = DAMPING;
        for _ in 0..search.rounds {
            let cost = dense::dot(&self.left, &self.left);
            if cost == 0.0 {
                break;
            }
            self.find_slopes(equations, false);
            let Some(next) = self.take_step(equations, &mut damping, cost) else { break };
            // Once it is solved, a few more rounds cost little and bring all digits.
            let is_slow = if self.is_solved(search.tolerance) {
                next > 0.25 * cost
            } else {
                next > cost * (1.0 - PROGRESS)
            };
            if is_slow {
                break;
            }
        }
    }

    /// Moves to a better point, and returns the sum of squares there. `None` if there is none.
    fn take_step(
        &mut self,
        equations: &mut impl Equations,
        damping: &mut f64,
        cost: f64,
    ) -> Option<f64> {
        let count = self.at.len();
        let size = (0..count).map(|unknown| dense::dot(self.column(unknown), self.column(unknown)));
        let largest = size.fold(0.0, f64::max);
        // Where nothing could be computed, every step is better that leads away.
        if !cost.is_finite() || largest == 0.0 {
            return None;
        }
        for _ in 0..TRIES {
            self.plan_step(*damping * largest);
            for unknown in 0..count {
                let next = self.at[unknown] + self.step[unknown];
                self.next[unknown] = within(next, self.lower[unknown], self.upper[unknown]);
            }
            if self.next == self.at {
                return None;
            }
            let objective = self.evaluate_next(equations);
            let next = dense::dot(&self.next_left, &self.next_left);
            if next < cost {
                let expected = self.expected();
                std::mem::swap(&mut self.at, &mut self.next);
                std::mem::swap(&mut self.left, &mut self.next_left);
                self.objective = objective;
                // The better the slopes told the result, the longer the next step can be.
                let gain = (cost - next) / (cost - expected).max(f64::MIN_POSITIVE);
                if gain > 0.75 {
                    *damping = (*damping * 0.05).max(LEAST_DAMPING);
                } else if gain < 0.25 {
                    *damping = (*damping * 8.0).min(MOST_DAMPING);
                }
                return Some(next);
            }
            if *damping >= MOST_DAMPING {
                return None;
            }
            *damping = (*damping * 30.0).min(MOST_DAMPING);
        }
        None
    }

    /// The sum of squares that the slopes promise for the planned step.
    fn expected(&mut self) -> f64 {
        self.shift.copy_from_slice(&self.left);
        for unknown in 0..self.at.len() {
            let by = self.next[unknown] - self.at[unknown];
            let count = self.left.len();
            let column = &self.slopes[unknown * count..][..count];
            for (shift, slope) in self.shift.iter_mut().zip(column) {
                *shift += slope * by;
            }
        }
        dense::dot(&self.shift, &self.shift)
    }

    /// The step with this damping that stays within the limits.
    fn plan_step(&mut self, damping: f64) {
        let equations = self.left.len();
        self.free.clear();
        for unknown in 0..self.at.len() {
            let slope = dense::dot(self.column(unknown), &self.left);
            if !self.is_held[unknown]
                && !self.is_at_end(unknown, slope)
                && self.lower[unknown] < self.upper[unknown]
            {
                self.free.push(unknown);
            }
        }
        self.step.fill(0.0);
        // Each round but the last holds at least one more unknown at its limit.
        while !self.free.is_empty() {
            // What is left once those that go to a limit are there.
            self.shift.copy_from_slice(&self.left);
            for (unknown, by) in self.step.iter().enumerate().filter(|(_, by)| **by != 0.0) {
                let column = &self.slopes[unknown * equations..][..equations];
                for (shift, slope) in self.shift.iter_mut().zip(column) {
                    *shift += slope * by;
                }
            }
            let columns =
                self.free.iter().map(|unknown| &self.slopes[unknown * equations..][..equations]);
            let some = &mut self.some[..self.free.len()];
            self.dense.damped(columns, &self.shift, damping, some);
            let before = self.free.len();
            let mut place = 0;
            let (at, step, some) = (&self.at, &mut self.step, &self.some);
            let (lower, upper) = (&self.lower, &self.upper);
            self.free.retain(|&unknown| {
                let next = at[unknown] + some[place];
                place += 1;
                let is_within = (lower[unknown]..=upper[unknown]).contains(&next);
                if !is_within {
                    step[unknown] = within(next, lower[unknown], upper[unknown]) - at[unknown];
                }
                is_within
            });
            if self.free.len() == before {
                for (unknown, by) in self.free.iter().zip(&self.some) {
                    self.step[*unknown] = *by;
                }
                break;
            }
        }
    }
}
