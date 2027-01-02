//! The best of many solutions.
//!
//! Where unknowns are left, the equations hold on a line, a surface or something of more
//! dimensions. This moves along it to where the objective is smallest: each round steps along
//! the directions in which the equations do not change at first, with the curvature that the
//! rounds before have shown, and then goes back to where they hold. J. Nocedal and S. J. Wright,
//! *Numerical Optimization*, 2nd edition, sections 16.2, 18.3 and, for the curvature, 18.3
//! with the damping of M. J. D. Powell.

use super::{Equations, Search, Solver, dense, within};

/// How often a shorter step is tried in a round.
const TRIES: usize = 14;
/// The most corrections until the equations hold again.
const CORRECTIONS: usize = 10;
/// So small that it only matters where equations depend on each other.
const DAMPING: f64 = 1e-20;
/// After so many slides in a row that gain next to nothing of what the slopes promise, they are no
/// help. A few are usual on the way to a limit.
const SLOW: usize = 5;
/// How far away the search for a better point around a corner begins, in scales, and how often it
/// comes closer, each time to a third.
const FARTHEST: f64 = 0.01;
const SIZES: usize = 9;

/// Memory for the curvature and the free directions.
#[derive(Clone, Debug, Default)]
pub(super) struct Bent {
    /// How the objective bends, with the part of the equations, as a full matrix.
    curve: Vec<f64>,
    /// The slopes and the point of the round before.
    slopes: Vec<f64>,
    gradient: Vec<f64>,
    at: Vec<f64>,
    /// How much each equation takes part in the objective.
    multipliers: Vec<f64>,
    /// The equations as columns.
    rows: Vec<f64>,
    /// The free directions, one after the other.
    directions: Vec<f64>,
    /// The curvature along them, its root, and the slope along them.
    small: Vec<f64>,
    along: Vec<f64>,
    change: Vec<f64>,
    bend: Vec<f64>,
    is_held: Vec<bool>,
}

impl Bent {
    pub fn new(unknowns: usize, equations: usize) -> Self {
        let (all, square) = (vec![0.0; unknowns], vec![0.0; unknowns * unknowns]);
        Self {
            curve: square.clone(),
            slopes: vec![0.0; unknowns * equations],
            gradient: all.clone(),
            at: all.clone(),
            multipliers: vec![0.0; equations],
            rows: vec![0.0; unknowns * equations],
            directions: square.clone(),
            small: square,
            along: all.clone(),
            change: all.clone(),
            bend: all,
            is_held: vec![false; unknowns],
        }
    }

    /// Begins without knowledge: bent the same way in all directions, so much that the first
    /// step has the size of the scales at most.
    fn forget(&mut self, size: f64) {
        let count = self.at.len();
        self.curve.fill(0.0);
        for place in 0..count {
            self.curve[place * count + place] = size;
        }
    }
}

impl Solver {
    /// Goes along the solutions to the best one. Returns how many directions are free there, and
    /// whether it is the best one near.
    pub(super) fn prefer(
        &mut self,
        equations: &mut impl Equations,
        search: &Search,
    ) -> (usize, bool) {
        let mut bent = std::mem::take(&mut self.bent);
        let result = self.slide(equations, search, &mut bent);
        self.bent = bent;
        result
    }

    fn slide(
        &mut self,
        equations: &mut impl Equations,
        search: &Search,
        bent: &mut Bent,
    ) -> (usize, bool) {
        for (unknown, is_held) in bent.is_held.iter_mut().enumerate() {
            *is_held = self.limit(unknown).is_some();
        }
        let (mut is_known, mut slow, mut patience) = (false, 0, SLOW);
        for _ in 0..search.rounds {
            // Without free directions nothing can be better, which the slopes from before show.
            if !is_known && self.find_directions(bent) == 0 && !bent.is_held.contains(&true) {
                return (0, true);
            }
            self.find_slopes(equations, true);
            let freedom = self.find_directions(bent);
            self.find_multipliers(bent);
            let largest = self.gradient.iter().fold(0.0, |most: f64, slope| most.max(slope.abs()));
            if is_known {
                self.learn(bent);
            } else {
                bent.forget(largest.max(f64::MIN_POSITIVE));
                is_known = true;
            }
            bent.slopes.copy_from_slice(&self.slopes);
            bent.gradient.copy_from_slice(&self.gradient);
            bent.at.copy_from_slice(&self.at);
            let level = 1e-7 * largest + 1e-9 * (1.0 + self.objective.abs());
            let free = self.free.len();
            for (along, direction) in
                bent.along.iter_mut().zip(bent.directions.chunks_exact(free.max(1))).take(freedom)
            {
                *along = self.free.iter().zip(direction).map(|(u, d)| self.gradient[*u] * d).sum();
            }
            if bent.along[..freedom].iter().all(|slope| slope.abs() <= level) {
                // A limit that holds something back against its will lets go.
                let Some(unknown) = self.pulls_away(bent, level) else { return (freedom, true) };
                bent.is_held[unknown] = false;
                continue;
            }
            let promise = self.plan_slide(bent, freedom);
            let before = self.objective;
            if let Some(promise) = promise
                && self.try_slide(equations, search, bent, promise)
            {
                let is_slow = before - self.objective < 0.01 * promise;
                slow = if is_slow { slow + 1 } else { 0 };
                if slow < patience {
                    continue;
                }
            }
            // Unless what is left to gain is as small as rounding, this can be at a corner, where
            // slopes promise what is not there. The best place often is at one, such as the
            // largest lift of a wing.
            let least = self.least_gain();
            if promise.is_some_and(|promise| promise <= least)
                || !self.look_around(equations, search, bent, freedom)
            {
                return (freedom, true);
            }
            // The corner will be there in the next rounds too.
            (is_known, slow, patience) = (false, 0, 1);
        }
        self.find_slopes(equations, true);
        let freedom = self.find_directions(bent);
        (freedom, !self.look_around(equations, search, bent, freedom))
    }

    /// Finds the directions along which no equation changes and no limit is passed.
    fn find_directions(&mut self, bent: &mut Bent) -> usize {
        let count = self.left.len();
        self.free.clear();
        self.free.extend((0..self.at.len()).filter(|unknown| !bent.is_held[*unknown]));
        if self.free.is_empty() {
            return 0;
        }
        let columns = self.free.iter().map(|unknown| &self.slopes[unknown * count..][..count]);
        self.dense.null_space(columns, count, &mut bent.directions)
    }

    /// Finds the sum of the equations whose slope is that of the objective, as far as possible.
    fn find_multipliers(&mut self, bent: &mut Bent) {
        let (count, free) = (self.left.len(), self.free.len());
        let mut largest = 0.0_f64;
        for (place, unknown) in self.free.iter().enumerate() {
            self.some[place] = self.gradient[*unknown];
            for equation in 0..count {
                let slope = self.slopes[unknown * count + equation];
                largest = largest.max(slope.abs());
                bent.rows[equation * free + place] = slope;
            }
        }
        if free == 0 {
            bent.multipliers.fill(0.0);
            return;
        }
        let rows = bent.rows[..count * free].chunks_exact(free);
        let damping = DAMPING * largest * largest;
        self.dense.damped(rows, &self.some[..free], damping, &mut bent.multipliers);
    }

    /// The unknown that a limit holds although the objective falls away from the limit.
    fn pulls_away(&self, bent: &Bent, level: f64) -> Option<usize> {
        let held = (0..self.at.len()).filter(|unknown| {
            bent.is_held[*unknown] && self.lower[*unknown] < self.upper[*unknown]
        });
        let pull = held.filter_map(|unknown| {
            let slope =
                self.gradient[unknown] + dense::dot(self.column(unknown), &bent.multipliers);
            let pull = if self.limit(unknown)? { slope } else { -slope };
            (pull > level).then_some((unknown, pull))
        });
        pull.max_by(|a, b| a.1.total_cmp(&b.1)).map(|(unknown, _)| unknown)
    }

    /// Updates the curvature with what the last step has shown.
    fn learn(&mut self, bent: &mut Bent) {
        let (count, equations) = (self.at.len(), self.left.len());
        for unknown in 0..count {
            self.step[unknown] = self.at[unknown] - bent.at[unknown];
            let old = &bent.slopes[unknown * equations..][..equations];
            bent.change[unknown] = self.gradient[unknown] - bent.gradient[unknown]
                + dense::dot(self.column(unknown), &bent.multipliers)
                - dense::dot(old, &bent.multipliers);
        }
        for (bend, row) in bent.bend.iter_mut().zip(bent.curve.chunks_exact(count)) {
            *bend = dense::dot(row, &self.step);
        }
        let known = dense::dot(&self.step, &bent.bend);
        let seen = dense::dot(&self.step, &bent.change);
        if known <= 0.0 || !seen.is_finite() {
            return;
        }
        // Mixed with what was known, so that it stays bent upwards.
        let share = if seen >= 0.2 * known { 1.0 } else { 0.8 * known / (known - seen) };
        for (change, bend) in bent.change.iter_mut().zip(&bent.bend) {
            *change = share * *change + (1.0 - share) * bend;
        }
        let seen = dense::dot(&self.step, &bent.change);
        for row in 0..count {
            for column in 0..count {
                bent.curve[row * count + column] += bent.change[row] * bent.change[column] / seen
                    - bent.bend[row] * bent.bend[column] / known;
            }
        }
    }

    /// Plans the step to the lowest point of the bent surface. Returns how much the objective
    /// falls for it at first, or `None` if it does not.
    fn plan_slide(&mut self, bent: &mut Bent, freedom: usize) -> Option<f64> {
        let (count, free) = (self.at.len(), self.free.len());
        // The curvature along the directions.
        for column in 0..freedom {
            let direction = &bent.directions[column * free..][..free];
            for (place, unknown) in self.free.iter().enumerate() {
                let row = &bent.curve[unknown * count..][..count];
                bent.bend[place] = self.free.iter().zip(direction).map(|(u, d)| row[*u] * d).sum();
            }
            for row in 0..freedom {
                let other = &bent.directions[row * free..][..free];
                bent.small[row * freedom + column] = dense::dot(other, &bent.bend[..free]);
            }
        }
        // Cholesky: small = L L', then L y = -slope and L' x = y.
        let small = &mut bent.small;
        for row in 0..freedom {
            for column in 0..=row {
                let known: f64 = (0..column)
                    .map(|k| small[row * freedom + k] * small[column * freedom + k])
                    .sum();
                let rest = small[row * freedom + column] - known;
                small[row * freedom + column] = if row > column {
                    rest / small[column * freedom + column]
                } else if rest > 0.0 {
                    rest.sqrt()
                } else {
                    return None;
                };
            }
        }
        let x = &mut bent.change;
        for row in 0..freedom {
            let known: f64 = (0..row).map(|k| small[row * freedom + k] * x[k]).sum();
            x[row] = (-bent.along[row] - known) / small[row * freedom + row];
        }
        for row in (0..freedom).rev() {
            let known: f64 = (row + 1..freedom).map(|k| small[k * freedom + row] * x[k]).sum();
            x[row] = (x[row] - known) / small[row * freedom + row];
        }
        self.step.fill(0.0);
        for (direction, size) in bent.directions.chunks_exact(free).zip(&*x).take(freedom) {
            for (unknown, part) in self.free.iter().zip(direction) {
                self.step[*unknown] += size * part;
            }
        }
        let promise = -dense::dot(&self.step, &self.gradient);
        (promise > 0.0).then_some(promise)
    }

    /// Takes the planned step, or a shorter one. Returns whether that was better.
    fn try_slide(
        &mut self,
        equations: &mut impl Equations,
        search: &Search,
        bent: &mut Bent,
        promise: f64,
    ) -> bool {
        // Not further than the scales say, and not beyond the first limit.
        let longest = self.step.iter().fold(1.0, |most: f64, by| most.max(by.abs()));
        let mut share = 1.0 / longest;
        let mut first = None;
        for unknown in &self.free {
            let by = self.step[*unknown];
            let end = if by > 0.0 { self.upper[*unknown] } else { self.lower[*unknown] };
            let room = (end - self.at[*unknown]) / by;
            if by != 0.0 && room < share {
                (share, first) = (room.max(0.0), Some(*unknown));
            }
        }
        for attempt in 0..TRIES {
            for (next, (at, by)) in self.next.iter_mut().zip(self.at.iter().zip(&self.step)) {
                *next = at + share * by;
            }
            if let (0, Some(unknown)) = (attempt, first) {
                self.next[unknown] = if self.step[unknown] > 0.0 {
                    self.upper[unknown]
                } else {
                    self.lower[unknown]
                };
            }
            let objective = self.correct(equations, search.tolerance);
            if let Some(objective) = objective
                && objective < self.objective - 1e-4 * share * promise
            {
                std::mem::swap(&mut self.at, &mut self.next);
                std::mem::swap(&mut self.left, &mut self.next_left);
                self.objective = objective;
                for (unknown, is_held) in bent.is_held.iter_mut().enumerate() {
                    *is_held |= self.limit(unknown).is_some();
                }
                return true;
            }
            if let (0, Some(unknown)) = (attempt, first)
                && share == 0.0
            {
                // It is at the limit already, and presses on it.
                bent.is_held[unknown] = true;
                return true;
            }
            share *= 0.3;
        }
        false
    }

    /// What counts as better: more than rounding can make of the objective.
    fn least_gain(&self) -> f64 {
        1e-9 * (1.0 + self.objective.abs())
    }

    /// Tries points near this one on both sides along each free direction, without trust in the
    /// slopes here. Moves to the first that is better, and returns whether there was one.
    fn look_around(
        &mut self,
        equations: &mut impl Equations,
        search: &Search,
        bent: &Bent,
        freedom: usize,
    ) -> bool {
        // The best of all starts is the present point, so its memory is free.
        self.best.0.copy_from_slice(&self.at);
        self.best.1.copy_from_slice(&self.left);
        self.best.2 = self.objective;
        let enough = self.objective - self.least_gain();
        let free = self.free.len().max(1);
        let mut size = FARTHEST;
        for _ in 0..SIZES {
            for direction in bent.directions.chunks_exact(free).take(freedom) {
                for by in [size, -size] {
                    self.at.copy_from_slice(&self.best.0);
                    for (unknown, part) in self.free.iter().zip(direction) {
                        let next = self.at[*unknown] + by * part;
                        self.at[*unknown] =
                            within(next, self.lower[*unknown], self.upper[*unknown]);
                    }
                    if self.return_to_equations(equations, search.tolerance)
                        && self.objective < enough
                    {
                        return true;
                    }
                }
            }
            size /= 3.0;
        }
        self.at.copy_from_slice(&self.best.0);
        self.left.copy_from_slice(&self.best.1);
        self.objective = self.best.2;
        false
    }

    /// Moves the present point to where the equations hold, with slopes of its own, since those on
    /// the other side of a corner do not lead there. Returns whether it got there.
    fn return_to_equations(&mut self, equations: &mut impl Equations, tolerance: f64) -> bool {
        let count = self.left.len();
        let mut last = f64::INFINITY;
        for _ in 0..CORRECTIONS {
            self.evaluate_here(equations);
            let most = self.left.iter().fold(0.0, |most: f64, left| most.max(left.abs()));
            if self.is_solved(tolerance) && (most <= 1e-4 * tolerance || most > 0.25 * last) {
                return true;
            }
            if !most.is_finite() {
                return false;
            }
            last = most;
            self.find_slopes(equations, false);
            let columns = self.free.iter().map(|unknown| &self.slopes[unknown * count..][..count]);
            let some = &mut self.some[..self.free.len()];
            self.dense.damped(columns, &self.left, DAMPING, some);
            for (unknown, by) in self.free.iter().zip(some) {
                let next = self.at[*unknown] + *by;
                self.at[*unknown] = within(next, self.lower[*unknown], self.upper[*unknown]);
            }
        }
        false
    }

    /// Moves the next point to where the equations hold, and returns the objective there.
    fn correct(&mut self, equations: &mut impl Equations, tolerance: f64) -> Option<f64> {
        let count = self.left.len();
        let mut last = f64::INFINITY;
        for _ in 0..CORRECTIONS {
            let objective = self.evaluate_next(equations);
            let most = self.next_left.iter().fold(0.0, |most: f64, left| most.max(left.abs()));
            let is_solved = most <= tolerance;
            // As exact as the first search leaves it, unless rounding is in the way.
            if is_solved && (most <= 1e-4 * tolerance || most > 0.25 * last) {
                return Some(objective);
            }
            if !most.is_finite() || most > 2.0 * last {
                return None;
            }
            last = most;
            let columns = self.free.iter().map(|unknown| &self.slopes[unknown * count..][..count]);
            let some = &mut self.some[..self.free.len()];
            self.dense.damped(columns, &self.next_left, DAMPING, some);
            for (unknown, by) in self.free.iter().zip(some) {
                let next = self.next[*unknown] + *by;
                self.next[*unknown] = within(next, self.lower[*unknown], self.upper[*unknown]);
            }
        }
        None
    }
}
