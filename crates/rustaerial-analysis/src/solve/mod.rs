//! Solves small systems of equations within limits.
//!
//! The unknowns are scaled, so that one is a large change for each of them. Then
//!
//! 1. `least_squares.rs` looks for the smallest sum of squares of what is left of the equations,
//!    from the start that the caller gives, and from other points if that is not zero.
//! 2. If more unknowns are left than equations, `preference.rs` moves along the solutions to the
//!    one with the smallest objective.
//! 3. Both can end too early. `explore.rs` then goes on from other places.
//!
//! All memory is taken by [`Solver::new`], and every loop has a fixed most number of rounds.

mod dense;
mod explore;
mod least_squares;
mod preference;
#[cfg(test)]
mod tests;

use dense::Dense;
use rustaerial_model::Range;

/// What a [`Solver`] solves.
pub trait Equations {
    /// Writes what is left of each equation at `unknowns`, and returns the objective, which only
    /// matters if there are many solutions. `None` if something is not finite there.
    fn evaluate(&mut self, unknowns: &[f64], left: &mut [f64]) -> Option<f64>;
}

/// An unknown of a [`Solver`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Unknown {
    /// Where the search begins.
    pub start: f64,
    /// Its limits, which can be infinite.
    pub range: Range<f64>,
    /// What counts as a large change. Above zero.
    pub scale: f64,
}

/// How long a [`Solver`] searches.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Search {
    /// What may be left of each equation.
    pub tolerance: f64,
    /// The most rounds from each start. In one, each unknown is changed once.
    pub rounds: usize,
    /// From how many other points to begin if the first start finds no solution. Without any, the
    /// search also does not try single unknowns in other places.
    pub restarts: usize,
    /// From how many other solutions to go on to the best one, if there are many. Each can lead to
    /// another place where nothing near is better. Zero finds the one that the first leads to, and
    /// more than 16 are as 16.
    pub slides: usize,
}

impl Default for Search {
    fn default() -> Self {
        Self { tolerance: 1e-9, rounds: 60, restarts: 8, slides: 8 }
    }
}

/// How a search ended. The result is in [`Solver::unknowns`] and [`Solver::left`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ending {
    /// Whether all equations hold.
    pub is_solved: bool,
    /// The objective at the result.
    pub objective: f64,
    /// How many directions were free at the result, along which all equations hold.
    pub freedom: usize,
    /// Whether the objective has reached its smallest value near the result. Always true
    /// without freedom. A better one can be further away.
    pub is_best: bool,
    /// The number of the start that led here, from 0. One above those of all
    /// [restarts](Search::restarts) is for a single unknown in another place.
    pub start: usize,
    /// How often the equations were evaluated.
    pub evaluations: usize,
}

/// The memory of a search.
#[derive(Clone, Debug)]
pub struct Solver {
    dense: Dense,
    /// The unknowns, divided by their scale, with their limits and starts.
    at: Vec<f64>,
    lower: Vec<f64>,
    upper: Vec<f64>,
    scales: Vec<f64>,
    starts: Vec<f64>,
    /// What is left of the equations there, and the objective.
    left: Vec<f64>,
    objective: f64,
    /// How the equations and the objective change with each unknown, column by column.
    slopes: Vec<f64>,
    gradient: Vec<f64>,
    /// The result in the units of the caller.
    unknowns: Vec<f64>,
    /// The best result of all starts.
    best: (Vec<f64>, Vec<f64>, f64),
    /// For a step: the next point, what is left there, and lists for the calculation.
    next: Vec<f64>,
    next_left: Vec<f64>,
    other_left: Vec<f64>,
    step: Vec<f64>,
    shift: Vec<f64>,
    some: Vec<f64>,
    free: Vec<usize>,
    /// The unknowns that stay as they are for a while.
    is_held: Vec<bool>,
    bent: preference::Bent,
    /// The best of all solutions, and others that could lead to a better one.
    top: Vec<f64>,
    others: explore::Others,
    evaluations: usize,
}

impl Solver {
    /// Memory for this many unknowns and equations.
    #[must_use]
    pub fn new(unknowns: usize, equations: usize) -> Self {
        let (all, each) = (vec![0.0; unknowns], vec![0.0; equations]);
        // The multipliers of the equations are a problem with the two numbers exchanged.
        let most = unknowns.max(equations);
        Self {
            dense: Dense::new(most, most),
            at: all.clone(),
            lower: all.clone(),
            upper: all.clone(),
            scales: all.clone(),
            starts: all.clone(),
            left: each.clone(),
            objective: 0.0,
            slopes: vec![0.0; unknowns * equations],
            gradient: all.clone(),
            unknowns: all.clone(),
            best: (all.clone(), each.clone(), f64::INFINITY),
            next: all.clone(),
            next_left: each.clone(),
            other_left: each.clone(),
            step: all.clone(),
            shift: each,
            some: all.clone(),
            free: Vec::with_capacity(unknowns),
            is_held: vec![false; unknowns],
            top: all,
            others: explore::Others::new(unknowns),
            bent: preference::Bent::new(unknowns, equations),
            evaluations: 0,
        }
    }

    /// The result.
    #[must_use]
    pub fn unknowns(&self) -> &[f64] {
        &self.unknowns
    }

    /// What is left of each equation at the result.
    #[must_use]
    pub fn left(&self) -> &[f64] {
        &self.left
    }

    /// How the equation with this number changes at the result with the unknown with that
    /// number. Known after a search without a solution.
    #[must_use]
    pub fn slope(&self, equation: usize, unknown: usize) -> f64 {
        self.slopes[unknown * self.left.len() + equation] / self.scales[unknown]
    }

    /// For an unknown that is at a limit, how much the sum of squares of what is left would fall
    /// at first if the limit gave way, for each [scale](Unknown::scale). Zero for one that is at
    /// none, or that does not press against it: less than a millionth of what is left is rounding.
    /// Known after a search without a solution.
    #[must_use]
    pub fn pressure(&self, unknown: usize) -> f64 {
        let slope = 2.0 * dense::dot(self.column(unknown), &self.left);
        let is_pressing = self.is_at_end(unknown, slope) && slope.abs() > 1e-6 * self.cost();
        if is_pressing { slope.abs() } else { 0.0 }
    }

    /// Which limit an unknown is at, if it is at one. `true` for the upper one.
    #[must_use]
    pub fn limit(&self, unknown: usize) -> Option<bool> {
        if self.at[unknown] >= self.upper[unknown] {
            return Some(true);
        }
        (self.at[unknown] <= self.lower[unknown]).then_some(false)
    }

    /// Searches from the starts of the unknowns, which must be as many as in [`new`](Self::new).
    ///
    /// The same input gives the same result. If nothing solves the equations, the result is the
    /// point with the smallest sum of squares that was found.
    pub fn solve(
        &mut self,
        equations: &mut impl Equations,
        unknowns: &[Unknown],
        search: &Search,
    ) -> Ending {
        for (number, unknown) in unknowns.iter().enumerate() {
            let scale = if unknown.scale > 0.0 { unknown.scale } else { 1.0 };
            self.scales[number] = scale;
            self.lower[number] = unknown.range.lower / scale;
            self.upper[number] = unknown.range.upper / scale;
            self.starts[number] = unknown.start / scale;
        }
        self.evaluations = 0;
        self.is_held.fill(false);
        self.best.2 = f64::INFINITY;
        let mut start = 0;
        for number in 0..=search.restarts {
            self.begin(number);
            self.settle(equations, search);
            // The first counts also if nothing is finite there.
            if self.keep_best() || number == 0 {
                self.best.0.copy_from_slice(&self.at);
                self.best.1.copy_from_slice(&self.left);
                start = number;
            }
            if self.is_solved(search.tolerance) {
                break;
            }
            // What is near the first start comes before what is far away.
            if (number == 0 || number == search.restarts)
                && search.restarts > 0
                && self.probe(equations, search)
            {
                start = search.restarts + 1;
                break;
            }
        }
        self.at.copy_from_slice(&self.best.0);
        self.left.copy_from_slice(&self.best.1);
        // Also fills in the slopes, which tell about limits.
        self.evaluate_here(equations);
        self.find_slopes(equations, false);
        let is_solved = self.is_solved(search.tolerance);
        let (freedom, is_best) =
            if is_solved { self.prefer_all(equations, search) } else { (0, false) };
        for ((unknown, at), scale) in self.unknowns.iter_mut().zip(&self.at).zip(&self.scales) {
            *unknown = at * scale;
        }
        let (objective, evaluations) = (self.objective, self.evaluations);
        Ending { is_solved, objective, freedom, is_best, start, evaluations }
    }

    /// Goes to one of the starts. Those after the first fill the space between the limits evenly:
    /// M. Roberts, "The unreasonable effectiveness of quasirandom sequences", 2018. Without
    /// limits they are around the first, each further away than the one before.
    fn begin(&mut self, number: usize) {
        // The root of x^(d+1) = x + 1.
        let count = self.at.len();
        #[expect(clippy::cast_precision_loss, reason = "both are small")]
        let (power, number) = (1.0 / (count as f64 + 1.0), number as f64);
        let mut ratio = 2.0_f64;
        for _ in 0..40 {
            ratio = (1.0 + ratio).powf(power);
        }
        let mut share = 1.0;
        for place in 0..count {
            share /= ratio;
            let (lower, upper) = (self.lower[place], self.upper[place]);
            let start = self.starts[place];
            self.at[place] = if number == 0.0 {
                within(start, lower, upper)
            } else {
                let part = (0.5 + share * number).fract();
                let wide = 2.0 * number;
                let low = if lower.is_finite() { lower } else { upper.min(start + number) - wide };
                let high = if upper.is_finite() { upper } else { low + wide };
                low + part * (high - low)
            };
        }
    }

    fn is_solved(&self, tolerance: f64) -> bool {
        // The comparison is false for NaN.
        self.left.iter().all(|left| left.abs() <= tolerance)
    }

    /// How all equations change with an unknown.
    fn column(&self, unknown: usize) -> &[f64] {
        let count = self.left.len();
        &self.slopes[unknown * count..][..count]
    }

    /// Whether something that falls against `slope` is held by a limit.
    fn is_at_end(&self, unknown: usize, slope: f64) -> bool {
        (self.at[unknown] <= self.lower[unknown] && slope > 0.0)
            || (self.at[unknown] >= self.upper[unknown] && slope < 0.0)
    }

    /// Evaluates at the present point.
    fn evaluate_here(&mut self, equations: &mut impl Equations) {
        self.next.copy_from_slice(&self.at);
        let objective = self.evaluate_next(equations);
        self.left.copy_from_slice(&self.next_left);
        self.objective = objective;
    }

    /// Evaluates at the next point. What is not finite is as bad as it can be.
    fn evaluate_next(&mut self, equations: &mut impl Equations) -> f64 {
        self.evaluations += 1;
        for ((unknown, at), scale) in self.unknowns.iter_mut().zip(&self.next).zip(&self.scales) {
            *unknown = at * scale;
        }
        let objective = equations.evaluate(&self.unknowns, &mut self.next_left);
        objective.filter(|_| self.next_left.iter().all(|left| left.is_finite())).unwrap_or_else(
            || {
                self.next_left.fill(f64::INFINITY);
                f64::INFINITY
            },
        )
    }

    /// Finds how everything changes with each unknown, by differences: to one side, or with
    /// `both` to both, which is more exact and takes twice as long.
    fn find_slopes(&mut self, equations: &mut impl Equations, both: bool) {
        // Near the root of the rounding for one side and its cube root for both, which makes the
        // error of the difference as large as that of rounding.
        let size = if both { 1e-5 } else { 1e-7 };
        let count = self.left.len();
        for unknown in 0..self.at.len() {
            let here = self.at[unknown];
            self.next.copy_from_slice(&self.at);
            // Away from a limit that is near.
            let forward = if here + size > self.upper[unknown] { -size } else { size };
            let other = here - forward;
            let has_other = both && (self.lower[unknown]..=self.upper[unknown]).contains(&other);
            self.next[unknown] = here + forward;
            let mut objective = self.evaluate_next(equations);
            let (mut from, mut from_objective) = (here, self.objective);
            self.other_left.copy_from_slice(&self.left);
            if has_other {
                let ahead = objective;
                std::mem::swap(&mut self.next_left, &mut self.other_left);
                self.next[unknown] = other;
                from_objective = self.evaluate_next(equations);
                std::mem::swap(&mut self.next_left, &mut self.other_left);
                (from, objective) = (other, ahead);
            }
            let width = (here + forward) - from;
            // Where nothing can be computed beside it, it counts as level, and other steps are
            // tried.
            let level = |slope: f64| if slope.is_finite() { slope } else { 0.0 };
            let slopes = &mut self.slopes[unknown * count..][..count];
            for ((slope, next), before) in
                slopes.iter_mut().zip(&self.next_left).zip(&self.other_left)
            {
                *slope = level((next - before) / width);
            }
            self.gradient[unknown] = level((objective - from_objective) / width);
        }
    }
}

/// The nearest value within the limits. Without order among them, the lower one.
fn within(value: f64, lower: f64, upper: f64) -> f64 {
    value.min(upper).max(lower)
}
