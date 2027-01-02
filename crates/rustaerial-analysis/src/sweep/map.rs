//! What a sweep has found.

use std::fmt::{self, Display, Formatter};

use super::grid::{Axis, Grid};
use super::in_parallel;
use crate::{Evaluator, Found, Outcome};

/// The steady states of a grid, and where there are none.
#[derive(Clone, Debug)]
pub struct Map {
    pub(super) grid: Grid,
    pub(super) points: Vec<Point>,
}

/// A point of a map.
#[derive(Clone, Debug)]
pub struct Point {
    /// Its values, in the order of the axes.
    pub values: Vec<f64>,
    /// What was found there.
    pub found: Found,
}

/// Whether a point has a steady state, and what is in the way if it has none.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mark<'a> {
    /// It has one.
    Steady,
    /// Something goes on changing, or the vehicle touches something or is tied to it: see [`Found::outcome`].
    Uncertain,
    /// This number would have to go beyond its limit. There can be more: see [`Found::limits`].
    Limit {
        /// The name of the number.
        name: &'a str,
        /// Whether it is the upper limit.
        is_upper: bool,
    },
    /// This number is at no limit but gives already the most that it can, such as the angle of
    /// attack in a stall.
    Most(&'a str),
    /// No limit would help.
    Nothing,
}

impl Point {
    /// Whether it has a steady state, and if not, by which limit.
    #[must_use]
    pub fn mark(&self) -> Mark<'_> {
        match self.found.outcome {
            Outcome::Steady => Mark::Steady,
            Outcome::Restless | Outcome::Touching | Outcome::Tied => Mark::Uncertain,
            Outcome::NotFound => match self.found.limiting() {
                Some(value) => match value.limit {
                    Some(is_upper) => Mark::Limit { name: &value.name, is_upper },
                    None => Mark::Most(&value.name),
                },
                None => Mark::Nothing,
            },
        }
    }
}

impl Display for Mark<'_> {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::Steady => f.write_str("steady"),
            Self::Uncertain => f.write_str("steady for a moment only"),
            Self::Limit { name, is_upper: true } => write!(f, "upper limit of {name}"),
            Self::Limit { name, is_upper: false } => write!(f, "lower limit of {name}"),
            Self::Most(name) => write!(f, "the most that {name} can give"),
            Self::Nothing => f.write_str("no steady state"),
        }
    }
}

impl Map {
    /// The axes of the sweep.
    #[must_use]
    pub fn axes(&self) -> &[Axis] {
        self.grid.axes()
    }

    /// All points. The last axis changes fastest.
    #[must_use]
    pub fn points(&self) -> &[Point] {
        &self.points
    }

    /// The point with these numbers of values, one for each axis.
    #[must_use]
    pub fn at(&self, indices: &[usize]) -> Option<&Point> {
        self.points.get(self.grid.point(indices)?)
    }

    /// Where steady flight is possible along an axis, while the others stay at the values of
    /// `indices`: the first and the last value of each stretch. So for a map over speed and
    /// attitude, this gives the corridor of attitudes at a speed. The true ends are up to a step
    /// of the grid further out.
    ///
    /// Empty if there is no such axis or point.
    #[must_use]
    pub fn possible(&self, axis: usize, indices: &[usize]) -> Vec<[f64; 2]> {
        let mut stretches: Vec<[f64; 2]> = Vec::new();
        let Some(along) = self.axes().get(axis) else { return stretches };
        let mut indices = indices.to_vec();
        let mut is_inside = false;
        for (number, value) in along.values.iter().enumerate() {
            if let Some(index) = indices.get_mut(axis) {
                *index = number;
            }
            let is_steady = self.at(&indices).is_some_and(|point| point.found.is_steady());
            match stretches.last_mut() {
                Some(stretch) if is_steady && is_inside => stretch[1] = *value,
                _ if is_steady => stretches.push([*value; 2]),
                _ => {}
            }
            is_inside = is_steady;
        }
        stretches
    }

    /// Repeats an analysis at all steady points, such as a [linear model](crate::linear), on as
    /// many threads. The results are in the order of the points, with `None` for the others.
    ///
    /// Each thread has an evaluator of its own.
    pub fn analyse<R: Send>(
        &self,
        evaluator: &Evaluator<f64>,
        threads: usize,
        work: impl Fn(&mut Evaluator<f64>, &Point) -> R + Sync,
    ) -> Vec<Option<R>> {
        in_parallel(threads, &self.points, evaluator, |evaluator, point| {
            point.found.is_steady().then(|| work(evaluator, point))
        })
    }
}
