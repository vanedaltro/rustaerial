//! What a linearisation gives.

use std::ops::{Index, IndexMut};

use super::eigen::{Mode, eigenvalues};
use crate::TrimError;

/// A matrix of numbers.
#[derive(Clone, Debug, PartialEq)]
pub struct Matrix {
    rows: usize,
    columns: usize,
    values: Vec<f64>,
}

impl Matrix {
    /// With zeros everywhere.
    #[must_use]
    pub fn zero(rows: usize, columns: usize) -> Self {
        Self { rows, columns, values: vec![0.0; rows * columns] }
    }

    /// With ones from the upper left to the lower right.
    #[must_use]
    pub fn identity(size: usize) -> Self {
        let mut one = Self::zero(size, size);
        for place in 0..size {
            one[(place, place)] = 1.0;
        }
        one
    }

    /// How many rows it has.
    #[must_use]
    pub fn rows(&self) -> usize {
        self.rows
    }

    /// How many columns it has.
    #[must_use]
    pub fn columns(&self) -> usize {
        self.columns
    }

    /// Its numbers, row after row.
    #[must_use]
    pub fn values(&self) -> &[f64] {
        &self.values
    }

    /// The numbers of a row. Empty if there is none with this number.
    #[must_use]
    pub fn row(&self, row: usize) -> &[f64] {
        self.values.get(row * self.columns..(row + 1) * self.columns).unwrap_or_default()
    }

    /// The product of two matrices. The first has as many columns as the other has rows.
    fn times(&self, other: &Self) -> Self {
        let mut product = Self::zero(self.rows, other.columns);
        for row in 0..self.rows {
            for (middle, left) in self.row(row).iter().enumerate() {
                if *left != 0.0 {
                    for (column, right) in other.row(middle).iter().enumerate() {
                        product[(row, column)] += left * right;
                    }
                }
            }
        }
        product
    }
}

impl Index<(usize, usize)> for Matrix {
    type Output = f64;

    fn index(&self, (row, column): (usize, usize)) -> &f64 {
        &self.values[row * self.columns..][..self.columns][column]
    }
}

impl IndexMut<(usize, usize)> for Matrix {
    fn index_mut(&mut self, (row, column): (usize, usize)) -> &mut f64 {
        &mut self.values[row * self.columns..][..self.columns][column]
    }
}

/// A state, input or output of a linear model.
#[derive(Clone, Debug, PartialEq)]
pub struct Signal {
    /// Its name.
    pub name: String,
    /// Its unit. Empty if it has none.
    pub unit: String,
    /// Its value where the model was computed, in this unit. Ways and tilts count from there, so
    /// they are zero.
    pub value: f64,
}

/// How good a column of the matrices is.
///
/// Each comes from differences with steps of several sizes. The one is taken that changes least
/// when the step becomes four times smaller: with larger steps the curves of the forces show, and
/// with smaller ones the rounding.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Check {
    /// The size of the step, in SI units.
    pub step: f64,
    /// How much the column changed from the larger step to this one, as a share of its largest
    /// number. An estimate of its error, from above for smooth forces.
    pub error: f64,
    /// How much the change to one side differs from that to the other, in the same way. Near zero
    /// for smooth forces. If it is large, the state is at the corner of a table or at a limit,
    /// where no linear model is right, and the matrices have the mean of both sides.
    pub corner: f64,
}

/// A linear model. [The module](crate::linear) says what it means.
#[derive(Clone, Debug, PartialEq)]
pub struct LinearModel {
    /// The time from step to step in seconds. `None` for a model in continuous time.
    pub timestep: Option<f64>,
    /// Its states.
    pub states: Vec<Signal>,
    /// Its inputs.
    pub inputs: Vec<Signal>,
    /// Its outputs.
    pub outputs: Vec<Signal>,
    /// What the states do to their own change.
    pub a: Matrix,
    /// What the inputs do to it.
    pub b: Matrix,
    /// What outputs show of the states.
    pub c: Matrix,
    /// What they show of the inputs at once.
    pub d: Matrix,
    /// How fast each state changes where the model was computed, or by how much in a step. In a
    /// steady state this is zero, and only then the matrices alone say what the vehicle does.
    pub drift: Vec<f64>,
    /// How good the columns for the states are, and then those for the inputs.
    pub checks: Vec<Check>,
}

/// So long that Taylor's series of the exponential needs few terms.
const SHORT: f64 = 0.5;
/// So many that the first one that is left out is below the rounding: 0.5^17 / 17! = 2e-20.
const TERMS: u32 = 16;

impl LinearModel {
    /// How its free motion goes: a mode for each real eigenvalue, and one for each pair of complex
    /// ones, the slowest first.
    ///
    /// # Errors
    ///
    /// See [`eigenvalues`].
    pub fn modes(&self) -> Result<Vec<Mode>, TrimError> {
        let values = eigenvalues(&self.a)?;
        let upper = values.into_iter().filter(|[_, imaginary]| *imaginary >= 0.0);
        let mut modes: Vec<_> = upper.map(|value| Mode::new(value, self.timestep)).collect();
        modes.sort_by(|a, b| a.frequency.total_cmp(&b.frequency));
        Ok(modes)
    }

    /// The model from step to step, for inputs that stay the same during each step, as those of a
    /// digital controller. It is exact for the linear model. One that goes in steps already is
    /// returned as it is.
    ///
    /// # Errors
    ///
    /// If the step is not above zero, or so long that the numbers become too large.
    pub fn sampled(&self, step: f64) -> Result<Self, TrimError> {
        if self.timestep.is_some() {
            return Ok(self.clone());
        }
        let (states, all) = (self.a.rows, self.a.rows + self.b.columns);
        // The inputs are states that stay as they are: C. F. Van Loan, "Computing integrals
        // involving the matrix exponential", IEEE Transactions on Automatic Control 23(3), 1978.
        let mut joined = Matrix::zero(all, all);
        for row in 0..states {
            let parts = self.a.row(row).iter().chain(self.b.row(row));
            for (column, value) in parts.enumerate() {
                joined[(row, column)] = value * step;
            }
        }
        let sum = |row| joined.row(row).iter().map(|value| value.abs()).sum::<f64>();
        let size = (0..all).map(sum).fold(0.0, f64::max);
        if !(step > 0.0 && size < 1e6) {
            return Err(TrimError::new(format!(
                "a step of {step} s is not possible; take one above zero that is not much longer \
                 than the slowest motion"
            )));
        }
        let mut halvings = 0;
        let mut scale = 1.0;
        while size * scale > SHORT {
            scale *= 0.5;
            halvings += 1;
        }
        joined.values.iter_mut().for_each(|value| *value *= scale);
        let mut sum = Matrix::identity(all);
        for term in (1..=TERMS).rev() {
            // Horner: 1 + X/1 (1 + X/2 (1 + ...))
            sum = joined.times(&sum);
            sum.values.iter_mut().for_each(|value| *value /= f64::from(term));
            (0..all).for_each(|place| sum[(place, place)] += 1.0);
        }
        for _ in 0..halvings {
            sum = sum.times(&sum);
        }
        if !sum.values.iter().all(|value| value.is_finite()) {
            return Err(TrimError::new(format!(
                "in a step of {step} s the motion grows without limit; take a shorter one"
            )));
        }
        let mut sampled = self.clone();
        sampled.timestep = Some(step);
        for row in 0..states {
            let (a, b) = sum.row(row).split_at(states);
            sampled.a.values[row * states..][..states].copy_from_slice(a);
            sampled.b.values[row * b.len()..][..b.len()].copy_from_slice(b);
        }
        // Only for a start that is steady: a drift is an input that stays.
        sampled.drift.iter_mut().for_each(|rate| *rate *= step);
        Ok(sampled)
    }
}
