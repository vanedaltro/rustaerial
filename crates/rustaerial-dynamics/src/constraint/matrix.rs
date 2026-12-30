//! Symmetric matrices with one row for each velocity, and their factors.
//!
//! Only the part from the diagonal to the last velocity that a row is coupled with is
//! stored and used. The equations are solved from the last velocity to the first. In a
//! tree the last are those of the leaves, which are coupled only with what carries them.
//! So the factor has no numbers where the branches of a tree, or bodies that do not touch
//! each other, have none.

use rustaerial_math::Real;

/// Where the numbers of a matrix are: row after row in one list, each from the diagonal
/// to the last velocity that it can ever be coupled with.
#[derive(Clone, Debug, Default)]
pub(super) struct Layout {
    /// Where each row begins, and at the end how many numbers there are.
    starts: Vec<usize>,
}

impl Layout {
    /// `last` is the last velocity that each can be coupled with.
    pub fn new(last: &[usize]) -> Self {
        let mut starts = vec![0; last.len() + 1];
        for (row, last) in last.iter().enumerate() {
            starts[row + 1] = starts[row] + last + 1 - row;
        }
        Self { starts }
    }

    /// How many numbers a matrix has.
    pub fn size(&self) -> usize {
        self.starts.last().copied().unwrap_or(0)
    }

    /// The place of a number. The row must not be larger than the column.
    #[inline]
    pub fn at(&self, row: usize, column: usize) -> usize {
        debug_assert!(row <= column && self.starts[row] + column - row < self.starts[row + 1]);
        self.starts[row] + column - row
    }

    /// The numbers of a row from the diagonal to the column `last`.
    #[inline]
    pub fn row<'a, T>(&self, matrix: &'a [T], row: usize, last: usize) -> &'a [T] {
        &matrix[self.starts[row]..][..=last - row]
    }

    /// `result = matrix * vector`. `sizes` gets the same with all signs positive, which
    /// tells how large the rounding errors can be.
    pub fn multiply<T: Real>(
        &self,
        matrix: &[T],
        last: &[usize],
        vector: &[T],
        result: &mut [T],
        sizes: &mut [T],
    ) {
        result.fill(T::ZERO);
        sizes.fill(T::ZERO);
        for (row, &last) in last.iter().enumerate() {
            let numbers = self.row(matrix, row, last);
            let own = vector[row];
            let (mut sum, mut size) = (numbers[0] * own, (numbers[0] * own).abs());
            for (offset, &number) in numbers.iter().enumerate().skip(1) {
                let column = row + offset;
                let (here, there) = (number * vector[column], number * own);
                sum += here;
                size += here.abs();
                result[column] += there;
                sizes[column] += there.abs();
            }
            result[row] += sum;
            sizes[row] += size;
        }
    }

    /// Replaces a positive definite matrix `H` by its factor: `H = U U'`, where `U` has
    /// numbers only from the diagonal on. In place of its diagonal is one divided by it.
    pub fn factor<T: Real>(&self, matrix: &mut [T], last: &[usize]) {
        for row in (0..last.len()).rev() {
            let (own, below) = matrix[self.starts[row]..].split_at_mut(last[row] + 1 - row);
            // The rest of the list begins with what this row has besides.
            let begin = self.starts[row] + own.len();
            for column in (row + 1..=last[row]).rev() {
                let shared = last[row].min(last[column]) - column;
                let other = &below[self.starts[column] - begin..][..=shared];
                let offset = column - row;
                let sum = dot(&own[offset + 1..][..shared], &other[1..]);
                own[offset] = (own[offset] - sum) * other[0];
            }
            let (diagonal, others) = (own[0], &own[1..]);
            let left = diagonal - dot(others, others);
            // What is less than this is only rounding. A larger number gives a shorter way,
            // but still one along which the cost falls.
            let least = diagonal * T::EPSILON * T::from_f64(8.0);
            own[0] = T::ONE / left.select_less(least, least, left).sqrt();
        }
    }

    /// Solves `H x = values` with the factor of `H`, in place.
    pub fn solve<T: Real>(&self, factor: &[T], last: &[usize], values: &mut [T]) {
        for (row, &last) in last.iter().enumerate().rev() {
            let own = self.row(factor, row, last);
            let sum = dot(&own[1..], &values[row + 1..=last]);
            values[row] = (values[row] - sum) * own[0];
        }
        for (row, &last) in last.iter().enumerate() {
            let own = self.row(factor, row, last);
            let value = values[row] * own[0];
            values[row] = value;
            for (to, number) in values[row + 1..=last].iter_mut().zip(&own[1..]) {
                *to -= *number * value;
            }
        }
    }
}

/// Four sums at once, which the processor can do at the same time.
pub(super) fn dot<T: Real>(a: &[T], b: &[T]) -> T {
    let ((parts, rest), (others, other_rest)) = (a.as_chunks::<4>(), b.as_chunks::<4>());
    let rest = rest.iter().zip(other_rest).fold(T::ZERO, |sum, (a, b)| sum + *a * *b);
    let mut sums = [T::ZERO; 4];
    for (a, b) in parts.iter().zip(others) {
        for i in 0..4 {
            sums[i] += a[i] * b[i];
        }
    }
    (sums[0] + sums[1]) + (sums[2] + sums[3]) + rest
}

#[cfg(test)]
mod tests {
    use rustaerial_math::Random;

    use super::*;

    /// Random matrices with random couplings: the solution fits the equations.
    #[test]
    fn the_solution_fits_the_equations() {
        for case in 0..200 {
            let mut random = Random::new(3, case, 0, 0);
            let mut next = || random.uniform::<f64>();
            let count = 1 + case as usize % 12;
            let pick = |from: usize, share: f64| {
                // Between `from` and the last one.
                (from..count).find(|_| share < 0.3).unwrap_or(count - 1)
            };
            let widest: Vec<_> = (0..count).map(|row| pick(row, next())).collect();
            let last: Vec<_> = widest.iter().enumerate().map(|(r, w)| r.max(w - w % 2)).collect();
            let layout = Layout::new(&widest);
            let mut matrix = vec![f64::NAN; layout.size()];
            let mut sums = vec![0.1; count];
            for row in 0..count {
                for column in row + 1..=last[row] {
                    let value = 2.0 * next() - 1.0;
                    matrix[layout.at(row, column)] = value;
                    sums[row] += value.abs();
                    sums[column] += value.abs();
                }
            }
            for row in 0..count {
                matrix[layout.at(row, row)] = sums[row];
            }
            let expected: Vec<_> = (0..count).map(|_| next() - 0.5).collect();
            let (mut values, mut sizes) = (vec![0.0; count], vec![0.0; count]);
            layout.multiply(&matrix, &last, &expected, &mut values, &mut sizes);
            assert!(values.iter().zip(&sizes).all(|(value, size)| value.abs() <= size + 1e-15));
            layout.factor(&mut matrix, &last);
            layout.solve(&matrix, &last, &mut values);
            for (value, expected) in values.iter().zip(&expected) {
                assert!((value - expected).abs() < 1e-12, "{case}: {value} {expected}");
            }
        }
    }
}
