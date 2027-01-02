//! Least squares for small full matrices, in memory that the caller gives.
//!
//! Matrices are stored column by column.

/// What is so much smaller than the largest column counts as zero.
const NEGLIGIBLE: f64 = 1e-11;

/// The sum of the products of two lists.
pub(super) fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// `y += a x`
fn add(a: f64, x: &[f64], y: &mut [f64]) {
    for (y, x) in y.iter_mut().zip(x) {
        *y += a * x;
    }
}

/// Memory for matrices with up to so many rows and columns.
#[derive(Clone, Debug)]
pub(super) struct Dense {
    matrix: Vec<f64>,
    right: Vec<f64>,
    factors: Vec<f64>,
    order: Vec<usize>,
}

impl Dense {
    pub fn new(rows: usize, columns: usize) -> Self {
        let height = rows + columns;
        Self {
            matrix: vec![0.0; height * columns],
            right: vec![0.0; height],
            factors: vec![0.0; columns],
            order: vec![0; columns],
        }
    }

    /// The `x` with the smallest `|A x + b|^2 + damping |x|^2`. A has the given `columns`, each as
    /// long as `b`.
    ///
    /// By Householder's reflections of A with the root of the damping below it, which keeps twice
    /// the digits that the normal equations would: G. H. Golub and C. F. Van Loan, *Matrix
    /// Computations*, 4th edition, sections 5.2 and 6.1.
    pub fn damped<'a>(
        &mut self,
        columns: impl ExactSizeIterator<Item = &'a [f64]>,
        b: &[f64],
        damping: f64,
        x: &mut [f64],
    ) {
        let (count, rows) = (columns.len(), b.len());
        let height = rows + count;
        let root = damping.sqrt();
        for (number, column) in columns.enumerate() {
            let own = &mut self.matrix[number * height..][..height];
            own[..rows].copy_from_slice(column);
            own[rows..].fill(0.0);
            own[rows + number] = root;
        }
        let right = &mut self.right[..height];
        right[..rows].copy_from_slice(b);
        right[rows..].fill(0.0);
        for pivot in 0..count {
            let (done, rest) = self.matrix[..height * count].split_at_mut((pivot + 1) * height);
            let own = &mut done[pivot * height + pivot..];
            let (diagonal, factor) = reflect(own);
            self.factors[pivot] = diagonal;
            for other in rest.chunks_exact_mut(height) {
                let other = &mut other[pivot..];
                add(-factor * dot(own, other), own, other);
            }
            let below = &mut right[pivot..];
            add(-factor * dot(own, below), own, below);
        }
        for row in (0..count).rev() {
            let known: f64 =
                (row + 1..count).map(|other| self.matrix[other * height + row] * x[other]).sum();
            let diagonal = self.factors[row];
            x[row] = if diagonal == 0.0 { 0.0 } else { -(right[row] + known) / diagonal };
        }
    }

    /// Directions of length one, upright to each other, along which no row of A changes. A has
    /// `rows` rows in `columns`, and the directions have as many numbers as it has columns. They
    /// are written one after the other. Returns how many there are.
    pub fn null_space<'a>(
        &mut self,
        columns: impl ExactSizeIterator<Item = &'a [f64]>,
        rows: usize,
        directions: &mut [f64],
    ) -> usize {
        // The rows of A become the columns of this matrix. What is upright to all of them is what
        // their reflections leave.
        let height = columns.len();
        for (number, column) in columns.enumerate() {
            for (row, value) in column[..rows].iter().enumerate() {
                self.matrix[row * height + number] = *value;
            }
        }
        for (place, order) in self.order.iter_mut().enumerate() {
            *order = place;
        }
        let matrix = &mut self.matrix[..height * rows];
        let (mut rank, mut largest) = (0, 0.0);
        while rank < rows.min(height) {
            // The longest first, so that what is left is small when the rest depends on these.
            let length = |column: usize| {
                let own = &matrix[column * height + rank..(column + 1) * height];
                dot(own, own)
            };
            let Some(longest) = (rank..rows).max_by(|a, b| length(*a).total_cmp(&length(*b)))
            else {
                break;
            };
            let size = length(longest).sqrt();
            largest = f64::max(largest, size);
            // False for NaN too, which ends it.
            let counts = size > NEGLIGIBLE * largest;
            if !counts {
                break;
            }
            for row in 0..height {
                matrix.swap(rank * height + row, longest * height + row);
            }
            let (done, rest) = matrix.split_at_mut((rank + 1) * height);
            let own = &mut done[rank * height + rank..];
            let (_, factor) = reflect(own);
            self.factors[rank] = factor;
            for other in rest.chunks_exact_mut(height) {
                let other = &mut other[rank..];
                add(-factor * dot(own, other), own, other);
            }
            rank += 1;
        }
        for (number, direction) in
            directions.chunks_exact_mut(height).take(height - rank).enumerate()
        {
            direction.fill(0.0);
            direction[rank + number] = 1.0;
            for pivot in (0..rank).rev() {
                let own = &matrix[pivot * height + pivot..(pivot + 1) * height];
                let below = &mut direction[pivot..];
                add(-self.factors[pivot] * dot(own, below), own, below);
            }
        }
        height - rank
    }
}

/// Makes the reflection that leaves only the first number of a column. The column becomes the
/// direction `v` of it. Returns that first number, and the factor `f` of `1 - f v v'`.
fn reflect(column: &mut [f64]) -> (f64, f64) {
    let size = dot(column, column).sqrt();
    if size == 0.0 {
        return (0.0, 0.0);
    }
    let first = if column[0] > 0.0 { -size } else { size };
    column[0] -= first;
    (first, 2.0 / dot(column, column))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn least_squares_fit_a_line() {
        // y = a + b t at t = 0, 1, 2, 3, with errors that no line follows.
        let (ones, times) = ([1.0; 4], [0.0, 1.0, 2.0, 3.0]);
        let values = [1.0 + 0.1, 3.0 - 0.3, 5.0 + 0.3, 7.0 - 0.1].map(|y: f64| -y);
        let mut found = [0.0; 2];
        let columns = [&ones[..], &times[..]];
        Dense::new(4, 2).damped(columns.into_iter(), &values, 0.0, &mut found);
        // These errors are upright to both columns.
        assert!((found[0] - 1.0).abs() < 1e-14, "{found:?}");
        assert!((found[1] - 2.0).abs() < 1e-14, "{found:?}");
    }

    #[test]
    fn damping_chooses_the_shortest_of_many_solutions() {
        // x + 2 y + 2 z = 9, whose nearest point to zero is (1, 2, 2).
        let columns = [[1.0], [2.0], [2.0]];
        let mut found = [0.0; 3];
        let columns = columns.iter().map(|column| &column[..]);
        Dense::new(1, 3).damped(columns, &[-9.0], 1e-16, &mut found);
        for (found, right) in found.iter().zip([1.0, 2.0, 2.0]) {
            assert!((found - right).abs() < 1e-12, "{found}");
        }
    }

    #[test]
    fn directions_without_change_are_found() {
        // The second row is twice the first, so two directions of three are left.
        let columns = [[1.0, 2.0], [2.0, 4.0], [-1.0, -2.0]];
        let mut directions = [0.0; 9];
        let given = columns.iter().map(|column| &column[..]);
        let count = Dense::new(2, 3).null_space(given, 2, &mut directions);
        assert_eq!(count, 2);
        let (a, b) = (&directions[..3], &directions[3..6]);
        for direction in [a, b] {
            assert!((dot(direction, direction) - 1.0).abs() < 1e-14);
            assert!(dot(direction, &[1.0, 2.0, -1.0]).abs() < 1e-14);
        }
        assert!(dot(a, b).abs() < 1e-14);
    }
}
