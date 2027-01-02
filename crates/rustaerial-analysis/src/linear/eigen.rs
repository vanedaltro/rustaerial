//! Eigenvalues of small matrices, and what they say about motion.

use super::model::Matrix;
use crate::TrimError;

/// A way in which a linear model moves by itself.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mode {
    /// The eigenvalue: its real and its imaginary part. The latter is not below zero, and a mode
    /// that swings has the conjugate one too.
    pub value: [f64; 2],
    /// How fast it grows: after this many seconds turned around, it is 2.7 times as large. Below
    /// zero if it dies out. In a model from step to step, this and all below are those of the
    /// continuous motion that the steps show.
    pub growth: f64,
    /// How fast it swings, in rad/s. Zero if it does not.
    pub swing: f64,
    /// Its natural frequency in rad/s, which it would have without damping. For one that does not
    /// swing, how fast it grows or dies out.
    pub frequency: f64,
    /// The share of the critical damping, above zero if it dies out: 1 if it does not swing, 0 if
    /// it swings for ever, -1 if it only grows. 0 for one that stays as it is.
    pub damping: f64,
}

impl Mode {
    /// From an eigenvalue of a model in continuous time, or of one with steps of this length.
    #[must_use]
    pub fn new(value: [f64; 2], timestep: Option<f64>) -> Self {
        let [real, imaginary] = value;
        let [growth, swing] = match timestep {
            None => value,
            Some(step) => [real.hypot(imaginary).ln() / step, imaginary.atan2(real) / step],
        };
        let frequency = growth.hypot(swing);
        let damping = if frequency == 0.0 {
            0.0
        } else if growth.is_infinite() {
            1.0
        } else {
            -growth / frequency
        };
        Self { value, growth, swing, frequency, damping }
    }
}

/// The most rounds to balance a matrix.
const ROUNDS: usize = 60;
/// The most rounds for all eigenvalues together, for each row. Mostly two are enough, but a matrix
/// with hundreds of eigenvalues near zero needs many for a few of them, and then none for others.
const ROUNDS_FOR_ROW: usize = 10;
/// The largest matrix. The time grows with the third power of the size: this one takes a second or
/// two, in which nobody can stop it.
pub(super) const LARGEST: usize = 600;

/// The eigenvalues of a square matrix, each with its real and its imaginary part. Conjugate ones
/// come one after the other.
///
/// By the double steps of Francis with balancing: G. H. Golub and C. F. Van Loan, *Matrix
/// Computations*, 4th edition, 2013, sections 7.4 and 7.5.
///
/// # Errors
///
/// If the matrix is not square, is larger than 600, or has numbers that are not finite.
pub fn eigenvalues(matrix: &Matrix) -> Result<Vec<[f64; 2]>, TrimError> {
    let size = matrix.rows();
    if size != matrix.columns() || size > LARGEST {
        return Err(TrimError::new(format!(
            "a matrix with {size} rows and {} columns has no eigenvalues that can be computed: it \
             has to be square with at most {LARGEST} rows",
            matrix.columns()
        )));
    }
    if !matrix.values().iter().all(|value| value.is_finite()) {
        return Err(TrimError::new("a matrix with numbers that are not finite has no eigenvalues"));
    }
    let mut rest = matrix.clone();
    let mut found = Vec::with_capacity(size);
    let parts = isolate(&mut rest, &mut found);
    balance(&mut rest, &parts);
    let mut small = Matrix::zero(parts.len(), parts.len());
    for (row, from) in parts.iter().enumerate() {
        for (column, other) in parts.iter().enumerate() {
            small[(row, column)] = rest[(*from, *other)];
        }
    }
    reduce(&mut small);
    iterate(&mut small, &mut found)?;
    Ok(found)
}

/// Takes out the eigenvalues that can be read off: those of a state that only follows others, or
/// that no other follows, such as a place. Otherwise rounding would make a small circle of a few
/// that are zero together. Returns the numbers of the rest.
fn isolate(matrix: &mut Matrix, found: &mut Vec<[f64; 2]>) -> Vec<usize> {
    let mut rest: Vec<usize> = (0..matrix.rows()).collect();
    loop {
        let is_alone = |place: &usize| {
            let others = || rest.iter().filter(|other| *other != place);
            others().all(|other| matrix[(*place, *other)] == 0.0)
                || others().all(|other| matrix[(*other, *place)] == 0.0)
        };
        let Some(at) = rest.iter().position(is_alone) else { return rest };
        let place = rest.remove(at);
        found.push([matrix[(place, place)], 0.0]);
    }
}

/// Scales states so that rows and columns are of similar size, by powers of two, which are exact.
fn balance(matrix: &mut Matrix, parts: &[usize]) {
    for _ in 0..ROUNDS {
        let mut is_done = true;
        for &place in parts {
            let (mut row, mut column) = (0.0, 0.0);
            for &other in parts.iter().filter(|other| **other != place) {
                row += matrix[(place, other)].abs();
                column += matrix[(other, place)].abs();
            }
            if row == 0.0 || column == 0.0 {
                continue;
            }
            let exponent = ((row / column).log2() / 2.0).round().clamp(-500.0, 500.0);
            let scale = exponent.exp2();
            if scale == 1.0 || column * scale + row / scale > 0.95 * (column + row) {
                continue;
            }
            is_done = false;
            for &other in parts {
                matrix[(other, place)] *= scale;
                matrix[(place, other)] /= scale;
            }
        }
        if is_done {
            return;
        }
    }
}

/// The mirror that turns a vector into one along its first axis: the vector of Householder, and
/// what its products are multiplied with.
fn mirror<const N: usize>(mut vector: [f64; N]) -> Option<([f64; N], f64)> {
    let size = vector.iter().fold(0.0_f64, |most, value| most.max(value.abs()));
    if size == 0.0 {
        return None;
    }
    for value in &mut vector {
        *value /= size;
    }
    let length = vector.iter().map(|value| value * value).sum::<f64>().sqrt();
    vector[0] += if vector[0] < 0.0 { -length } else { length };
    let square: f64 = vector.iter().map(|value| value * value).sum();
    Some((vector, 2.0 / square))
}

/// Brings the matrix to the form of Hessenberg: zeros below the first diagonal under the main one.
fn reduce(matrix: &mut Matrix) {
    let size = matrix.rows();
    for column in 0..size.saturating_sub(2) {
        // By elimination with pivots, which needs half the work of mirrors.
        let largest = |a: &usize, b: &usize| {
            matrix[(*a, column)].abs().total_cmp(&matrix[(*b, column)].abs())
        };
        let Some(pivot) = (column + 1..size).max_by(largest) else { return };
        let first = column + 1;
        if matrix[(pivot, column)] == 0.0 {
            continue;
        }
        if pivot != first {
            for other in 0..size {
                let (a, b) = (matrix[(pivot, other)], matrix[(first, other)]);
                (matrix[(pivot, other)], matrix[(first, other)]) = (b, a);
            }
            for other in 0..size {
                let (a, b) = (matrix[(other, pivot)], matrix[(other, first)]);
                (matrix[(other, pivot)], matrix[(other, first)]) = (b, a);
            }
        }
        for row in first + 1..size {
            let share = matrix[(row, column)] / matrix[(first, column)];
            if share == 0.0 {
                continue;
            }
            for other in 0..size {
                let value = matrix[(first, other)];
                matrix[(row, other)] -= share * value;
            }
            matrix[(row, column)] = 0.0;
            for other in 0..size {
                let value = matrix[(other, row)];
                matrix[(other, first)] += share * value;
            }
        }
    }
}

/// Finds the eigenvalues of a matrix in the form of Hessenberg, from the end to the start.
fn iterate(matrix: &mut Matrix, found: &mut Vec<[f64; 2]>) -> Result<(), TrimError> {
    let mut end = matrix.rows();
    let mut rounds = 0;
    let mut left = ROUNDS + ROUNDS_FOR_ROW * end;
    while end > 0 {
        // The part at the end that hangs together.
        let mut start = end - 1;
        while start > 0 {
            let near = matrix[(start - 1, start - 1)].abs() + matrix[(start, start)].abs();
            let near = if near == 0.0 { 1.0 } else { near };
            if matrix[(start, start - 1)].abs() <= f64::EPSILON * near {
                matrix[(start, start - 1)] = 0.0;
                break;
            }
            start -= 1;
        }
        if end - start <= 2 {
            if end - start == 1 {
                found.push([matrix[(start, start)], 0.0]);
            } else {
                let at = |row, column| matrix[(start + row, start + column)];
                found.extend(of_two([[at(0, 0), at(0, 1)], [at(1, 0), at(1, 1)]]));
            }
            end = start;
            rounds = 0;
            continue;
        }
        rounds += 1;
        left = left
            .checked_sub(1)
            .ok_or_else(|| TrimError::new("the eigenvalues of this matrix could not be found"))?;
        double_step(matrix, start, end, rounds);
    }
    Ok(())
}

/// The eigenvalues of a matrix with two rows.
fn of_two([[a, b], [c, d]]: [[f64; 2]; 2]) -> [[f64; 2]; 2] {
    let (middle, half) = (f64::midpoint(a, d), (a - d) / 2.0);
    let square = half * half + b * c;
    if square < 0.0 {
        let imaginary = (-square).sqrt();
        return [[middle, imaginary], [middle, -imaginary]];
    }
    // The one further from zero first, and the other one from the determinant, so that it is
    // right too if it is small.
    let far = middle + if middle < 0.0 { -square.sqrt() } else { square.sqrt() };
    let near = if far == 0.0 { 0.0 } else { (a * d - b * c) / far };
    [[far, 0.0], [near, 0.0]]
}

/// A step of Francis on the part from `start` to `end`, which has at least three rows.
fn double_step(matrix: &mut Matrix, start: usize, end: usize, round: usize) {
    let at = |row: usize, column: usize| matrix[(row, column)];
    let last = end - 1;
    // The two eigenvalues at the end are those of [[x, .], [., y]], where `w` is the product of
    // the others, or something else if that goes round in circles.
    let (x, y, w) = if round.is_multiple_of(10) {
        let size = at(last, last - 1).abs() + at(last - 1, last - 2).abs();
        let middle = at(last, last) + 0.75 * size;
        (middle, middle, -0.4375 * size * size)
    } else {
        let others = at(last, last - 1) * at(last - 1, last);
        (at(last, last), at(last - 1, last - 1), others)
    };
    let begin = |row: usize| {
        let (a, b) = (at(row, row), at(row, row + 1));
        let (c, d) = (at(row + 1, row), at(row + 1, row + 1));
        // From differences, because eigenvalues can be much closer to each other than to zero, as
        // those of a model with small steps.
        let (x, y) = (x - a, y - a);
        let vector = [x * y - w + b * c, c * (d - a - x - y), c * at(row + 2, row + 1)];
        let size = vector.iter().map(|value| value.abs()).sum::<f64>();
        vector.map(|value| if size > 0.0 { value / size } else { value })
    };
    // As far down as the part above hardly notices it. What is chosen at the end would be lost in
    // rounding on its way through a place that is nearly zero, and it would never end.
    let (first, mut vector) = (start..end - 2)
        .rev()
        .map(|row| (row, begin(row)))
        .find(|(row, vector)| {
            *row == start || {
                let around = at(row - 1, row - 1).abs() + at(*row, *row).abs();
                let around = around + at(row + 1, row + 1).abs();
                let above = at(*row, row - 1).abs() * (vector[1].abs() + vector[2].abs());
                above <= f64::EPSILON * vector[0].abs() * around
            }
        })
        .unwrap_or_else(|| (start, begin(start)));
    for row in first..last {
        let count = (end - row).min(3);
        if row > first {
            vector = [0, 1, 2].map(|next| {
                if next < count { at_or_zero(matrix, row + next, row - 1) } else { 0.0 }
            });
        }
        if count == 2 {
            vector[2] = 0.0;
        }
        let Some((mirror, factor)) = mirror(vector) else { continue };
        for column in row.saturating_sub(1).max(start)..end {
            let sum: f64 = (0..count).map(|next| mirror[next] * matrix[(row + next, column)]).sum();
            for next in 0..count {
                matrix[(row + next, column)] -= factor * sum * mirror[next];
            }
        }
        for other in start..(row + 4).min(end) {
            let sum: f64 = (0..count).map(|next| mirror[next] * matrix[(other, row + next)]).sum();
            for next in 0..count {
                matrix[(other, row + next)] -= factor * sum * mirror[next];
            }
        }
        if row > start {
            for next in 1..count {
                matrix[(row + next, row - 1)] = 0.0;
            }
        }
    }
}

fn at_or_zero(matrix: &Matrix, row: usize, column: usize) -> f64 {
    if row < matrix.rows() { matrix[(row, column)] } else { 0.0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sorted(mut values: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
        values.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        values
    }

    fn matrix(rows: &[&[f64]]) -> Matrix {
        let mut matrix = Matrix::zero(rows.len(), rows.len());
        for (row, values) in rows.iter().enumerate() {
            for (column, value) in values.iter().enumerate() {
                matrix[(row, column)] = *value;
            }
        }
        matrix
    }

    /// Numbers from -0.5 to 0.5, always the same.
    fn random() -> impl FnMut() -> f64 {
        let mut random = 1_u64;
        move || {
            random = random.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695);
            #[expect(clippy::cast_precision_loss, reason = "random anyway")]
            let share = (random >> 11) as f64 / (1_u64 << 53) as f64;
            share - 0.5
        }
    }

    fn assert_near(found: Vec<[f64; 2]>, expected: &[[f64; 2]], most: f64) {
        let (found, expected) = (sorted(found), sorted(expected.to_vec()));
        assert_eq!(found.len(), expected.len());
        for (found, expected) in found.iter().zip(&expected) {
            let apart = (found[0] - expected[0]).hypot(found[1] - expected[1]);
            assert!(apart <= most, "{found:?} is not {expected:?}");
        }
    }

    #[test]
    fn a_companion_matrix_has_the_roots_of_its_polynomial() {
        // (x - 1)(x - 2)(x + 3)(x^2 + 2 x + 5) = x^5 + 2 x^4 - 2 x^3 - 8 x^2 - 23 x + 30
        let rows: [&[f64]; 5] = [
            &[-2.0, 2.0, 8.0, 23.0, -30.0],
            &[1.0, 0.0, 0.0, 0.0, 0.0],
            &[0.0, 1.0, 0.0, 0.0, 0.0],
            &[0.0, 0.0, 1.0, 0.0, 0.0],
            &[0.0, 0.0, 0.0, 1.0, 0.0],
        ];
        let expected = [[1.0, 0.0], [2.0, 0.0], [-3.0, 0.0], [-1.0, 2.0], [-1.0, -2.0]];
        assert_near(eigenvalues(&matrix(&rows)).expect("it has some"), &expected, 1e-13);
    }

    #[test]
    fn a_chain_of_integrators_has_exact_zeros() {
        // In another order than that of the chain, and with another state at its start.
        let rows: [&[f64]; 4] = [
            &[0.0, 0.0, 0.0, 9.81],
            &[1.0, 0.0, 0.0, 0.0],
            &[0.0, 0.0, -20.0, 0.0],
            &[0.0, 0.0, 3e7, 0.0],
        ];
        let expected = [[0.0, 0.0], [0.0, 0.0], [0.0, 0.0], [-20.0, 0.0]];
        assert_near(eigenvalues(&matrix(&rows)).expect("it has some"), &expected, 0.0);
    }

    #[test]
    fn a_cyclic_matrix_has_the_roots_of_unity() {
        // Its steps go round in circles without other shifts.
        for size in [3, 4, 7, 40] {
            let mut ring = Matrix::zero(size, size);
            for place in 0..size {
                ring[(place, (place + 1) % size)] = 1.0;
            }
            #[expect(clippy::cast_precision_loss, reason = "small")]
            let root = |place: usize| {
                let angle = std::f64::consts::TAU * place as f64 / size as f64;
                [angle.cos(), angle.sin()]
            };
            let found = eigenvalues(&ring).expect("it has some");
            for root in (0..size).map(root) {
                let near = |value: &[f64; 2]| (value[0] - root[0]).hypot(value[1] - root[1]);
                let nearest = found.iter().map(near).fold(f64::INFINITY, f64::min);
                assert!(nearest < 1e-13, "{size}: {root:?} {nearest}");
            }
        }
    }

    #[test]
    fn the_sums_of_powers_are_the_traces() {
        // Any matrix, without structure, and of very different units.
        let size = 30;
        let mut next = random();
        let mut wild = Matrix::zero(size, size);
        for row in 0..size {
            for column in 0..size {
                let scale = [1.0, 1e3, 1e-4][row % 3] / [1.0, 1e3, 1e-4][column % 3];
                wild[(row, column)] = next() * scale;
            }
        }
        let found = eigenvalues(&wild).expect("it has some");
        assert_eq!(found.len(), size);
        let trace: f64 = (0..size).map(|place| wild[(place, place)]).sum();
        let sum: f64 = found.iter().map(|value| value[0]).sum();
        assert!((trace - sum).abs() < 1e-12, "{trace} {sum}");
        let pairs = (0..size).flat_map(|row| (0..size).map(move |column| (row, column)));
        let square: f64 =
            pairs.map(|(row, column)| wild[(row, column)] * wild[(column, row)]).sum();
        let sum: f64 = found.iter().map(|value| value[0] * value[0] - value[1] * value[1]).sum();
        assert!((square - sum).abs() < 1e-11, "{square} {sum}");
    }

    #[test]
    fn many_eigenvalues_near_zero_are_found() {
        // Each row is a smooth hill, so that most of the matrix is hardly more than rounding. One
        // of its eigenvalues needs 81 rounds, and the others far fewer.
        let size = 300;
        let mut hills = Matrix::zero(size, size);
        #[expect(clippy::cast_precision_loss, reason = "small")]
        for row in 0..size {
            for column in 0..size {
                let (at, way) = (row as f64, row as f64 - column as f64);
                hills[(row, column)] = (-way * way / 20.0).exp() * (1.0 + 0.3 * (0.1 * at).sin());
            }
        }
        let found = eigenvalues(&hills).expect("it has some");
        assert_eq!(found.len(), size);
        let trace: f64 = (0..size).map(|place| hills[(place, place)]).sum();
        let sum: f64 = found.iter().map(|value| value[0]).sum();
        assert!((trace - sum).abs() < 1e-10, "{trace} {sum}");
    }

    #[test]
    fn very_small_steps_have_eigenvalues_near_one() {
        for (size, step) in [(20, 1e-9), (20, 1e-12), (60, 1e-14)] {
            let mut next = random();
            let mut steps = Matrix::zero(size, size);
            for row in 0..size {
                for column in 0..size {
                    steps[(row, column)] = step * next();
                }
                steps[(row, row)] += 1.0;
            }
            let found = eigenvalues(&steps).expect("it has some");
            // None is further from one than the largest sum of a row.
            #[expect(clippy::cast_precision_loss, reason = "small")]
            let most = step * size as f64;
            assert!(found.iter().all(|value| (value[0] - 1.0).hypot(value[1]) < most));
            let trace: f64 = (0..size).map(|place| steps[(place, place)] - 1.0).sum();
            let sum: f64 = found.iter().map(|value| value[0] - 1.0).sum();
            assert!((trace - sum).abs() < 1e-13, "{trace} {sum}");
        }
    }

    #[test]
    fn what_has_none_is_refused() {
        assert!(eigenvalues(&Matrix::zero(2, 3)).is_err());
        assert!(eigenvalues(&matrix(&[&[f64::NAN]])).is_err());
        assert_eq!(eigenvalues(&Matrix::zero(0, 0)).expect("it is square").len(), 0);
    }

    #[test]
    fn modes_are_the_same_in_steps() {
        let [growth, swing] = [-0.3, 2.0];
        let step = 0.05_f64;
        let size = (growth * step).exp();
        let value = [size * (swing * step).cos(), size * (swing * step).sin()];
        let (one, other) = (Mode::new([growth, swing], None), Mode::new(value, Some(step)));
        assert!((one.frequency - other.frequency).abs() < 1e-12);
        assert!((one.damping - other.damping).abs() < 1e-12);
        assert!((one.damping - 0.3 / 4.09_f64.sqrt()).abs() < 1e-15);
        assert!((Mode::new([0.0, 0.0], Some(step)).damping - 1.0).abs() < 1e-15);
        assert!(Mode::new([0.0, 0.0], None).damping.abs() < 1e-15);
    }
}
