//! Filters that turn white noise into turbulence.
//!
//! The gust along a path is the sum of up to three parts. Each fades out with the distance, and
//! noise drives all of them. A step of a filter is exact for any distance: it keeps a share of
//! the parts and adds normal random numbers with the covariance that the noise on the way has.
//! So the strength and the spectrum do not depend on the length of a step, as they do with the
//! usual approximations. Lengths are shares of the length of the turbulence, and the strength is
//! one.

use rustaerial_math::Real;

/// How the gust along or across the path depends on the noise.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Shape {
    /// The spectrum of Dryden along the path: `1 / (1 + s)`.
    DrydenAlong,
    /// Across the path: `(1 + sqrt(3) s) / (1 + s)^2`.
    DrydenAcross,
    /// The spectrum of von Kármán along the path. It has no exact filter of this kind.
    /// The usual stand-in is `(1 + 0.25 s) / (1 + 1.357 s + 0.1987 s^2)`.
    VonKarmanAlong,
    /// Across the path, `(1 + 2.7478 s + 0.3398 s^2) / (1 + 2.9958 s + 1.9754 s^2 + 0.1539 s^3)`.
    VonKarmanAcross,
}

/// A step of a filter. The next part `i` is the sum of `keep[i][j] * part[j]` and
/// `noise[i][j] * normal[j]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Filter<T> {
    pub keep: [[T; 3]; 3],
    pub noise: [[T; 3]; 3],
}

/// So far that nothing is left of what was before. A step of this length begins the turbulence,
/// because it gives what the noise of all time before has made.
pub(super) const FAR: f64 = 1e4;

// How fast the parts fade out and how strong the noise drives each, from the fractions above.
// The strengths are scaled by 2 % so that the variance is one; a test multiplies them out again.
const ALONG: [[f64; 2]; 3] =
    [[0.8403154269119582, 1.1094314574102386], [5.989075614859557, 0.6984061248038113], [1.0, 0.0]];
const ACROSS: [[f64; 2]; 3] = [
    [0.48010621319320934, -0.20373033972560659],
    [1.214821158639554, 1.6681245409303347],
    [11.140680165529162, 0.7863254777226166],
];

impl<T: Real> Filter<T> {
    /// A step over this distance.
    pub fn new(shape: Shape, distance: T) -> Self {
        let far = T::from_f64(FAR);
        let distance = distance.select_less(far, distance, far);
        match shape {
            Shape::DrydenAlong => {
                parts(&[[1.0, std::f64::consts::SQRT_2], [1.0, 0.0], [1.0, 0.0]], distance)
            }
            Shape::DrydenAcross => dryden_across(distance),
            Shape::VonKarmanAlong => parts(&ALONG, distance),
            Shape::VonKarmanAcross => parts(&ACROSS, distance),
        }
    }

    /// The parts after this step.
    #[inline]
    pub fn step(&self, parts: [T; 3], normals: [T; 3]) -> [T; 3] {
        let sum = |row: &[T; 3], by: &[T; 3]| row[0] * by[0] + row[1] * by[1] + row[2] * by[2];
        std::array::from_fn(|part| sum(&self.keep[part], &parts) + sum(&self.noise[part], &normals))
    }
}

/// What is missing to one in `e ^ -distance`.
pub(super) fn lost<T: Real>(distance: T) -> T {
    -(-distance).exp_m1()
}

/// A filter whose parts do not drive each other.
fn parts<T: Real>(parts: &[[f64; 2]; 3], distance: T) -> Filter<T> {
    let mut keep = [[T::ZERO; 3]; 3];
    let mut covariance = [[T::ZERO; 3]; 3];
    for (i, [rate, gain]) in parts.iter().enumerate() {
        keep[i][i] = (-(distance * T::from_f64(*rate))).exp();
        for (j, [other_rate, other_gain]) in parts.iter().enumerate().take(i + 1) {
            let rates = rate + other_rate;
            covariance[i][j] =
                T::from_f64(gain * other_gain / rates) * lost(distance * T::from_f64(rates));
        }
    }
    Filter { keep, noise: root(covariance) }
}

/// Both poles are the same here, so the first part drives the second.
fn dryden_across<T: Real>(distance: T) -> Filter<T> {
    let n = T::from_f64;
    let first = 3.0_f64.sqrt();
    let second = 1.0 - first;
    let left = (-distance).exp();
    let (twice, left_twice) = (T::TWO * distance, left * left);
    // The integrals of e^-2x, x e^-2x and x^2 e^-2x over the way.
    let missing = lost(twice);
    let plain = T::HALF * missing;
    let linear = n(0.25) * (missing - twice * left_twice);
    let squared = n(0.25) * (missing - twice * left_twice * (T::ONE + distance));
    let zero = T::ZERO;
    Filter {
        keep: [
            [left, zero, zero],
            [n(second / first) * distance * left, left, zero],
            // A part that another kind of turbulence has left behind fades out as well.
            [zero, zero, left],
        ],
        noise: root([
            [n(first * first) * plain, zero, zero],
            [n(first * second) * linear, n(second * second) * squared, zero],
            [zero; 3],
        ]),
    }
}

/// The lower triangle whose product with its transpose is this matrix, of which only the lower
/// triangle counts. After a short way the parts have nearly the same noise, and what
/// rounding leaves below zero is zero.
fn root<T: Real>(matrix: [[T; 3]; 3]) -> [[T; 3]; 3] {
    let positive = |value: T| T::ZERO.select_less(value, value, T::ZERO);
    let over = |value: T, by: T| if by > T::ZERO { value / by } else { T::ZERO };
    let mut root = [[T::ZERO; 3]; 3];
    root[0][0] = positive(matrix[0][0]).sqrt();
    root[1][0] = over(matrix[1][0], root[0][0]);
    root[2][0] = over(matrix[2][0], root[0][0]);
    root[1][1] = positive(matrix[1][1] - root[1][0] * root[1][0]).sqrt();
    root[2][1] = over(matrix[2][1] - root[2][0] * root[1][0], root[1][1]);
    root[2][2] = positive(matrix[2][2] - root[2][0] * root[2][0] - root[2][1] * root[2][1]).sqrt();
    root
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL: [Shape; 4] =
        [Shape::DrydenAlong, Shape::DrydenAcross, Shape::VonKarmanAlong, Shape::VonKarmanAcross];

    type Matrix = [[f64; 3]; 3];

    fn product(a: &Matrix, b: &Matrix) -> Matrix {
        std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
    }

    fn transposed(a: &Matrix) -> Matrix {
        std::array::from_fn(|i| std::array::from_fn(|j| a[j][i]))
    }

    fn total(matrix: &Matrix) -> f64 {
        matrix.iter().flatten().sum()
    }

    /// The covariance of the parts when the turbulence has always been there.
    fn steady(shape: Shape) -> Matrix {
        let noise = Filter::<f64>::new(shape, FAR).noise;
        product(&noise, &transposed(&noise))
    }

    /// The covariance of the gusts at two places is the transform of the spectrum. Dryden's
    /// have closed forms, and the filters have these for every length of a step. No random
    /// number takes part, so this holds without any luck.
    #[test]
    fn dryden_has_the_strength_and_covariance_of_the_specification() {
        for (shape, covariance) in [
            (Shape::DrydenAlong, (|x: f64| (-x).exp()) as fn(f64) -> f64),
            (Shape::DrydenAcross, |x: f64| (-x).exp() * (1.0 - 0.5 * x)),
        ] {
            let steady = steady(shape);
            assert!((total(&steady) - 1.0).abs() < 1e-14, "{shape:?}");
            for distance in [1e-6, 1e-3, 0.1, 0.7, 3.0, 20.0] {
                let Filter { keep, .. } = Filter::<f64>::new(shape, distance);
                let mut parts = steady;
                for steps in 1..=5 {
                    parts = product(&keep, &parts);
                    let expected = covariance(distance * f64::from(steps));
                    let found = total(&parts);
                    assert!((found - expected).abs() < 1e-13, "{shape:?} {distance} {found}");
                }
            }
        }
    }

    /// A step of any length leaves the strength as it is, also with 32 bits.
    #[test]
    fn a_step_keeps_the_strength() {
        for shape in ALL {
            let steady = steady(shape);
            for distance in [0.0, 1e-7, 1e-4, 0.02, 1.0, 50.0, f64::INFINITY] {
                let after = |keep: &Matrix, noise: &Matrix| {
                    let kept = product(&product(keep, &steady), &transposed(keep));
                    total(&kept) + total(&product(noise, &transposed(noise)))
                };
                let Filter { keep, noise } = Filter::<f64>::new(shape, distance);
                assert!((after(&keep, &noise) - 1.0).abs() < 1e-14, "{shape:?} {distance}");
                #[allow(clippy::cast_possible_truncation, reason = "these are the 32 bits")]
                let Filter { keep, noise } = Filter::<f32>::new(shape, distance as f32);
                let wide = |matrix: [[f32; 3]; 3]| matrix.map(|row| row.map(f64::from));
                let error = after(&wide(keep), &wide(noise)) - 1.0;
                // A step that is so short changes the strength only after as many steps as
                // there are in the whole length.
                assert!(error.abs() < 3e-7, "{shape:?} {distance} {error}");
            }
        }
    }

    /// The square of the filter at a wave number, which is the spectrum of its gusts.
    fn spectrum(parts: &[[f64; 2]; 3], x: f64) -> f64 {
        let (mut real, mut imaginary) = (0.0, 0.0);
        for [rate, gain] in parts {
            let size = rate * rate + x * x;
            real += gain * rate / size;
            imaginary -= gain * x / size;
        }
        (real * real + imaginary * imaginary) / std::f64::consts::PI
    }

    /// The usual filters, and how far they are from the spectrum that they stand for: at most
    /// 6 % over the two decades around the length of the turbulence.
    #[test]
    fn von_karman_follows_the_specification_over_two_decades() {
        let polynomial = |factors: &[f64], x: f64| {
            // Real and imaginary part at s = ix.
            let mut value = [0.0, 0.0];
            for factor in factors.iter().rev() {
                value = [factor - x * value[1], x * value[0]];
            }
            value[0] * value[0] + value[1] * value[1]
        };
        let text = include_str!("../../tests/data/turbulence.csv");
        let mut count = 0;
        for line in text.lines().filter_map(|line| line.strip_prefix("spectrum ")) {
            let numbers: Vec<f64> = line.split(' ').map(|number| number.parse().unwrap()).collect();
            let x = numbers[0];
            let fraction = polynomial(&[1.0, 0.25], x) / polynomial(&[1.0, 1.357, 0.1987], x);
            let scale = spectrum(&ALONG, x) / fraction;
            assert!((scale / (2.0 / 0.968_713_735_8 / std::f64::consts::PI) - 1.0).abs() < 1e-9);
            let fraction = polynomial(&[1.0, 2.7478, 0.3398], x)
                / polynomial(&[1.0, 2.9958, 1.9754, 0.1539], x);
            let scale = spectrum(&ACROSS, x) / fraction;
            assert!((scale / (1.0 / 0.962_335_912_4 / std::f64::consts::PI) - 1.0).abs() < 1e-9);
            if (0.0999..10.01).contains(&x) {
                for (found, expected) in
                    [(spectrum(&ALONG, x), numbers[3]), (spectrum(&ACROSS, x), numbers[4])]
                {
                    assert!((found / expected - 1.0).abs() < 0.062, "{x}: {found} {expected}");
                }
                count += 1;
            }
        }
        assert_eq!(count, 13);
    }
}
