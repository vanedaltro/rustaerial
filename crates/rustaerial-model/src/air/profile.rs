//! How the steady wind changes with the height above the ground.

use rustaerial_math::Real;

use super::Plan;
use crate::builder::fits;

/// The factor between the steady wind at some height and the one that a model gives, which is
/// that at a reference height. The ground is at the height 0 of the world. Only the speed
/// changes, not the direction.
#[derive(Clone, Debug, Default, PartialEq)]
pub enum ProfileSpec {
    /// The same at every height, also below the ground.
    #[default]
    Uniform,
    /// `ln(z / roughness) / ln(height / roughness)`, and no wind at the height of the roughness
    /// and below. It holds for a steady strong wind over flat land, up to about 100 m.
    Logarithmic {
        /// The reference height in m.
        height: f64,
        /// The roughness length of the ground in m, such as 0.03 for grass. Below `height`.
        roughness: f64,
    },
    /// `(z / height) ^ exponent`, and no wind on the ground.
    Power {
        /// The reference height in m.
        height: f64,
        /// From 0 to 1, such as 1/7 over open land.
        exponent: f64,
    },
    /// Measured, with straight lines between the heights. Below the first height and above the
    /// last one it stays as it is there.
    Table {
        /// The heights in m, from the lowest to the highest.
        heights: Vec<f64>,
        /// The factor at each of them.
        shares: Vec<f64>,
    },
}

/// A [`ProfileSpec`] in a compiled model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Profile<T> {
    /// The same everywhere.
    Uniform,
    /// By the logarithm of the height.
    Logarithmic {
        /// The roughness length in m.
        roughness: T,
        /// One through the logarithm at the reference height.
        scale: T,
    },
    /// By a power of the height.
    Power {
        /// One through the reference height.
        scale: T,
        /// The power.
        exponent: T,
    },
    /// By a table in [`AirModel::numbers`](super::AirModel::numbers).
    Table {
        /// Where the heights begin. The factors follow them.
        first: usize,
        /// How many heights there are.
        count: usize,
    },
}

impl ProfileSpec {
    pub(super) fn check<T: Real>(&self) -> Result<(), String> {
        let problem = match self {
            Self::Uniform => return Ok(()),
            &Self::Logarithmic { height, roughness } => {
                let is_positive = fits::<T>(&[height, roughness]) && roughness > 0.0;
                // Closer together, 32 bits could not tell them apart.
                if is_positive && height >= 1.01 * roughness && T::from_f64(roughness) > T::ZERO {
                    return Ok(());
                }
                "the roughness must be above zero, and the height of the wind above the roughness"
            }
            &Self::Power { height, exponent } => {
                let is_positive = fits::<T>(&[height, 1.0 / height]) && height > 0.0;
                if is_positive && (0.0..=1.0).contains(&exponent) {
                    return Ok(());
                }
                "the height of the wind must be above zero, and the exponent from 0 to 1"
            }
            Self::Table { heights, shares }
                if heights.is_empty() || heights.len() != shares.len() =>
            {
                "the table needs as many factors as heights, and at least one"
            }
            Self::Table { heights, shares } => {
                // Rounding to 32 bits must not make two heights the same.
                let is_rising = heights.is_sorted_by(|a, b| T::from_f64(*a) < T::from_f64(*b));
                if !fits::<T>(heights) || !fits::<T>(shares) {
                    "the numbers of the table must be finite"
                } else if !is_rising {
                    "each height of the table must be above the one before"
                } else {
                    return Ok(());
                }
            }
        };
        Err(problem.into())
    }

    pub(super) fn compile<T: Real>(&self, plan: &mut Plan<T>) -> Profile<T> {
        let n = T::from_f64;
        match self {
            Self::Uniform => Profile::Uniform,
            &Self::Logarithmic { height, roughness } => Profile::Logarithmic {
                roughness: n(roughness),
                scale: n(1.0 / (height / roughness).ln()),
            },
            &Self::Power { height, exponent } => {
                Profile::Power { scale: n(1.0 / height), exponent: n(exponent) }
            }
            Self::Table { heights, shares } => {
                let first = plan.store(heights.iter().chain(shares).map(|number| n(*number))).start;
                Profile::Table { first, count: heights.len() }
            }
        }
    }
}

impl<T: Real> Profile<T> {
    /// The factor at a height in m above the ground. `numbers` are those of the
    /// [air](super::AirModel::numbers).
    #[inline]
    #[must_use]
    pub fn factor(&self, height: T, numbers: &[T]) -> T {
        match *self {
            Self::Uniform => T::ONE,
            Self::Logarithmic { roughness, .. } if height <= roughness => T::ZERO,
            Self::Logarithmic { roughness, scale } => (height / roughness).ln() * scale,
            Self::Power { .. } if height <= T::ZERO => T::ZERO,
            Self::Power { scale, exponent } => (height * scale).powf(exponent),
            Self::Table { first, count } => {
                let (heights, shares) = numbers[first..first + 2 * count].split_at(count);
                interpolate(heights, shares, height)
            }
        }
    }
}

/// The value of a table that rises along `places`, and stays the same beyond its ends.
fn interpolate<T: Real>(places: &[T], values: &[T], place: T) -> T {
    let next = places.partition_point(|other| *other <= place);
    if next == 0 {
        return values[0];
    }
    let (Some(high), Some(above)) = (places.get(next), values.get(next)) else {
        return values[values.len() - 1];
    };
    let (low, below) = (places[next - 1], values[next - 1]);
    below + (*above - below) * ((place - low) / (*high - low))
}
