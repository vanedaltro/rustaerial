use rustaerial_math::Real;

use crate::settings::{Settings, Value};
use crate::{Draw, EnvError};

/// What a number that differs between episodes can be. A task writes it as
///
/// - a number, which it always is;
/// - `[low, high]`: anything between, all equally likely;
/// - `{ mean = 1, deviation = 0.1 }`: a normal distribution. What would be outside of
///   `limits = [low, high]` is drawn again; they are 3 deviations from the mean if left out.
///
/// So there is always a least and a largest value, and a term can check that all are possible.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Distribution {
    /// Always this.
    Constant(f64),
    /// Between these two.
    Uniform([f64; 2]),
    /// A normal distribution without its ends.
    Normal {
        /// The mean, without the limits.
        mean: f64,
        /// The standard deviation, without the limits.
        deviation: f64,
        /// The least and the largest value.
        limits: [f64; 2],
    },
}

/// How often a value outside of the limits is drawn again before the nearest limit counts.
const TRIES: usize = 16;

impl Distribution {
    /// Reads a setting. No value may be outside of `possible`.
    ///
    /// # Errors
    ///
    /// When it is something else, or can give an impossible value.
    pub fn read(
        settings: &mut Settings,
        name: &str,
        default: impl Into<Value>,
        possible: [f64; 2],
    ) -> Result<Self, EnvError> {
        let default = default.into();
        let value = settings.value(name, Some(default.clone()))?;
        let read = match &value {
            Value::Number(number) => Some(Self::Constant(*number)),
            Value::List(list) => match list[..] {
                [Value::Number(low), Value::Number(high)] if low <= high => {
                    Some(Self::Uniform([low, high]))
                }
                _ => None,
            },
            Value::Table(table) => {
                let place = format!("{}: '{name}'", settings.place());
                let mut inner = Settings::new(place, table.clone());
                let mean = inner.number("mean", None)?;
                let deviation = inner.within("deviation", None, [0.0, f64::INFINITY])?;
                let around = [mean - 3.0 * deviation, mean + 3.0 * deviation];
                let limits = inner.numbers("limits", around)?;
                if !(limits[0]..=limits[1]).contains(&mean) {
                    return Err(inner.error("the mean must be between the limits"));
                }
                settings.complete(name, Value::Table(inner.finish()?));
                Some(Self::Normal { mean, deviation, limits })
            }
            _ => None,
        };
        let [least, most] = possible;
        let is_possible = |read: &Self| {
            let [low, high] = read.limits();
            low.is_finite() && high.is_finite() && least <= low && high <= most
        };
        read.filter(is_possible).ok_or_else(|| {
            let range = match (least.is_finite(), most.is_finite()) {
                (true, true) => format!(" from {least} to {most}"),
                (true, false) => format!(" of at least {least}"),
                _ => String::new(),
            };
            let wanted = format!(
                "a number, [low, high] or {{ mean, deviation, limits }}, with values{range}"
            );
            settings.wrong(name, &wanted, &value, Some(default))
        })
    }

    /// The least and the largest value.
    #[must_use]
    pub fn limits(&self) -> [f64; 2] {
        match *self {
            Self::Constant(value) => [value; 2],
            Self::Uniform(limits) | Self::Normal { limits, .. } => limits,
        }
    }

    /// Draws a value. A constant takes no random number.
    #[must_use]
    pub fn draw<T: Real>(&self, draw: &mut Draw) -> T {
        let n = T::from_f64;
        match *self {
            Self::Constant(value) => n(value),
            Self::Uniform(limits) => draw.uniform(limits.map(n)),
            Self::Normal { mean, deviation, limits: [low, high] } => {
                let mut value = n(mean);
                for _ in 0..TRIES {
                    value = n(mean) + n(deviation) * draw.normal::<T>();
                    if n(low) <= value && value <= n(high) {
                        return value;
                    }
                }
                let value = value.select_less(n(low), n(low), value);
                n(high).select_less(value, n(high), value)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::draw::Purpose;

    /// Many draws of what a text describes.
    fn draws(text: &str) -> Vec<f64> {
        let given = toml::from_str(text).unwrap();
        let mut settings = Settings::new("it", given);
        let any = [f64::NEG_INFINITY, f64::INFINITY];
        let distribution = Distribution::read(&mut settings, "x", 0.0, any).unwrap();
        assert!(settings.finish().is_ok());
        let of = |env| distribution.draw(&mut Draw::new(1, env, 0, Purpose::Random(0)));
        (0..100_000).map(of).collect()
    }

    #[allow(clippy::cast_precision_loss, reason = "there are few")]
    fn mean(values: &[f64], of: impl Fn(f64) -> f64) -> f64 {
        values.iter().map(|value| of(*value)).sum::<f64>() / values.len() as f64
    }

    /// The limits of the checks are 5 standard errors.
    #[test]
    fn draws_have_the_right_moments() {
        assert!(draws("x = 3").iter().all(|value| *value == 3.0));
        // The variance is (high - low)^2 / 12, and the fourth moment (high - low)^4 / 80.
        let uniform = draws("x = [2, 5]");
        assert!(uniform.iter().all(|value| (2.0..=5.0).contains(value)));
        assert!((mean(&uniform, |x| x) - 3.5).abs() < 5.0 * (0.75_f64 / 1e5).sqrt());
        let error = 5.0 * ((81.0 / 80.0 - 0.75 * 0.75) / 1e5_f64).sqrt();
        assert!((mean(&uniform, |x| (x - 3.5).powi(2)) - 0.75).abs() < error);
        // Cut at one deviation on both sides: with the density p and the distribution P of the
        // normal distribution the variance is 1 - 2 p(1) / (2 P(1) - 1) = 0.29112.
        let cut = draws("x = { mean = 1, deviation = 2, limits = [-1, 3] }");
        assert!(cut.iter().all(|value| (-1.0..=3.0).contains(value)));
        assert!((mean(&cut, |x| x) - 1.0).abs() < 5.0 * (4.0 * 0.29112_f64 / 1e5).sqrt());
        assert!((mean(&cut, |x| (x - 1.0).powi(2)) - 4.0 * 0.29112).abs() < 0.02);
        // Three deviations are the limits if none are given; 0.97334 is left of the variance.
        let normal = draws("x = { mean = -1, deviation = 0.5 }");
        assert!(normal.iter().all(|value| (-2.5..=0.5).contains(value)));
        assert!((mean(&normal, |x| x) + 1.0).abs() < 5.0 * 0.5 / 1e5_f64.sqrt());
        assert!((mean(&normal, |x| (x + 1.0).powi(2)) - 0.25 * 0.97334).abs() < 0.006);
        let limits = Distribution::Normal { mean: 0.0, deviation: 1.0, limits: [0.0, 1e-9] };
        let value: f64 = limits.draw(&mut Draw::new(1, 0, 0, Purpose::Random(0)));
        assert!((0.0..=1e-9).contains(&value));
    }
}
