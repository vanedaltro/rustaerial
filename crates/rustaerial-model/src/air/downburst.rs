//! Air that falls from a cloud and spreads over the ground.

use rustaerial_math::{Real, Vec3};

use super::Plan;
use crate::builder::fits;

/// A downburst: a round column of air that falls and spreads to all sides over the ground.
///
/// The model is that of R. Oseguera and R. Bowles, *A Simple, Analytic 3-Dimensional Downburst
/// Model Based on Boundary Layer Stagnation Flow*, NASA TM-100632, 1988. It does not change with
/// time and does not move, and no air comes from nowhere or gets lost. It was fitted to
/// downbursts with a radius of some hundred metres up to 2 km, below about 500 m.
#[derive(Clone, Debug, PartialEq)]
pub struct DownburstSpec {
    /// Its name, or empty.
    pub name: String,
    /// Where its middle meets the ground, in the world.
    pub position: Vec3<f64>,
    /// The radius of the falling column in m. The wind outward is strongest at 1.12 times this.
    pub radius: f64,
    /// The largest horizontal speed in m/s.
    pub speed: f64,
    /// The height in m above `position` at which the wind outward is strongest. The air in the
    /// middle falls with up to 17.8 `speed` `height` / `radius`.
    pub height: f64,
}

impl Default for DownburstSpec {
    fn default() -> Self {
        Self {
            name: String::new(),
            position: Vec3::ZERO,
            radius: 1000.0,
            speed: 15.0,
            height: 1000.0 * Self::USUAL_HEIGHT,
        }
    }
}

/// A downburst in a compiled model. With *r* the distance from the middle, *z* the height and
/// *s = (r / R)²*, the air moves outward with *strength R²/(2 r) (1 - e^-s) (e^(-z/upper) -
/// e^(-z/lower))*, and up with *-strength e^-s (upper (1 - e^(-z/upper)) - lower (1 -
/// e^(-z/lower)))*.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Downburst<T> {
    /// Where its middle meets the ground, in the world.
    pub position: Vec3<T>,
    /// One through the radius *R*.
    pub inverse_radius: T,
    /// In 1/s.
    pub strength: T,
    /// The height in m over which the wind fades upward.
    pub upper: T,
    /// The height in m over which the friction of the ground slows it.
    pub lower: T,
}

/// The ratio of the two heights. The authors found it with a simulation of a whole storm.
const LOWER: f64 = 0.08;

impl DownburstSpec {
    /// A usual `height` for a radius of 1 m. The middle then falls with up to 0.9 times the
    /// speed.
    pub const USUAL_HEIGHT: f64 = 0.05;

    pub(super) fn check<T: Real>(&self) -> Result<(), String> {
        let Self { name: _, position, radius, speed, height } = self;
        if !fits::<T>(&position.to_array()) {
            return Err("the position must be finite".into());
        }
        // The limits also keep everything that is computed from them finite in 32 bits.
        let is_size = |size: &f64| (0.01..=1e6).contains(size);
        if !is_size(radius) || !is_size(height) {
            return Err("the radius and the height must be from 1 cm to 1000 km".into());
        }
        // Air can also rise, as in warm weather.
        if !(-1000.0..=1000.0).contains(speed) {
            return Err("the speed must be from -1000 to 1000 m/s".into());
        }
        Ok(())
    }

    pub(super) fn compile<T: Real>(&self, _: &mut Plan<T>) -> Downburst<T> {
        // Where the wind over the height is largest, its derivative is zero:
        // e^(-z/upper) / upper = e^(-z/lower) / lower.
        let share = LOWER * LOWER.recip().ln() / (1.0 - LOWER);
        let over_height = (-share).exp() - (-share / LOWER).exp();
        // The same over the distance: 2 s + 1 = e^s, so s = 1.25643.
        let square = largest_outflow();
        let over_distance = (1.0 - (-square).exp()) / (2.0 * square.sqrt());
        let upper = self.height / share;
        let n = T::from_f64;
        Downburst {
            position: self.position.cast(),
            inverse_radius: n(self.radius.recip()),
            strength: n(self.speed / (self.radius * over_distance * over_height)),
            upper: n(upper),
            lower: n(upper * LOWER),
        }
    }
}

/// The solution above zero of `2 s + 1 = e^s`.
fn largest_outflow() -> f64 {
    // Each round leaves 0.57 of the error, the slope of ln(2 s + 1) there.
    (0..100).fold(1.25, |square: f64, _| (2.0 * square).ln_1p())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::air::AirPart;
    use crate::{Element, ModelBuilder};

    /// The numbers of the paper: the strongest wind is at 1.1212 times the radius and at 0.22
    /// times the upper height, and is 0.2357 of strength times radius.
    #[test]
    fn the_speed_gives_the_strength() {
        assert!((largest_outflow().sqrt() - 1.1209).abs() < 1e-4);
        let spec = DownburstSpec { radius: 800.0, speed: 20.0, height: 66.0, ..Default::default() };
        let mut builder = ModelBuilder::new();
        builder.air.downbursts.push(spec);
        let model = builder.build::<f64>().unwrap();
        let Downburst { strength, upper, lower, .. } = model.air().downbursts[0];
        assert!((strength * 800.0 * 0.2357 / 20.0 - 1.0).abs() < 2e-4, "{strength}");
        assert!((upper - 300.0).abs() < 1.0 && (lower - 24.0).abs() < 0.1, "{upper} {lower}");
    }

    #[test]
    fn impossible_downbursts_are_refused() {
        for change in [
            (|burst| burst.position.y = f64::INFINITY) as fn(&mut DownburstSpec),
            |burst| burst.radius = 0.0,
            |burst| burst.radius = f64::NAN,
            |burst| burst.height = -1.0,
            |burst| burst.height = 1e7,
            |burst| burst.speed = f64::NAN,
            |burst| burst.speed = 1e4,
        ] {
            let mut spec = DownburstSpec::default();
            change(&mut spec);
            let mut builder = ModelBuilder::new();
            builder.air.downbursts.push(spec);
            let problem = builder.build::<f64>().unwrap_err();
            assert_eq!(problem.element(), Element::Air(AirPart::Downburst(0)));
        }
    }
}
