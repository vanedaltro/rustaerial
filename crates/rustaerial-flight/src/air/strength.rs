//! How strong turbulence is at each height, and how long its gusts are, by MIL-F-8785C.

use rustaerial_math::Real;
use rustaerial_model::air::TurbulenceKind;

const FOOT: f64 = 0.3048;
/// Below the first height, the ground and the wind near it count. Above the second, only the
/// weather does.
const LOW: f64 = 1000.0 * FOOT;
const HIGH: f64 = 2000.0 * FOOT;
/// The formulas near the ground begin here.
const LOWEST: f64 = 10.0 * FOOT;

/// The heights of the curves in figure 7, in m.
const HEIGHTS: [f64; 11] = [
    500.0 * FOOT,
    1750.0 * FOOT,
    3750.0 * FOOT,
    7500.0 * FOOT,
    15000.0 * FOOT,
    25000.0 * FOOT,
    35000.0 * FOOT,
    45000.0 * FOOT,
    55000.0 * FOOT,
    65000.0 * FOOT,
    75000.0 * FOOT,
];
/// The curves from 1 to 7 in m/s, after one with calm air. `tests/data/turbulence.py` computes
/// them, and a test compares.
const CURVES: [[f64; 11]; 8] = [
    [0.0; 11],
    [0.9862, 0.6642, 0.4572, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [1.2661, 1.0959, 1.0180, 0.4796, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [1.9974, 2.1100, 2.2500, 2.0291, 1.4061, 0.8143, 0.1114, 0.0, 0.0, 0.0, 0.0],
    [2.6362, 2.9156, 3.2175, 3.0763, 2.4462, 1.9979, 1.5350, 1.2769, 0.8359, 0.0, 0.0],
    [3.5895, 3.9715, 4.8895, 4.6059, 3.5339, 2.9438, 2.4762, 2.4865, 2.3950, 1.4833, 0.9728],
    [4.7472, 5.3677, 6.9901, 7.1888, 6.7342, 6.1218, 4.8584, 4.5988, 3.6728, 2.4098, 1.8967],
    [5.7131, 6.5408, 8.6678, 9.2066, 9.3429, 9.4459, 7.6722, 7.0456, 5.3470, 3.2601, 2.5670],
];

/// Turbulence at one height.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Strength<T> {
    /// The standard deviation of the level velocities in m/s.
    pub level: T,
    /// That of the vertical velocity.
    pub vertical: T,
    /// The length of the level gusts in m.
    pub level_length: T,
    /// That of the vertical gusts.
    pub vertical_length: T,
}

impl<T: Real> Strength<T> {
    /// At a height above the ground, for a wind 6 m above it and a severity up to 7.
    pub fn new(kind: TurbulenceKind, height: T, wind_speed: T, severity: T) -> Self {
        let n = T::from_f64;
        let height = height.select_less(n(LOWEST), n(LOWEST), height);
        if height < n(LOW) {
            return near_ground(height, wind_speed);
        }
        // Each kind has the length that fits measurements best with its spectrum.
        let feet = if kind == TurbulenceKind::VonKarman { 2500.0 } else { 1750.0 };
        let weather = |height: T| {
            let (strength, length) = (by_weather(height, severity), n(feet * FOOT));
            Self {
                level: strength,
                vertical: strength,
                level_length: length,
                vertical_length: length,
            }
        };
        if height > n(HIGH) {
            return weather(height);
        }
        // Between them, a straight line leads from one to the other.
        let (low, high) = (near_ground(n(LOW), wind_speed), weather(n(HIGH)));
        let share = (height - n(LOW)) / n(HIGH - LOW);
        let mix = |low: T, high: T| low + (high - low) * share;
        Self {
            level: mix(low.level, high.level),
            vertical: mix(low.vertical, high.vertical),
            level_length: mix(low.level_length, high.level_length),
            vertical_length: mix(low.vertical_length, high.vertical_length),
        }
    }
}

/// Figures 10 and 11 of the specification. The formulas are for feet.
fn near_ground<T: Real>(height: T, wind_speed: T) -> Strength<T> {
    let n = T::from_f64;
    let slope = n(0.177) + n(0.000_823 / FOOT) * height;
    let vertical = n(0.1) * wind_speed;
    Strength {
        level: vertical / slope.powf(n(0.4)),
        vertical,
        level_length: height / slope.powf(n(1.2)),
        vertical_length: height,
    }
}

/// Figure 7, with straight lines between its curves.
fn by_weather<T: Real>(height: T, severity: T) -> T {
    let n = T::from_f64;
    let next = HEIGHTS.partition_point(|other| n(*other) <= height).clamp(1, HEIGHTS.len() - 1);
    let (low, high) = (n(HEIGHTS[next - 1]), n(HEIGHTS[next]));
    let share = (height - low) / (high - low);
    let share = share.select_less(T::ZERO, T::ZERO, share);
    let share = share.select_less(T::ONE, share, T::ONE);
    let on = |curve: &[f64; 11]| n(curve[next - 1]) + n(curve[next] - curve[next - 1]) * share;
    // Small enough for any number to be exact.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it is from 0 to 6")]
    let curve = (severity.to_f64() as usize).min(CURVES.len() - 2);
    let (below, above) = (on(&CURVES[curve]), on(&CURVES[curve + 1]));
    below + (above - below) * (severity - n(f64::from(u8::try_from(curve).unwrap_or(0))))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(height: f64, severity: f64) -> Strength<f64> {
        Strength::new(TurbulenceKind::Dryden, height * FOOT, 15.0, severity)
    }

    #[test]
    fn the_curves_are_those_of_the_script() {
        let text = include_str!("../../tests/data/turbulence.csv");
        let numbers = |line: &str| -> Vec<f64> {
            line.split(' ').skip(1).map(|number| number.parse().unwrap()).collect()
        };
        let heights = text.lines().find(|line| line.starts_with("altitudes ")).unwrap();
        assert_eq!(numbers(heights).len(), HEIGHTS.len());
        let curves: Vec<_> = text.lines().filter(|line| line.starts_with("curve ")).collect();
        assert_eq!(curves.len(), 7);
        for (row, line) in CURVES.iter().skip(1).zip(curves) {
            assert_eq!(numbers(line)[1..], *row);
        }
        for (place, height) in numbers(heights).into_iter().enumerate() {
            assert!((HEIGHTS[place] - height * FOOT).abs() < 1e-9);
            if height > 2000.0 {
                for (number, curve) in (0_u8..).zip(&CURVES) {
                    let found = at(height, f64::from(number)).level;
                    assert!((found - curve[place]).abs() < 1e-12, "{number} {height} {found}");
                }
            }
        }
    }

    /// Nothing jumps with the height or the severity, and nothing is there without wind.
    #[test]
    fn strength_and_length_change_without_a_jump() {
        for kind in [TurbulenceKind::Dryden, TurbulenceKind::VonKarman] {
            for height in [LOWEST, LOW, HIGH, HEIGHTS[1], HEIGHTS[10]] {
                for severity in [0.5, 1.0, 3.0, 6.999_999, 7.0] {
                    let near = |height, severity: f64| {
                        Strength::new(kind, height, 15.0, severity.min(7.0))
                    };
                    let (a, b) =
                        (near(height - 1e-7, severity), near(height + 1e-7, severity + 1e-8));
                    for (a, b) in [
                        (a.level, b.level),
                        (a.vertical, b.vertical),
                        (a.level_length, b.level_length),
                        (a.vertical_length, b.vertical_length),
                    ] {
                        assert!((a - b).abs() < 1e-5, "{height} {severity}: {a} {b}");
                    }
                }
            }
        }
        let calm = Strength::new(TurbulenceKind::Dryden, 50.0_f64, 0.0, 7.0);
        assert_eq!((calm.level, calm.vertical), (0.0, 0.0));
    }

    /// Worked by hand from the formulas of the specification, for a wind of 15 m/s.
    #[test]
    fn near_the_ground_the_wind_counts() {
        let low = at(200.0, 7.0);
        let slope = 0.177 + 0.000_823 * 200.0_f64;
        assert!((low.vertical - 1.5).abs() < 1e-12);
        assert!((low.level - 1.5 / slope.powf(0.4)).abs() < 1e-12);
        assert!((low.vertical_length - 200.0 * FOOT).abs() < 1e-12);
        assert!((low.level_length - 200.0 * FOOT / slope.powf(1.2)).abs() < 1e-9);
        // Lower than 10 ft is like 10 ft, also in the ground.
        assert_eq!(at(10.0, 3.0), at(-500.0, 3.0));
        // In the middle between both parts.
        let middle = at(1500.0, 3.0);
        assert!((middle.level_length - 1375.0 * FOOT).abs() < 1e-9);
        assert!((middle.level - f64::midpoint(1.5, at(2000.0, 3.0).level)).abs() < 1e-12);
    }
}
