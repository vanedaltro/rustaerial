//! Air that falls and spreads over the ground. [`Downburst`] has the formulas and their source.

use rustaerial_math::{Real, Vec3};
use rustaerial_model::air::Downburst;

use super::Spot;

/// The velocity that it adds at a place, in world axes.
pub(super) fn velocity<T: Real>(downburst: &Downburst<T>, spot: &Spot<'_, T>) -> Vec3<T> {
    let Downburst { position, inverse_radius, strength, upper, lower } = *downburst;
    let Vec3 { x, y, z } = spot.position - position;
    // There is no wind in the ground.
    let z = z.select_less(T::ZERO, T::ZERO, z);
    let (across, along) = (x * inverse_radius, y * inverse_radius);
    let square = across * across + along * along;
    let (near, high) = ((-square).exp(), (-z / upper).exp());
    let low = (-z / lower).exp();
    let out = strength * T::HALF * decrease(square, near) * (high - low);
    let down = strength * near * (upper * (T::ONE - high) - lower * (T::ONE - low));
    Vec3::new(x * out, y * out, -down)
}

/// `(1 - e^-s) / s`, where `near` is `e^-s`.
fn decrease<T: Real>(square: T, near: T) -> T {
    if square >= T::HALF {
        return (T::ONE - near) / square;
    }
    // For a small s, rounding of 1 - e^-s would be most of it. The logarithm of the rounded number
    // has the same error, so it goes away.
    if near >= T::ONE { T::ONE } else { (near - T::ONE) / near.ln() }
}

#[cfg(test)]
mod tests {
    use rustaerial_model::air::DownburstSpec;
    use rustaerial_model::{BodyMotion, ModelBuilder, StageInput, State};

    use super::*;
    use crate::air_at;

    const SPEC: DownburstSpec = DownburstSpec {
        name: String::new(),
        position: Vec3::new(300.0, -200.0, 10.0),
        radius: 800.0,
        speed: 20.0,
        height: 60.0,
    };

    /// The wind of [`SPEC`] at places relative to its middle.
    fn winds<T: Real>(places: &[Vec3<f64>]) -> Vec<Vec3<f64>> {
        let mut builder = ModelBuilder::new();
        builder.air.downbursts.push(SPEC);
        let model = builder.build::<T>().unwrap();
        let state = State::new(&model);
        let bodies = [BodyMotion::default()];
        let input =
            StageInput { model: &model, state: &state, bodies: &bodies, rotor_accelerations: &[] };
        let at = |place: &Vec3<f64>| air_at(&input, 0, (SPEC.position + *place).cast()).velocity;
        places.iter().map(|place| at(place).cast()).collect()
    }

    fn wind(x: f64, y: f64, z: f64) -> Vec3<f64> {
        winds::<f64>(&[Vec3::new(x, y, z)])[0]
    }

    #[test]
    fn it_has_the_speed_that_was_asked_for() {
        // At 1.12091 radii and the height of the description.
        let best = wind(1.120_906 * 800.0, 0.0, 60.0);
        assert!((best.x - 20.0).abs() < 1e-9 && best.y.abs() < 1e-12, "{best:?}");
        for (x, z) in [(850.0, 60.0), (950.0, 60.0), (896.0, 50.0), (896.0, 70.0)] {
            assert!(wind(x, 0.0, z).x < 20.0);
        }
        // To all sides it is the same.
        let other = wind(-0.6 * 896.7, 0.8 * 896.7, 60.0);
        assert!((other - Vec3::new(-12.0, 16.0, other.z)).norm() < 1e-5, "{other:?}");
        // The middle falls, and at the ground and in it nothing moves.
        let middle = wind(0.0, 0.0, 1e5);
        assert!((middle.z / (-17.8 * 20.0 * 60.0 / 800.0) - 1.0).abs() < 2e-3, "{middle:?}");
        for height in [0.0, -5.0, -1e9] {
            assert_eq!(wind(500.0, 100.0, height).norm().to_bits(), 0.0_f64.to_bits());
        }
        assert!(wind(1e9, 1e9, 60.0).norm() < 1e-3);
    }

    /// What flows out at the sides comes from above.
    #[test]
    fn no_air_gets_lost() {
        let step = 0.01;
        for (x, y, z) in [(1.0, 2.0, 5.0), (400.0, -300.0, 60.0), (900.0, 700.0, 300.0)] {
            let along = |axis: Vec3<f64>| {
                let place = Vec3::new(x, y, z);
                let [next, before] = [1.0, -1.0].map(|side| {
                    let at = place + axis * (side * step);
                    wind(at.x, at.y, at.z).dot(axis)
                });
                (next - before) / (2.0 * step)
            };
            let parts = [
                along(Vec3::new(1.0, 0.0, 0.0)),
                along(Vec3::new(0.0, 1.0, 0.0)),
                along(Vec3::new(0.0, 0.0, 1.0)),
            ];
            let size: f64 = parts.iter().map(|part| part.abs()).sum();
            let sum: f64 = parts.iter().sum();
            assert!(size > 1e-4 && sum.abs() < 1e-6 * size, "{parts:?}");
        }
    }

    /// The scenario of the specification: headwind, then downwind, then tailwind.
    #[test]
    fn who_crosses_it_meets_three_winds() {
        let places: Vec<_> =
            (-60..=60).map(|step| Vec3::new(f64::from(step) * 50.0, 30.0, 100.0)).collect();
        let winds = winds::<f64>(&places);
        // The flight goes along x, so a wind against x is a headwind.
        let (before, after) = winds.split_at(60);
        assert!(before.iter().all(|wind| wind.x < 0.0));
        assert!(after[1..].iter().all(|wind| wind.x > 0.0));
        let strongest = |of: fn(&Vec3<f64>) -> f64| {
            let all = winds.iter().enumerate();
            all.max_by(|(_, a), (_, b)| of(a).total_cmp(&of(b))).unwrap().0
        };
        let (head, down, tail) =
            (strongest(|wind| -wind.x), strongest(|wind| -wind.z), strongest(|wind| wind.x));
        assert_eq!((head, down, tail), (60 - 18, 60, 60 + 18));
        assert!(winds[head].x < -18.0 && winds[down].z < -5.0 && winds[tail].x > 18.0);
    }

    #[test]
    fn it_is_the_same_in_32_bit() {
        let places: Vec<_> = [0.0, 1e-3, 0.3, 20.0, 565.0, 566.0, 3000.0]
            .into_iter()
            .flat_map(|x| [1.0, 60.0, 900.0].map(|z| Vec3::new(x, 0.5 * x, z)))
            .collect();
        for (single, double) in winds::<f32>(&places).iter().zip(winds::<f64>(&places)) {
            // The place itself is rounded to 3e-5 m, and the wind changes by up to 1 m/s in 1 m.
            assert!((*single - double).norm() < 1e-4, "{single:?} {double:?}");
        }
    }
}
