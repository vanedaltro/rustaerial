//! Wind on a grid, linear between its places in each direction and in time.

use rustaerial_math::{Real, Vec3};
use rustaerial_model::air::Field;

use super::Spot;

/// The velocity that it adds at a place, in world axes.
pub(super) fn velocity<T: Real>(field: &Field<T>, spot: &Spot<'_, T>) -> Vec3<T> {
    let Vec3 { x, y, z } = spot.position - field.position;
    let here = [x, y, z, spot.input.state.time];
    let origin = field.position.to_array();
    // The place before this one along each axis, and how far it is to the next one.
    let (mut before, mut shares) = ([0; 4], [T::ZERO; 4]);
    for axis in 0..4 {
        let count = field.counts[axis];
        if count < 2 {
            continue;
        }
        let last = whole::<T>(count - 1);
        let place = (here[axis] - field.first[axis]) * field.inverse_step[axis];
        // Time has no outside.
        if axis < 3 && !field.is_extended {
            // The ends belong to the grid, so what rounding can add does not count.
            let size = here[axis].abs() + origin[axis].abs() + field.first[axis].abs();
            let room = T::from_f64(4.0) * T::EPSILON * (size * field.inverse_step[axis] + last);
            if !(place >= -room && place <= last + room) {
                return Vec3::ZERO;
            }
        }
        let place = place.select_less(T::ZERO, T::ZERO, place);
        let place = last.select_less(place, last, place);
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "0 to last")]
        let index = (place.to_f64() as usize).min(count - 2);
        before[axis] = index;
        shares[axis] = place - whole(index);
    }
    let numbers = &spot.input.model.air().numbers[field.numbers.clone()];
    let mut velocity = Vec3::ZERO;
    // Each bit chooses one of the two places along an axis.
    for corner in 0..16_usize {
        let (mut weight, mut number) = (field.factor, 0);
        for axis in (0..4).rev() {
            let is_next = corner >> axis & 1;
            weight *= if is_next == 1 { shares[axis] } else { T::ONE - shares[axis] };
            number = number * field.counts[axis] + before[axis] + is_next;
        }
        // Where there is no next place, its share is zero.
        if weight != T::ZERO
            && let Some(&[x, y, z]) = numbers.get(3 * number..).and_then(<[T]>::first_chunk)
        {
            velocity += Vec3::new(x, y, z) * weight;
        }
    }
    velocity
}

/// The number of a place, as a number to calculate with.
fn whole<T: Real>(number: usize) -> T {
    #[allow(clippy::cast_precision_loss, reason = "at most a few million")]
    T::from_f64(number as f64)
}

#[cfg(test)]
mod tests {
    use rustaerial_model::air::{Axis, FieldSpec, Grid};
    use rustaerial_model::{BodyMotion, Model, ModelBuilder, StageInput, State};

    use super::*;
    use crate::air_at;

    /// A wind that a grid has exactly: linear along each axis and in time, also in products.
    fn known(place: Vec3<f64>, time: f64) -> Vec3<f64> {
        let Vec3 { x, y, z } = place;
        Vec3::new(1.0 + 2.0 * x - y * z, 0.5 * x * y * z + time, 3.0 - time * (x + z))
    }

    fn spec() -> FieldSpec {
        let axes = [
            Axis { first: -1.0, step: 0.5, count: 5 },
            Axis { first: 2.0, step: 0.25, count: 3 },
            Axis { first: 0.0, step: 2.0, count: 2 },
        ];
        let times = Axis { first: 1.0, step: 0.1, count: 4 };
        let mut velocities = Vec::new();
        let at = |axis: Axis, number: i32| axis.first + axis.step * f64::from(number);
        for time in 0..4 {
            for (z, y) in (0..2).flat_map(|z| (0..3).map(move |y| (z, y))) {
                let place = |x| Vec3::new(at(axes[0], x), at(axes[1], y), at(axes[2], z));
                velocities.extend((0..5).map(|x| known(place(x), at(times, time))));
            }
        }
        let grid = Grid { axes, times, velocities: velocities.into() };
        FieldSpec { grid, position: Vec3::new(10.0, 0.0, -1.0), ..FieldSpec::default() }
    }

    fn model<T: Real>(spec: FieldSpec) -> Model<T> {
        let mut builder = ModelBuilder::new();
        builder.air.fields.push(spec);
        builder.build().unwrap()
    }

    /// At a place in the coordinates of the grid.
    fn wind<T: Real>(model: &Model<T>, place: Vec3<f64>, time: f64) -> Vec3<f64> {
        let mut state = State::new(model);
        state.time = T::from_f64(time);
        let bodies = [BodyMotion::default()];
        let input = StageInput { model, state: &state, bodies: &bodies, rotor_accelerations: &[] };
        air_at(&input, 0, (place + Vec3::new(10.0, 0.0, -1.0)).cast()).velocity.cast()
    }

    #[test]
    fn a_known_field_is_found_again() {
        let (double, single) = (model::<f64>(spec()), model::<f32>(spec()));
        for number in 0..2000 {
            let share = |step: f64| (f64::from(number) * step).fract();
            let place = Vec3::new(
                -1.0 + 2.0 * share(0.618_034),
                2.0 + 0.5 * share(0.414_214),
                2.0 * share(0.732_051),
            );
            let time = 1.0 + 0.3 * share(0.236_068);
            let expected = known(place, time);
            assert!((wind(&double, place, time) - expected).norm() < 1e-12, "{place:?}");
            assert!((wind(&single, place, time) - expected).norm() < 2e-5, "{place:?}");
        }
        // The corners belong to the grid.
        for (x, y, z) in [(-1.0, 2.0, 0.0), (1.0, 2.5, 2.0)] {
            let place = Vec3::new(x, y, z);
            assert!((wind(&double, place, 1.3) - known(place, 1.3)).norm() < 1e-13);
        }
    }

    #[test]
    fn outside_there_is_nothing_or_the_edge() {
        let inside = Vec3::new(0.3, 2.1, 1.5);
        let places = [
            (Vec3::new(-1.01, 2.1, 1.5), Vec3::new(-1.0, 2.1, 1.5)),
            (Vec3::new(0.3, 7.0, 1.5), Vec3::new(0.3, 2.5, 1.5)),
            (Vec3::new(0.3, 2.1, -1e12), Vec3::new(0.3, 2.1, 0.0)),
        ];
        let (cut, extended) =
            (model::<f64>(spec()), model::<f64>(FieldSpec { is_extended: true, ..spec() }));
        for (outside, edge) in places {
            assert_eq!(wind(&cut, outside, 1.2), Vec3::ZERO);
            assert!((wind(&extended, outside, 1.2) - known(edge, 1.2)).norm() < 1e-12);
        }
        // Before the first and after the last moment the wind stays as it is there.
        for model in [&cut, &extended] {
            assert!((wind(model, inside, 0.0) - known(inside, 1.0)).norm() < 1e-12);
            assert!((wind(model, inside, 1e9) - known(inside, 1.3)).norm() < 1e-12);
        }
    }

    /// Also where rounding puts them a little outside, such as (0.8 - 0.1) / 0.1.
    #[test]
    fn the_last_places_belong_to_the_grid() {
        fn check<T: Real>(step: f64, count: u32, origin: f64) {
            let places = count as usize;
            let grid = Grid {
                axes: [Axis { first: step, step, count: places }, Axis::default(), Axis::default()],
                velocities: vec![Vec3::new(5.0, 0.0, 0.0); places].into(),
                ..Grid::default()
            };
            let position = Vec3::new(origin, 0.0, 0.0);
            let model = model::<T>(FieldSpec { grid, position, ..FieldSpec::default() });
            let state = State::new(&model);
            let bodies = [BodyMotion::default()];
            let input = StageInput {
                model: &model,
                state: &state,
                bodies: &bodies,
                rotor_accelerations: &[],
            };
            let at = |x: f64| {
                let place = Vec3::new(T::from_f64(x), T::ZERO, T::ZERO);
                air_at(&input, 0, place).velocity.cast::<f64>().x
            };
            let (first, last) = (origin + step, origin + step * f64::from(count));
            for x in [first, last] {
                assert!((at(x) - 5.0).abs() < 1e-5, "{step} {count} {origin}: {}", at(x));
            }
            // A thousandth of the distance is outside.
            assert_eq!((at(first - 1e-3 * step), at(last + 1e-3 * step)), (0.0, 0.0));
        }
        for tenths in 1..=33 {
            for count in 2..60 {
                for origin in [0.0, -7.3] {
                    check::<f64>(f64::from(tenths) * 0.1, count, origin);
                    check::<f32>(f64::from(tenths) * 0.1, count, origin);
                }
            }
        }
    }

    #[test]
    fn what_has_one_place_along_an_axis_is_the_same_all_along_it() {
        let velocities = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(3.0, 0.0, 0.0)].into();
        let axes = [Axis::default(), Axis { first: 0.0, step: 4.0, count: 2 }, Axis::default()];
        let grid = Grid { axes, velocities, ..Grid::default() };
        let spec = FieldSpec { grid, factor: -2.0, ..FieldSpec::default() };
        let model = model::<f64>(FieldSpec { position: Vec3::new(10.0, 0.0, -1.0), ..spec });
        for (x, z) in [(0.0, 0.0), (-50.0, 1e6)] {
            let found = wind(&model, Vec3::new(x, 1.0, z), 7.0);
            assert!((found - Vec3::new(-3.0, 0.0, 0.0)).norm() < 1e-14, "{found:?}");
        }
    }
}
