//! Operations of control systems that need no memory.

mod geodesic;

use rustaerial_math::Real;

use crate::aircraft::Register;

/// An operation that a control system needs besides those of functions, and that only depends on
/// its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Logic {
    /// The first, but not below the second and not above the third. As it is if the third is
    /// below the second.
    Limit,
    /// The first after whole turns that bring it from the second to the third. As it is if the
    /// third is below the second, and the second if they are equal.
    Turn,
    /// By how much the first is outside of a band around zero that is twice the second wide, or
    /// zero within it.
    Outside,
    /// Where something is after a timestep that was at the second and goes to the first. Its
    /// positions are this many numbers that never fall. It begins with the third input: the
    /// timestep, the positions, and then the times to each of them from the one before. Where
    /// that time is zero, it arrives at once.
    Travel(u32),
    /// The direction in which the shortest way from one place on earth to another begins, in
    /// radians from north to the east. Its four registers in a row begin with the first input:
    /// the latitude and longitude of both in radians. NaN for latitudes beyond a pole.
    Heading,
    /// The length of that way in metres.
    Distance,
}

impl Logic {
    /// The registers in a row that it reads: the number of the input that names the first one,
    /// and how many.
    pub(in crate::aircraft) fn row(self) -> Option<(usize, usize)> {
        match self {
            Self::Limit | Self::Turn | Self::Outside => None,
            Self::Travel(count) => Some((2, 2 * count as usize + 1)),
            Self::Heading | Self::Distance => Some((0, 4)),
        }
    }

    /// The result. The values are those of `inputs`.
    #[inline]
    pub(in crate::aircraft) fn run<T: Real>(
        self,
        [a, b, c]: [T; 3],
        inputs: [Register; 3],
        registers: &[T],
    ) -> T {
        let row = |input: usize, count: usize| &registers[inputs[input].index()..][..count];
        match self {
            Self::Limit | Self::Turn if c < b => a,
            Self::Turn if b < c => {
                let range = c - b;
                let rest = T::from_f64((a - b).to_f64() % range.to_f64()) + b;
                if rest < b { rest + range } else { rest }
            }
            Self::Limit | Self::Turn => within(a, b, c),
            Self::Outside if a < -b => a + b,
            Self::Outside if a > b => a - b,
            Self::Outside => T::ZERO,
            Self::Travel(count) => {
                let (step, rest) = registers[inputs[2].index()..].split_at(1);
                let (positions, rest) = rest.split_at(count as usize);
                travel(a, b, step[0], positions, &rest[..count as usize])
            }
            Self::Heading | Self::Distance => {
                // 32 bits would be metres on earth.
                let place = |first: usize| [0, 1].map(|next| row(0, 4)[first + next].to_f64());
                let way = geodesic::way(place(0), place(2));
                T::from_f64(if self == Self::Heading { way.heading } else { way.distance })
            }
        }
    }
}

/// The value, but not below `low` and not above `high`.
fn within<T: Real>(value: T, low: T, high: T) -> T {
    if value < low {
        low
    } else if value > high {
        high
    } else {
        value
    }
}

/// Goes from one position to another for as long as the timestep lasts, through each part of the
/// way with its own speed. It is kept out of the loop over all operations, which stays small.
#[inline(never)]
fn travel<T: Real>(goal: T, start: T, step: T, positions: &[T], times: &[T]) -> T {
    if positions.len() < 2 {
        return goal;
    }
    let last = positions.len() - 1;
    let (mut at, mut left) = (start, step);
    // Each round ends the timestep or a part of the way.
    for _ in positions {
        // What only rounding keeps apart has arrived, or a limit would turn up again and again.
        let size = if goal.abs() < at.abs() { at.abs() } else { goal.abs() };
        let near = T::TWO * T::EPSILON * size;
        if (goal - at).abs() <= near || left <= T::ZERO {
            break;
        }
        // The part that it is in now. At the border of two, it is the one ahead.
        let is_rising = at < goal;
        let is_ahead = |place: &T| if is_rising { *place > at } else { *place >= at };
        let end = positions.iter().skip(1).position(is_ahead).map_or(last, |found| found + 1);
        let (low, high, time) = (positions[end - 1], positions[end], times[end]);
        if time <= T::ZERO {
            return goal;
        }
        let speed = (high - low) / time;
        let next = within(goal, low, high);
        let needed = ((next - at) / speed).abs();
        if left < needed {
            return if is_rising { at + left * speed } else { at - left * speed };
        }
        at = next;
        left -= needed;
    }
    at
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(operation: Logic, values: [f64; 3]) -> f64 {
        operation.run(values, [Register(0); 3], &[])
    }

    #[test]
    fn limits_hold_unless_they_are_the_wrong_way_round() {
        assert_eq!(run(Logic::Limit, [3.0, -1.0, 2.0]), 2.0);
        assert_eq!(run(Logic::Limit, [-3.0, -1.0, 2.0]), -1.0);
        assert_eq!(run(Logic::Limit, [0.5, -1.0, 2.0]), 0.5);
        assert_eq!(run(Logic::Limit, [3.0, 2.0, -1.0]), 3.0);
    }

    #[test]
    fn a_turn_stays_within_its_range() {
        assert_eq!(run(Logic::Turn, [190.0, -180.0, 180.0]), -170.0);
        assert_eq!(run(Logic::Turn, [-190.0, -180.0, 180.0]), 170.0);
        assert_eq!(run(Logic::Turn, [725.0, 0.0, 360.0]), 5.0);
        assert_eq!(run(Logic::Turn, [7.0, 3.0, 3.0]), 3.0);
    }

    #[test]
    fn a_band_around_zero_counts_as_zero() {
        assert_eq!(run(Logic::Outside, [3.0, 1.0, 0.0]), 2.0);
        assert_eq!(run(Logic::Outside, [-3.0, 1.0, 0.0]), -2.0);
        assert_eq!(run(Logic::Outside, [1.0, 1.0, 0.0]), 0.0);
    }

    /// Three positions, with 2 s to the second and 1 s to the third.
    fn travelled(goal: f64, start: f64, step: f64, times: [f64; 3]) -> f64 {
        let [a, b, c] = times;
        let registers = [goal, start, step, 0.0, 1.0, 5.0, a, b, c];
        let inputs = [Register(0), Register(1), Register(2)];
        Logic::Travel(3).run([goal, start, step], inputs, &registers)
    }

    #[test]
    fn each_part_of_the_way_has_its_speed() {
        let times = [9.0, 2.0, 1.0];
        // Within a part, over a border, and to the goal.
        assert_eq!(travelled(5.0, 0.0, 1.0, times), 0.5);
        assert_eq!(travelled(5.0, 0.0, 2.5, times), 3.0);
        assert_eq!(travelled(5.0, 0.0, 9.0, times), 5.0);
        assert_eq!(travelled(0.0, 5.0, 2.0, times), 0.5);
        assert_eq!(travelled(1.0, 1.0, 1.0, times), 1.0);
        // From outside, where something else put it.
        assert_eq!(travelled(5.0, 9.0, 0.5, times), 7.0);
        assert_eq!(travelled(0.0, -1.0, 1.0, times), -0.5);
        // A part that takes no time ends at the goal, not at its border.
        assert_eq!(travelled(5.0, 0.5, 0.01, [0.0, 0.0, 1.0]), 5.0);
        assert_eq!(travelled(5.0, 2.0, 0.25, [0.0, 0.0, 1.0]), 3.0);
        // What is no number still comes to an end.
        travelled(f64::NAN, 0.0, 1.0, times);
    }

    #[test]
    fn places_are_read_in_a_row() {
        let registers = [7.0, 0.0, 0.0, 0.0, 1e-3];
        let inputs = [Register(1); 3];
        let heading = Logic::Heading.run([0.0; 3], inputs, &registers);
        assert!((heading - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        let distance = Logic::Distance.run([0.0; 3], inputs, &registers);
        assert!((distance - 6378.137).abs() < 1e-6);
        // In 32 bits, only the places and the result are less exact.
        let registers = registers.map(|number: f64| <f32 as Real>::from_f64(number));
        let distance = Logic::Distance.run([0.0; 3], inputs, &registers);
        assert!((distance - 6378.137).abs() < 1e-2);
    }

    /// Where it arrives must not depend on rounding, or it would never rest.
    #[test]
    fn it_arrives_and_rests_in_32_bits() {
        let registers: [f32; 9] = [0.3, 0.0, 0.007, 0.0, 0.1, 0.7, 0.0, 0.3, 0.9];
        let inputs = [Register(0), Register(1), Register(2)];
        let mut at = 0.0;
        for _ in 0..200 {
            at = Logic::Travel(3).run([0.3, at, 0.007], inputs, &registers);
        }
        assert_eq!(at, 0.3);
    }
}
