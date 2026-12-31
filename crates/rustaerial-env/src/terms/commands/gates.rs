use rustaerial_math::{Real, Vec3};

use super::vector;
use crate::registry::Command;
use crate::settings::Value;
use crate::terms::write;
use crate::{Draw, EnvError, Field, Settings, View};

/// How many of the next gates a policy can see.
const SEEN: usize = 2;
/// Where the numbers after those of the gates begin.
const REST: usize = 6 * SEEN;
const FIELDS: usize = REST + 8;

/// A round of gates. Each is an upright rectangle that is passed in one direction.
///
/// Only the next gate counts. So flying through one again, or through the wrong one, or
/// backwards, gives nothing.
pub(super) struct Gates<T> {
    round: Vec<Gate<T>>,
    /// Half of the width and of the height.
    half: [T; 2],
    /// Whether an episode begins with the gate that is nearest ahead.
    is_ahead_first: bool,
}

#[derive(Clone, Copy)]
struct Gate<T> {
    center: Vec3<T>,
    /// Level, and of length one.
    direction: Vec3<T>,
}

/// There are never so many gates that this would round.
#[allow(clippy::cast_precision_loss, reason = "see above")]
fn number<T: Real>(count: usize) -> T {
    T::from_f64(count as f64)
}

/// What the way between two moments did to a gate.
#[derive(Debug, PartialEq, Eq)]
enum Crossing {
    None,
    Through,
    /// In the right direction, but next to it.
    Beside,
}

impl<T: Real> Gate<T> {
    /// How far a place is beyond the plane of the gate.
    fn beyond(&self, place: Vec3<T>) -> T {
        (place - self.center).dot(self.direction)
    }

    /// Looks at the straight line between two places, so a fast vehicle cannot jump over it.
    fn crossing(&self, from: Vec3<T>, to: Vec3<T>, half: [T; 2]) -> Crossing {
        let (before, after) = (self.beyond(from), self.beyond(to));
        if before >= T::ZERO || after < T::ZERO {
            return Crossing::None;
        }
        let place = from + (to - from) * (before / (before - after)) - self.center;
        let side = place.y * self.direction.x - place.x * self.direction.y;
        if side.abs() <= half[0] && place.z.abs() <= half[1] {
            Crossing::Through
        } else {
            Crossing::Beside
        }
    }
}

impl<T: Real> Gates<T> {
    pub fn new(settings: &mut Settings) -> Result<Self, EnvError> {
        let given = settings.value("gates", None)?;
        let read = |value: &Value| {
            let Value::List(numbers) = value else { return None };
            let [Value::Number(x), Value::Number(y), Value::Number(z), Value::Number(degrees)] =
                numbers[..]
            else {
                return None;
            };
            let (sin, cos) = degrees.to_radians().sin_cos();
            Some(Gate {
                center: Vec3::new(x, y, z).cast(),
                direction: Vec3::new(cos, sin, 0.0).cast(),
            })
        };
        let gates = match &given {
            Value::List(list) if !list.is_empty() => list.iter().map(read).collect(),
            _ => None,
        };
        let round: Vec<Gate<T>> = gates.ok_or_else(|| {
            let wanted = "a list with [x, y, z, heading in degrees] for every gate";
            settings.wrong("gates", wanted, &given, None)
        })?;
        let size = settings.numbers("size", [1.0, 1.0])?;
        if size.iter().any(|size| *size <= 0.0) {
            return Err(settings.error("'size', the width and height, must be above zero"));
        }
        let first = settings.choice("first", Some("ahead"), &["ahead", "first"])?;
        let half = size.map(|size| T::from_f64(size / 2.0));
        Ok(Self { round, half, is_ahead_first: first == 0 })
    }

    /// Writes the next gates from this one on.
    fn show(&self, next: usize, values: &mut [T]) {
        for (number, values) in values[..REST].chunks_mut(6).enumerate() {
            let gate = self.round[(next + number) % self.round.len()];
            write(gate.center, &mut values[..3]);
            write(gate.direction, &mut values[3..]);
        }
        values[REST] = number(next);
    }
}

impl<T: Real> Command<T> for Gates<T> {
    fn fields(&self) -> Vec<Field> {
        let after = |number: usize| if number == 0 { String::new() } else { number.to_string() };
        let gate = |number| {
            let after = after(number);
            vector("", &after, "m").into_iter().chain(vector("direction_", &after, "1"))
        };
        let rest =
            [("next", "1"), ("passed", "1"), ("missed", "1"), ("passes", "1"), ("gained", "m")];
        (0..SEEN)
            .flat_map(gate)
            .chain(rest.map(|(name, unit)| Field::new(name, unit)))
            .chain(vector("last_", "", "m"))
            .collect()
    }

    fn start(&self, view: &View<'_, T>, _: &mut Draw, values: &mut [T]) {
        let place = view.position();
        let distance = |gate: &Gate<T>| (gate.center - place).norm();
        let ahead = self.round.iter().enumerate().filter(|(_, gate)| gate.beyond(place) < T::ZERO);
        let nearest = ahead.reduce(|a, b| if distance(b.1) < distance(a.1) { b } else { a });
        let next = nearest.filter(|_| self.is_ahead_first).map_or(0, |(number, _)| number);
        self.show(next, values);
        write(place, &mut values[FIELDS - 3..]);
    }

    fn update(&self, view: &View<'_, T>, _: &mut Draw, values: &mut [T]) {
        let place = view.position();
        let last = Vec3::new(values[FIELDS - 3], values[FIELDS - 2], values[FIELDS - 1]);
        let count = self.round.len();
        let next = (0..count).find(|&gate| number::<T>(gate) == values[REST]).unwrap_or(0);
        let gate = self.round[next];
        let crossing = gate.crossing(last, place, self.half);
        let flag = |is: bool| if is { T::ONE } else { T::ZERO };
        let passed = flag(crossing == Crossing::Through);
        let missed = flag(crossing == Crossing::Beside);
        // Always to the same gate, so what is gained by flying back and forth is lost again.
        let gained = (gate.center - last).norm() - (gate.center - place).norm();
        let passes = values[REST + 3] + passed;
        values[REST + 1..REST + 5].copy_from_slice(&[passed, missed, passes, gained]);
        if crossing == Crossing::Through {
            self.show((next + 1) % count, values);
        }
        write(place, &mut values[FIELDS - 3..]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A gate at 2 m height through which one flies to +y.
    #[test]
    fn a_gate_is_passed_only_inside_and_forwards() {
        let gate =
            Gate::<f64> { center: Vec3::new(1.0, 5.0, 2.0), direction: Vec3::new(0.0, 1.0, 0.0) };
        let crossing = |from: [f64; 3], to: [f64; 3]| {
            gate.crossing(Vec3::from_array(from), Vec3::from_array(to), [0.5, 0.25])
        };
        assert_eq!(crossing([1.0, 4.0, 2.0], [1.0, 6.0, 2.0]), Crossing::Through);
        // On the way from x = 0 to 1.6 the line crosses at y = 5 with x = 0.8.
        assert_eq!(crossing([0.0, 4.0, 2.0], [1.6, 6.0, 2.0]), Crossing::Through);
        // With both ends beside the gate, but its middle inside, and the other way round.
        assert_eq!(crossing([0.0, 4.0, 2.0], [2.0, 6.0, 2.0]), Crossing::Through);
        assert_eq!(crossing([1.0, 4.9, 2.0], [3.0, 5.1, 2.0]), Crossing::Beside);
        assert_eq!(crossing([1.0, 4.0, 2.3], [1.0, 6.0, 2.3]), Crossing::Beside);
        // Backwards, and not far enough.
        assert_eq!(crossing([1.0, 6.0, 2.0], [1.0, 4.0, 2.0]), Crossing::None);
        assert_eq!(crossing([1.0, 4.0, 2.0], [1.0, 4.9, 2.0]), Crossing::None);
        // Exactly in the plane counts as passed, but only once.
        assert_eq!(crossing([1.0, 4.0, 2.0], [1.0, 5.0, 2.0]), Crossing::Through);
        assert_eq!(crossing([1.0, 5.0, 2.0], [1.0, 6.0, 2.0]), Crossing::None);
    }
}
