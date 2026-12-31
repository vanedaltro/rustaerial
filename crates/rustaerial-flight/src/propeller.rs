//! Thrust and torque of a propeller, from its coefficients.

use rustaerial_math::Real;
use rustaerial_model::{CurvePoint, Model, Rotor, RotorVariation};

/// What the air does to a healthy propeller.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PropellerLoad<T> {
    /// The force along the axis of the rotor, in N.
    pub thrust: T,
    /// The torque that holds it back, in N m.
    pub torque: T,
    /// The power that this takes, in W.
    pub power: T,
    /// How far it moves through the air in a turn, in diameters: airspeed / (turns
    /// per second * diameter). Zero for a propeller that stands still.
    pub advance_ratio: T,
    /// Whether that is outside of one of its tables. The coefficient at the edge
    /// was used then.
    pub is_outside: bool,
}

/// The load of a rotor of a model that turns with `speed` in rad/s. `airspeed` is
/// its velocity through the air along its axis, in m/s: positive if it flies to
/// where its thrust points.
///
/// - Flow across the axis has no effect.
/// - A propeller that stands still has no load, however fast the air is.
/// - Air from behind gives a negative advance ratio. Tables seldom go that far, and
///   then their first value counts.
/// - There is no load without air. A negative speed counts as zero.
#[must_use]
pub fn propeller_load<T: Real>(
    model: &Model<T>,
    rotor: &Rotor<T>,
    speed: T,
    airspeed: T,
) -> PropellerLoad<T> {
    Air::new(model, rotor, airspeed, T::ONE, &RotorVariation::default()).load(speed)
}

/// A propeller in air of a certain speed.
///
/// With `n` turns per second, a coefficient `c` gives a load that is proportional to
/// `c n^2`. On a straight piece of a table, `c = base + slope * flow / n`. So the
/// load is `base n^2 + slope flow n`, without a division by `n`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Air<'a, T> {
    thrust: &'a [CurvePoint<T>],
    power: &'a [CurvePoint<T>],
    /// Thrust and torque for a coefficient of one and one turn per second.
    thrust_scale: T,
    /// The same thrust as the model has it. Who commands a thrust knows no other.
    model_thrust_scale: T,
    torque_scale: T,
    /// The airspeed in diameters per second.
    flow: T,
}

impl<'a, T: Real> Air<'a, T> {
    #[inline]
    pub fn new(
        model: &'a Model<T>,
        rotor: &Rotor<T>,
        airspeed: T,
        density: T,
        variation: &RotorVariation<T>,
    ) -> Self {
        let square = rotor.diameter * rotor.diameter;
        let model_thrust_scale = model.options().air_density * square * square;
        let scale = model_thrust_scale * density;
        let points = model.curve_points();
        // A rotor of another model could name other points.
        let curve = |range: &std::ops::Range<usize>| points.get(range.clone()).unwrap_or_default();
        Self {
            thrust: curve(&rotor.thrust),
            power: curve(&rotor.power),
            thrust_scale: scale * variation.thrust,
            model_thrust_scale,
            torque_scale: scale * variation.torque * rotor.diameter / (T::TWO * T::PI),
            flow: airspeed / rotor.diameter,
        }
    }

    pub fn is_finite(&self) -> bool {
        self.flow.is_finite()
    }

    fn load(&self, speed: T) -> PropellerLoad<T> {
        let torque = self.torque(speed);
        PropellerLoad {
            thrust: self.thrust(speed),
            torque,
            power: torque * speed.select_less(T::ZERO, T::ZERO, speed),
            advance_ratio: self.ratio(speed),
            is_outside: self.is_outside(speed),
        }
    }

    fn ratio(&self, speed: T) -> T {
        let turns = turns(speed);
        if turns > T::ZERO { self.flow / turns } else { T::ZERO }
    }

    #[inline]
    pub fn is_outside(&self, speed: T) -> bool {
        // Constant coefficients need no division.
        let is_table = self.thrust.len() > 1 || self.power.len() > 1;
        is_table
            && [self.thrust, self.power].iter().any(|table| is_outside(table, self.ratio(speed)))
    }

    #[inline]
    pub fn thrust(&self, speed: T) -> T {
        self.thrust_scale * squared(self.thrust, self.flow, turns(speed))
    }

    #[inline]
    pub fn torque(&self, speed: T) -> T {
        self.torque_scale * squared(self.power, self.flow, turns(speed))
    }

    /// How much the thrust falls for each m/s of airspeed.
    #[inline]
    pub fn thrust_damping(&self, speed: T, diameter: T) -> T {
        let turns = turns(speed);
        if turns <= T::ZERO {
            return T::ZERO;
        }
        let (_, slope) = piece(self.thrust, piece_at(self.thrust, self.flow / turns));
        -self.thrust_scale * slope * turns / diameter
    }

    /// The speed that gives this thrust in still air by the model. Zero if none does.
    #[inline]
    pub fn speed_for(&self, thrust: T, still_coefficient: T) -> T {
        let per_square = self.model_thrust_scale * still_coefficient;
        // NaN has to pass, so that a wrong control value is noticed.
        if thrust <= T::ZERO || per_square <= T::ZERO {
            return T::ZERO;
        }
        T::TWO * T::PI * (thrust / per_square).sqrt()
    }

    /// Whether the load of a rotor could fall when it turns faster. With a constant
    /// power coefficient it cannot.
    pub fn has_power_table(&self) -> bool {
        self.power.len() > 1
    }

    /// The speed `w` at which `per_speed * w` and the torque of the air add up to
    /// `torque`, and how fast this sum grows with the speed there. Zero if the sum is
    /// larger at any speed, and infinite if it is always smaller.
    ///
    /// With some tables there are several such speeds. A rotor speeds up from `start`
    /// if the sum is too small there, and else slows down, until it comes to the first
    /// one. This is the one that is found. The sum always grows with the speed there.
    ///
    /// On each piece of the table this is a quadratic equation. The pieces are tried
    /// one after the other, in the direction in which the speed changes.
    #[inline]
    pub fn balance(&self, per_speed: T, torque: T, start: T) -> (T, T) {
        // Everything grows with the speed then, and only one piece counts.
        if !self.has_power_table() || self.flow == T::ZERO {
            let equation = self.equation(piece_at(self.power, T::ZERO), per_speed, torque);
            let turns = if torque > T::ZERO { equation.root().0 } else { T::ZERO };
            return equation.speed_and_growth(turns);
        }
        self.balance_on_table(per_speed, torque, start)
    }

    fn balance_on_table(&self, per_speed: T, torque: T, start: T) -> (T, T) {
        let mut turns = turns(start);
        // At rest the ratio is infinite.
        let mut index = piece_at(self.power, self.flow / turns);
        let is_rising = self.equation(index, per_speed, torque).excess(turns) < T::ZERO;
        loop {
            let equation = self.equation(index, per_speed, torque);
            let (least, most) = self.turns_on(index);
            let end = if is_rising { most } else { least };
            let is_last = if is_rising { !most.is_finite() } else { least <= T::ZERO };
            let (root, basin) = equation.root();
            // Without this, rounding could hide a root at the edge from both pieces.
            let slack = T::ONE + T::from_f64(100.0) * T::EPSILON;
            let is_here = root * slack >= least && root <= most * slack;
            // Only for a value above zero, there is always one on the way down to rest.
            let is_passed = if is_last {
                !is_rising && torque > T::ZERO
            } else {
                (equation.excess(end) < T::ZERO) != is_rising
            };
            if is_passed || is_here && T::TWO * equation.square * turns + basin > T::ZERO {
                let root = root.select_less(least, least, root);
                return equation.speed_and_growth(most.select_less(root, most, root));
            }
            if is_last {
                return equation.speed_and_growth(if is_rising { most } else { T::ZERO });
            }
            // Air from the front has the largest ratio at the lowest speed.
            index = if is_rising == (self.flow > T::ZERO) { index - 1 } else { index + 1 };
            turns = end;
        }
    }

    /// The balance in turns per second, for a piece of the power table.
    #[inline]
    fn equation(&self, index: usize, per_speed: T, torque: T) -> Quadratic<T> {
        let (base, slope) = piece(self.power, index);
        Quadratic {
            square: self.torque_scale * base,
            linear: per_speed * T::TWO * T::PI + self.torque_scale * slope * self.flow,
            value: torque,
        }
    }

    /// The turns per second at which the advance ratio is on a piece of the power
    /// table. Not for still air.
    #[inline]
    fn turns_on(&self, index: usize) -> (T, T) {
        let at = |index: Option<usize>| {
            let ratio = self.power.get(index?)?.ratio;
            // The others belong to air from the other side.
            (ratio * self.flow > T::ZERO).then(|| self.flow / ratio)
        };
        let (before, after) = (at(index.checked_sub(1)), at(Some(index)));
        let (least, most) = if self.flow > T::ZERO { (after, before) } else { (before, after) };
        (least.unwrap_or(T::ZERO), most.unwrap_or(T::ONE / T::ZERO))
    }
}

/// The equation `square x^2 + linear x = value`.
#[derive(Clone, Copy)]
struct Quadratic<T> {
    square: T,
    linear: T,
    value: T,
}

impl<T: Real> Quadratic<T> {
    /// By how much the left side is too large.
    #[inline]
    fn excess(&self, x: T) -> T {
        (self.square * x + self.linear) * x - self.value
    }

    /// The speed in rad/s, and how fast the left side grows with it.
    #[inline]
    fn speed_and_growth(&self, turns: T) -> (T, T) {
        let to_turns = T::TWO * T::PI;
        (turns * to_turns, (T::TWO * self.square * turns + self.linear) / to_turns)
    }

    /// The solution where the left side grows with `x`; there is at most one. Not
    /// finite or not a number if there is none. The second number `b` tells whether `x`
    /// is on the same side of the other solution: `2 square x + b` is above zero then.
    #[inline]
    fn root(&self) -> (T, T) {
        let Self { square, linear, value } = *self;
        let root = (linear * linear + T::from_f64(4.0) * square * value).sqrt();
        // The usual form loses digits if both have the same sign.
        let solution = if linear < T::ZERO {
            (root - linear) / (T::TWO * square)
        } else {
            T::TWO * value / (linear + root)
        };
        (solution, linear + root)
    }
}

/// Turns per second.
#[inline]
fn turns<T: Real>(speed: T) -> T {
    // Faster than a division.
    speed.select_less(T::ZERO, T::ZERO, speed) * T::from_f64(1.0 / std::f64::consts::TAU)
}

/// The coefficient times the square of the turns.
#[inline]
fn squared<T: Real>(points: &[CurvePoint<T>], flow: T, turns: T) -> T {
    if turns <= T::ZERO {
        return T::ZERO;
    }
    let (base, slope) = piece(points, piece_at(points, flow / turns));
    (base * turns + slope * flow) * turns
}

/// Which piece of a table a ratio is on: 0 before the first point, and so on.
#[inline]
fn piece_at<T: Real>(points: &[CurvePoint<T>], ratio: T) -> usize {
    points.partition_point(|point| point.ratio < ratio)
}

/// The base and slope of a piece. Before the first and after the last point the
/// value stays the same.
#[inline]
fn piece<T: Real>(points: &[CurvePoint<T>], index: usize) -> (T, T) {
    let before = index.checked_sub(1).and_then(|index| points.get(index));
    match (before, points.get(index)) {
        (Some(a), Some(b)) => {
            let slope = (b.value - a.value) / (b.ratio - a.ratio);
            (a.value - slope * a.ratio, slope)
        }
        (Some(edge), None) | (None, Some(edge)) => (edge.value, T::ZERO),
        (None, None) => (T::ZERO, T::ZERO),
    }
}

/// A single point is a constant, which has no edge.
#[inline]
fn is_outside<T: Real>(points: &[CurvePoint<T>], ratio: T) -> bool {
    match points {
        [first, .., last] => ratio < first.ratio || last.ratio < ratio,
        _ => false,
    }
}
