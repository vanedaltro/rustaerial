//! How a constraint reacts to an error: the stiffness, damping and regularisation that
//! follow from [`Softness`].
//!
//! Adapted from `clampSolRef`, `computeB`, `getimpedance` and `mj_makeImpedance` in
//! `engine_core_constraint.c` of MuJoCo 4.2.0, see THIRD-PARTY.md.

use rustaerial_math::{MINIMUM, Real};
use rustaerial_model::{Model, Softness};

/// The limits of the impedance, MuJoCo's `mjMINIMP` and `mjMAXIMP`. At 0 a constraint
/// would do nothing, at 1 it would have no solution if two of them disagree.
const IMPEDANCE: (f64, f64) = (0.0001, 0.9999);

/// How a constraint reacts at one moment.
#[derive(Clone, Copy, Debug)]
pub(super) struct Reaction<T> {
    /// The wanted acceleration for each metre or radian of error.
    pub stiffness: T,
    /// The wanted acceleration for each unit of velocity.
    pub damping: T,
    /// The part of the wanted acceleration that the constraint reaches alone.
    pub impedance: T,
}

impl<T: Real> Reaction<T> {
    /// `error` is the distance minus the margin.
    pub fn new(model: &Model<T>, softness: &Softness<T>, error: T) -> Self {
        let curve = clamped(softness.impedance);
        let [time, ratio] = reference(model, softness.reference);
        let least = T::from_f64(MINIMUM);
        let (width, impedance) = (curve[1], impedance(curve, error));
        let stiffness = if time > T::ZERO {
            let product = width * time * ratio;
            T::ONE / max(least, product * product)
        } else {
            -time / max(least, width * width)
        };
        Self { stiffness: stiffness * impedance, damping: damping([time, ratio], width), impedance }
    }

    /// The damping for the directions of friction, if they have a reference of their own.
    pub fn friction_damping(&self, model: &Model<T>, own: [T; 2], softness: &Softness<T>) -> T {
        let is_mixed = (own[0] > T::ZERO) != (own[1] > T::ZERO);
        if is_mixed || own == [T::ZERO; 2] {
            return self.damping;
        }
        damping(reference(model, own), clamped(softness.impedance)[1])
    }

    /// How much a unit force changes the wanted acceleration, for a constraint that
    /// `weight` says how easily it moves.
    pub fn regularization(&self, weight: T) -> T {
        max(T::from_f64(MINIMUM), (T::ONE - self.impedance) * weight / self.impedance)
    }
}

/// The least regularisation that has a meaning: a share of `weight`, which says how easily
/// what the constraint acts on moves. That is 2e-15 in 64 bit and 1e-6 in 32.
///
/// Friction close to zero in a pyramidal cone asks for less, down to 1e-14, and so do large
/// ratios of friction. Then the rounding errors of the accelerations, times the stiffness,
/// are larger than the forces, and in 32 bit the search can lead to senseless numbers.
/// MuJoCo has no such limit, and in 64 bit it changes almost nothing. On the random problems
/// of the tests in 32 bit, a smaller number than this fails more often, and a larger one
/// makes the results that are good now worse.
pub(super) fn least_regularization<T: Real>(weight: T) -> T {
    T::from_f64(8.0) * T::EPSILON * weight
}

pub(super) fn max<T: Real>(a: T, b: T) -> T {
    a.select_less(b, b, a)
}

fn min<T: Real>(a: T, b: T) -> T {
    b.select_less(a, b, a)
}

fn clamped<T: Real>([start, end, width, middle, power]: [T; 5]) -> [T; 5] {
    let within = |value| min(T::from_f64(IMPEDANCE.1), max(T::from_f64(IMPEDANCE.0), value));
    [within(start), within(end), max(T::ZERO, width), within(middle), max(T::ONE, power)]
}

/// The two numbers of a reference, with the default in place of a mixture.
fn reference<T: Real>(model: &Model<T>, [mut time, mut ratio]: [T; 2]) -> [T; 2] {
    if (time > T::ZERO) != (ratio > T::ZERO) {
        [time, ratio] = Softness::default().reference;
    }
    let options = model.options();
    if options.constraints.safe_reference && time > T::ZERO {
        time = max(time, T::TWO * options.timestep);
    }
    [time, ratio]
}

fn damping<T: Real>([time, ratio]: [T; 2], width: T) -> T {
    let least = T::from_f64(MINIMUM);
    if ratio > T::ZERO { T::TWO / max(least, width * time) } else { -ratio / max(least, width) }
}

/// The curve goes from `start` without an error to `end` at the error `width`.
fn impedance<T: Real>([start, end, width, middle, power]: [T; 5], error: T) -> T {
    if start == end || width <= T::from_f64(MINIMUM) {
        return (start + end) * T::HALF;
    }
    let x = error.abs() / width;
    if x >= T::ONE {
        return end;
    }
    let share = if power == T::ONE {
        x
    } else if x <= middle {
        x.powf(power) / middle.powf(power - T::ONE)
    } else {
        T::ONE - (T::ONE - x).powf(power) / (T::ONE - middle).powf(power - T::ONE)
    };
    start + share * (end - start)
}
