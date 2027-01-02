use std::fmt::{Debug, Display};
use std::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

/// The number type of the physics: `f32` or `f64`.
///
/// A later type may hold one number for each of several copies. For such a type
/// a comparison has no single answer. So physics code uses
/// [`select_less`](Real::select_less) where computing both sides costs nothing,
/// and branches on values only where that saves real work.
pub trait Real:
    Copy
    + Debug
    + Display
    + Default
    + PartialOrd
    + Send
    + Sync
    + 'static
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
    + AddAssign
    + SubAssign
    + MulAssign
    + DivAssign
{
    /// 0
    const ZERO: Self;
    /// 1
    const ONE: Self;
    /// 1/2
    const HALF: Self;
    /// 2
    const TWO: Self;
    /// The ratio of a circle's circumference to its diameter.
    const PI: Self;
    /// The distance from 1 to the next larger number.
    const EPSILON: Self;

    /// The nearest number of this type. Used for constants in formulas.
    #[must_use]
    fn from_f64(value: f64) -> Self;
    /// This number in 64 bit, which is exact.
    #[must_use]
    fn to_f64(self) -> f64;
    /// Whether this is neither infinite nor NaN.
    #[must_use]
    fn is_finite(self) -> bool;
    /// `then` if `self < limit`, else `otherwise`. NaN counts as not less.
    #[must_use]
    fn select_less(self, limit: Self, then: Self, otherwise: Self) -> Self;
    /// The size without the sign.
    #[must_use]
    fn abs(self) -> Self;
    /// The square root, NaN below zero.
    #[must_use]
    fn sqrt(self) -> Self;
    /// Sine and cosine of an angle in radians.
    #[must_use]
    fn sin_cos(self) -> (Self, Self);
    /// The angle of the point `(x, self)` from the x axis, from -pi to pi.
    #[must_use]
    fn atan2(self, x: Self) -> Self;
    /// e to this power.
    #[must_use]
    fn exp(self) -> Self;
    /// e to this power less 1, with all its digits also where the power is near zero.
    #[must_use]
    fn exp_m1(self) -> Self;
    /// The natural logarithm, NaN below zero.
    #[must_use]
    fn ln(self) -> Self;
    /// The largest whole number that is not above this.
    #[must_use]
    fn floor(self) -> Self;
    /// This number to any power.
    #[must_use]
    fn powf(self, exponent: Self) -> Self;
}

macro_rules! real {
    ($type:ident) => {
        impl Real for $type {
            const ZERO: Self = 0.0;
            const ONE: Self = 1.0;
            const HALF: Self = 0.5;
            const TWO: Self = 2.0;
            const PI: Self = std::f64::consts::PI as $type;
            const EPSILON: Self = $type::EPSILON;

            #[inline]
            fn from_f64(value: f64) -> Self {
                value as $type
            }
            #[inline]
            fn to_f64(self) -> f64 {
                f64::from(self)
            }
            #[inline]
            fn is_finite(self) -> bool {
                $type::is_finite(self)
            }
            #[inline]
            fn select_less(self, limit: Self, then: Self, otherwise: Self) -> Self {
                if self < limit { then } else { otherwise }
            }
            #[inline]
            fn abs(self) -> Self {
                $type::abs(self)
            }
            #[inline]
            fn sqrt(self) -> Self {
                $type::sqrt(self)
            }
            #[inline]
            fn sin_cos(self) -> (Self, Self) {
                $type::sin_cos(self)
            }
            #[inline]
            fn atan2(self, x: Self) -> Self {
                $type::atan2(self, x)
            }
            #[inline]
            fn exp(self) -> Self {
                $type::exp(self)
            }
            #[inline]
            fn exp_m1(self) -> Self {
                $type::exp_m1(self)
            }
            #[inline]
            fn ln(self) -> Self {
                $type::ln(self)
            }
            #[inline]
            fn floor(self) -> Self {
                $type::floor(self)
            }
            #[inline]
            fn powf(self, exponent: Self) -> Self {
                $type::powf(self, exponent)
            }
        }
    };
}

#[allow(clippy::cast_possible_truncation, reason = "rounding to 32 bit is the purpose")]
mod single {
    use super::Real;
    real!(f32);
}
mod double {
    use super::Real;
    real!(f64);
}
