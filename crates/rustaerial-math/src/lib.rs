//! The number type, rotations, frames and spatial algebra of rustaerial.
//!
//! - [`Real`] is the number type: `f32` or `f64`.
//! - [`Vec3`], [`Mat3`] and [`SymMat3`] are plain 3D algebra.
//! - [`Quat`] is an attitude, [`Frame`] a pose.
//! - [`SpatialMotion`], [`SpatialForce`], [`RigidInertia`], [`SpatialInertia`]
//!   and [`SpatialMatrix`] join rotation and translation, as in Roy Featherstone,
//!   *Rigid Body Dynamics Algorithms*, Springer 2008. "RBDA" in the comments
//!   means this book.
//! - [`Random`] gives random numbers that do not depend on the order of work.
//!
//! # Conventions
//!
//! Units are SI and axes are right-handed. Quaternions put the scalar first and
//! turn body axes into world axes. Spatial vectors put the angular part first
//! and refer to the origin of the frame they are written in.
//!
//! No function here panics. Impossible requests, such as the inverse of a
//! singular matrix, give infinities or NaN.

/// Arithmetic that works on each field alone.
macro_rules! fieldwise {
    ($name:ident { $($field:ident),+ }) => {
        impl<T: $crate::Real> std::ops::Add for $name<T> {
            type Output = Self;
            #[inline]
            fn add(self, other: Self) -> Self {
                Self { $($field: self.$field + other.$field),+ }
            }
        }
        impl<T: $crate::Real> std::ops::Sub for $name<T> {
            type Output = Self;
            #[inline]
            fn sub(self, other: Self) -> Self {
                Self { $($field: self.$field - other.$field),+ }
            }
        }
        impl<T: $crate::Real> std::ops::Neg for $name<T> {
            type Output = Self;
            #[inline]
            fn neg(self) -> Self {
                Self { $($field: -self.$field),+ }
            }
        }
        /// Every element times a number.
        impl<T: $crate::Real> std::ops::Mul<T> for $name<T> {
            type Output = Self;
            #[inline]
            fn mul(self, factor: T) -> Self {
                Self { $($field: self.$field * factor),+ }
            }
        }
        impl<T: $crate::Real> std::ops::AddAssign for $name<T> {
            #[inline]
            fn add_assign(&mut self, other: Self) {
                *self = *self + other;
            }
        }
        impl<T: $crate::Real> std::ops::SubAssign for $name<T> {
            #[inline]
            fn sub_assign(&mut self, other: Self) {
                *self = *self - other;
            }
        }
    };
}

/// Anything smaller counts as zero, as in MuJoCo (`mjMINVAL`).
pub const MINIMUM: f64 = 1e-15;

mod matrix;
mod random;
mod real;
mod rotation;
mod spatial;
mod vector;

#[cfg(test)]
mod tests;

pub use matrix::{Mat3, SymMat3};
pub use random::Random;
pub use real::Real;
pub use rotation::{Frame, Quat};
pub use spatial::{RigidInertia, SpatialForce, SpatialInertia, SpatialMatrix, SpatialMotion};
pub use vector::Vec3;
