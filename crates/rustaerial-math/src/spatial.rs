use std::ops::Mul;

use crate::{Mat3, Real, SymMat3, Vec3};

/// A spatial velocity or acceleration.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SpatialMotion<T> {
    /// The angular part.
    pub angular: Vec3<T>,
    /// The linear part, of the point of the body that is at the origin.
    pub linear: Vec3<T>,
}

fieldwise!(SpatialMotion { angular, linear });

/// A spatial force or momentum.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SpatialForce<T> {
    /// The torque about the origin.
    pub angular: Vec3<T>,
    /// The force.
    pub linear: Vec3<T>,
}

fieldwise!(SpatialForce { angular, linear });

impl<T: Real> SpatialMotion<T> {
    /// No motion.
    pub const ZERO: Self = Self { angular: Vec3::ZERO, linear: Vec3::ZERO };

    /// A motion from its parts.
    #[inline]
    pub const fn new(angular: Vec3<T>, linear: Vec3<T>) -> Self {
        Self { angular, linear }
    }

    /// The velocity of the point of the body that is at `point`.
    #[inline]
    #[must_use]
    pub fn at_point(self, point: Vec3<T>) -> Vec3<T> {
        self.linear + self.angular.cross(point)
    }

    /// The scalar product with a force: the power.
    #[inline]
    #[must_use]
    pub fn dot(self, force: SpatialForce<T>) -> T {
        self.angular.dot(force.angular) + self.linear.dot(force.linear)
    }

    /// `self x other`, the rate of change of a motion vector that moves with
    /// this velocity (RBDA section 2.9).
    #[inline]
    #[must_use]
    pub fn cross(self, other: Self) -> Self {
        Self {
            angular: self.angular.cross(other.angular),
            linear: self.angular.cross(other.linear) + self.linear.cross(other.angular),
        }
    }

    /// `self x* force`, the rate of change of a force vector that moves with
    /// this velocity (RBDA section 2.9).
    #[inline]
    #[must_use]
    pub fn cross_force(self, force: SpatialForce<T>) -> SpatialForce<T> {
        SpatialForce {
            angular: self.angular.cross(force.angular) + self.linear.cross(force.linear),
            linear: self.angular.cross(force.linear),
        }
    }
}

impl<T: Real> SpatialForce<T> {
    /// No force.
    pub const ZERO: Self = Self { angular: Vec3::ZERO, linear: Vec3::ZERO };

    /// A force from its parts.
    #[inline]
    pub const fn new(angular: Vec3<T>, linear: Vec3<T>) -> Self {
        Self { angular, linear }
    }

    /// A force that acts at `point`, with its torque about the origin.
    #[inline]
    #[must_use]
    pub fn at_point(force: Vec3<T>, point: Vec3<T>) -> Self {
        Self { angular: point.cross(force), linear: force }
    }
}

/// The inertia of a rigid body about the origin of a frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RigidInertia<T> {
    /// The mass.
    pub mass: T,
    /// The mass times the position of its centre.
    pub first_moment: Vec3<T>,
    /// The rotational inertia about the origin, not about the centre.
    pub rotational: SymMat3<T>,
}

fieldwise!(RigidInertia { mass, first_moment, rotational });

impl<T: Real> RigidInertia<T> {
    /// The inertia of a mass whose centre is at `center`, with this rotational
    /// inertia about its centre (RBDA section 2.13).
    #[inline]
    #[must_use]
    pub fn new(mass: T, center: Vec3<T>, about_center: SymMat3<T>) -> Self {
        let squared = SymMat3::diagonal(Vec3::splat(center.dot(center)));
        let shift = (squared - SymMat3::outer(center)) * mass;
        Self { mass, first_moment: center * mass, rotational: about_center + shift }
    }
}

/// The momentum of a body that moves this way.
impl<T: Real> Mul<SpatialMotion<T>> for RigidInertia<T> {
    type Output = SpatialForce<T>;
    #[inline]
    fn mul(self, motion: SpatialMotion<T>) -> SpatialForce<T> {
        SpatialForce {
            angular: self.rotational * motion.angular + self.first_moment.cross(motion.linear),
            linear: motion.linear * self.mass - self.first_moment.cross(motion.angular),
        }
    }
}

/// A symmetric 6x6 matrix from motion to force vectors, such as an
/// articulated-body inertia.
///
/// ```text
/// | torque |   | angular     coupling |   | angular velocity |
/// | force  | = | coupling^T  linear   | * | linear velocity  |
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SpatialInertia<T> {
    /// From angular velocity to torque.
    pub angular: SymMat3<T>,
    /// From linear velocity to torque. Its transpose leads from angular velocity
    /// to force.
    pub coupling: Mat3<T>,
    /// From linear velocity to force.
    pub linear: SymMat3<T>,
}

fieldwise!(SpatialInertia { angular, coupling, linear });

impl<T: Real> SpatialInertia<T> {
    /// All zeros.
    pub const ZERO: Self =
        Self { angular: SymMat3::ZERO, coupling: Mat3::ZERO, linear: SymMat3::ZERO };

    /// `force force^T`, which the articulated-body algorithm subtracts for each
    /// joint, divided by a scalar (RBDA chapter 7).
    #[inline]
    #[must_use]
    pub fn outer(force: SpatialForce<T>) -> Self {
        let SpatialForce { angular: a, linear: l } = force;
        Self { angular: SymMat3::outer(a), coupling: Mat3::outer(a, l), linear: SymMat3::outer(l) }
    }
}

impl<T: Real> From<RigidInertia<T>> for SpatialInertia<T> {
    #[inline]
    fn from(rigid: RigidInertia<T>) -> Self {
        Self {
            angular: rigid.rotational,
            coupling: Mat3::skew(rigid.first_moment),
            linear: SymMat3::diagonal(Vec3::splat(rigid.mass)),
        }
    }
}

impl<T: Real> Mul<SpatialMotion<T>> for SpatialInertia<T> {
    type Output = SpatialForce<T>;
    #[inline]
    fn mul(self, motion: SpatialMotion<T>) -> SpatialForce<T> {
        SpatialForce {
            angular: self.angular * motion.angular + self.coupling * motion.linear,
            linear: self.coupling.transpose_mul(motion.angular) + self.linear * motion.linear,
        }
    }
}

/// Any 6x6 matrix from motion to force vectors, such as the derivative of a
/// force by velocity.
///
/// The name of a block says from what to what: `linear_to_torque` times a
/// linear velocity is a torque.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SpatialMatrix<T> {
    /// From angular velocity to torque.
    pub angular_to_torque: Mat3<T>,
    /// From linear velocity to torque.
    pub linear_to_torque: Mat3<T>,
    /// From angular velocity to force.
    pub angular_to_force: Mat3<T>,
    /// From linear velocity to force.
    pub linear_to_force: Mat3<T>,
}

fieldwise!(SpatialMatrix {
    angular_to_torque,
    linear_to_torque,
    angular_to_force,
    linear_to_force
});

impl<T: Real> SpatialMatrix<T> {
    /// All zeros.
    pub const ZERO: Self = Self {
        angular_to_torque: Mat3::ZERO,
        linear_to_torque: Mat3::ZERO,
        angular_to_force: Mat3::ZERO,
        linear_to_force: Mat3::ZERO,
    };

    /// Half the sum of the matrix and its transpose.
    #[inline]
    #[must_use]
    pub fn symmetric_part(&self) -> SpatialInertia<T> {
        SpatialInertia {
            angular: self.angular_to_torque.symmetric_part(),
            coupling: (self.linear_to_torque + self.angular_to_force.transpose()) * T::HALF,
            linear: self.linear_to_force.symmetric_part(),
        }
    }
}

impl<T: Real> From<SpatialInertia<T>> for SpatialMatrix<T> {
    #[inline]
    fn from(symmetric: SpatialInertia<T>) -> Self {
        Self {
            angular_to_torque: symmetric.angular.to_mat3(),
            linear_to_torque: symmetric.coupling,
            angular_to_force: symmetric.coupling.transpose(),
            linear_to_force: symmetric.linear.to_mat3(),
        }
    }
}

impl<T: Real> Mul<SpatialMotion<T>> for SpatialMatrix<T> {
    type Output = SpatialForce<T>;
    #[inline]
    fn mul(self, motion: SpatialMotion<T>) -> SpatialForce<T> {
        let SpatialMotion { angular, linear } = motion;
        SpatialForce {
            angular: self.angular_to_torque * angular + self.linear_to_torque * linear,
            linear: self.angular_to_force * angular + self.linear_to_force * linear,
        }
    }
}
