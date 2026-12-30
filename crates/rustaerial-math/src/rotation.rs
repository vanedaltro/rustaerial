use std::ops::Mul;

use crate::{
    MINIMUM, Mat3, Real, SpatialForce, SpatialInertia, SpatialMatrix, SpatialMotion, SymMat3, Vec3,
};

/// A quaternion, scalar first. As an attitude it has length one and turns body
/// axes into world axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat<T> {
    /// The scalar.
    pub w: T,
    /// The vector part along x.
    pub x: T,
    /// The vector part along y.
    pub y: T,
    /// The vector part along z.
    pub z: T,
}

impl<T: Real> Default for Quat<T> {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl<T: Real> Quat<T> {
    /// No rotation.
    pub const IDENTITY: Self = Self::new(T::ONE, T::ZERO, T::ZERO, T::ZERO);

    /// A quaternion from its elements, unchanged.
    #[inline]
    pub const fn new(w: T, x: T, y: T, z: T) -> Self {
        Self { w, x, y, z }
    }

    /// The elements, scalar first.
    #[inline]
    #[must_use]
    pub const fn to_array(self) -> [T; 4] {
        [self.w, self.x, self.y, self.z]
    }

    /// A quaternion from its elements, scalar first.
    #[inline]
    #[must_use]
    pub const fn from_array([w, x, y, z]: [T; 4]) -> Self {
        Self::new(w, x, y, z)
    }

    /// The part along x, y and z.
    #[inline]
    #[must_use]
    pub const fn vector(self) -> Vec3<T> {
        Vec3::new(self.x, self.y, self.z)
    }

    /// The length.
    #[inline]
    #[must_use]
    pub fn norm(self) -> T {
        (self.w * self.w + self.vector().dot(self.vector())).sqrt()
    }

    /// The same direction with length one. Zero becomes the identity, as in
    /// MuJoCo. NaN stays NaN, and a length whose square is too large for the
    /// number type gives NaN, so that a failed simulation is noticed.
    #[inline]
    #[must_use]
    pub fn normalized(self) -> Self {
        let norm = self.norm();
        let tiny = T::from_f64(MINIMUM);
        let scale = T::ONE / norm.select_less(tiny, T::ONE, norm);
        // Zero only for an infinite length. Then all elements would become zero,
        // and the next call would take that for the identity.
        let scale = T::ZERO.select_less(scale, scale, T::from_f64(f64::NAN));
        let pick = |value: T, identity| norm.select_less(tiny, identity, value * scale);
        Self::new(
            pick(self.w, T::ONE),
            pick(self.x, T::ZERO),
            pick(self.y, T::ZERO),
            pick(self.z, T::ZERO),
        )
    }

    /// The opposite rotation, for a quaternion of length one.
    #[inline]
    #[must_use]
    pub fn conjugate(self) -> Self {
        Self::new(self.w, -self.x, -self.y, -self.z)
    }

    /// Turns a vector from body to world axes.
    #[inline]
    #[must_use]
    pub fn rotate(self, v: Vec3<T>) -> Vec3<T> {
        let u = self.vector();
        let t = u.cross(v) * T::TWO;
        v + t * self.w + u.cross(t)
    }

    /// Turns a vector from world to body axes.
    #[inline]
    #[must_use]
    pub fn inverse_rotate(self, v: Vec3<T>) -> Vec3<T> {
        self.conjugate().rotate(v)
    }

    /// The rotation about the direction of `v` by its length in radians.
    #[inline]
    #[must_use]
    pub fn from_rotation_vector(v: Vec3<T>) -> Self {
        let angle = v.norm();
        let (sin, cos) = (angle * T::HALF).sin_cos();
        // sin(a/2)/a is accurate for every angle except zero, where it is 1/2.
        let is_zero = |then, otherwise| T::ZERO.select_less(angle, otherwise, then);
        let factor = is_zero(T::HALF, sin / is_zero(T::ONE, angle));
        // The comparison hides a NaN in the angle, but `v` and `cos` keep it.
        let u = v * factor;
        Self::new(cos, u.x, u.y, u.z)
    }

    /// The rotation about `axis`, which has length one, by `angle` in radians.
    #[inline]
    #[must_use]
    pub fn from_axis_angle(axis: Vec3<T>, angle: T) -> Self {
        let (sin, cos) = (angle * T::HALF).sin_cos();
        let u = axis * sin;
        Self::new(cos, u.x, u.y, u.z)
    }

    /// The shortest rotation vector that gives this attitude: axis times angle,
    /// with an angle up to pi.
    #[inline]
    #[must_use]
    pub fn rotation_vector(self) -> Vec3<T> {
        // q and -q are the same attitude; the one with w >= 0 is the shorter.
        let sign = self.w.select_less(T::ZERO, -T::ONE, T::ONE);
        let u = self.vector() * sign;
        let sin = u.norm();
        let angle = T::TWO * sin.atan2(self.w * sign);
        let is_zero = |then, otherwise| T::ZERO.select_less(sin, otherwise, then);
        u * is_zero(T::TWO, angle / is_zero(T::ONE, sin))
    }

    /// The attitude after turning for `time` with a constant angular velocity
    /// in body axes. This is exact, for any angle. The result has length one.
    #[inline]
    #[must_use]
    pub fn integrated(self, body_rate: Vec3<T>, time: T) -> Self {
        (self * Self::from_rotation_vector(body_rate * time)).normalized()
    }

    /// The rotation matrix from body to world axes.
    #[inline]
    #[must_use]
    pub fn to_matrix(self) -> Mat3<T> {
        let Self { w, x, y, z } = self;
        let two = T::TWO;
        Mat3::from_rows(
            Vec3::new(T::ONE - two * (y * y + z * z), two * (x * y - w * z), two * (x * z + w * y)),
            Vec3::new(two * (x * y + w * z), T::ONE - two * (x * x + z * z), two * (y * z - w * x)),
            Vec3::new(two * (x * z - w * y), two * (y * z + w * x), T::ONE - two * (x * x + y * y)),
        )
    }

    /// The attitude of a rotation matrix.
    ///
    /// Starts from the largest element, which avoids dividing by a small one:
    /// S. W. Shepperd, "Quaternion from Rotation Matrix", *Journal of Guidance
    /// and Control* 1(3), 1978.
    #[must_use]
    pub fn from_matrix(m: Mat3<T>) -> Self {
        let (xx, yy, zz) = (m.x.x, m.y.y, m.z.z);
        let one = T::ONE;
        // Each line is four times one element, times all four.
        let q = if xx + yy + zz > T::ZERO {
            Self::new(one + xx + yy + zz, m.z.y - m.y.z, m.x.z - m.z.x, m.y.x - m.x.y)
        } else if xx >= yy && xx >= zz {
            Self::new(m.z.y - m.y.z, one + xx - yy - zz, m.x.y + m.y.x, m.x.z + m.z.x)
        } else if yy >= zz {
            Self::new(m.x.z - m.z.x, m.x.y + m.y.x, one - xx + yy - zz, m.y.z + m.z.y)
        } else {
            Self::new(m.y.x - m.x.y, m.x.z + m.z.x, m.y.z + m.z.y, one - xx - yy + zz)
        };
        q.normalized()
    }

    /// Whether every element is finite.
    #[must_use]
    pub fn is_finite(self) -> bool {
        self.w.is_finite() && self.vector().is_finite()
    }

    /// The same quaternion in another number type.
    #[must_use]
    pub fn cast<U: Real>(self) -> Quat<U> {
        Quat::from_array(self.to_array().map(|value| U::from_f64(value.to_f64())))
    }
}

/// `a * b` turns by `b` first, in the axes that `a` leads from.
impl<T: Real> Mul for Quat<T> {
    type Output = Self;
    #[inline]
    fn mul(self, b: Self) -> Self {
        let a = self;
        Self::new(
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        )
    }
}

/// The pose of a child frame in its parent, for example of a body in the world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame<T> {
    /// Turns child axes into parent axes.
    pub rotation: Mat3<T>,
    /// The origin of the child, in parent axes.
    pub position: Vec3<T>,
}

impl<T: Real> Default for Frame<T> {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl<T: Real> Frame<T> {
    /// Child and parent are the same.
    pub const IDENTITY: Self = Self { rotation: Mat3::IDENTITY, position: Vec3::ZERO };

    /// A frame from an attitude of length one and a position.
    #[inline]
    #[must_use]
    pub fn new(attitude: Quat<T>, position: Vec3<T>) -> Self {
        Self { rotation: attitude.to_matrix(), position }
    }

    /// The z axis of the frame, in the parent.
    #[inline]
    #[must_use]
    pub fn axis_z(&self) -> Vec3<T> {
        let Mat3 { x, y, z } = self.rotation;
        Vec3::new(x.z, y.z, z.z)
    }

    /// Parent coordinates of a point given in child coordinates.
    #[inline]
    #[must_use]
    pub fn point_to_parent(&self, point: Vec3<T>) -> Vec3<T> {
        self.rotation * point + self.position
    }

    /// Child coordinates of a point given in parent coordinates.
    #[inline]
    #[must_use]
    pub fn point_to_child(&self, point: Vec3<T>) -> Vec3<T> {
        self.rotation.transpose_mul(point - self.position)
    }

    /// A motion vector of the child frame, written in the parent frame.
    #[inline]
    #[must_use]
    pub fn motion_to_parent(&self, motion: SpatialMotion<T>) -> SpatialMotion<T> {
        let angular = self.rotation * motion.angular;
        let linear = self.rotation * motion.linear + self.position.cross(angular);
        SpatialMotion { angular, linear }
    }

    /// A motion vector of the parent frame, written in the child frame.
    #[inline]
    #[must_use]
    pub fn motion_to_child(&self, motion: SpatialMotion<T>) -> SpatialMotion<T> {
        SpatialMotion {
            angular: self.rotation.transpose_mul(motion.angular),
            linear: self.rotation.transpose_mul(motion.at_point(self.position)),
        }
    }

    /// A force vector of the child frame, written in the parent frame.
    #[inline]
    #[must_use]
    pub fn force_to_parent(&self, force: SpatialForce<T>) -> SpatialForce<T> {
        let linear = self.rotation * force.linear;
        let angular = self.rotation * force.angular + self.position.cross(linear);
        SpatialForce { angular, linear }
    }

    /// A force vector of the parent frame, written in the child frame.
    #[inline]
    #[must_use]
    pub fn force_to_child(&self, force: SpatialForce<T>) -> SpatialForce<T> {
        let angular = force.angular - self.position.cross(force.linear);
        SpatialForce {
            angular: self.rotation.transpose_mul(angular),
            linear: self.rotation.transpose_mul(force.linear),
        }
    }

    /// An inertia of the child frame, written in the parent frame.
    #[inline]
    #[must_use]
    pub fn inertia_to_parent(&self, inertia: &SpatialInertia<T>) -> SpatialInertia<T> {
        // RBDA chapter 2: X* I X^-1, first the rotation, then the shift.
        let r = self.rotation;
        let p = Mat3::skew(self.position);
        let linear: SymMat3<T> = inertia.linear.rotated(r);
        let turned = r * inertia.coupling * r.transpose();
        let coupling = turned + p * linear.to_mat3();
        let shift = p * coupling.transpose() - turned * p;
        let angular = inertia.angular.rotated(r) + shift.symmetric_part();
        SpatialInertia { angular, coupling, linear }
    }

    /// A matrix from motion to force of the child frame, written in the parent
    /// frame.
    #[inline]
    #[must_use]
    pub fn matrix_to_parent(&self, matrix: &SpatialMatrix<T>) -> SpatialMatrix<T> {
        // The same as above, but the lower left block does not follow from the
        // upper right one.
        let turned = |block: Mat3<T>| self.rotation * block * self.rotation.transpose();
        let p = Mat3::skew(self.position);
        let linear_to_force = turned(matrix.linear_to_force);
        let linear_to_torque = turned(matrix.linear_to_torque);
        let angular_to_force = turned(matrix.angular_to_force) - linear_to_force * p;
        SpatialMatrix {
            angular_to_torque: turned(matrix.angular_to_torque) - linear_to_torque * p
                + p * angular_to_force,
            linear_to_torque: linear_to_torque + p * linear_to_force,
            angular_to_force,
            linear_to_force,
        }
    }
}

/// `a * b` is the pose of `b`'s child in `a`'s parent.
impl<T: Real> Mul for Frame<T> {
    type Output = Self;
    #[inline]
    fn mul(self, child: Self) -> Self {
        Self {
            rotation: self.rotation * child.rotation,
            position: self.point_to_parent(child.position),
        }
    }
}
