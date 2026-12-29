use crate::Real;

/// Three numbers along x, y and z.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3<T> {
    /// Along x.
    pub x: T,
    /// Along y.
    pub y: T,
    /// Along z.
    pub z: T,
}

fieldwise!(Vec3 { x, y, z });

impl<T: Real> Vec3<T> {
    /// The zero vector.
    pub const ZERO: Self = Self::new(T::ZERO, T::ZERO, T::ZERO);

    /// A vector from its elements.
    #[inline]
    pub const fn new(x: T, y: T, z: T) -> Self {
        Self { x, y, z }
    }

    /// The same number three times.
    #[inline]
    #[must_use]
    pub const fn splat(value: T) -> Self {
        Self::new(value, value, value)
    }

    /// The vector as an array.
    #[inline]
    #[must_use]
    pub const fn to_array(self) -> [T; 3] {
        [self.x, self.y, self.z]
    }

    /// A vector from an array.
    #[inline]
    #[must_use]
    pub const fn from_array([x, y, z]: [T; 3]) -> Self {
        Self::new(x, y, z)
    }

    /// The scalar product.
    #[inline]
    #[must_use]
    pub fn dot(self, other: Self) -> T {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    /// The vector product `self x other`.
    #[inline]
    #[must_use]
    pub fn cross(self, other: Self) -> Self {
        Self::new(
            self.y * other.z - self.z * other.y,
            self.z * other.x - self.x * other.z,
            self.x * other.y - self.y * other.x,
        )
    }

    /// Element by element product.
    #[inline]
    #[must_use]
    pub fn component_mul(self, other: Self) -> Self {
        Self::new(self.x * other.x, self.y * other.y, self.z * other.z)
    }

    /// The length.
    #[inline]
    #[must_use]
    pub fn norm(self) -> T {
        self.dot(self).sqrt()
    }

    /// Whether every element is finite.
    #[must_use]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    /// The same vector in another number type.
    #[must_use]
    pub fn cast<U: Real>(self) -> Vec3<U> {
        let [x, y, z] = self.to_array().map(|value| U::from_f64(value.to_f64()));
        Vec3::new(x, y, z)
    }
}
