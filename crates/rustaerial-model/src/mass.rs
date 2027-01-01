use rustaerial_math::{MINIMUM, Quat, Real, RigidInertia, SymMat3, Vec3};

use crate::MassError;

/// How many numbers [`MassProperties`] are.
pub(crate) const MASS_SIZE: usize = 11;

/// The mass of a body and how it is spread, in body axes.
///
/// Kept as principal moments and axes, as in MuJoCo, because the inertia-box
/// fluid model needs them. A tensor with two equal moments does not say which
/// axes were meant, so they cannot be found again later.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassProperties<T> {
    /// The mass in kg.
    pub mass: T,
    /// The centre of mass.
    pub center: Vec3<T>,
    /// The moments of inertia about the principal axes through the centre.
    pub principal: Vec3<T>,
    /// Turns the principal axes into body axes. Length one.
    pub attitude: Quat<T>,
}

/// No mass.
impl<T: Real> Default for MassProperties<T> {
    fn default() -> Self {
        Self { mass: T::ZERO, center: Vec3::ZERO, principal: Vec3::ZERO, attitude: Quat::IDENTITY }
    }
}

impl<T: Real> MassProperties<T> {
    /// Mass properties from the inertia tensor about the centre of mass, in
    /// body axes. The off-diagonal elements are `-∫xy dm` and so on.
    #[must_use]
    pub fn from_tensor(mass: T, center: Vec3<T>, about_center: SymMat3<T>) -> Self {
        let (principal, axes) = about_center.eigen();
        // A thin rod has one moment of zero, which rounding can make negative.
        let Vec3 { x, y, z } = principal;
        let largest = [x, y, z].into_iter().fold(T::ZERO, |most, v| most.select_less(v, v, most));
        let rounding = -T::from_f64(8.0) * T::EPSILON * largest;
        let clean = |v: T| if v < T::ZERO && v >= rounding { T::ZERO } else { v };
        let principal = Vec3::new(clean(x), clean(y), clean(z));
        Self { mass, center, principal, attitude: Quat::from_matrix(axes) }
    }

    /// The inertia tensor about the centre of mass, in body axes.
    #[inline]
    #[must_use]
    pub fn tensor(&self) -> SymMat3<T> {
        SymMat3::diagonal(self.principal).rotated(self.attitude.to_matrix())
    }

    /// The inertia about the body origin, in body axes.
    #[inline]
    #[must_use]
    pub fn rigid_inertia(&self) -> RigidInertia<T> {
        RigidInertia::new(self.mass, self.center, self.tensor())
    }

    /// Checks that a body can have these properties. Zero mass is allowed, for
    /// bodies that only connect others.
    ///
    /// # Errors
    ///
    /// Says what is wrong.
    pub fn check(&self) -> Result<(), MassError> {
        let Self { mass, center, principal, attitude } = self;
        let Vec3 { x, y, z } = *principal;
        let finite = [mass.is_finite(), center.is_finite(), principal.is_finite()];
        // The length can be infinite although no element is.
        if finite != [true; 3] || !attitude.norm().is_finite() {
            return Err(MassError::NotFinite);
        }
        if [*mass, x, y, z].into_iter().any(|value| value < T::ZERO) {
            return Err(MassError::Negative);
        }
        if attitude.norm() <= T::from_f64(MINIMUM) {
            return Err(MassError::NoAttitude);
        }
        // A flat plate has exactly the sum. Files round to about six digits.
        let slack = T::from_f64(1.0 + 1e-5);
        if x > (y + z) * slack || y > (x + z) * slack || z > (x + y) * slack {
            return Err(MassError::Triangle);
        }
        Ok(())
    }

    /// The same check for the body of an aircraft, where one moment of inertia can be larger
    /// than the sum of the others. No real body has that, but the estimates in the files of
    /// some aircraft do. The energy of a motion is still positive, so it needs no other care.
    ///
    /// # Errors
    ///
    /// Says what else is wrong.
    pub fn check_estimate(&self) -> Result<(), MassError> {
        // It is what `check` looks at last.
        self.check().or_else(|error| (error == MassError::Triangle).then_some(()).ok_or(error))
    }

    /// The same properties with an attitude of length one. An attitude that has
    /// it already, except for rounding, is not touched: writing back what was
    /// read must not change any bit.
    pub(crate) fn with_unit_attitude(self) -> Self {
        let error = (self.attitude.norm() - T::ONE).abs();
        if error <= T::from_f64(4.0) * T::EPSILON {
            return self;
        }
        Self { attitude: self.attitude.normalized(), ..self }
    }

    /// The same properties in another number type.
    #[must_use]
    pub fn cast<U: Real>(&self) -> MassProperties<U> {
        MassProperties {
            mass: U::from_f64(self.mass.to_f64()),
            center: self.center.cast(),
            principal: self.principal.cast(),
            attitude: self.attitude.cast(),
        }
    }

    pub(crate) fn to_array(self) -> [T; MASS_SIZE] {
        let Self { mass, center: c, principal: p, attitude: q } = self;
        [mass, c.x, c.y, c.z, p.x, p.y, p.z, q.w, q.x, q.y, q.z]
    }

    pub(crate) fn from_array(values: [T; MASS_SIZE]) -> Self {
        let [mass, cx, cy, cz, px, py, pz, w, x, y, z] = values;
        Self {
            mass,
            center: Vec3::new(cx, cy, cz),
            principal: Vec3::new(px, py, pz),
            attitude: Quat::new(w, x, y, z),
        }
    }
}
