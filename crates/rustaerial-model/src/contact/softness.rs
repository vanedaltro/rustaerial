use rustaerial_math::Real;

use crate::Range;

/// How hard a contact, a joint limit or friction loss is: MuJoCo's `solref` and
/// `solimp`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Softness<T> {
    /// How the error goes away. Two numbers above zero are the time constant in
    /// seconds and the damping ratio. Two numbers of at most zero are minus the
    /// stiffness and minus the damping. One of each kind counts as the default.
    pub reference: [T; 2],
    /// How much of the needed force the constraint gives: the part at the surface, the
    /// part at depth `width`, `width`, and the middle and power of the curve between
    /// them. What no curve can have is replaced by the nearest value that is possible.
    pub impedance: [T; 5],
}

impl<T: Real> Default for Softness<T> {
    fn default() -> Self {
        Self {
            reference: [0.02, 1.0].map(T::from_f64),
            impedance: [0.9, 0.95, 0.001, 0.5, 2.0].map(T::from_f64),
        }
    }
}

impl Softness<f64> {
    pub(crate) fn cast<T: Real>(self) -> Softness<T> {
        Softness {
            reference: self.reference.map(T::from_f64),
            impedance: self.impedance.map(T::from_f64),
        }
    }
}

/// In how many directions a contact pushes back, MuJoCo's `condim`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Dimensions {
    /// Only apart, without friction.
    Frictionless = 1,
    /// Also against sliding.
    #[default]
    Sliding = 3,
    /// Also against spinning about the normal.
    Spinning = 4,
    /// Also against rolling.
    Rolling = 6,
}

impl Dimensions {
    /// The number of directions.
    #[inline]
    #[must_use]
    pub const fn count(self) -> usize {
        self as usize
    }

    /// The one with this many directions. There are only 1, 3, 4 and 6.
    #[must_use]
    pub const fn with_count(count: i32) -> Option<Self> {
        match count {
            1 => Some(Self::Frictionless),
            3 => Some(Self::Sliding),
            4 => Some(Self::Spinning),
            6 => Some(Self::Rolling),
            _ => None,
        }
    }
}

/// What holds for a contact between two shapes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactParameters<T> {
    /// In how many directions it pushes back.
    pub dimensions: Dimensions,
    /// Friction along both tangents, against spinning, and against rolling about both
    /// tangents. The first two have no unit, the others are lengths. At least 1e-5.
    pub friction: [T; 5],
    /// How hard it is.
    pub softness: Softness<T>,
    /// The `reference` of [`Softness`] for the directions of friction. Two zeros mean
    /// the same as for the normal. Only elliptic cones use it.
    pub friction_reference: [T; 2],
    /// The distance from which on it pushes.
    pub margin: T,
    /// How much farther away it is already found. Such a contact has no force.
    pub gap: T,
}

impl<T: Real> ContactParameters<T> {
    /// The distance from which on a contact is found.
    #[inline]
    #[must_use]
    pub fn reach(&self) -> T {
        self.margin + self.gap
    }
}

impl ContactParameters<f64> {
    pub(crate) fn cast<T: Real>(&self) -> ContactParameters<T> {
        ContactParameters {
            dimensions: self.dimensions,
            friction: self.friction.map(T::from_f64),
            softness: self.softness.cast(),
            friction_reference: self.friction_reference.map(T::from_f64),
            margin: T::from_f64(self.margin),
            gap: T::from_f64(self.gap),
        }
    }
}

/// How far a joint can move.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limit<T> {
    /// The range of the position, in radians, or in metres for a slide joint. For a
    /// ball joint the larger number is the largest angle in any direction.
    pub range: Range<T>,
    /// How far before the limit the force begins.
    pub margin: T,
    /// How hard it is.
    pub softness: Softness<T>,
}

impl Limit<f64> {
    /// A limit with the default softness that begins at the end of the range.
    #[must_use]
    pub fn new(range: Range<f64>) -> Self {
        Self { range, margin: 0.0, softness: Softness::default() }
    }

    pub(crate) fn cast<T: Real>(self) -> Limit<T> {
        Limit {
            range: self.range.cast(),
            margin: T::from_f64(self.margin),
            softness: self.softness.cast(),
        }
    }
}

/// Dry friction in a joint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrictionLoss<T> {
    /// The largest force or torque with which it holds each velocity of the joint. Zero
    /// means none.
    pub force: T,
    /// How hard it holds.
    pub softness: Softness<T>,
}

impl<T: Real> Default for FrictionLoss<T> {
    fn default() -> Self {
        Self { force: T::ZERO, softness: Softness::default() }
    }
}

impl FrictionLoss<f64> {
    pub(crate) fn cast<T: Real>(self) -> FrictionLoss<T> {
        FrictionLoss { force: T::from_f64(self.force), softness: self.softness.cast() }
    }
}

/// The limit of a joint in a compiled model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointLimit<T> {
    /// The joint: a hinge, slide or ball.
    pub joint: usize,
    /// How far it can move.
    pub limit: Limit<T>,
}

/// The friction loss of a joint in a compiled model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointFrictionLoss<T> {
    /// The joint, of any kind.
    pub joint: usize,
    /// How strongly it holds.
    pub loss: FrictionLoss<T>,
}
