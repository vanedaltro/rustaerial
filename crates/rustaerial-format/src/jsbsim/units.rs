//! The units that JSBSim files give with a number.
//!
//! JSBSim converts with rounded factors: its pound of force is 5e-5 off, and its slug
//! times square foot 9e-5. Here they are exact, because a file means the unit and not the
//! error.

use std::f64::consts::PI;

/// What a number measures.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Quantity {
    Length,
    Area,
    Angle,
    /// A mass, which JSBSim calls a weight.
    Mass,
    Inertia,
    Stiffness,
    /// A force for each speed.
    Damping,
    /// A force for the square of each speed.
    SquareDamping,
    Speed,
    AngularSpeed,
}

const FOOT: f64 = 0.3048;
const POUND: f64 = 0.453_592_37;
const POUND_FORCE: f64 = POUND * 9.806_65;
const SLUG: f64 = POUND_FORCE / FOOT;
/// A nautical mile in an hour.
pub(super) const KNOT: f64 = 1852.0 / 3600.0;

impl Quantity {
    /// Its units and what one of each is in SI units. The first counts if a file gives
    /// none.
    pub fn units(self) -> &'static [(&'static str, f64)] {
        const INCH: f64 = FOOT / 12.0;
        match self {
            Self::Length => &[("FT", FOOT), ("IN", INCH), ("M", 1.0), ("CM", 0.01), ("KM", 1000.0)],
            Self::Area => &[("FT2", FOOT * FOOT), ("M2", 1.0), ("IN2", INCH * INCH), ("CM2", 1e-4)],
            Self::Angle => &[("RAD", 1.0), ("DEG", PI / 180.0)],
            Self::Mass => &[("LBS", POUND), ("KG", 1.0), ("SLUG", SLUG)],
            Self::Stiffness => &[("LBS/FT", POUND_FORCE / FOOT), ("N/M", 1.0)],
            Self::Damping => &[("LBS/FT/SEC", POUND_FORCE / FOOT), ("N/M/SEC", 1.0)],
            Self::SquareDamping => {
                &[("LBS/FT2/SEC2", POUND_FORCE / (FOOT * FOOT)), ("N/M2/SEC2", 1.0)]
            }
            Self::Speed => &[
                ("FT/SEC", FOOT),
                ("KTS", KNOT),
                ("M/SEC", 1.0),
                ("M/S", 1.0),
                ("FT/S", FOOT),
                ("KM/SEC", 1000.0),
            ],
            Self::AngularSpeed => &[("RAD/SEC", 1.0), ("DEG/SEC", PI / 180.0)],
            Self::Inertia => &[("SLUG*FT2", SLUG * FOOT * FOOT), ("KG*M2", 1.0)],
        }
    }

    /// What one of this unit is in SI units.
    pub fn size_of(self, unit: &str) -> Option<f64> {
        self.units().iter().find(|(name, _)| name.eq_ignore_ascii_case(unit)).map(|found| found.1)
    }
}
