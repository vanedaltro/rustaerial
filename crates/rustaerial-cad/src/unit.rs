use std::fmt;

use serde::{Deserialize, Serialize};

/// A unit of length. The names are those of the model format.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Unit {
    /// Metre.
    #[serde(rename = "m")]
    Metre,
    /// Centimetre.
    #[serde(rename = "cm")]
    Centimetre,
    /// Millimetre.
    #[serde(rename = "mm")]
    Millimetre,
    /// Inch.
    #[serde(rename = "inch")]
    Inch,
    /// Foot.
    #[serde(rename = "ft")]
    Foot,
}

impl Unit {
    /// All units, the most usual first.
    pub const ALL: [Self; 5] =
        [Self::Millimetre, Self::Metre, Self::Centimetre, Self::Inch, Self::Foot];

    /// How many metres it is.
    #[must_use]
    pub fn metres(self) -> f64 {
        match self {
            Self::Metre => 1.0,
            Self::Centimetre => 0.01,
            Self::Millimetre => 0.001,
            Self::Inch => 0.0254,
            Self::Foot => 0.3048,
        }
    }
}

impl fmt::Display for Unit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Metre => "m",
            Self::Centimetre => "cm",
            Self::Millimetre => "mm",
            Self::Inch => "inch",
            Self::Foot => "ft",
        })
    }
}

/// Where the size of an assembly comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UnitSource {
    /// The file or its format says it.
    File,
    /// Somebody chose this unit in the settings.
    Chosen(Unit),
    /// Nobody said it yet, and this one was taken to have something to show. No model is
    /// made until it is confirmed.
    Assumed(Unit),
}
