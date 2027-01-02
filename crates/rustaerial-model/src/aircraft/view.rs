//! How a value is read under one of its names.

use rustaerial_math::Real;

use super::engine::EngineValue;
use super::ground::GroundValue;
use super::signal::{Part, Signal};
use crate::air::AirValue;

/// Where a number comes from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Source {
    /// It is always the same.
    Constant(f64),
    /// The engine computes it.
    Signal(Signal),
    /// Each copy keeps it: its place among the [stored numbers](super::Properties::stored)
    /// of the aircraft.
    Stored(usize),
    /// A function leaves it in this register.
    Register(Register),
    /// A point that touches the ground has it: the number of the point, and which value.
    Ground(usize, GroundValue),
    /// An engine has it: its place in [`Aircraft::engines`](super::Aircraft::engines), and which
    /// value.
    Engine(usize, EngineValue),
    /// It belongs to the air, such as a gust.
    Air(AirValue),
    /// A random number that stays the same within a step: the one with this number for each
    /// copy and step. Normal with mean 0 and standard deviation 1, or uniform from 0 to 1.
    Random {
        /// Which one.
        number: u32,
        /// Whether it is normal.
        is_normal: bool,
    },
    /// The magnetic field where the aircraft is, in tesla: along the body axis x forward, y left
    /// or z up, by its number. Only control systems can read it, and get that of this moment.
    Magnetic(u8),
}

impl Source {
    /// The part of the calculation that gives it. `None` for what a function gives, which
    /// belongs to the part of that function.
    #[must_use]
    pub fn part(self) -> Option<Part> {
        match self {
            Self::Constant(_)
            | Self::Stored(_)
            | Self::Air(_)
            | Self::Random { .. }
            | Self::Magnetic(_) => Some(Part::Motion),
            Self::Signal(signal) => Some(signal.part()),
            Self::Ground(..) => Some(Part::Ground),
            Self::Engine(..) => Some(Part::Engines),
            Self::Register(_) => None,
        }
    }
}

/// The number of a register, in which an aircraft has a number while it is computed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Register(pub u32);

impl Register {
    /// The same, to look into a list.
    #[inline]
    #[must_use]
    pub fn index(self) -> usize {
        self.0 as usize
    }
}

/// A value in the unit of one of its names.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct View {
    /// Where the value in SI units comes from.
    pub source: Source,
    /// The value in this unit is that in SI units times this.
    pub factor: f64,
    /// Whether the sign is left out.
    pub takes_size: bool,
}

impl View {
    /// The value as it is, in SI units.
    #[must_use]
    pub fn plain(source: Source) -> Self {
        Self { source, factor: 1.0, takes_size: false }
    }

    /// The value in this unit.
    #[inline]
    #[must_use]
    pub fn of<T: Real>(&self, value: T) -> T {
        let value = value * T::from_f64(self.factor);
        if self.takes_size { value.abs() } else { value }
    }

    /// The value in SI units that gives this one.
    #[must_use]
    pub fn back(&self, value: f64) -> f64 {
        value / self.factor
    }
}
