//! Random wind with a given strength and spectrum.

use std::ops::Range;

use rustaerial_math::{Real, Vec3};

use super::{AirModel, AirSlot, AirValue, Plan};
use crate::Place;
use crate::aircraft::{FPS, Name, ONE, RAD_S, Unit, air_name};
use crate::builder::fits;

/// The model of the turbulence.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum TurbulenceKind {
    /// None.
    Calm,
    /// Up and down gusts with a rhythm and random spikes, after S. Culp, as in JSBSim.
    Culp,
    /// The spectrum of H. L. Dryden in MIL-F-8785C.
    #[default]
    Dryden,
    /// The spectrum of T. von Kármán in MIL-F-8785C, which measurements fit better. Filters of
    /// second and third order stand for it.
    VonKarman,
}

impl TurbulenceKind {
    /// Its number. Those below 5 are the numbers that JSBSim has for them.
    #[must_use]
    pub fn number(self) -> f64 {
        match self {
            Self::Calm => 0.0,
            Self::Culp => 2.0,
            Self::Dryden => 3.0,
            Self::VonKarman => 5.0,
        }
    }

    /// The kind with the nearest number. JSBSim has two sets of filters for the spectrum of
    /// Dryden, 3 and 4. Ours are exact for every step, so they stand for both. Any other number
    /// is calm air, as there.
    #[must_use]
    pub fn from_number<T: Real>(number: T) -> Self {
        let number = number.to_f64();
        let is = |other: f64| (number - other).abs() < 0.5;
        if is(2.0) {
            Self::Culp
        } else if is(3.0) || is(4.0) {
            Self::Dryden
        } else if is(5.0) {
            Self::VonKarman
        } else {
            Self::Calm
        }
    }
}

/// Turbulence. Every copy can change these numbers, but for the spans.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurbulenceSpec {
    /// Its model.
    pub kind: TurbulenceKind,
    /// The speed of the wind 6 m above the ground in m/s, which gives the strength below
    /// 600 m. It is not the steady wind: that stays where it is described.
    pub wind_speed: f64,
    /// The strength above 300 m, from 0 to 7: the seven curves in figure 7 of MIL-F-8785C, for
    /// turbulence that is exceeded in 20 % of the time down to one millionth of it. 3 is light, 4
    /// moderate and 6 severe. 0 turns the turbulence of both spectra off.
    pub severity: f64,
    /// The wing span in m, which gives how turbulence turns the air around a vehicle; 0 for
    /// turbulence that does not turn. `None` takes that of the aircraft, or how far the tips
    /// of the rotors are apart.
    pub span: Option<f64>,
    /// The strength of Culp's model, from 0 to 1.
    pub gain: f64,
    /// How many gusts of Culp's model come in a second, from 0 to 30.
    pub rate: f64,
    /// The share of the rhythm in Culp's model. The rest is random spikes.
    pub rhythm: f64,
}

impl Default for TurbulenceSpec {
    fn default() -> Self {
        Self {
            kind: TurbulenceKind::Dryden,
            wind_speed: 0.0,
            severity: 3.0,
            span: None,
            gain: 1.0,
            rate: 10.0,
            rhythm: 0.1,
        }
    }
}

/// The turbulence of a compiled model: where its numbers are in
/// [`State::air`](crate::State::air).
#[derive(Clone, Debug, PartialEq)]
pub struct Turbulence<T> {
    /// North and east in world axes, for what JSBSim gives in these.
    pub compass: [Vec3<T>; 2],
    settings: usize,
    vehicles: usize,
}

/// What a copy can change about its turbulence.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurbulenceSettings<T> {
    /// Its model.
    pub kind: TurbulenceKind,
    /// See [`TurbulenceSpec::wind_speed`].
    pub wind_speed: T,
    /// See [`TurbulenceSpec::severity`].
    pub severity: T,
    /// See [`TurbulenceSpec::gain`].
    pub gain: T,
    /// See [`TurbulenceSpec::rate`].
    pub rate: T,
    /// See [`TurbulenceSpec::rhythm`].
    pub rhythm: T,
}

/// The numbers of a vehicle in [`State::air`](crate::State::air), in this order.
#[derive(Clone, Copy, Debug)]
pub struct TurbulenceMemory;

impl TurbulenceMemory {
    /// How many there are.
    pub const COUNT: usize = Self::ROLL + 1;
    /// The wing span in m. Users can change it.
    pub const SPAN: usize = 0;
    /// The velocity of the turbulence at the middle of the vehicle, in m/s and world axes.
    pub const VELOCITY: usize = 1;
    /// How fast it turns the air, in rad/s and world axes.
    pub const TURNING: usize = 4;
    /// The [number](TurbulenceKind::number) of the kind that the rest belongs to, or 0 before
    /// the first step.
    pub const KIND: usize = 7;
    /// Three vectors in world axes, whose sum is the velocity as a share of its strength.
    /// Culp's model keeps its strength, its spike and the time to the next one in the first.
    pub const PARTS: usize = 8;
    /// The velocity as such a share, as it was some way ago.
    pub const BEHIND: usize = 17;
    /// How fast it rolls, as a share of its strength.
    pub const ROLL: usize = 20;
}

/// How many numbers a copy can change for all its vehicles.
const SETTINGS: usize = 6;

impl TurbulenceSpec {
    pub(super) fn check<T: Real>(&self) -> Result<(), String> {
        let Self { kind: _, wind_speed, severity, span, gain, rate, rhythm } = *self;
        let is_positive = |number: f64| fits::<T>(&[number]) && number >= 0.0;
        let problem = if !is_positive(wind_speed) {
            "the speed of the wind must be finite and not negative"
        } else if !(0.0..=7.0).contains(&severity) {
            "the severity must be from 0 to 7"
        } else if !span.is_none_or(is_positive) {
            "the span must be finite and not negative"
        } else if !(0.0..=1.0).contains(&gain) || !(0.0..=1.0).contains(&rhythm) {
            "the gain and the rhythm must be from 0 to 1"
        } else if !(0.0..=30.0).contains(&rate) {
            "the rate must be from 0 to 30 Hz"
        } else {
            return Ok(());
        };
        Err(problem.into())
    }

    pub(super) fn compile<T: Real>(
        &self,
        place: Option<Place>,
        plan: &mut Plan<T>,
    ) -> Turbulence<T> {
        let Self { kind, wind_speed, severity, span, gain, rate, rhythm } = *self;
        let settings = [kind.number(), wind_speed, severity, gain, rate, rhythm];
        let settings = plan.keep(settings.map(T::from_f64)).start;
        let place = place.unwrap_or_default();
        let compass = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)];
        let mut vehicles = None;
        for own in plan.spans.clone() {
            let mut numbers = [T::ZERO; TurbulenceMemory::COUNT];
            numbers[TurbulenceMemory::SPAN] = T::from_f64(span.unwrap_or(own));
            vehicles.get_or_insert(plan.keep(numbers).start);
        }
        Turbulence {
            compass: compass.map(|axis| place.to_world(axis).cast()),
            settings,
            vehicles: vehicles.unwrap_or_default(),
        }
    }
}

impl<T: Real> Turbulence<T> {
    /// What this copy has set, within its limits.
    #[must_use]
    pub fn settings(&self, air: &[T]) -> TurbulenceSettings<T> {
        let numbers = &air[self.settings..self.settings + SETTINGS];
        let limited = |place: usize, most: f64| {
            let (number, most) = (numbers[place], T::from_f64(most));
            let number = number.select_less(T::ZERO, T::ZERO, number);
            most.select_less(number, most, number)
        };
        TurbulenceSettings {
            kind: TurbulenceKind::from_number(numbers[0]),
            wind_speed: limited(1, 1e3),
            severity: limited(2, 7.0),
            gain: limited(3, 1.0),
            rate: limited(4, 30.0),
            rhythm: limited(5, 1.0),
        }
    }

    /// The first of the numbers in [`TurbulenceSettings`], which have the order of its fields.
    #[must_use]
    pub fn settings_place(&self) -> usize {
        self.settings
    }

    /// Where the numbers of this [vehicle](AirModel::vehicles) are, in the order of
    /// [`TurbulenceMemory`].
    #[inline]
    #[must_use]
    pub fn vehicle(&self, number: usize) -> Range<usize> {
        let first = self.vehicles + number * TurbulenceMemory::COUNT;
        first..first + TurbulenceMemory::COUNT
    }
}

/// A value of the turbulence with a name of JSBSim.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TurbulenceValue {
    /// How fast the air turns about the forward axis of the body, in rad/s.
    TurningX,
    /// The same about the left axis.
    TurningY,
    /// The same about the upward axis.
    TurningZ,
    /// The velocity of the turbulence to the north, in m/s.
    North,
    /// The same to the east.
    East,
    /// The same upward.
    Up,
    /// The [number of the kind](TurbulenceKind::number).
    Kind,
    /// See [`TurbulenceSpec::wind_speed`], in m/s.
    WindSpeed,
    /// See [`TurbulenceSpec::severity`].
    Severity,
    /// See [`TurbulenceSpec::gain`].
    Gain,
    /// See [`TurbulenceSpec::rate`], in Hz.
    Rate,
    /// See [`TurbulenceSpec::rhythm`].
    Rhythm,
}

impl TurbulenceValue {
    /// What it means.
    #[must_use]
    pub fn description(self) -> &'static str {
        match self {
            Self::TurningX => "How fast turbulence turns the air about the forward axis",
            Self::TurningY => "How fast turbulence turns the air about the left axis",
            Self::TurningZ => "How fast turbulence turns the air about the upward axis",
            Self::North => "Velocity of the turbulence to the north",
            Self::East => "Velocity of the turbulence to the east",
            Self::Up => "Velocity of the turbulence upward",
            Self::Kind => "Model of turbulence: 0 none, 2 Culp, 3 or 4 Dryden, 5 von Karman",
            Self::WindSpeed => "Wind 6 m above the ground, for the strength near the ground",
            Self::Severity => "Strength of turbulence high up, from 0 to 7; 0 turns it off",
            Self::Gain => "Strength of the turbulence of Culp, from 0 to 1",
            Self::Rate => "How often the turbulence of Culp goes up and down",
            Self::Rhythm => "Share of the rhythm in the turbulence of Culp; the rest is spikes",
        }
    }

    pub(super) fn slot<T: Real>(self, air: &AirModel<T>) -> Option<AirSlot> {
        let first = air.turbulence.as_ref()?.settings;
        let number = match self {
            Self::TurningX
            | Self::TurningY
            | Self::TurningZ
            | Self::North
            | Self::East
            | Self::Up => return None,
            Self::Kind => 0,
            Self::WindSpeed => 1,
            Self::Severity => 2,
            Self::Gain => 3,
            Self::Rate => 4,
            Self::Rhythm => 5,
        };
        Some(AirSlot { place: first + number, factor: 1.0, offset: 0.0 })
    }
}

const fn name(name: &'static str, unit: Unit, value: TurbulenceValue) -> Name {
    air_name(name, unit, AirValue::Turbulence(value))
}

const HERTZ: Unit = Unit("Hz", 1.0);

pub(super) const NAMES: &[Name] = &[
    name("atmosphere/p-turb-rad_sec", RAD_S, TurbulenceValue::TurningX),
    name("atmosphere/q-turb-rad_sec", RAD_S, TurbulenceValue::TurningY).against(),
    name("atmosphere/r-turb-rad_sec", RAD_S, TurbulenceValue::TurningZ).against(),
    name("atmosphere/turb-north-fps", FPS, TurbulenceValue::North),
    name("atmosphere/turb-east-fps", FPS, TurbulenceValue::East),
    name("atmosphere/turb-down-fps", FPS, TurbulenceValue::Up).against(),
    name("atmosphere/turb-type", ONE, TurbulenceValue::Kind).writable(),
    name("atmosphere/turb-gain", ONE, TurbulenceValue::Gain).writable(),
    name("atmosphere/turb-rate", HERTZ, TurbulenceValue::Rate).writable(),
    name("atmosphere/turb-rhythmicity", ONE, TurbulenceValue::Rhythm).writable(),
    name(
        "atmosphere/turbulence/milspec/windspeed_at_20ft_AGL-fps",
        FPS,
        TurbulenceValue::WindSpeed,
    )
    .writable(),
    name("atmosphere/turbulence/milspec/severity", ONE, TurbulenceValue::Severity).writable(),
];
