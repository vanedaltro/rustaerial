//! Wind that begins and ends.

use rustaerial_math::{Real, Vec3};

use super::{AirModel, AirSlot, AirValue, Plan};
use crate::Place;
use crate::aircraft::{FPS, Name, ONE, S, Unit, air_name};
use crate::builder::fits;

/// The axes in which a gust has its direction.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum GustAxes {
    /// Those of the world.
    #[default]
    World,
    /// Those of the vehicle when the gust starts: forward, left and up.
    Body,
    /// Forward along the velocity of the vehicle through the air when the gust starts, and up
    /// in the plane of its forward and upward axes.
    Flow,
    /// North, west and up.
    Compass,
}

impl GustAxes {
    /// Its number. Those below 4 are the numbers that JSBSim has for them.
    #[must_use]
    pub fn number(self) -> f64 {
        match self {
            Self::Body => 1.0,
            Self::Flow => 2.0,
            Self::Compass => 3.0,
            Self::World => 4.0,
        }
    }

    /// The axes with the nearest number. There is no gust with any other, as in JSBSim.
    #[must_use]
    pub fn from_number<T: Real>(number: T) -> Option<Self> {
        let all = [Self::Body, Self::Flow, Self::Compass, Self::World];
        all.into_iter().find(|axes| (number.to_f64() - axes.number()).abs() < 0.5)
    }
}

/// A gust that rises as half a cosine, stays and falls in the same way. It is the same
/// everywhere, but each vehicle has its own axes. Every copy can change all these numbers.
#[derive(Clone, Debug, PartialEq)]
pub struct GustSpec {
    /// Its name, or empty.
    pub name: String,
    /// The velocity of the air in it at most, in m/s.
    pub velocity: Vec3<f64>,
    /// The axes of the velocity.
    pub axes: GustAxes,
    /// When it starts, in s. Without this it waits until somebody starts it.
    pub start: Option<f64>,
    /// How long it rises, in s.
    pub rise: f64,
    /// How long it stays, in s.
    pub hold: f64,
    /// How long it falls, in s.
    pub fall: f64,
}

impl Default for GustSpec {
    fn default() -> Self {
        Self {
            name: String::new(),
            velocity: Vec3::ZERO,
            axes: GustAxes::World,
            start: Some(0.0),
            rise: 1.0,
            hold: 0.0,
            fall: 1.0,
        }
    }
}

/// A gust in a compiled model: where its numbers are in [`State::air`](crate::State::air).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gust<T> {
    /// North in world axes.
    pub north: Vec3<T>,
    place: usize,
}

/// The numbers of a gust in [`State::air`](crate::State::air), in this order. After them, each
/// [vehicle](AirModel::vehicles) has three for the velocity in world axes of the gust that
/// blows, once it is known.
#[derive(Clone, Copy, Debug)]
pub struct GustMemory;

impl GustMemory {
    /// How many there are.
    pub const COUNT: usize = Self::CALLED + 1;
    /// When it starts in s, or below zero if it waits. It waits again when it has started.
    pub const START: usize = 0;
    /// Above zero while it blows. Who sets it starts the gust with the next step.
    pub const RUNS: usize = 1;
    /// How long it rises.
    pub const RISE: usize = 2;
    /// How long it stays.
    pub const HOLD: usize = 3;
    /// How long it falls.
    pub const FALL: usize = 4;
    /// Its largest speed.
    pub const SPEED: usize = 5;
    /// Its direction, of any length.
    pub const DIRECTION: usize = 6;
    /// The [number](GustAxes::number) of the axes of its direction.
    pub const AXES: usize = 9;
    /// A velocity to the north, to the west and upward that is always there: JSBSim has such a
    /// constant gust beside the steady wind.
    pub const CONSTANT: usize = 10;
    /// How long it blows already, or -1.
    pub const TIME: usize = 13;
    /// Above zero if somebody started the gust that blows, and not the time. Then it ends as in
    /// JSBSim: a step that reaches beyond the end has no gust.
    pub const CALLED: usize = 14;
}

impl GustSpec {
    /// How many a model can have. Each costs time at every rotor in every step, and keeps numbers
    /// for every vehicle.
    pub const MOST: usize = 16;

    pub(super) fn check<T: Real>(&self) -> Result<(), String> {
        let Self { name: _, velocity, axes: _, start, rise, hold, fall } = self;
        let speed = velocity.norm();
        let problem = if !fits::<T>(&[velocity.x, velocity.y, velocity.z, speed * speed]) {
            "the velocity must be finite and not too large"
        } else if !start.is_none_or(|start| fits::<T>(&[start]) && start >= 0.0) {
            "the start must be finite and not negative"
        } else if !fits::<T>(&[*rise, *hold, *fall, rise + hold + fall])
            || [rise, hold, fall].into_iter().any(|time| *time < 0.0)
        {
            "the times must be finite and not negative"
        } else {
            return Ok(());
        };
        Err(problem.into())
    }

    pub(super) fn compile<T: Real>(&self, place: Option<Place>, plan: &mut Plan<T>) -> Gust<T> {
        type M = GustMemory;
        let n = T::from_f64;
        let Self { name: _, velocity, axes, start, rise, hold, fall } = self;
        let mut numbers = [T::ZERO; M::COUNT];
        numbers[M::START] = n(start.unwrap_or(-1.0));
        (numbers[M::RISE], numbers[M::HOLD], numbers[M::FALL]) = (n(*rise), n(*hold), n(*fall));
        let speed = velocity.norm();
        numbers[M::SPEED] = n(speed);
        // Whoever gives it another speed later also needs a direction.
        let direction =
            if speed > 0.0 { *velocity * (1.0 / speed) } else { Vec3::new(1.0, 0.0, 0.0) };
        numbers[M::DIRECTION..][..3].copy_from_slice(&direction.cast().to_array());
        numbers[M::AXES] = n(axes.number());
        numbers[M::TIME] = -T::ONE;
        let first = plan.keep(numbers).start;
        plan.keep(vec![T::ZERO; 3 * plan.spans.len()]);
        let north = place.unwrap_or_default().to_world(Vec3::new(1.0, 0.0, 0.0));
        Gust { north: north.cast(), place: first }
    }
}

impl<T: Real> Gust<T> {
    /// Where its first number is, see [`GustMemory`].
    #[inline]
    #[must_use]
    pub fn place(&self) -> usize {
        self.place
    }

    /// Where the velocity is that the gust has for this [vehicle](AirModel::vehicles).
    #[inline]
    #[must_use]
    pub fn vehicle(&self, number: usize) -> usize {
        self.place + GustMemory::COUNT + 3 * number
    }
}

/// A value of the first gust with a name of JSBSim, which has only one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum GustValue {
    /// The constant gust to the north, in m/s.
    North,
    /// The constant gust to the east.
    East,
    /// The constant gust upward.
    Up,
    /// How long the cosine gust rises, in s.
    Rise,
    /// How long it stays, in s.
    Hold,
    /// How long it falls, in s.
    Fall,
    /// Its largest speed, in m/s.
    Speed,
    /// Its direction forward or to the north. Only the ratio of the three counts.
    DirectionX,
    /// Its direction to the left or west.
    DirectionY,
    /// Its direction upward.
    DirectionZ,
    /// The [number of its axes](GustAxes::number).
    Axes,
    /// Above zero while it blows. Setting it to 1 starts the gust.
    Runs,
}

impl GustValue {
    /// What it means.
    #[must_use]
    pub fn description(self) -> &'static str {
        match self {
            Self::North => "Velocity of a constant gust to the north",
            Self::East => "Velocity of a constant gust to the east",
            Self::Up => "Velocity of a constant gust upward",
            Self::Rise => "How long the gust rises",
            Self::Hold => "How long the gust stays",
            Self::Fall => "How long the gust falls",
            Self::Speed => "Largest speed of the gust",
            Self::DirectionX => "Direction of the gust forward or north; only the ratio counts",
            Self::DirectionY => "Direction of the gust to the side; only the ratio counts",
            Self::DirectionZ => "Direction of the gust up or down; only the ratio counts",
            Self::Axes => "Axes of the gust when it starts: 1 body, 2 flow, 3 compass, 4 world",
            Self::Runs => "1 while the gust blows; setting it to 1 starts it",
        }
    }

    pub(super) fn slot<T: Real>(self, air: &AirModel<T>) -> Option<AirSlot> {
        type M = GustMemory;
        let first = air.gusts.first()?.place;
        let (number, factor) = match self {
            Self::North => (M::CONSTANT, 1.0),
            // West is kept.
            Self::East => (M::CONSTANT + 1, -1.0),
            Self::Up => (M::CONSTANT + 2, 1.0),
            Self::Rise => (M::RISE, 1.0),
            Self::Hold => (M::HOLD, 1.0),
            Self::Fall => (M::FALL, 1.0),
            Self::Speed => (M::SPEED, 1.0),
            Self::DirectionX => (M::DIRECTION, 1.0),
            Self::DirectionY => (M::DIRECTION + 1, 1.0),
            Self::DirectionZ => (M::DIRECTION + 2, 1.0),
            Self::Axes => (M::AXES, 1.0),
            Self::Runs => (M::RUNS, 1.0),
        };
        Some(AirSlot { place: first + number, factor, offset: 0.0 })
    }
}

const fn name(name: &'static str, unit: Unit, value: GustValue) -> Name {
    air_name(name, unit, AirValue::Gust(value)).writable()
}

pub(super) const NAMES: &[Name] = &[
    name("atmosphere/gust-north-fps", FPS, GustValue::North),
    name("atmosphere/gust-east-fps", FPS, GustValue::East),
    name("atmosphere/gust-down-fps", FPS, GustValue::Up).against(),
    name("atmosphere/cosine-gust/startup-duration-sec", S, GustValue::Rise),
    name("atmosphere/cosine-gust/steady-duration-sec", S, GustValue::Hold),
    name("atmosphere/cosine-gust/end-duration-sec", S, GustValue::Fall),
    name("atmosphere/cosine-gust/magnitude-ft_sec", FPS, GustValue::Speed),
    name("atmosphere/cosine-gust/X-velocity-ft_sec", FPS, GustValue::DirectionX),
    name("atmosphere/cosine-gust/Y-velocity-ft_sec", FPS, GustValue::DirectionY).against(),
    name("atmosphere/cosine-gust/Z-velocity-ft_sec", FPS, GustValue::DirectionZ).against(),
    name("atmosphere/cosine-gust/frame", ONE, GustValue::Axes),
    name("atmosphere/cosine-gust/start", ONE, GustValue::Runs),
];
