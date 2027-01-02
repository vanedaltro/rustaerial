//! The air of a model: wind that differs from place to place and from moment to moment, and
//! whether the density follows the altitude.
//!
//! [`AirSpec`] describes it, and [`AirModel`] is what a model keeps of it: flat lists of
//! numbers without boxes or functions. The forces are in `rustaerial-flight`, whose `air_at`
//! gives the air at one place. Each topic has its own file here and one of the same name there.
//!
//! The steady wind is [`State::wind`], that of the model and that of the copy together. A
//! [profile](ProfileSpec) makes it depend on the height. Everything else is added to it.
//!
//! # What a copy remembers
//!
//! [`State::air`] has the numbers that change or that differ between copies. Every part of the
//! air has a range of them, which it asks for with [`Plan::keep`]: first what a user can change,
//! then what the part remembers from step to step. They stay the same during a step, also for
//! the four parts of a step of Runge and Kutta, and change once at its end, as JSBSim does it.
//! Random numbers come from [`State::random`] with the stream [`AIR_STREAM`], so they depend only
//! on the seed, the copy and the step, and not on threads.
//!
//! [`State::wind`]: crate::State::wind
//! [`State::air`]: crate::State::air
//! [`State::random`]: crate::State::random

use std::ops::Range;
use std::sync::Arc;

use rustaerial_math::{Frame, Real};

use crate::aircraft::{Aircraft, Name};
use crate::{Body, Options, Rotor};

mod atmosphere;
mod downburst;
mod field;
mod gust;
mod profile;
mod turbulence;

pub use atmosphere::{Atmosphere, AtmosphereSpec, SeaLevel, Weather, WeatherValue};
pub use downburst::{Downburst, DownburstSpec};
pub use field::{Axis, Field, FieldSpec, Grid};
pub use gust::{Gust, GustAxes, GustMemory, GustSpec, GustValue};
pub use profile::{Profile, ProfileSpec};
pub use turbulence::{
    Turbulence, TurbulenceKind, TurbulenceMemory, TurbulenceSettings, TurbulenceSpec,
    TurbulenceValue,
};

/// The stream of random numbers that belongs to the air, see
/// [`State::random`](crate::State::random).
pub const AIR_STREAM: u8 = 250;

/// The description of the air. Without anything it is a uniform wind through air of one density,
/// both from the [`Options`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AirSpec {
    /// How the steady wind changes with the height.
    pub profile: ProfileSpec,
    /// If it is there, density, temperature and pressure follow the altitude for all forces.
    pub atmosphere: Option<AtmosphereSpec>,
    /// Random wind.
    pub turbulence: Option<TurbulenceSpec>,
    /// Gusts, which begin and end.
    pub gusts: Vec<GustSpec>,
    /// Air that falls and spreads over the ground.
    pub downbursts: Vec<DownburstSpec>,
    /// Wind on a grid, such as from a file.
    pub fields: Vec<FieldSpec>,
    /// Numbers that a [`ForceStage`](crate::ForceStage) of your own keeps in each copy, and what
    /// they are at the start. It changes them in
    /// [`advance_air`](crate::ForceStage::advance_air).
    pub own: Vec<f64>,
}

/// The part of the air that an error is about.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum AirPart {
    /// The steady wind and its profile.
    Wind,
    /// The atmosphere.
    Atmosphere,
    /// The turbulence.
    Turbulence,
    /// A gust. They count from 0.
    Gust(usize),
    /// A downburst. They count from 0.
    Downburst(usize),
    /// A wind field. They count from 0.
    Field(usize),
}

impl AirSpec {
    /// What is wrong with it, for each part the first thing.
    pub(crate) fn problems<T: Real>(&self, options: &Options<f64>) -> Vec<(AirPart, String)> {
        let Self { profile, atmosphere, turbulence, gusts, downbursts, fields, own } = self;
        let mut problems = Vec::new();
        let mut check = |part, checked: Result<(), String>| {
            problems.extend(checked.err().map(|problem| (part, problem)));
        };
        check(AirPart::Wind, profile.check::<T>());
        if !crate::builder::fits::<T>(own) {
            check(AirPart::Wind, Err("the numbers of its own stage must be finite".into()));
        }
        if let Some(spec) = atmosphere {
            check(AirPart::Atmosphere, spec.check::<T>(options));
        }
        if let Some(spec) = turbulence {
            check(AirPart::Turbulence, spec.check::<T>());
        }
        if gusts.len() > GustSpec::MOST {
            let text = format!("a model can have at most {} gusts", GustSpec::MOST);
            check(AirPart::Gust(GustSpec::MOST), Err(text));
        }
        for (number, spec) in gusts.iter().enumerate().take(GustSpec::MOST) {
            check(AirPart::Gust(number), spec.check::<T>());
        }
        for (number, spec) in downbursts.iter().enumerate() {
            check(AirPart::Downburst(number), spec.check::<T>());
        }
        for (number, spec) in fields.iter().enumerate() {
            check(AirPart::Field(number), spec.check::<T>());
        }
        problems
    }
}

/// The air of a compiled model.
#[derive(Clone, Debug, PartialEq)]
pub struct AirModel<T> {
    /// How the steady wind changes with the height.
    pub profile: Profile<T>,
    /// Temperature, pressure and density.
    pub atmosphere: Atmosphere<T>,
    /// Random wind.
    pub turbulence: Option<Turbulence<T>>,
    /// All gusts.
    pub gusts: Vec<Gust<T>>,
    /// All downbursts.
    pub downbursts: Vec<Downburst<T>>,
    /// All wind fields. Their numbers are in [`numbers`](Self::numbers).
    pub fields: Vec<Field<T>>,
    /// Long lists of the parts, such as the grids of wind fields, one after the other.
    pub numbers: Arc<Vec<T>>,
    /// The bodies that move on their own, each with all that hangs on it: a drone with its
    /// arms is one vehicle. Each has its own turbulence, and a gust can begin for each at
    /// another moment.
    pub vehicles: Vec<usize>,
    /// The place in `vehicles` for each body.
    vehicle_of: Vec<Option<u32>>,
    /// Where the numbers of [`AirSpec::own`] are in [`State::air`](crate::State::air).
    pub own: Range<usize>,
    /// What [`State::air`](crate::State::air) is at the start.
    pub start: Vec<T>,
    is_uniform: bool,
    is_level: bool,
    is_lasting: bool,
}

/// What can belong to a vehicle.
type Parts<'a, T> = (&'a [Body<T>], &'a [Rotor<T>], &'a [Aircraft<T>]);

impl<T: Real> AirModel<T> {
    /// Without bodies, which the builder needs before it has any.
    pub(crate) fn empty() -> Self {
        Self::new(&AirSpec::default(), &Options::default(), (&[], &[], &[]))
    }

    pub(crate) fn new(
        spec: &AirSpec,
        options: &Options<f64>,
        (bodies, rotors, aircraft): Parts<'_, T>,
    ) -> Self {
        let (vehicles, vehicle_of) = vehicles(bodies);
        let mut plan = Plan {
            timestep: options.timestep,
            vehicles: vehicles.len(),
            spans: spans(&vehicle_of, vehicles.len(), (bodies, rotors, aircraft)),
            start: Vec::new(),
            numbers: Vec::new(),
        };
        // `atmosphere` tells only about density, temperature and pressure.
        let AirSpec { profile, atmosphere, turbulence, gusts, downbursts, fields, own } = spec;
        let is_level =
            *profile == ProfileSpec::Uniform && downbursts.is_empty() && fields.is_empty();
        let has_no_gusts = turbulence.is_none() && gusts.is_empty();
        Self {
            profile: profile.compile(&mut plan),
            atmosphere: Atmosphere::new(atmosphere.as_ref(), options, &mut plan),
            turbulence: turbulence.as_ref().map(|spec| spec.compile(options.place, &mut plan)),
            gusts: gusts.iter().map(|spec| spec.compile(options.place, &mut plan)).collect(),
            downbursts: downbursts.iter().map(|spec| spec.compile(&mut plan)).collect(),
            fields: fields.iter().map(|spec| spec.compile(&mut plan)).collect(),
            own: plan.keep(own.iter().map(|number| T::from_f64(*number))),
            numbers: Arc::new(plan.numbers),
            start: plan.start,
            vehicles,
            vehicle_of,
            is_uniform: is_level && has_no_gusts,
            is_level,
            is_lasting: has_no_gusts && own.is_empty(),
        }
    }

    /// The same atmosphere without any wind of its own. What each copy keeps has the same places.
    pub(crate) fn without_wind(&self) -> Self {
        Self {
            profile: Profile::Uniform,
            turbulence: None,
            gusts: Vec::new(),
            downbursts: Vec::new(),
            fields: Vec::new(),
            is_uniform: true,
            is_level: true,
            is_lasting: self.own.is_empty(),
            ..self.clone()
        }
    }

    /// Whether the wind is the same at every place. It is [`State::wind`](crate::State::wind)
    /// then, and nothing else of this is needed.
    #[inline]
    #[must_use]
    pub fn is_uniform(&self) -> bool {
        self.is_uniform
    }

    /// Whether the wind is the same at every place when turbulence is left out.
    #[inline]
    #[must_use]
    pub fn is_level(&self) -> bool {
        self.is_level
    }

    /// Whether a step leaves [`State::air`](crate::State::air) as it is: it has nothing but
    /// what users set, such as the weather.
    #[inline]
    #[must_use]
    pub fn is_lasting(&self) -> bool {
        self.is_lasting
    }

    /// The steady wind at a height above the ground, as a share of the one that the model and
    /// the copy give.
    #[inline]
    #[must_use]
    pub fn share_of_wind(&self, height: T) -> T {
        self.profile.factor(height, &self.numbers)
    }

    /// Whether only a step uses this number of [`State::air`](crate::State::air): what
    /// turbulence and gusts remember. All others have a meaning for users.
    #[must_use]
    pub fn is_memory(&self, place: usize) -> bool {
        let in_turbulence = self.turbulence.as_ref().is_some_and(|turbulence| {
            (0..self.vehicles.len()).any(|vehicle| {
                let own = turbulence.vehicle(vehicle);
                own.contains(&place) && place - own.start >= TurbulenceMemory::KIND
            })
        });
        let in_gust = self.gusts.iter().any(|gust| {
            // Who started it, and behind that its velocities.
            let first = gust.place() + GustMemory::CALLED;
            (first..gust.vehicle(self.vehicles.len())).contains(&place)
        });
        in_turbulence || in_gust
    }

    /// The place among [`vehicles`](Self::vehicles) of the one to which a body belongs. `None`
    /// for the world and whatever cannot move.
    #[inline]
    #[must_use]
    pub fn vehicle(&self, body: usize) -> Option<usize> {
        self.vehicle_of.get(body).copied().flatten().map(|vehicle| vehicle as usize)
    }
}

/// What the parts of the air share while they are compiled.
#[derive(Debug)]
pub struct Plan<T> {
    /// The length of a step in s.
    pub timestep: f64,
    /// How many vehicles there are, see [`AirModel::vehicles`].
    pub vehicles: usize,
    /// How wide each of them is in m, or 0 if nobody knows: the wing span of its aircraft, or
    /// else from tip to tip of its rotors.
    pub spans: Vec<f64>,
    start: Vec<T>,
    numbers: Vec<T>,
}

impl<T: Real> Plan<T> {
    /// Keeps these numbers in every copy, and returns where they are in
    /// [`State::air`](crate::State::air).
    pub fn keep(&mut self, start: impl IntoIterator<Item = T>) -> Range<usize> {
        let first = self.start.len();
        self.start.extend(start);
        first..self.start.len()
    }

    /// Keeps a long list in the model, and returns where it is in [`AirModel::numbers`].
    pub fn store(&mut self, numbers: impl IntoIterator<Item = T>) -> Range<usize> {
        let first = self.numbers.len();
        self.numbers.extend(numbers);
        first..self.numbers.len()
    }
}

/// The children of the world with a joint in them or below, and for each body to which of them it
/// belongs.
fn vehicles<T: Real>(bodies: &[Body<T>]) -> (Vec<usize>, Vec<Option<u32>>) {
    let mut root = vec![0; bodies.len()];
    let mut moves = vec![false; bodies.len()];
    // Parents come before their children.
    for (number, body) in bodies.iter().enumerate().skip(1) {
        root[number] = if body.parent == 0 { number } else { root[body.parent] };
        moves[root[number]] |= !body.joints.is_empty();
    }
    let vehicles: Vec<usize> = (1..bodies.len()).filter(|body| moves[*body]).collect();
    let mut place = vec![None; bodies.len()];
    for (number, body) in (0_u32..).zip(&vehicles) {
        place[*body] = Some(number);
    }
    let vehicle_of = root.iter().map(|root| place[*root]).collect();
    (vehicles, vehicle_of)
}

/// The width of each vehicle along the left axis of its first body, see [`Plan::spans`].
fn spans<T: Real>(
    vehicle_of: &[Option<u32>],
    count: usize,
    (bodies, rotors, aircraft): Parts<'_, T>,
) -> Vec<f64> {
    if rotors.is_empty() && aircraft.is_empty() {
        return vec![0.0; count];
    }
    // Where each body is in the first one of its vehicle.
    let mut places = vec![Frame::<T>::IDENTITY; bodies.len()];
    for (number, body) in bodies.iter().enumerate().skip(1) {
        if body.parent != 0 {
            places[number] = places[body.parent] * Frame::new(body.attitude, body.position);
        }
    }
    let mut sides = vec![None::<[f64; 2]>; count];
    for rotor in rotors {
        let Some(vehicle) = vehicle_of[rotor.body] else { continue };
        let middle = places[rotor.body].point_to_parent(rotor.position).y.to_f64();
        let radius = 0.5 * rotor.diameter.to_f64();
        let [right, left] = sides[vehicle as usize].get_or_insert([middle; 2]);
        (*right, *left) = (right.min(middle - radius), left.max(middle + radius));
    }
    let mut spans: Vec<f64> =
        sides.into_iter().map(|sides| sides.map_or(0.0, |[right, left]| left - right)).collect();
    for aircraft in aircraft {
        let span = aircraft.geometry.span.to_f64();
        if let Some(vehicle) = vehicle_of[aircraft.body]
            && span > 0.0
        {
            spans[vehicle as usize] = span;
        }
    }
    spans
}

/// A value of the air that has a name of JSBSim, in SI units. Directions are north, east and up.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum AirValue {
    /// Of the temperature, pressure and humidity.
    Weather(WeatherValue),
    /// Of the turbulence.
    Turbulence(TurbulenceValue),
    /// Of the gusts.
    Gust(GustValue),
}

/// A number of [`State::air`](crate::State::air) under a name: the value is
/// `(number + offset) * factor`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AirSlot {
    /// Its place.
    pub place: usize,
    /// See above.
    pub factor: f64,
    /// See above.
    pub offset: f64,
}

impl AirValue {
    /// What it means.
    #[must_use]
    pub fn description(self) -> &'static str {
        match self {
            Self::Weather(value) => value.description(),
            Self::Turbulence(value) => value.description(),
            Self::Gust(value) => value.description(),
        }
    }

    /// The number of a copy that it shows, if it is one that can be changed.
    #[must_use]
    pub fn slot<T: Real>(self, air: &AirModel<T>) -> Option<AirSlot> {
        match self {
            Self::Weather(value) => value.slot(air),
            Self::Turbulence(value) => value.slot(air),
            Self::Gust(value) => value.slot(air),
        }
    }

    /// A number that no other value has.
    pub(crate) fn number(self) -> usize {
        match self {
            Self::Weather(value) => value as usize,
            Self::Turbulence(value) => 100 + value as usize,
            Self::Gust(value) => 200 + value as usize,
        }
    }
}

/// The names of JSBSim for them.
pub(crate) fn names() -> impl Iterator<Item = &'static Name> {
    atmosphere::NAMES.iter().chain(turbulence::NAMES).chain(gust::NAMES)
}

#[cfg(test)]
mod tests;
