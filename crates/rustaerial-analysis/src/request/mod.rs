//! Requests with the names of a model, as plain data: for the command line, files and other
//! languages.
//!
//! ```no_run
//! # use std::sync::Arc;
//! use rustaerial_analysis::request::{TrimRequest, Wanted};
//! use rustaerial_analysis::{Evaluator, Trimmer};
//! # use rustaerial_model::State;
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # let loaded = rustaerial_format::load_file("examples/quadrotor.xml")?;
//! # let model = Arc::new(loaded.model);
//! let evaluator = Evaluator::new(model.clone()).with_names(loaded.builder.aircraft());
//! let request = TrimRequest::flight([("speed", Wanted::Given(8.0))]);
//! let start = State::new(&model);
//! let trim = request.trim(&evaluator, &start)?;
//! let found = Trimmer::with_evaluator(evaluator, &trim)?.find(&start)?;
//! # Ok(())
//! # }
//! ```
//!
//! # Names
//!
//! All numbers are in SI units and radians. A name is, in this order:
//!
//! - one of a [`Flight`]: `height`, `speed`, `climb angle`, `track`, `angle of attack`, `sideslip`,
//!   `bank`, `turn rate` or `pull-up rate`. `_` and `-` are like a space;
//! - an actuator, by its name or as `actuator 3`;
//! - a joint of the vehicle, as `joint tilt` or `tilt`. Something then holds it, which the model
//!   need not have;
//! - a value of an aircraft, such as `fcs/elevator-cmd-norm`, in the unit of this name.

mod linear;
mod sweep;

use std::collections::BTreeMap;
use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use rustaerial_dynamics::Workspace;
use rustaerial_model::aircraft::{Aircraft, AircraftSpec, Source};
use rustaerial_model::{JointKind, Model, Quantity, State, Target};
use serde::{Deserialize, Serialize};

pub use linear::{LinearRequest, MEASURES};
pub use sweep::{AxisRequest, SweepRequest};

use crate::evaluate::parts;
use crate::modes::Mode;
use crate::names::name_of_joint;
use crate::place::place;
use crate::{
    Control, Evaluator, Flight, JointRule, Measure, Number, Preference, SpeedOf, Trim, TrimError,
};

/// What a trim is asked for.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct TrimRequest {
    /// The kind of flight.
    pub kind: Kind,
    /// The body that flies. The first one that can, if it is empty.
    pub vehicle: String,
    /// Numbers by their [names](self), given or to be found between limits.
    pub numbers: BTreeMap<String, Wanted>,
    /// What the speed is measured against. Without it, the air if there is a speed, and the ground
    /// for a hover.
    pub speed_of: Option<SpeedOf>,
    /// What is better if there are many answers.
    pub prefer: Prefer,
}

/// A number of a request. As JSON it is `1.5` or `[0, 2]`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Wanted {
    /// It has this value.
    Given(f64),
    /// It is to be found between these two.
    Between(f64, f64),
}

/// The kind of flight of a [`TrimRequest`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Kind {
    /// Straight and level with the speed that is given, and a hover without one. Every number can
    /// be changed. Angle of attack and bank are found, and with a bank the turn rate instead.
    ///
    /// What pushes at a place of the vehicle, such as a rotor, is free. So are the commands of an
    /// aircraft for elevator, aileron, rudder and throttle, if nothing else writes them. Actuators
    /// of joints keep their value unless they are named.
    #[default]
    Flight,
    /// Along the path that it takes without an engine. Rotors keep the control value that they
    /// have, and throttles are closed.
    Glide,
    /// At rest on the ground, with the controls as they are.
    Ground,
    /// [`Mode::Longitudinal`] of JSBSim. Numbers of the flight are those with which it begins.
    Longitudinal,
    /// [`Mode::Full`] of JSBSim.
    Full,
    /// [`Mode::Turn`] of JSBSim, with the given `bank`.
    Turn,
    /// [`Mode::PullUp`] of JSBSim, with the given `load factor`.
    PullUp,
}

/// What is better among many answers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Prefer {
    /// See [`Preference::Nearest`].
    #[default]
    Nearest,
    /// The least [`Measure::Power`].
    Power,
}

/// The name of the number that only [`Kind::PullUp`] has.
const LOAD_FACTOR: &str = "load factor";

/// How many names an error shows at most. More helps nobody.
const MOST_NAMES: usize = 40;

/// The commands for each surface of an aircraft, from the pilot to the surface. The first one that
/// does something is taken.
const SURFACES: [&[&str]; 3] = [
    &["fcs/elevator-cmd-norm", "fcs/elevator-pos-rad", "fcs/elevator-pos-norm"],
    &["fcs/aileron-cmd-norm", "fcs/left-aileron-pos-rad", "fcs/left-aileron-pos-norm"],
    &["fcs/rudder-cmd-norm", "fcs/rudder-pos-rad", "fcs/rudder-pos-norm"],
];

impl Wanted {
    /// As a number of a trim. A search begins at `near`, or at the limit that is nearest to it.
    fn number(self, near: f64) -> Number {
        match self {
            Self::Given(value) => Number::Given(value),
            Self::Between(lower, upper) => {
                Number::free(near.max(lower).min(upper.max(lower)), lower, upper)
            }
        }
    }
}

impl Kind {
    /// The mode of JSBSim, if it is one.
    fn mode(self, load_factor: f64) -> Option<Mode> {
        match self {
            Self::Flight | Self::Glide | Self::Ground => None,
            Self::Longitudinal => Some(Mode::Longitudinal),
            Self::Full => Some(Mode::Full),
            Self::Turn => Some(Mode::Turn),
            Self::PullUp => Some(Mode::PullUp(load_factor)),
        }
    }
}

/// The name of a flight number that is meant by a text.
fn flight_name(name: &str) -> Option<usize> {
    let plain = |name: &str| name.trim().replace(['_', '-'], " ");
    let name = plain(name);
    Flight::NAMES.iter().position(|own| plain(own) == name)
}

fn is_load_factor(kind: Kind, name: &str) -> bool {
    kind == Kind::PullUp && name.replace(['_', '-'], " ") == LOAD_FACTOR
}

/// What a name stands for. One number can have several names.
#[derive(Clone, Debug, PartialEq)]
enum Meaning {
    /// A number of the flight, by its place.
    Flight(usize),
    LoadFactor,
    /// A joint that is held, by its number.
    Joint(usize),
    /// What a control writes.
    Places(Vec<(Quantity, usize)>),
}

impl Meaning {
    fn of(control: &Control) -> Self {
        Self::Places(control.places.iter().map(|place| (place.quantity, place.index)).collect())
    }

    /// Whether both cannot be given together.
    fn meets(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Places(own), Self::Places(other)) => own.iter().any(|at| other.contains(at)),
            _ => self == other,
        }
    }
}

/// What belongs to a request and a model.
struct Vehicle<'a> {
    model: &'a Arc<Model<f64>>,
    body: usize,
    /// Its aircraft, with the number in the model, if it has the elements of one.
    aircraft: Option<(usize, &'a Aircraft<f64>, &'a AircraftSpec)>,
}

impl<'a> Vehicle<'a> {
    fn named(evaluator: &'a Evaluator<f64>, name: &str) -> Result<Self, TrimError> {
        let model = evaluator.model();
        let flies = |body: &usize| {
            let mut joints = model.joints()[model.bodies()[*body].joints.clone()].iter();
            joints.any(|joint| joint.kind == JointKind::Free)
        };
        let all: Vec<_> = (1..model.bodies().len()).filter(flies).collect();
        let found = all.iter().find(|body| name.is_empty() || model.body_name(**body) == name);
        let Some(body) = found else {
            if all.is_empty() {
                return Err(TrimError::new(
                    "the model has no body with a free joint, so nothing can fly",
                ));
            }
            let names: Vec<_> = all.iter().map(|body| model.body_name(*body)).collect();
            return Err(TrimError::new(format!(
                "no body that flies is called '{name}'; there are: {}",
                names.join(", ")
            )));
        };
        let own = parts(model, *body);
        let mut aircraft = model.aircraft().iter().enumerate().zip(evaluator.specs());
        let aircraft = aircraft.find(|((_, aircraft), _)| own.contains(&aircraft.body));
        Ok(Self {
            model,
            body: *body,
            aircraft: aircraft.map(|((number, aircraft), spec)| (number, aircraft, spec)),
        })
    }

    /// Whether an aircraft uses a value of this name, and no part of its control system writes
    /// it.
    fn is_command(&self, name: &str) -> bool {
        let Some((_, aircraft, spec)) = self.aircraft else { return false };
        let view = spec.properties.look_up(name, &spec.ground.contacts);
        let Some(Source::Stored(place)) = view.map(|view| view.source) else { return false };
        let place = aircraft.stored + place;
        let mut slots = aircraft.control.slots.iter().filter(|slot| slot.place == place);
        match slots.next() {
            Some(slot) => !slot.is_written && !slots.any(|slot| slot.is_written),
            None => aircraft.kept.iter().any(|kept| kept.place == place),
        }
    }

    /// The commands for the surfaces and the throttles.
    fn commands(&self) -> Result<Vec<Control>, TrimError> {
        let Some((number, _, spec)) = self.aircraft else { return Ok(Vec::new()) };
        let mut all = Vec::new();
        for names in SURFACES {
            if let Some(name) = names.iter().find(|name| self.is_command(name)) {
                all.push(Control::property(self.model, number, spec, name)?);
            }
        }
        if spec.engines.iter().next().is_some() && self.is_command("fcs/throttle-cmd-norm") {
            all.push(Control::throttles(self.model, number, spec)?);
        }
        Ok(all)
    }

    /// Actuators that push at a place of the vehicle, such as rotors.
    fn pushers(&self) -> Vec<Control> {
        let own = parts(self.model, self.body);
        let actuators = self.model.actuators().iter().enumerate();
        let pushers = actuators.filter(|(_, actuator)| match &actuator.target {
            Target::Site(site) | Target::SiteAgainst { site, .. } => {
                actuator.is_enabled && own.contains(&site.body)
            }
            _ => false,
        });
        pushers.filter_map(|(number, _)| Control::actuator(self.model, number).ok()).collect()
    }

    /// All that is free without further words.
    fn controls(&self) -> Result<Vec<Control>, TrimError> {
        let mut all = self.pushers();
        all.extend(self.commands()?);
        Ok(all)
    }

    /// The actuator or the value of the aircraft with this name.
    fn control(&self, name: &str) -> Result<Option<Control>, TrimError> {
        let number = name.strip_prefix("actuator ").and_then(|number| number.parse().ok());
        let number = number.filter(|number| *number < self.model.actuators().len());
        if let Some(number) = self.model.actuator_named(name).or(number) {
            return Control::actuator(self.model, number).map(Some);
        }
        let Some((number, _, spec)) = self.aircraft else { return Ok(None) };
        if spec.properties.look_up(name, &spec.ground.contacts).is_none() {
            return Ok(None);
        }
        Control::property(self.model, number, spec, name).map(Some)
    }

    /// The joint of the vehicle with this name.
    fn joint(&self, name: &str) -> Option<usize> {
        let own = parts(self.model, self.body);
        let mut joints = self.model.joints().iter().enumerate();
        let found = joints.find(|(number, joint)| {
            let is_it = self.model.joint_name(*number) == name
                || name_of_joint(self.model, *number) == name;
            is_it && own.contains(&joint.body) && joint.kind != JointKind::Free
        });
        found.map(|(number, _)| number)
    }

    /// What a name stands for in a flight of this kind, in the order of [the names](self).
    fn meaning(&self, kind: Kind, name: &str) -> Result<Meaning, TrimError> {
        if let Some(place) = flight_name(name) {
            return Ok(Meaning::Flight(place));
        }
        if is_load_factor(kind, name) {
            return Ok(Meaning::LoadFactor);
        }
        // Such as all throttles together.
        if let Some(control) = self.commands()?.iter().find(|control| control.name == name) {
            return Ok(Meaning::of(control));
        }
        if self.model.actuator_named(name).is_none()
            && let Some(joint) = self.joint(name)
        {
            return Ok(Meaning::Joint(joint));
        }
        let control = self.control(name)?.ok_or_else(|| self.unknown(name))?;
        Ok(Meaning::of(&control))
    }

    /// Refuses two names for the same number, of which only one could count.
    fn check_names<'n>(
        &self,
        kind: Kind,
        names: impl Iterator<Item = &'n String>,
    ) -> Result<(), TrimError> {
        let mut known: Vec<(&String, Meaning)> = Vec::new();
        for name in names {
            let meaning = self.meaning(kind, name)?;
            if let Some((other, _)) = known.iter().find(|(_, other)| other.meets(&meaning)) {
                return Err(TrimError::new(format!(
                    "'{other}' and '{name}' are two names for the same number; give only one"
                )));
            }
            known.push((name, meaning));
        }
        Ok(())
    }

    fn unknown(&self, name: &str) -> TrimError {
        let own = parts(self.model, self.body);
        let mut names: Vec<_> = Flight::NAMES.map(str::to_owned).to_vec();
        names.extend(Control::actuators(self.model).into_iter().map(|control| control.name));
        let joints = self.model.joints().iter().enumerate();
        let joints = joints
            .filter(|(_, joint)| own.contains(&joint.body) && joint.kind != JointKind::Free)
            .map(|(number, _)| name_of_joint(self.model, number));
        names.extend(joints);
        let more = if names.len() > MOST_NAMES { " and others" } else { "" };
        names.truncate(MOST_NAMES);
        let or = if self.aircraft.is_some() { ", or a value of the aircraft" } else { "" };
        TrimError::new(format!(
            "no number is called '{name}'; there are: {}{more}{or}",
            names.join(", ")
        ))
    }
}

impl TrimRequest {
    /// A flight with these numbers.
    #[must_use]
    pub fn flight<'n>(numbers: impl IntoIterator<Item = (&'n str, Wanted)>) -> Self {
        let numbers = numbers.into_iter().map(|(name, wanted)| (name.to_owned(), wanted));
        Self { numbers: numbers.collect(), ..Self::default() }
    }

    /// The trim for a model. `start` is the state from which the search will begin. The
    /// evaluator needs [the names](Evaluator::with_names) if there is an aircraft.
    ///
    /// # Errors
    ///
    /// When a name does not exist, two names mean the same number, or a number does not fit the
    /// kind of flight.
    pub fn trim(&self, evaluator: &Evaluator<f64>, start: &State<f64>) -> Result<Trim, TrimError> {
        start.check(evaluator.model())?;
        let vehicle = Vehicle::named(evaluator, &self.vehicle)?;
        vehicle.check_names(self.kind, self.numbers.keys())?;
        let mut numbers: [Option<Wanted>; Flight::COUNT] = [None; Flight::COUNT];
        let mut others = Vec::new();
        let mut load_factor = None;
        for (name, wanted) in &self.numbers {
            if let Some(place) = flight_name(name) {
                numbers[place] = Some(*wanted);
            } else if is_load_factor(self.kind, name) {
                load_factor = Some(*wanted);
            } else {
                others.push((name.as_str(), *wanted));
            }
        }
        let load_factor = match (self.kind, load_factor) {
            (Kind::PullUp, Some(Wanted::Given(value))) if value.is_finite() => value,
            (Kind::PullUp, _) => {
                return Err(TrimError::new("a pull-up needs the number 'load factor', such as 2"));
            }
            _ => 1.0,
        };
        let mut trim = match self.kind.mode(load_factor) {
            Some(mode) => vehicle.trim_by(&mode, &numbers, start)?,
            None => self.trim_freely(&vehicle, &numbers, start)?,
        };
        if self.prefer == Prefer::Power {
            trim.preference = Preference::Least(Measure::Power);
        }
        for (name, wanted) in others {
            vehicle.set(&mut trim, name, wanted, start)?;
        }
        Ok(trim)
    }

    fn trim_freely(
        &self,
        vehicle: &Vehicle<'_>,
        numbers: &[Option<Wanted>; Flight::COUNT],
        start: &State<f64>,
    ) -> Result<Trim, TrimError> {
        let (model, body) = (vehicle.model, vehicle.body);
        let place_of = |name: &str| Flight::NAMES.iter().position(|own| *own == name);
        let wanted = |name: &str| place_of(name).and_then(|place| numbers[place]);
        let mut trim = match self.kind {
            Kind::Ground => {
                let now = Flight::of(model, start, body)?;
                let height = if let Number::Given(height) = now.height { height } else { 0.0 };
                Trim::on_ground(body, height, Vec::new())
            }
            Kind::Glide => {
                let mut trim = Trim::new(model, body, Flight::glide(0.0));
                trim.controls = vehicle.commands()?;
                for control in &mut trim.controls {
                    if control.name.starts_with("fcs/throttle") {
                        control.value = Number::Given(0.0);
                    }
                }
                trim
            }
            _ => {
                let is_hover = wanted("speed").is_none();
                let flight = if is_hover { Flight::hover() } else { Flight::level(0.0) };
                let mut trim = Trim::new(model, body, flight);
                trim.controls = vehicle.controls()?;
                trim
            }
        };
        let flight = &mut trim.flight;
        flight.speed_of = self.speed_of.unwrap_or(flight.speed_of);
        for (number, wanted) in flight.numbers_mut().into_iter().zip(numbers) {
            if let Some(wanted) = wanted {
                let near = match *number {
                    Number::Free(unknown) => unknown.start,
                    Number::Given(value) => value,
                    Number::Kept => 0.0,
                };
                *number = wanted.number(near);
            }
        }
        let speed = match wanted("speed") {
            Some(Wanted::Given(speed) | Wanted::Between(_, speed)) => speed,
            None => 0.0,
        };
        // Something has to give way for a bank. At rest there is no turn that would.
        if let (Number::Given(bank), None) = (flight.bank, wanted("turn rate"))
            && speed > 0.0
            && bank.abs() < FRAC_PI_2
        {
            flight.turn_rate = Flight::rate_for(speed, bank);
        }
        Ok(trim)
    }
}

impl Vehicle<'_> {
    /// A mode of JSBSim begins with a flight, and here that is the one of the state with the given
    /// numbers.
    fn trim_by(
        &self,
        mode: &Mode,
        numbers: &[Option<Wanted>; Flight::COUNT],
        start: &State<f64>,
    ) -> Result<Trim, TrimError> {
        let Some((aircraft, _, spec)) = self.aircraft else {
            return Err(TrimError::new(
                "the modes of JSBSim need an aircraft with its elements; take the kind 'flight'",
            ));
        };
        let now = Flight::of(self.model, start, self.body)?;
        let mut values = now.numbers().map(|number| match number {
            Number::Given(value) => value,
            _ => 0.0,
        });
        for (value, wanted) in values.iter_mut().zip(numbers) {
            match wanted {
                Some(Wanted::Given(given)) if given.is_finite() => *value = *given,
                Some(Wanted::Given(_)) => {
                    return Err(TrimError::new("a number of the flight is not finite"));
                }
                _ => {}
            }
        }
        let mut flying = start.clone();
        let mut workspace = Workspace::new(self.model);
        place(self.model, &mut workspace, &mut flying, self.body, now.speed_of, &values)?;
        let mut trim = mode.trim(self.model, aircraft, spec, &flying)?;
        let flight = trim.flight.numbers_mut().into_iter().zip(numbers).zip(Flight::NAMES);
        for ((number, wanted), name) in flight {
            let Some(wanted @ Wanted::Between(..)) = wanted else { continue };
            let Number::Free(unknown) = number else {
                return Err(TrimError::new(format!(
                    "this mode of JSBSim does not look for '{name}', so it needs one value and no \
                     limits; the kind 'flight' finds it"
                )));
            };
            *number = wanted.number(unknown.start);
        }
        Ok(trim)
    }

    /// Gives a control or a joint what is wanted of it.
    fn set(
        &self,
        trim: &mut Trim,
        name: &str,
        wanted: Wanted,
        start: &State<f64>,
    ) -> Result<(), TrimError> {
        let near = |control: &Control| match control.value {
            // What an aircraft is told to do is near to what it shall do. Throttles and the like,
            // which are shut at first, begin where the search can feel them.
            Number::Free(unknown) if unknown.start == 0.0 => control.read(start),
            Number::Free(unknown) => unknown.start,
            _ => 0.0,
        };
        // Such as all throttles together.
        if let Some(control) = trim.controls.iter_mut().find(|control| control.name == name) {
            control.value = wanted.number(near(control));
            return Ok(());
        }
        let joint = || self.joint(name).map(|joint| (joint, self.model.joints()[joint].position));
        if self.model.actuator_named(name).is_none()
            && let Some((joint, position)) = joint()
        {
            let value = wanted.number(start.positions[position]);
            trim.joints.push((joint, JointRule::Held(value)));
            return Ok(());
        }
        let mut control = self.control(name)?.ok_or_else(|| self.unknown(name))?;
        control.value = wanted.number(near(&control));
        // The same number can have several names.
        let places =
            |control: &Control| control.places.iter().map(|at| at.index).collect::<Vec<_>>();
        trim.controls.retain(|other| {
            other.places[0].quantity != control.places[0].quantity
                || !places(other).iter().any(|at| places(&control).contains(at))
        });
        trim.controls.push(control);
        Ok(())
    }
}
