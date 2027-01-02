use std::error::Error;
use std::fmt::{self, Display, Formatter};

use crate::Quantity;
use crate::air::AirPart;

/// The part of a description that an error is about.
///
/// Bodies count from 1 in the order in which they were added, because the world
/// is body 0. The joints and ellipsoids of a body count from 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Element {
    /// The options of the model.
    Options,
    /// A body.
    Body(usize),
    /// A joint of a body.
    Joint {
        /// The body.
        body: usize,
        /// The joint among those of the body.
        joint: usize,
    },
    /// An ellipsoid of a body.
    Ellipsoid {
        /// The body.
        body: usize,
        /// The ellipsoid among those of the body.
        ellipsoid: usize,
    },
    /// An actuator. They count from 0.
    Actuator(usize),
    /// A rotor. They count from 0.
    Rotor(usize),
    /// A battery. They count from 0.
    Battery(usize),
    /// A drag area. They count from 0.
    Drag(usize),
    /// A shape that can touch others. They count from 0.
    Shape(usize),
    /// An explicit pair of shapes. They count from 0.
    Pair(usize),
    /// Two bodies that may not touch. They count from 0.
    Exclusion(usize),
    /// A height field. They count from 0.
    HeightField(usize),
    /// A sensor. They count from 0.
    Sensor(usize),
    /// An equality. They count from 0.
    Equality(usize),
    /// A tendon. They count from 0.
    Tendon(usize),
    /// An aircraft. They count from 0.
    Aircraft(usize),
    /// A controller. They count from 0.
    Controller(usize),
    /// A part of the air.
    Air(AirPart),
}

/// A model that cannot be built. The text names the part that is wrong.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BuildError {
    element: Element,
    name: String,
    problem: String,
}

impl BuildError {
    /// A problem with this part, whose name can be empty.
    #[must_use]
    pub fn new(element: Element, name: &str, problem: impl Into<String>) -> Self {
        Self { element, name: name.to_owned(), problem: problem.into() }
    }

    /// The part that is wrong, so that a file reader can find its line.
    #[must_use]
    pub fn element(&self) -> Element {
        self.element
    }

    /// What is wrong with it.
    #[must_use]
    pub fn problem(&self) -> &str {
        &self.problem
    }
}

impl Display for BuildError {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        let Self { element, name, problem } = self;
        match element {
            Element::Options => write!(f, "options: {problem}"),
            Element::Body(body) => write!(f, "body {body} '{name}': {problem}"),
            Element::Joint { body, joint } => {
                write!(f, "joint {joint} '{name}' of body {body}: {problem}")
            }
            Element::Ellipsoid { body, ellipsoid } => {
                write!(f, "ellipsoid {ellipsoid} of body {body} '{name}': {problem}")
            }
            Element::Actuator(actuator) => write!(f, "actuator {actuator} '{name}': {problem}"),
            Element::Rotor(rotor) => write!(f, "rotor {rotor} '{name}': {problem}"),
            Element::Battery(battery) => write!(f, "battery {battery} '{name}': {problem}"),
            Element::Drag(drag) => write!(f, "drag {drag}: {problem}"),
            Element::Shape(shape) => write!(f, "shape {shape} '{name}': {problem}"),
            Element::Pair(pair) => write!(f, "pair {pair} '{name}': {problem}"),
            Element::Exclusion(exclusion) => write!(f, "exclusion {exclusion}: {problem}"),
            Element::HeightField(field) => write!(f, "height field {field}: {problem}"),
            Element::Sensor(sensor) => write!(f, "sensor {sensor} '{name}': {problem}"),
            Element::Equality(equality) => write!(f, "equality {equality} '{name}': {problem}"),
            Element::Tendon(tendon) => write!(f, "tendon {tendon} '{name}': {problem}"),
            Element::Aircraft(aircraft) => write!(f, "aircraft {aircraft} '{name}': {problem}"),
            Element::Controller(number) => write!(f, "controller {number} '{name}': {problem}"),
            Element::Air(part) => match part {
                AirPart::Wind => write!(f, "wind: {problem}"),
                AirPart::Atmosphere => write!(f, "atmosphere: {problem}"),
                AirPart::Turbulence => write!(f, "turbulence: {problem}"),
                AirPart::Gust(gust) => write!(f, "gust {gust}: {problem}"),
                AirPart::Downburst(downburst) => write!(f, "downburst {downburst}: {problem}"),
                AirPart::Field(field) => write!(f, "wind field {field}: {problem}"),
            },
        }
    }
}

impl Error for BuildError {}

/// Mass properties that no body can have.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MassError {
    /// A value is infinite or NaN.
    NotFinite,
    /// The mass or a moment of inertia is below zero.
    Negative,
    /// The attitude of the principal axes is zero.
    NoAttitude,
    /// One moment of inertia is larger than the sum of the others.
    Triangle,
}

impl Display for MassError {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NotFinite => "mass, centre and inertia must be finite",
            Self::Negative => "mass and moments of inertia must not be negative",
            Self::NoAttitude => "the attitude of the principal axes must not be zero",
            Self::Triangle => {
                "each principal moment of inertia must be at most the sum of the other two"
            }
        })
    }
}

impl Error for MassError {}

/// A state that cannot be made, read or written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StateError {
    /// There is no memory for this many copies.
    TooManyCopies {
        /// The number of copies asked for.
        copies: usize,
    },
    /// The model has fewer bodies.
    NoSuchBody {
        /// The body asked for.
        body: usize,
        /// The number of bodies, with the world.
        bodies: usize,
    },
    /// The model has fewer rotors.
    NoSuchRotor {
        /// The rotor asked for.
        rotor: usize,
        /// The number of rotors.
        rotors: usize,
    },
    /// The model has fewer batteries.
    NoSuchBattery {
        /// The battery asked for.
        battery: usize,
        /// The number of batteries.
        batteries: usize,
    },
    /// The model has fewer sensors.
    NoSuchSensor {
        /// The sensor asked for.
        sensor: usize,
        /// The number of sensors.
        sensors: usize,
    },
    /// The model has fewer equalities.
    NoSuchEquality {
        /// The equality asked for.
        equality: usize,
        /// The number of equalities.
        equalities: usize,
    },
    /// The equality is about joints or tendons, so it cannot hold bodies where they are.
    HoldsNoPlaces {
        /// The equality asked for.
        equality: usize,
    },
    /// No body can have this mass.
    Mass(MassError),
    /// A factor of a [`Variation`](crate::Variation) is not above zero.
    Variation,
    /// The batch has fewer copies.
    NoSuchCopy {
        /// The copy asked for.
        copy: usize,
        /// The number of copies.
        copies: usize,
    },
    /// A step gave infinite or NaN values.
    NotFinite {
        /// The first quantity that has them.
        quantity: Quantity,
    },
    /// The state belongs to another model, because its size differs.
    WrongSize {
        /// The first quantity whose size differs.
        quantity: Quantity,
        /// The size in this model.
        expected: usize,
        /// The size in the other state.
        found: usize,
    },
}

impl Display for StateError {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooManyCopies { copies } => write!(f, "no memory for {copies} copies"),
            Self::NoSuchBody { body, bodies } => {
                write!(f, "there is no body {body}: the model has {bodies}, counted from 0")
            }
            Self::NoSuchRotor { rotor, rotors } => {
                write!(f, "there is no rotor {rotor}: the model has {rotors}, counted from 0")
            }
            Self::NoSuchBattery { battery, batteries } => {
                write!(
                    f,
                    "there is no battery {battery}: the model has {batteries}, counted from 0"
                )
            }
            Self::NoSuchSensor { sensor, sensors } => {
                write!(f, "there is no sensor {sensor}: the model has {sensors}, counted from 0")
            }
            Self::NoSuchEquality { equality, equalities } => {
                write!(
                    f,
                    "there is no equality {equality}: the model has {equalities}, counted from 0"
                )
            }
            Self::HoldsNoPlaces { equality } => write!(
                f,
                "equality {equality} is about joints or tendons; only those of two places can \
                 attach a body where it is"
            ),
            Self::Mass(error) => error.fmt(f),
            Self::Variation => f.write_str("every factor of the variation must be above zero"),
            Self::NoSuchCopy { copy, copies } => {
                write!(f, "there is no copy {copy}: the batch has {copies}, counted from 0")
            }
            Self::NotFinite { quantity } => write!(f, "{quantity:?}: a value is not finite"),
            Self::WrongSize { quantity, expected, found } => {
                write!(
                    f,
                    "the state is of another model: {quantity:?} has {found} numbers instead of {expected}"
                )
            }
        }
    }
}

impl Error for StateError {}
