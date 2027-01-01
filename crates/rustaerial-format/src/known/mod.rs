//! The elements and attributes of MuJoCo XML that we know, and what we do with
//! them.
//!
//! Warnings and suggestions follow from this table.
//! The names are those that MuJoCo 4.2.0 prints as its schema, and those that it
//! reads for `frame` and `replicate`, which the schema leaves out.

/// A reference to an element that has no name of its own in the code.
macro_rules! known {
    ($known:expr) => {{
        static KNOWN: Known = $known;
        &KNOWN
    }};
}

mod actuators;
mod aerial;
mod assets;
mod joints;
mod other;
mod settings;
mod urdf;
mod world;

pub(crate) use urdf::URDF;

/// What happens with an element or attribute.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// It is read and has its effect. Where that depends on its value, the code
    /// that reads it gives the warning.
    Used,
    /// It gives no warning, for this reason. Either it does not change what is
    /// simulated, or the warning of something else covers it.
    Quiet(&'static str),
    /// It gives a warning until this change is done. Nothing in MuJoCo files has to wait now, but
    /// other formats and later changes use it.
    Later(&'static str),
    /// It gives a warning, and no change will bring it.
    NotPlanned,
}

/// How often an element may stand in the one around it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Count {
    /// Any number of times.
    Any,
    /// Once or not at all.
    AtMostOnce,
}

/// Attributes with the same status.
#[derive(Clone, Copy, Debug)]
pub struct Attributes {
    /// Their names, separated by spaces.
    pub names: &'static str,
    /// What happens with them.
    pub status: Status,
    /// Values that change nothing and give no warning, separated by `|`. Numbers
    /// are compared as numbers, and one of them also stands for several.
    pub harmless: &'static str,
    /// Whether they may not be set in a default class.
    pub not_in_defaults: bool,
}

/// An element, or an element of a default class.
#[derive(Clone, Copy, Debug)]
pub struct Known {
    /// Its name.
    pub name: &'static str,
    /// How often it may occur.
    pub count: Count,
    /// What happens with it.
    pub status: Status,
    /// Its attributes.
    pub attributes: &'static [Attributes],
    /// The elements inside it.
    pub children: &'static [&'static Known],
    /// Whether it stands in a default class. Attributes that
    /// are `not_in_defaults` are unknown there.
    pub in_defaults: bool,
    /// Whether another part of the reader checks what is inside it.
    pub is_foreign: bool,
}

impl Known {
    /// An element that can occur any number of times, with nothing inside.
    const fn new(name: &'static str, status: Status, attributes: &'static [Attributes]) -> Self {
        Self {
            name,
            count: Count::Any,
            status,
            attributes,
            children: &[],
            in_defaults: false,
            is_foreign: false,
        }
    }

    const fn once(self) -> Self {
        Self { count: Count::AtMostOnce, ..self }
    }

    const fn with(self, children: &'static [&'static Self]) -> Self {
        Self { children, ..self }
    }

    /// The same element in a default class. What is inside it is left out.
    const fn as_default(self) -> Self {
        Self { in_defaults: true, count: Count::AtMostOnce, children: &[], ..self }
    }

    /// The attributes that it can have here.
    pub fn groups(&self) -> impl Iterator<Item = &'static Attributes> + use<> {
        let in_defaults = self.in_defaults;
        self.attributes.iter().filter(move |group| !(in_defaults && group.not_in_defaults))
    }

    /// The names of all its attributes.
    pub fn attribute_names(&self) -> impl Iterator<Item = &'static str> + use<> {
        self.groups().flat_map(|group| group.names.split(' ')).filter(|name| !name.is_empty())
    }

    /// The group of the attribute with this name.
    #[must_use]
    pub fn attribute(&self, name: &str) -> Option<&'static Attributes> {
        self.groups().find(|group| group.names.split(' ').any(|other| other == name))
    }

    /// The element with this name inside it.
    #[must_use]
    pub fn child(&self, name: &str) -> Option<&'static Self> {
        self.children.iter().copied().find(|child| child.name == name)
    }
}

const fn attributes(status: Status, names: &'static str) -> Attributes {
    Attributes { names, status, harmless: "", not_in_defaults: false }
}

/// Attributes that are read and have their effect.
const fn used(names: &'static str) -> Attributes {
    attributes(Status::Used, names)
}

/// Attributes that give no warning, and why.
const fn quiet(reason: &'static str, names: &'static str) -> Attributes {
    attributes(Status::Quiet(reason), names)
}

impl Attributes {
    const fn unless(self, harmless: &'static str) -> Self {
        Self { harmless, ..self }
    }

    const fn not_in_defaults(self) -> Self {
        Self { not_in_defaults: true, ..self }
    }
}

/// Why something needs no warning.
mod reason {
    pub const DISPLAY: &str = "it only changes how the model looks";
    pub const USER: &str = "it is data for programs that use MuJoCo";
    pub const MUJOCO: &str = "it only changes how MuJoCo works or saves files";
}

/// The root of a MuJoCo file. Everything else is inside it.
pub static MUJOCO: Known = Known::new("mujoco", Status::Used, &[used("model")]).with(&[
    &settings::COMPILER,
    &actuators::OPTION,
    &other::SIZE,
    &other::STATISTIC,
    &other::VISUAL,
    &world::DEFAULT,
    &other::EXTENSION,
    &assets::ASSET,
    &world::WORLDBODY,
    &other::DEFORMABLE,
    &other::CONTACT,
    &other::TENDON,
    &other::EQUALITY,
    &actuators::ACTUATOR,
    &other::SENSOR,
    &other::CUSTOM,
    &actuators::KEYFRAME,
    &aerial::AERIAL,
]);
