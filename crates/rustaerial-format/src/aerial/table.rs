//! The elements and attributes of the aerial block.
//!
//! The reader follows this table, and [`schema`](super::schema) writes it as an
//! XML schema, so the two cannot disagree.

use super::units::Quantity;
use crate::names::Kind;

/// The version of the format that is read. A file can also have a second number,
/// as in `1.2`. It counts additions, so such files are read as long as they use
/// nothing that is unknown here.
pub(super) const VERSION: u32 = 1;

/// An element.
#[derive(Debug)]
pub(super) struct Entry {
    pub name: &'static str,
    /// For the schema: what it is.
    pub about: &'static str,
    /// Whether the element around it can have only one.
    pub is_single: bool,
    pub fields: &'static [Field],
    pub children: &'static [&'static Entry],
}

/// An attribute.
#[derive(Debug)]
pub(super) struct Field {
    pub name: &'static str,
    /// For the schema: what it is.
    pub about: &'static str,
    pub value: Value,
    pub need: Need,
    /// Whether a default class can give it.
    pub in_defaults: bool,
}

/// Whether an attribute must be there.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Need {
    Optional,
    /// In the element itself or in its defaults.
    Somewhere,
    /// In the element itself.
    Here,
}

/// What an attribute can have as its value.
#[derive(Clone, Copy, Debug)]
pub(super) enum Value {
    /// The version of the format, such as `1` or `1.2`.
    Version,
    /// The name of this element.
    Name,
    /// The name of a default class of the block.
    Class,
    /// The name of a battery of the block.
    Battery,
    /// The name of an element of the MuJoCo part.
    Reference(Kind),
    /// The path of a file.
    File,
    /// One of these words.
    Word(&'static [&'static str]),
    /// A whole number between these.
    Whole(u32, u32),
    /// This many numbers with one unit.
    Numbers(Quantity, usize, Sign),
}

/// Which numbers are allowed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Sign {
    Positive,
    NotNegative,
}

impl Field {
    const fn new(name: &'static str, value: Value, about: &'static str) -> Self {
        Self { name, about, value, need: Need::Optional, in_defaults: true }
    }

    const fn number(
        name: &'static str,
        quantity: Quantity,
        sign: Sign,
        about: &'static str,
    ) -> Self {
        Self::new(name, Value::Numbers(quantity, 1, sign), about)
    }

    /// An attribute that belongs to one element only.
    const fn own(self) -> Self {
        Self { in_defaults: false, ..self }
    }

    const fn needed(self, need: Need) -> Self {
        Self { need, ..self }
    }
}

impl Entry {
    /// The attribute with this name, if it can be there.
    pub(super) fn field(&self, name: &str, in_defaults: bool) -> Option<&'static Field> {
        self.fields(in_defaults).find(|field| field.name == name)
    }

    pub(super) fn fields(&self, in_defaults: bool) -> impl Iterator<Item = &'static Field> + use<> {
        // The class of a `default` is its own name.
        let keeps_all = !in_defaults || self.name == DEFAULT.name;
        self.fields.iter().filter(move |field| keeps_all || field.in_defaults)
    }
}

const NAME: Field = Field::new("name", Value::Name, "Its name, for others to refer to").own();
const CLASS: Field =
    Field::new("class", Value::Class, "The default class whose attributes it takes over").own();

pub(super) static AERIAL: Entry = Entry {
    name: "aerial",
    about: "What flies: rotors, batteries and drag of the bodies in a MuJoCo model",
    is_single: true,
    fields: &[Field::new("version", Value::Version, "The version of this format, 1")
        .own()
        .needed(Need::Here)],
    children: &[&DEFAULT, &BATTERY, &ROTOR, &DRAG],
};

pub(super) static DEFAULT: Entry = Entry {
    name: "default",
    about: "Attributes that elements take over. A default inside another is a class: it begins \
            with the attributes of the outer one",
    is_single: false,
    fields: &[Field::new("class", Value::Name, "The name of the class; not for the outermost")],
    children: &[&DEFAULT, &BATTERY, &ROTOR, &DRAG],
};

static BATTERY: Entry = Entry {
    name: "battery",
    about: "A battery that feeds motors",
    is_single: false,
    fields: &[
        NAME,
        CLASS,
        Field::new("body", Value::Reference(Kind::Body), "The body that carries it").own(),
        Field::new("cells", Value::Whole(1, 1000), "How many cells are in series")
            .needed(Need::Somewhere),
        Field::number("capacity", Quantity::Charge, Sign::Positive, "How much charge it holds")
            .needed(Need::Somewhere),
        Field::number(
            "resistance",
            Quantity::Resistance,
            Sign::NotNegative,
            "The internal resistance of the whole battery; 0 if left out",
        ),
    ],
    children: &[],
};

static ROTOR: Entry = Entry {
    name: "rotor",
    about: "A propeller, at the site of an actuator or at a site of its own",
    is_single: false,
    fields: &[
        NAME,
        CLASS,
        Field::new(
            "actuator",
            Value::Reference(Kind::Actuator),
            "The MuJoCo actuator that it replaces. Either this or 'site' is needed",
        )
        .own(),
        Field::new(
            "site",
            Value::Reference(Kind::Site),
            "The site of a rotor without an actuator in MuJoCo; its thrust is along the z axis",
        )
        .own(),
        Field::new(
            "spin",
            Value::Word(&["cw", "ccw"]),
            "Which way it turns, seen from where its thrust points to",
        )
        .needed(Need::Somewhere),
        Field::new(
            "command",
            Value::Word(&["thrust", "speed", "throttle"]),
            "What the control value means; thrust in newtons if left out",
        ),
        Field::number("diameter", Quantity::Length, Sign::Positive, "Its diameter")
            .needed(Need::Somewhere),
        Field::number(
            "inertia",
            Quantity::Inertia,
            Sign::Positive,
            "The moment of inertia of all that turns, about its axis. Needed with an electric \
             motor; 0 if left out",
        ),
        Field::number(
            "ct",
            Quantity::Ratio,
            Sign::NotNegative,
            "The thrust coefficient: thrust / (density * turns per second^2 * diameter^4)",
        ),
        Field::number(
            "cp",
            Quantity::Ratio,
            Sign::NotNegative,
            "The power coefficient: power / (density * turns per second^3 * diameter^5)",
        ),
        Field::new(
            "battery",
            Value::Battery,
            "The battery that feeds its motor. Needed with an \
             electric motor",
        ),
    ],
    children: &[&MOTOR, &TABLE],
};

static MOTOR: Entry = Entry {
    name: "motor",
    about: "The motor of a rotor. Either 'kv' and 'resistance' describe an electric motor by the \
            values of its data sheet, or 'time_constant' says only how fast it reacts",
    is_single: true,
    fields: &[
        Field::number(
            KV,
            Quantity::SpeedConstant,
            Sign::Positive,
            "Its speed for each volt without load",
        ),
        Field::number(RESISTANCE, Quantity::Resistance, Sign::Positive, "Of its windings"),
        Field::number(
            "no_load_current",
            Quantity::Current,
            Sign::NotNegative,
            "The current that it needs to turn without load; 0 if left out",
        ),
        Field::number(
            "current_limit",
            Quantity::Current,
            Sign::Positive,
            "The largest current through its windings; no limit if left out",
        ),
        Field::number(
            TIME_CONSTANT,
            Quantity::Time,
            Sign::NotNegative,
            "The time in which its speed makes 63 percent of a change. Without 'kv' and \
             'resistance'",
        ),
    ],
    children: &[],
};

pub(super) const KV: &str = "kv";
pub(super) const RESISTANCE: &str = "resistance";
pub(super) const TIME_CONSTANT: &str = "time_constant";

static TABLE: Entry = Entry {
    name: "table",
    about: "A coefficient over the advance ratio, used instead of 'ct' or 'cp' in the same place",
    is_single: false,
    fields: &[
        Field::new("name", Value::Word(&[THRUST_TABLE, POWER_TABLE]), "Which coefficient")
            .needed(Need::Here),
        Field::new(
            "file",
            Value::File,
            "The file with the table, seen from the file with this element",
        )
        .needed(Need::Here),
        Field::number(
            SPEED,
            Quantity::Speed,
            Sign::Positive,
            "Which table of a file with one for each speed: the nearest is used",
        ),
    ],
    children: &[],
};

pub(super) const THRUST_TABLE: &str = "C_THRUST";
pub(super) const POWER_TABLE: &str = "C_POWER";
pub(super) const SPEED: &str = "speed";

static DRAG: Entry = Entry {
    name: "drag",
    about: "Drag of a body without an aerodynamic model",
    is_single: false,
    fields: &[
        NAME,
        CLASS,
        Field::new("body", Value::Reference(Kind::Body), "The body that it acts on")
            .own()
            .needed(Need::Here),
        Field::new(
            "area",
            Value::Numbers(Quantity::Area, 3, Sign::NotNegative),
            "The area that the air meets along each axis of the body",
        )
        .needed(Need::Somewhere),
        Field::number("cd", Quantity::Ratio, Sign::NotNegative, "The drag coefficient")
            .needed(Need::Somewhere),
    ],
    children: &[],
};

/// Elements that `docs/model-format.md` promises, with the change that brings
/// each. Until then they are mistakes, because the model would not fly as written.
pub(super) const LATER: &[(&str, &str)] = &[
    ("atmosphere", "add-atmosphere-and-wind"),
    ("wind", "add-atmosphere-and-wind"),
    ("aerodynamics", "add-jsbsim-models"),
    ("flight_control", "add-flight-control"),
    ("autopilot", "add-flight-control"),
    ("system", "add-flight-control"),
    ("wing", "add-vtol-aerodynamics"),
    ("surface", "add-vtol-aerodynamics"),
    ("airfoil", "add-vtol-aerodynamics"),
    ("interaction", "add-vtol-aerodynamics"),
    ("engine", "add-engine-library"),
    ("tank", "add-engine-library"),
    ("gas_cell", "add-lighter-than-air"),
    ("task", "add-rl-environments"),
];
