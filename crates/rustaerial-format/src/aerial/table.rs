//! The elements and attributes of the aerial block.
//!
//! The reader follows this table, and [`schema`](super::schema) writes it as an
//! XML schema, so the two cannot disagree.

use super::air::{ATMOSPHERE, WIND};
use super::parts;
use super::units::{Per, Quantity};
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
    /// The name of a rotor of the block.
    Rotor,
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
    /// The same for x, y and z, or one number for all of them.
    Vector(Quantity, Sign),
    /// Numbers whose unit is that of a sensor, or follows from it. How many there can be
    /// stands in the list, the most last.
    Measured(Per, &'static [usize], Sign),
}

/// Which numbers are allowed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Sign {
    Any,
    Positive,
    NotNegative,
}

impl Field {
    pub(super) const fn new(name: &'static str, value: Value, about: &'static str) -> Self {
        Self { name, about, value, need: Need::Optional, in_defaults: true }
    }

    pub(super) const fn number(
        name: &'static str,
        quantity: Quantity,
        sign: Sign,
        about: &'static str,
    ) -> Self {
        Self::new(name, Value::Numbers(quantity, 1, sign), about)
    }

    /// An attribute that belongs to one element only.
    pub(super) const fn own(self) -> Self {
        Self { in_defaults: false, ..self }
    }

    pub(super) const fn needed(self, need: Need) -> Self {
        Self { need, ..self }
    }
}

impl Entry {
    /// Whether what is inside has other rules, and is checked where it is read.
    pub(super) fn is_foreign(&self) -> bool {
        self.name == AERODYNAMICS.name || self.name == AIRCRAFT.name
    }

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

pub(super) const NAME: Field =
    Field::new("name", Value::Name, "Its name, for others to refer to").own();
const CLASS: Field =
    Field::new("class", Value::Class, "The default class whose attributes it takes over").own();

pub(super) static AERIAL: Entry = Entry {
    name: "aerial",
    about: "What flies: rotors, batteries, drag and more sensors for a MuJoCo model",
    is_single: true,
    fields: &[Field::new("version", Value::Version, "The version of this format, 1")
        .own()
        .needed(Need::Here)],
    children: &[
        &DEFAULT,
        &PLACE,
        &ATMOSPHERE,
        &WIND,
        &BATTERY,
        &ROTOR,
        &DRAG,
        &AERODYNAMICS,
        &AIRCRAFT,
        &CONTROLLER,
        &BAROMETER,
        &AIRSPEED,
        &GPS_POSITION,
        &GPS_VELOCITY,
        &OPTICAL_FLOW,
        &ROTOR_SPEED,
        &BATTERY_VOLTAGE,
        &BATTERY_CURRENT,
        &BATTERY_CHARGE,
        &SENSOR_ERRORS,
    ],
};

pub(super) static DEFAULT: Entry = Entry {
    name: "default",
    about: "Attributes that elements take over. A default inside another is a class: it begins \
            with the attributes of the outer one",
    is_single: false,
    fields: &[Field::new("class", Value::Name, "The name of the class; not for the outermost")],
    children: &[&DEFAULT, &BATTERY, &ROTOR, &DRAG, &SENSOR_ERRORS],
};

pub(super) static AERODYNAMICS: Entry = Entry {
    name: "aerodynamics",
    about: "Forces of the air from functions and tables, with the elements of JSBSim",
    is_single: false,
    fields: &[
        NAME,
        Field::new("body", Value::Reference(Kind::Body), "The body on which the forces act")
            .own()
            .needed(Need::Here),
        Field::new(
            "units",
            Value::Word(&["si", "jsbsim"]),
            "The units of its forces, torques and places: si, which is the default, or jsbsim \
             for the pounds, feet and inches of a part that was copied from JSBSim",
        )
        .own(),
    ],
    children: &[],
};

pub(super) static AIRCRAFT: Entry = Entry {
    name: "aircraft",
    about: "An aircraft with the sections and units of JSBSim: metrics, ground_reactions, \
            aerodynamics, external_reactions, propulsion with electric \
            motors, and the control systems system, autopilot and flight_control. The ground is \
            at z = 0. Its mass is that of the \
            body. A property gives a number a start, and with fixed=\"true\" it never changes",
    is_single: false,
    fields: &[
        NAME,
        Field::new("body", Value::Reference(Kind::Body), "The body of the aircraft")
            .own()
            .needed(Need::Here),
        Field::new(
            "origin",
            Value::Numbers(Quantity::Length, 3, Sign::Any),
            "Where the origin of the body is in the axes of the sections, which point back, \
             right and up; 0 0 0 m if left out",
        )
        .own(),
    ],
    children: &[],
};

static CONTROLLER: Entry = Entry {
    name: "controller",
    about: "A controller that flies a body with rotors. What it has to know about the body and \
            its rotors follows from the model, and a gain that is left out does too. It is an \
            extension: MuJoCo and JSBSim have none",
    is_single: false,
    fields: &[
        NAME,
        Field::new("body", Value::Reference(Kind::Body), "The body with the free joint")
            .own()
            .needed(Need::Here),
        Field::new(
            "level",
            Value::Word(&["mixer", "rates", "attitude", "velocity", "position"]),
            "What it is told. mixer: thrust in N and torque in N m. rates: thrust in weights and \
             turn rates. attitude: thrust in weights, roll, pitch and how fast the heading \
             changes. velocity: velocity in world axes and how fast the heading changes. \
             position: a place and the heading, at first those of the body",
        )
        .own()
        .needed(Need::Here),
        Field::number(
            "rate",
            Quantity::Frequency,
            Sign::Positive,
            "How often it works, at most once in a step; 500 Hz if left out",
        ),
        gain(
            "rate_gain",
            "How much of an error of the turn rates about x and y is gone per second",
        ),
        gain("yaw_gain", "The same for the turn rate about z"),
        gain("attitude_gain", "The same for the attitude"),
        gain("velocity_gain", "The same for the velocity"),
        gain("position_gain", "The same for the position"),
        Field::new(
            "most_rate",
            Value::Numbers(Quantity::Rate, 3, Sign::NotNegative),
            "The fastest turn about each axis that the levels above rates ask for; 5 5 2 rad/s \
             if left out",
        ),
        Field::number(
            "most_tilt",
            Quantity::Angle,
            Sign::Positive,
            "The largest tilt that the levels velocity and position ask for; 0.6 rad if left out",
        ),
        Field::new(
            "most_speed",
            Value::Numbers(Quantity::Velocity, 3, Sign::NotNegative),
            "The highest speed along each axis of the world that the level position asks for; \
             3 3 2 m/s if left out",
        ),
    ],
    children: &[],
};

const fn gain(name: &'static str, about: &'static str) -> Field {
    Field::number(name, Quantity::Ratio, Sign::Positive, about)
}

static PLACE: Entry = Entry {
    name: "place",
    about: "Where on Earth the origin of the world is, for barometers, magnetometers and \
            satellite receivers",
    is_single: true,
    fields: &[
        Field::number("latitude", Quantity::Angle, Sign::Any, "Above zero in the north")
            .needed(Need::Here),
        Field::number("longitude", Quantity::Angle, Sign::Any, "Above zero in the east")
            .needed(Need::Here),
        Field::number(
            "altitude",
            Quantity::Length,
            Sign::Any,
            "The altitude of the origin above sea level; 0 if left out",
        ),
        Field::number(
            "heading",
            Quantity::Angle,
            Sign::Any,
            "Where the x axis of the world points to on a compass that knows true north; 90 deg, \
             which is east, if left out",
        ),
        Field::number(
            "year",
            Quantity::Ratio,
            Sign::Any,
            "The date as a year with a fraction, from 2025 to 2030. With it, magnetometers show \
             the magnetic field of the Earth in tesla, and otherwise 'magnetic' of the MuJoCo \
             option",
        ),
    ],
    children: &[],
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

/// A sensor that MuJoCo does not have, which measures at a site.
const fn sensor_at_site(name: &'static str, about: &'static str) -> Entry {
    const FIELDS: &[Field] = &[
        NAME,
        Field::new(SITE, Value::Reference(Kind::Site), "Where it is").own().needed(Need::Here),
    ];
    Entry { name, about, is_single: false, fields: FIELDS, children: &[] }
}

const fn sensor_of_battery(name: &'static str, about: &'static str) -> Entry {
    const FIELDS: &[Field] =
        &[NAME, Field::new("battery", Value::Battery, "The battery").own().needed(Need::Here)];
    Entry { name, about, is_single: false, fields: FIELDS, children: &[] }
}

pub(super) const SITE: &str = "site";

static BAROMETER: Entry = sensor_at_site(
    "barometer",
    "A sensor for the pressure of the still air, in Pa. It follows <atmosphere>, or the standard \
     one without it",
);
static AIRSPEED: Entry = sensor_at_site(
    "airspeed",
    "A sensor for the speed of the air against the x axis of its site, in m/s",
);
static GPS_POSITION: Entry = sensor_at_site(
    "gps_position",
    "A satellite receiver that gives its position in the world, in m",
);
static GPS_VELOCITY: Entry = sensor_at_site(
    "gps_velocity",
    "A satellite receiver that gives its velocity along the axes of the world, in m/s",
);
static OPTICAL_FLOW: Entry = sensor_at_site(
    "optical_flow",
    "A sensor for how fast the surface in front of it moves past, in rad/s along x and y of its \
     site. It looks along the z axis",
);
static BATTERY_VOLTAGE: Entry =
    sensor_of_battery("battery_voltage", "A sensor for the voltage of a battery, in V");
static BATTERY_CURRENT: Entry =
    sensor_of_battery("battery_current", "A sensor for the current out of a battery, in A");
static BATTERY_CHARGE: Entry = sensor_of_battery(
    "battery_charge",
    "A sensor for the charge that was taken from a battery, in C",
);
static ROTOR_SPEED: Entry = Entry {
    name: "rotor_speed",
    about: "A sensor for how fast a rotor turns, in rad/s",
    is_single: false,
    fields: &[NAME, Field::new("rotor", Value::Rotor, "The rotor").own().needed(Need::Here)],
    children: &[],
};

/// One number, or one for each of x, y and z.
const AXES: &[usize] = &[1, 3];

static SENSOR_ERRORS: Entry = Entry {
    name: "sensor_errors",
    about: "How the readings of a sensor differ from the truth, and when they arrive. Numbers \
            have the unit of the readings. Three of them are for x, y and z, and one is for all",
    is_single: false,
    fields: &[
        CLASS,
        Field::new(
            "sensor",
            Value::Reference(Kind::Sensor),
            "The sensor, one of MuJoCo or of this block",
        )
        .own()
        .needed(Need::Here),
        Field::new(
            PART,
            Value::Word(&parts::NAMES),
            "An inertial sensor whose typical values from its data sheet are used. Attributes \
             beside it replace single values",
        ),
        Field::new("scale", Value::Vector(Quantity::Ratio, Sign::Any), "A factor; 1 if left out"),
        Field::new(
            "misalignment",
            Value::Vector(Quantity::Angle, Sign::Any),
            "How the sensor is turned against its place: a rotation vector",
        ),
        measured("bias", Per::One, AXES, Sign::Any, "What is always added"),
        measured(
            "bias_deviation",
            Per::One,
            AXES,
            Sign::NotNegative,
            "The standard deviation of what is added besides, chosen anew at every start",
        ),
        measured(
            NOISE,
            Per::One,
            AXES,
            Sign::NotNegative,
            "The standard deviation of white noise, whatever the rate",
        ),
        measured(
            NOISE_DENSITY,
            Per::RootHertz,
            AXES,
            Sign::NotNegative,
            "White noise, instead of 'noise', by its Allan deviation at 1 s. At a rate R its \
             standard deviation is this times the root of R. The density of a data sheet has to \
             be divided by the root of 2",
        ),
        measured(
            "instability",
            Per::One,
            AXES,
            Sign::NotNegative,
            "The bias instability. The lowest point of the Allan deviation is 0.664 times this",
        ),
        measured(
            "drift",
            Per::RootSecond,
            AXES,
            Sign::NotNegative,
            "The random walk of the bias. After t seconds its standard deviation is this times \
             the root of t",
        ),
        measured("range", Per::One, &[2], Sign::Any, "The smallest and the largest reading"),
        measured("resolution", Per::One, &[1], Sign::NotNegative, "The step between two readings"),
        Field::number(
            "rate",
            Quantity::Frequency,
            Sign::Positive,
            "How often it measures; in every step if left out",
        ),
        Field::number(
            "delay",
            Quantity::Time,
            Sign::NotNegative,
            "How long after the measurement a reading arrives",
        ),
    ],
    children: &[],
};

const fn measured(
    name: &'static str,
    per: Per,
    counts: &'static [usize],
    sign: Sign,
    about: &'static str,
) -> Field {
    Field::new(name, Value::Measured(per, counts, sign), about)
}

pub(super) const PART: &str = "part";
pub(super) const NOISE: &str = "noise";
pub(super) const NOISE_DENSITY: &str = "noise_density";

/// Elements that `docs/model-format.md` promises, with the change that brings
/// each. Until then they are mistakes, because the model would not fly as written.
pub(super) const LATER: &[(&str, &str)] = &[
    ("wing", "add-vtol-aerodynamics"),
    ("surface", "add-vtol-aerodynamics"),
    ("airfoil", "add-vtol-aerodynamics"),
    ("interaction", "add-vtol-aerodynamics"),
    ("engine", "add-engine-library"),
    ("tank", "add-engine-library"),
    ("gas_cell", "add-lighter-than-air"),
    ("task", "add-rl-environments"),
];
