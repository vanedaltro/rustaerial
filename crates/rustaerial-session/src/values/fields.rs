//! The parameters of a model: every field of its description, with a name.
//!
//! Each function here takes a description apart without `..`. So a new field of the
//! engine stops this file from compiling until it has a name too.

use std::collections::HashMap;

use rustaerial::math::{MINIMUM, Quat, Vec3};
use rustaerial::model::air::AirPart;
use rustaerial::model::{
    ActuatorSpec, BatterySpec, BodyHandle, BodySpec, CoefficientSpec, Cone, ConstraintOptions,
    ContactMode, ContactOverride, ContactParameters, DragSpec, Dynamics, EllipsoidSpec,
    FluidCoefficients, FrictionLoss, FrictionMix, Integrator, Interpolation, JointKind, JointSpec,
    Limit, MassProperties, ModelBuilder, Motor, MountSpec, Options, PairSpec, Range, RotorCommand,
    RotorDrive, RotorSpec, ShapeSpec, Softness, SoftnessMix, Solid, Spin, TargetSpec, Visibility,
};

use super::When::{self, Always, AtStart, Never};
use super::sensors::{self, ErrorUnits};
use super::ties;
use super::units::{ForceUnits, UNKNOWN};
use crate::data::Data;

/// The names of the components of a value.
pub(crate) type Labels = &'static [&'static str];

pub(crate) const XYZ: Labels = &["x", "y", "z"];
pub(crate) const WXYZ: Labels = &["w", "x", "y", "z"];
const RANGE: Labels = &["lower", "upper"];
const GEAR: Labels = &["x", "y", "z", "turn_x", "turn_y", "turn_z"];
const REFERENCE: Labels = &["time", "ratio"];
/// A time and a ratio, or stiffness and damping for each unit of mass.
const REFERENCE_UNIT: &str = "s and 1 or 1/s2 and 1/s";
const IMPEDANCE: Labels = &["start", "end", "width", "middle", "power"];
const FRICTION: Labels = &["slide", "spin", "roll"];
const PAIR_FRICTION: Labels = &["slide_1", "slide_2", "spin", "roll_1", "roll_2"];
const AFFINE: Labels = &["constant", "per_length", "per_velocity"];

/// The part of a description that has parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Owner {
    Options,
    Body(BodyHandle),
    Joint(BodyHandle, usize),
    Ellipsoid(BodyHandle, usize),
    Actuator(usize),
    Rotor(usize),
    Battery(usize),
    Drag(usize),
    Controller(usize),
    Shape(usize),
    Pair(usize),
    Sensor(usize),
    Tendon(usize),
    Equality(usize),
    Air(AirPart),
}

/// The paths of the elements that others refer to, without a `/` at the end.
#[derive(Debug, Default)]
pub(crate) struct ElementPaths {
    pub bodies: HashMap<BodyHandle, String>,
    /// By body, and the number among its joints.
    pub joints: HashMap<(BodyHandle, usize), String>,
    pub actuators: Vec<String>,
    pub rotors: Vec<String>,
    pub batteries: Vec<String>,
    pub shapes: Vec<String>,
    pub sensors: Vec<String>,
    pub tendons: Vec<String>,
}

/// One parameter.
pub(crate) struct Field<'a> {
    pub name: &'static str,
    pub unit: &'static str,
    pub description: &'static str,
    pub when: When,
    pub place: Place<'a>,
}

/// Where a parameter is kept.
pub(crate) enum Place<'a> {
    Number(&'a mut f64),
    Vector(&'a mut Vec3<f64>),
    Attitude(&'a mut Quat<f64>),
    List(&'a mut [f64], Labels),
    Range(&'a mut Option<Range<f64>>),
    /// A range that cannot be taken away.
    Bounds(&'a mut Range<f64>),
    Count(&'a mut usize),
    Most(&'a mut Option<usize>),
    Contact(&'a mut ContactMode),
    Cone(&'a mut Cone),
    FrictionMix(&'a mut FrictionMix),
    SoftnessMix(&'a mut SoftnessMix),
    Limit(&'a mut Option<f64>),
    Flag(&'a mut bool),
    Integrator(&'a mut Integrator),
    Spin(&'a mut Spin),
    Command(&'a mut RotorCommand),
    Interpolation(&'a mut Interpolation),
    Curve(&'a mut CoefficientSpec),
    /// What makes the structure of the model.
    Fixed(String),
}

/// Its length must stay one, so a single number makes no sense.
pub(crate) const ATTITUDE_COMPONENT: &str =
    "the four numbers of an attitude can only be changed together";

const INTEGRATORS: &[(&str, Integrator)] = &[
    ("euler", Integrator::Euler),
    ("rk4", Integrator::RungeKutta4),
    ("implicitfast", Integrator::ImplicitFast),
];
const CONTACT: &[(&str, ContactMode)] =
    &[("off", ContactMode::Off), ("detect", ContactMode::Detect), ("solve", ContactMode::Solve)];
const CONES: &[(&str, Cone)] = &[("pyramidal", Cone::Pyramidal), ("elliptic", Cone::Elliptic)];
const FRICTION_MIXES: &[(&str, FrictionMix)] =
    &[("max", FrictionMix::Max), ("geometric", FrictionMix::Geometric), ("min", FrictionMix::Min)];
const SOFTNESS_MIXES: &[(&str, SoftnessMix)] =
    &[("average", SoftnessMix::Average), ("series", SoftnessMix::Series)];
const SPINS: &[(&str, Spin)] = &[("cw", Spin::Clockwise), ("ccw", Spin::Counterclockwise)];
const COMMANDS: &[(&str, RotorCommand)] = &[
    ("thrust", RotorCommand::Thrust),
    ("speed", RotorCommand::Speed),
    ("throttle", RotorCommand::Throttle),
];
const INTERPOLATIONS: &[(&str, Interpolation)] = &[
    ("hold", Interpolation::Hold),
    ("linear", Interpolation::Linear),
    ("cubic", Interpolation::Cubic),
];

impl Place<'_> {
    pub fn labels(&self) -> Labels {
        match self {
            Self::Vector(_) => XYZ,
            Self::Attitude(_) => WXYZ,
            Self::List(_, labels) => labels,
            Self::Range(_) | Self::Bounds(_) => RANGE,
            _ => &[],
        }
    }

    pub fn read(&self) -> Data {
        match self {
            Self::Number(value) => Data::Number(**value),
            Self::Vector(value) => Data::from_numbers(&value.to_array()),
            Self::Attitude(value) => Data::from_numbers(&value.to_array()),
            Self::List(values, _) => Data::from_numbers(values),
            Self::Range(None) | Self::Limit(None) | Self::Most(None) => Data::Nothing,
            Self::Bounds(range) => Data::from_numbers(&[range.lower, range.upper]),
            Self::Count(count) => Data::Integer(**count as u64),
            Self::Most(Some(count)) => Data::Integer(*count as u64),
            Self::Contact(value) => word(CONTACT, value),
            Self::Cone(value) => word(CONES, value),
            Self::FrictionMix(value) => word(FRICTION_MIXES, value),
            Self::SoftnessMix(value) => word(SOFTNESS_MIXES, value),
            Self::Range(Some(range)) => Data::from_numbers(&[range.lower, range.upper]),
            Self::Limit(Some(limit)) => Data::Number(*limit),
            Self::Flag(value) => Data::Flag(**value),
            Self::Integrator(value) => word(INTEGRATORS, value),
            Self::Spin(value) => word(SPINS, value),
            Self::Command(value) => word(COMMANDS, value),
            Self::Interpolation(value) => word(INTERPOLATIONS, value),
            Self::Curve(CoefficientSpec::Constant(value)) => Data::Number(*value),
            Self::Curve(CoefficientSpec::Table(points)) => Data::Table(points.clone()),
            Self::Fixed(text) => Data::Text(text.clone()),
        }
    }

    /// Changes it, or only one of its components. Whether the model still makes sense
    /// is for its builder to say.
    pub fn write(&mut self, component: Option<usize>, data: &Data) -> Result<(), String> {
        if let Some(component) = component {
            if matches!(self, Self::Attitude(_)) {
                return Err(ATTITUDE_COMPONENT.into());
            }
            let mut numbers = self.read().numbers().ok_or("it is not set; give all its numbers")?;
            let number = numbers.get_mut(component).ok_or("there is no such component")?;
            *number = data.exactly(1)?[0];
            return self.write(None, &Data::Vector(numbers));
        }
        match self {
            Self::Number(value) => **value = data.exactly(1)?[0],
            Self::Vector(value) => **value = vector(&data.exactly(3)?),
            Self::Attitude(value) => **value = attitude(&data.exactly(4)?)?,
            Self::List(values, _) => values.copy_from_slice(&data.exactly(values.len())?),
            Self::Range(value) => {
                **value = match data {
                    Data::Nothing => None,
                    _ => data.exactly(2).map(|n| Some(Range { lower: n[0], upper: n[1] }))?,
                }
            }
            Self::Bounds(value) => {
                let numbers = data.exactly(2)?;
                **value = Range { lower: numbers[0], upper: numbers[1] };
            }
            Self::Count(value) => **value = count(data)?,
            Self::Most(value) => {
                **value = match data {
                    Data::Nothing => None,
                    _ => Some(count(data)?),
                }
            }
            Self::Contact(value) => **value = choose(CONTACT, data)?,
            Self::Cone(value) => **value = choose(CONES, data)?,
            Self::FrictionMix(value) => **value = choose(FRICTION_MIXES, data)?,
            Self::SoftnessMix(value) => **value = choose(SOFTNESS_MIXES, data)?,
            Self::Limit(value) => {
                **value = match data {
                    Data::Nothing => None,
                    _ => Some(data.exactly(1)?[0]),
                }
            }
            Self::Flag(value) => match data {
                Data::Flag(flag) => **value = *flag,
                _ => return Err("it is either true or false".into()),
            },
            Self::Integrator(value) => **value = choose(INTEGRATORS, data)?,
            Self::Spin(value) => **value = choose(SPINS, data)?,
            Self::Command(value) => **value = choose(COMMANDS, data)?,
            Self::Interpolation(value) => **value = choose(INTERPOLATIONS, data)?,
            Self::Curve(value) => {
                **value = match data {
                    Data::Table(points) => CoefficientSpec::Table(points.clone()),
                    _ => CoefficientSpec::Constant(data.exactly(1)?[0]),
                }
            }
            Self::Fixed(_) => return Err("only another model file can change it".into()),
        }
        Ok(())
    }
}

fn count(data: &Data) -> Result<usize, String> {
    let count = match data {
        Data::Integer(count) => usize::try_from(*count).ok(),
        _ => None,
    };
    count.ok_or_else(|| "a whole number from 0 is needed".into())
}

pub(super) fn word<T: PartialEq>(words: &[(&str, T)], value: &T) -> Data {
    let found = words.iter().find(|(_, other)| other == value);
    Data::Text(found.map_or_else(String::new, |(word, _)| (*word).to_owned()))
}

pub(super) fn choose<T: Copy>(words: &[(&str, T)], data: &Data) -> Result<T, String> {
    let found = words
        .iter()
        .find(|(word, _)| matches!(data, Data::Text(text) if text.eq_ignore_ascii_case(word)));
    found.map(|(_, value)| *value).ok_or_else(|| {
        let words: Vec<_> = words.iter().map(|(word, _)| *word).collect();
        format!("it is one of {}", words.join(", "))
    })
}

fn vector(numbers: &[f64]) -> Vec3<f64> {
    Vec3::new(numbers[0], numbers[1], numbers[2])
}

/// Files can give any length, and so can users.
pub(crate) fn attitude(numbers: &[f64]) -> Result<Quat<f64>, String> {
    let attitude = Quat::new(numbers[0], numbers[1], numbers[2], numbers[3]);
    let norm = attitude.norm();
    if (norm - 1.0).abs() <= 4.0 * f64::EPSILON {
        // Writing back what was read must not change any bit.
        Ok(attitude)
    } else if norm.is_finite() && norm > MINIMUM {
        Ok(attitude.normalized())
    } else {
        Err("an attitude must not be zero or very large".into())
    }
}

pub(super) fn field<'a>(
    name: &'static str,
    unit: &'static str,
    when: When,
    place: Place<'a>,
    description: &'static str,
) -> Field<'a> {
    Field { name, unit, description, when, place }
}

/// The parameters of one part, always in the same order. Empty if there is no such
/// part.
pub(crate) fn fields<'a>(
    builder: &'a mut ModelBuilder,
    owner: Owner,
    paths: &ElementPaths,
) -> Vec<Field<'a>> {
    match owner {
        Owner::Options => options(&mut builder.options),
        Owner::Air(part) => super::air::fields(&mut builder.air, part),
        Owner::Body(handle) => builder.body_mut(handle).map_or_default(body),
        Owner::Joint(handle, number) => {
            let body = builder.body_mut(handle);
            body.and_then(|body| body.joints.get_mut(number)).map_or_default(joint)
        }
        Owner::Ellipsoid(handle, number) => {
            let body = builder.body_mut(handle);
            let shape = body.and_then(|body| body.ellipsoids.get_mut(number));
            shape.map_or_default(ellipsoid)
        }
        Owner::Actuator(number) => {
            let units = ForceUnits::of_actuator(builder, number);
            let actuator = builder.actuators_mut().get_mut(number);
            actuator.map_or_default(|spec| self::actuator(spec, &units, paths))
        }
        Owner::Rotor(number) => {
            let rotor = builder.rotors_mut().get_mut(number);
            rotor.map_or_default(|spec| self::rotor(spec, paths))
        }
        Owner::Battery(number) => builder.batteries_mut().get_mut(number).map_or_default(battery),
        Owner::Controller(number) => {
            builder.controllers_mut().get_mut(number).map_or_default(super::controllers::fields)
        }
        Owner::Drag(number) => {
            let drag = builder.drags_mut().get_mut(number);
            drag.map_or_default(|spec| self::drag(spec, paths))
        }
        Owner::Shape(number) => {
            builder.shapes_mut().get_mut(number).map_or_default(|spec| shape(spec, paths))
        }
        Owner::Pair(number) => {
            builder.pairs_mut().get_mut(number).map_or_default(|spec| pair(spec, paths))
        }
        Owner::Tendon(number) => {
            builder.tendons_mut().get_mut(number).map_or_default(|spec| ties::tendon(spec, paths))
        }
        Owner::Equality(number) => {
            let equality = builder.equalities_mut().get_mut(number);
            equality.map_or_default(|spec| ties::equality(spec, paths))
        }
        Owner::Sensor(number) => {
            let units = builder.sensors().get(number).map(|spec| ErrorUnits::new(builder, spec));
            units
                .zip(builder.sensors_mut().get_mut(number))
                .map_or_default(|(units, spec)| sensors::sensor(spec, &units, paths))
        }
    }
}

/// Their names are complete paths, because they belong to no element.
fn options(options: &mut Options<f64>) -> Vec<Field<'_>> {
    let Options {
        timestep,
        gravity,
        integrator,
        wind,
        density,
        viscosity,
        air_density,
        magnetic_field,
        place,
        implicit_damping,
        actuation,
        constraints,
    } = options;
    let mut fields = vec![
        field(
            "simulation/timestep",
            "s",
            AtStart,
            Place::Number(timestep),
            "Length of a simulation step",
        ),
        field(
            "simulation/gravity",
            "m/s2",
            Always,
            Place::Vector(gravity),
            "Acceleration of gravity, in world axes",
        ),
        field(
            "simulation/integrator",
            "",
            AtStart,
            Place::Integrator(integrator),
            "How a step is made: euler, rk4 or implicitfast",
        ),
        field(
            "simulation/implicit_damping",
            "",
            AtStart,
            Place::Flag(implicit_damping),
            "Whether the Euler integrator treats the damping of joints as implicit",
        ),
        field(
            "simulation/actuation",
            "",
            Always,
            Place::Flag(actuation),
            "Whether actuators do anything",
        ),
        field("air/wind", "m/s", Always, Place::Vector(wind), "Velocity of the air, in world axes"),
        field(
            "air/density",
            "kg/m3",
            Always,
            Place::Number(air_density),
            "Density of the air for rotors and drag areas",
        ),
        field(
            "air/fluid_density",
            "kg/m3",
            Always,
            Place::Number(density),
            "Density for MuJoCo's simple fluid forces; 0 turns them off",
        ),
        field(
            "air/fluid_viscosity",
            "Pa*s",
            Always,
            Place::Number(viscosity),
            "Viscosity for MuJoCo's simple fluid forces; 0 turns it off",
        ),
        field(
            "earth/magnetic_field",
            UNKNOWN,
            Always,
            Place::Vector(magnetic_field),
            "Magnetic field in world axes, in the unit of the model file; a place with a year \
             has that of the Earth instead",
        ),
    ];
    fields.extend(place.as_mut().map_or_default(self::place));
    fields.extend(constraint_options(constraints));
    fields
}

fn place(place: &mut rustaerial::model::Place) -> Vec<Field<'_>> {
    let rustaerial::model::Place { latitude, longitude, altitude, heading, year } = place;
    let field = |name, unit, place, description| field(name, unit, Always, place, description);
    vec![
        field(
            "earth/latitude",
            "rad",
            Place::Number(latitude),
            "Latitude of the origin of the world, above zero in the north",
        ),
        field(
            "earth/longitude",
            "rad",
            Place::Number(longitude),
            "Longitude of the origin of the world, above zero in the east",
        ),
        field(
            "earth/altitude",
            "m",
            Place::Number(altitude),
            "Altitude of the origin of the world above the sea",
        ),
        field(
            "earth/heading",
            "rad",
            Place::Number(heading),
            "Where the x axis of the world points to, from north to the east",
        ),
        field(
            "earth/year",
            "year",
            Place::Limit(year),
            "Date for the magnetic field of the Earth, as a year with a fraction",
        ),
    ]
}

/// Whether there are constraints decides what a state holds, so none of this can change
/// after the start.
#[allow(clippy::too_many_lines, reason = "it is only a list")]
fn constraint_options(options: &mut ConstraintOptions<f64>) -> Vec<Field<'_>> {
    let ConstraintOptions {
        contact,
        limits,
        friction_loss,
        equalities,
        skip_parents,
        several_contacts,
        contact_capacity,
        cone,
        friction_ratio,
        friction_mix,
        softness_mix,
        replace,
        safe_reference,
        warm_start,
        iterations,
        tolerance,
        line_iterations,
        line_tolerance,
        convex_iterations,
        convex_tolerance,
    } = options;
    let field = |name, unit, place, description| field(name, unit, AtStart, place, description);
    let mut fields = vec![
        field(
            "contact/mode",
            "",
            Place::Contact(contact),
            "What contacts do: off, detect without a force, or solve",
        ),
        field(
            "contact/skip_parents",
            "",
            Place::Flag(skip_parents),
            "Whether a body goes through its parent, unless that is fixed to the world",
        ),
        field(
            "contact/several_points",
            "",
            Place::Flag(several_contacts),
            "Whether pairs with flat faces get several contacts",
        ),
        field(
            "contact/most",
            "1",
            Place::Most(contact_capacity),
            "The most contacts of a copy at one moment; none takes what fits the model",
        ),
        field(
            "contact/cone",
            "",
            Place::Cone(cone),
            "Shape of the limit of friction: pyramidal or elliptic",
        ),
        field(
            "contact/friction_ratio",
            "1",
            Place::Number(friction_ratio),
            "How much harder friction is than the normal direction",
        ),
        field(
            "contact/friction_mix",
            "",
            Place::FrictionMix(friction_mix),
            "How the friction of two shapes makes one: max, geometric or min",
        ),
        field(
            "contact/softness_mix",
            "",
            Place::SoftnessMix(softness_mix),
            "How the softness of two shapes makes one: average or series",
        ),
        field("solver/limits", "", Place::Flag(limits), "Whether joints have limits"),
        field(
            "solver/friction_loss",
            "",
            Place::Flag(friction_loss),
            "Whether joints have friction loss",
        ),
        field("solver/equalities", "", Place::Flag(equalities), "Whether equalities hold anything"),
        field(
            "solver/safe_reference",
            "",
            Place::Flag(safe_reference),
            "Whether the time constant of a constraint is at least two steps",
        ),
        field(
            "solver/warm_start",
            "",
            Place::Flag(warm_start),
            "Whether the solver starts from the result of the step before",
        ),
        field(
            "solver/iterations",
            "1",
            Place::Count(iterations),
            "The most iterations, up to 10,000",
        ),
        field(
            "solver/tolerance",
            "1",
            Place::Number(tolerance),
            "Error of the accelerations at which the solver stops, squared and relative to the \
             inertia",
        ),
        field(
            "solver/line_iterations",
            "1",
            Place::Count(line_iterations),
            "The most iterations of the search along a line",
        ),
        field(
            "solver/line_tolerance",
            "1",
            Place::Number(line_tolerance),
            "Slope at which that search stops, relative to that at its start",
        ),
        field(
            "contact/convex_iterations",
            "1",
            Place::Count(convex_iterations),
            "The most iterations of the search for contact between convex shapes, up to 200",
        ),
        field(
            "contact/convex_tolerance",
            "m",
            Place::Number(convex_tolerance),
            "Distance at which that search stops",
        ),
    ];
    if let Some(ContactOverride { margin, softness, friction }) = replace {
        let Softness { reference, impedance } = softness;
        fields.extend([
            field(
                "contact/all/margin",
                "m",
                Place::Number(margin),
                "Distance from which on every contact pushes",
            ),
            field(
                "contact/all/reference",
                REFERENCE_UNIT,
                Place::List(reference, REFERENCE),
                "How the error of every contact goes away, as in solref",
            ),
            field(
                "contact/all/impedance",
                "1 or m",
                Place::List(impedance, IMPEDANCE),
                "How hard every contact is, as in solimp",
            ),
            field(
                "contact/all/friction",
                "1 or m",
                Place::List(friction, PAIR_FRICTION),
                "Friction of every contact",
            ),
        ]);
    }
    fields
}

/// What a contact or a limit has in the end. `names` are those of the two parts.
pub(super) fn softness<'a>(
    softness: &'a mut Softness<f64>,
    names: [&'static str; 2],
) -> [Field<'a>; 2] {
    let Softness { reference, impedance } = softness;
    [
        field(
            names[0],
            REFERENCE_UNIT,
            AtStart,
            Place::List(reference, REFERENCE),
            "How the error goes away: time constant and damping ratio, or minus stiffness and \
             damping",
        ),
        field(
            names[1],
            "1 or m",
            AtStart,
            Place::List(impedance, IMPEDANCE),
            "How hard it is, as in solimp",
        ),
    ]
}

fn shape<'a>(spec: &'a mut ShapeSpec, paths: &ElementPaths) -> Vec<Field<'a>> {
    let ShapeSpec {
        name: _,
        body,
        position,
        attitude,
        solid,
        collision_type,
        collision_affinity,
        dimensions,
        priority,
        friction,
        softness,
        margin,
        gap,
        visibility,
    } = spec;
    let word = match solid {
        Solid::Plane => "plane",
        Solid::HeightField(_) => "height_field",
        Solid::Sphere { .. } => "sphere",
        Solid::Capsule { .. } => "capsule",
        Solid::Ellipsoid { .. } => "ellipsoid",
        Solid::Cylinder { .. } => "cylinder",
        Solid::Box { .. } => "box",
        Solid::Mesh(_) => "mesh",
    };
    let fixed =
        |name, text: String, description| field(name, "", Never, Place::Fixed(text), description);
    let length =
        |name, value, description| field(name, "m", AtStart, Place::Number(value), description);
    let mut fields = vec![
        fixed("kind", word.into(), "What it is"),
        fixed("body", paths.bodies.get(body).cloned().unwrap_or_default(), "Its body"),
        fixed("type", collision_type.to_string(), "The bits of contype"),
        fixed("affinity", collision_affinity.to_string(), "The bits of conaffinity"),
        fixed("dimensions", dimensions.count().to_string(), "In how many directions it pushes"),
        fixed("priority", priority.to_string(), "The higher one decides about a contact"),
        fixed("visibility", seen(visibility), "What the rays of sensors hit of it"),
        field("position", "m", AtStart, Place::Vector(position), "Its position in its body"),
        field("attitude", "1", AtStart, Place::Attitude(attitude), "Its attitude in its body"),
        field(
            "friction",
            "1 or m",
            AtStart,
            Place::List(friction, FRICTION),
            "Friction against sliding, spinning and rolling; the last two are lengths",
        ),
        length("margin", margin, "Its part of the distance from which on contacts push"),
        length("gap", gap, "How much farther away contacts are found"),
    ];
    fields.extend(self::softness(softness, ["reference", "impedance"]));
    fields.extend(sizes(solid, ["radius", "half_length", "half_lengths"]));
    fields
}

fn seen(visibility: &Visibility<f64>) -> String {
    match visibility {
        Visibility::Full => "all".into(),
        Visibility::Hidden => "nothing".into(),
        Visibility::Within([x, y]) => format!("up to {x} m along x and {y} m along y, 0 is all"),
    }
}

/// The lengths of a solid. `names` are those of a radius, half a length, and all half
/// lengths.
pub(super) fn sizes<'a>(solid: &'a mut Solid, names: [&'static str; 3]) -> Vec<Field<'a>> {
    let length =
        |name, value, description| field(name, "m", AtStart, Place::Number(value), description);
    match solid {
        Solid::Plane | Solid::HeightField(_) | Solid::Mesh(_) => Vec::new(),
        Solid::Sphere { radius } => vec![length(names[0], radius, "Its radius")],
        Solid::Capsule { radius, half_length } | Solid::Cylinder { radius, half_length } => vec![
            length(names[0], radius, "Its radius"),
            length(names[1], half_length, "Half the length of its cylinder"),
        ],
        Solid::Ellipsoid { semi_axes: size } | Solid::Box { half_lengths: size } => {
            let place = Place::Vector(size);
            vec![field(names[2], "m", AtStart, place, "Half its lengths")]
        }
    }
}

fn pair<'a>(spec: &'a mut PairSpec, paths: &ElementPaths) -> Vec<Field<'a>> {
    let PairSpec { name: _, shapes, parameters } = spec;
    let ContactParameters { dimensions, friction, softness, friction_reference, margin, gap } =
        parameters;
    let fixed =
        |name, text: String, description| field(name, "", Never, Place::Fixed(text), description);
    let mut fields = vec![
        fixed("first", found(paths.shapes.get(shapes[0])), "The first of its shapes"),
        fixed("second", found(paths.shapes.get(shapes[1])), "The second of its shapes"),
        fixed("dimensions", dimensions.count().to_string(), "In how many directions it pushes"),
        field(
            "friction",
            "1 or m",
            AtStart,
            Place::List(friction, PAIR_FRICTION),
            "Friction against sliding, spinning and rolling; the last three are lengths",
        ),
        field(
            "friction_reference",
            REFERENCE_UNIT,
            AtStart,
            Place::List(friction_reference, REFERENCE),
            "The same as reference for the directions of friction; zeros take that",
        ),
        field(
            "margin",
            "m",
            AtStart,
            Place::Number(margin),
            "Distance from which on its contacts push",
        ),
        field(
            "gap",
            "m",
            AtStart,
            Place::Number(gap),
            "How much farther away its contacts are found",
        ),
    ];
    fields.extend(self::softness(softness, ["reference", "impedance"]));
    fields
}

/// The first of them, up to [`MASS_FIELDS`], are also in the state of each copy.
fn body(spec: &mut BodySpec) -> Vec<Field<'_>> {
    // Joints and ellipsoids have parameters of their own.
    let BodySpec { name: _, position, attitude, mass, joints: _, ellipsoids: _ } = spec;
    let MassProperties { mass, center, principal, attitude: inertia_attitude } = mass;
    vec![
        field(
            "mass",
            "kg",
            Always,
            Place::Number(mass),
            "Mass of the body alone; changing it does not change the inertia",
        ),
        field("center_of_mass", "m", Always, Place::Vector(center), "Centre of mass, in body axes"),
        field(
            "inertia",
            "kg*m2",
            Always,
            Place::Vector(principal),
            "Moments of inertia about the principal axes through the centre of mass",
        ),
        field(
            "inertia_attitude",
            "1",
            Always,
            Place::Attitude(inertia_attitude),
            "Attitude of the principal axes of inertia in the body, as a quaternion",
        ),
        field(
            "offset",
            "m",
            AtStart,
            Place::Vector(position),
            "Place in the parent body while all joints are at their reference",
        ),
        field(
            "offset_attitude",
            "1",
            AtStart,
            Place::Attitude(attitude),
            "Attitude in the parent body while all joints are at their reference, as a \
             quaternion",
        ),
    ]
}

/// How many of the parameters of a body are in the state too.
pub(crate) const MASS_FIELDS: usize = 4;

fn joint(spec: &mut JointSpec) -> Vec<Field<'_>> {
    let JointSpec {
        name: _,
        kind,
        axis,
        anchor,
        damping,
        stiffness,
        spring_reference,
        reference,
        armature,
        actuator_force_range,
        limit,
        friction_loss,
    } = spec;
    let kind = *kind;
    let (position, force, damping_unit, stiffness_unit, armature_unit) = match kind {
        JointKind::Slide => ("m", "N", "N*s/m", "N/m", "kg"),
        JointKind::Hinge | JointKind::Ball => ("rad", "N*m", "N*m*s/rad", "N*m/rad", "kg*m2"),
        // The first three velocities are along axes, the others about them.
        JointKind::Free => ("", "", "N*s/m or N*m*s/rad", "N/m or N*m/rad", "kg or kg*m2"),
    };
    let word = match kind {
        JointKind::Free => "free",
        JointKind::Ball => "ball",
        JointKind::Hinge => "hinge",
        JointKind::Slide => "slide",
    };
    let mut fields = vec![
        field("kind", "", Never, Place::Fixed(word.into()), "What it allows"),
        field(
            "damping",
            damping_unit,
            Always,
            Place::Number(damping),
            "Force against each velocity, without that of actuators",
        ),
        field(
            "stiffness",
            stiffness_unit,
            Always,
            Place::Number(stiffness),
            "Force of its spring for each displacement",
        ),
        field(
            "armature",
            armature_unit,
            Always,
            Place::Number(armature),
            "Inertia added to each velocity, without that of actuators",
        ),
    ];
    // The engine does not use the others for a free joint.
    if kind != JointKind::Free {
        fields.push(field(
            "anchor",
            "m",
            AtStart,
            Place::Vector(anchor),
            "Point about which it turns, in body axes",
        ));
    }
    if matches!(kind, JointKind::Hinge | JointKind::Slide) {
        fields.extend([
            field(
                "axis",
                "1",
                AtStart,
                Place::Vector(axis),
                "Its direction in body axes, of any length",
            ),
            field(
                "spring_reference",
                position,
                Always,
                Place::Number(spring_reference),
                "Position at which its spring rests",
            ),
            field(
                "reference",
                position,
                AtStart,
                Place::Number(reference),
                "Its position while the body is as described",
            ),
            field(
                "actuator_force_range",
                force,
                Always,
                Place::Range(actuator_force_range),
                "Limits of the sum of all actuator forces on it",
            ),
        ]);
    }
    fields.extend(joint_constraints(friction_loss, limit, kind, position, force));
    fields
}

/// Friction loss and limits of a joint. `position` and `force` are the units of both.
fn joint_constraints<'a>(
    friction_loss: &'a mut FrictionLoss<f64>,
    limit: &'a mut Option<Limit<f64>>,
    kind: JointKind,
    position: &'static str,
    force: &'static str,
) -> Vec<Field<'a>> {
    let FrictionLoss { force: loss, softness: loss_softness } = friction_loss;
    let unit = if kind == JointKind::Free { "N or N*m" } else { force };
    let mut fields = vec![field(
        "friction_loss",
        unit,
        AtStart,
        Place::Number(loss),
        "Largest force with which dry friction holds each velocity",
    )];
    let names = ["friction_loss_reference", "friction_loss_impedance"];
    fields.extend(softness(loss_softness, names));
    if let Some(Limit { range, margin, softness }) = limit {
        fields.push(field(
            "limits",
            position,
            AtStart,
            Place::Bounds(range),
            "How far it can move; for a ball joint the larger angle counts",
        ));
        fields.push(field(
            "limit_margin",
            position,
            AtStart,
            Place::Number(margin),
            "How far before its limits the force begins",
        ));
        fields.extend(self::softness(softness, ["limit_reference", "limit_impedance"]));
    }
    fields
}

fn ellipsoid(spec: &mut EllipsoidSpec) -> Vec<Field<'_>> {
    let EllipsoidSpec { position, attitude, semi_axes, coefficients } = spec;
    let FluidCoefficients { blunt_drag, slender_drag, angular_drag, kutta_lift, magnus_lift } =
        coefficients;
    let coefficient =
        |name, value, description| field(name, "1", Always, Place::Number(value), description);
    vec![
        field(
            "position",
            "m",
            AtStart,
            Place::Vector(position),
            "Centre of a shape for MuJoCo's ellipsoid fluid model, in its body",
        ),
        field(
            "attitude",
            "1",
            AtStart,
            Place::Attitude(attitude),
            "Attitude of the shape in its body, as a quaternion",
        ),
        field(
            "semi_axes",
            "m",
            AtStart,
            Place::Vector(semi_axes),
            "Half the length of the shape along each of its axes",
        ),
        coefficient("blunt_drag", blunt_drag, "Drag coefficient of a blunt body"),
        coefficient("slender_drag", slender_drag, "Drag coefficient of a slender body"),
        coefficient("angular_drag", angular_drag, "Drag coefficient against turning"),
        coefficient("kutta_lift", kutta_lift, "Lift coefficient at an angle to the flow"),
        coefficient("magnus_lift", magnus_lift, "Lift coefficient of a turning body"),
    ]
}

/// The builder made sure that there is such an element.
pub(super) fn found(path: Option<&String>) -> String {
    path.cloned().unwrap_or_default()
}

/// The two parameters of a place in a body, and which body it is.
pub(super) fn mount<'a>(
    spec: &'a mut MountSpec,
    paths: &ElementPaths,
    names: [&'static str; 3],
) -> [Field<'a>; 3] {
    let MountSpec { body, position, attitude } = spec;
    let body = found(paths.bodies.get(body));
    [
        field(names[0], "", Never, Place::Fixed(body), "The body that the place is in"),
        field(
            names[1],
            "m",
            AtStart,
            Place::Vector(position),
            "The place, in the axes of its body",
        ),
        field(
            names[2],
            "1",
            AtStart,
            Place::Attitude(attitude),
            "Attitude of the place in its body, as a quaternion",
        ),
    ]
}

/// What a joint or tendon gets from its actuator.
fn own_values<'a>(
    damping: &'a mut f64,
    armature: &'a mut f64,
    units: &ForceUnits,
) -> [Field<'a>; 2] {
    [
        field(
            "damping",
            units.damping,
            Always,
            Place::Number(damping),
            "Damping of the motor itself, before the gear",
        ),
        field(
            "armature",
            units.armature,
            Always,
            Place::Number(armature),
            "Inertia of the motor itself, before the gear",
        ),
    ]
}

#[allow(clippy::too_many_lines, reason = "it is only a list")]
fn actuator<'a>(
    spec: &'a mut ActuatorSpec,
    units: &ForceUnits,
    paths: &ElementPaths,
) -> Vec<Field<'a>> {
    let ActuatorSpec {
        name: _,
        target,
        gear,
        law,
        dynamics,
        gain,
        bias,
        control_range,
        force_range,
        activation_range,
        acts_early,
        damping,
        armature,
        is_enabled,
    } = spec;
    let mut fields = vec![
        field("enabled", "", Always, Place::Flag(is_enabled), "Whether it does anything"),
        field(
            "control_range",
            units.control,
            Always,
            Place::Range(control_range),
            "Limits of its control value",
        ),
        field("force_range", units.force, Always, Place::Range(force_range), "Limits of its force"),
        field(
            "gear",
            "1",
            Always,
            Place::List(gear, GEAR),
            "Scales the force for each direction of the target; a hinge or slide joint uses \
             only x, a ball joint x, y and z",
        ),
        field(
            "gain",
            UNKNOWN,
            Always,
            Place::List(gain, AFFINE),
            "Force for each unit of input: constant, per length and per velocity",
        ),
        field(
            "bias",
            UNKNOWN,
            Always,
            Place::List(bias, AFFINE),
            "Force without input: constant, per length and per velocity",
        ),
    ];
    let (word, time) = match dynamics {
        Dynamics::None => ("none", None),
        Dynamics::Integrator => ("integrator", None),
        Dynamics::Filter(time) => ("filter", Some(time)),
        Dynamics::ExactFilter(time) => ("exact_filter", Some(time)),
    };
    if word != "none" {
        fields.push(field(
            "activation_range",
            units.input,
            Always,
            Place::Range(activation_range),
            "Limits of its activation",
        ));
        fields.push(field(
            "acts_early",
            "",
            Always,
            Place::Flag(acts_early),
            "Whether the force uses the activation at the end of the step",
        ));
    }
    let description = "How the control value becomes the input of the force";
    fields.push(field("dynamics", "", Never, Place::Fixed(word.into()), description));
    if let Some(time) = time {
        let description = "Time constant with which the activation follows the control value";
        fields.push(field("time_constant", "s", Always, Place::Number(time), description));
    }
    fields.extend(ties::law(law));
    let description = "What it acts on";
    match target {
        TargetSpec::Tendon(tendon) => {
            let path = Place::Fixed(found(paths.tendons.get(*tendon)));
            fields.push(field("target", "", Never, path, description));
            fields.extend(own_values(damping, armature, units));
        }
        TargetSpec::Body(body) => {
            let path = Place::Fixed(found(paths.bodies.get(body)));
            fields.push(field("target", "", Never, path, description));
        }
        TargetSpec::Nothing => {
            let nothing = Place::Fixed("nothing".into());
            fields.push(field("target", "", Never, nothing, description));
        }
        TargetSpec::Joint { body, joint, in_parent } => {
            let path = Place::Fixed(found(paths.joints.get(&(*body, *joint))));
            fields.extend([
                field("target", "", Never, path, description),
                field(
                    "in_parent",
                    "",
                    AtStart,
                    Place::Flag(in_parent),
                    "Whether the gear of a ball or free joint is in the axes of the parent",
                ),
            ]);
            fields.extend(own_values(damping, armature, units));
        }
        TargetSpec::Site { site, reference } => {
            fields.extend(mount(site, paths, ["target", "site_position", "site_attitude"]));
            if let Some(reference) = reference {
                let names = ["reference", "reference_position", "reference_attitude"];
                fields.extend(mount(reference, paths, names));
            }
        }
    }
    fields
}

#[allow(clippy::too_many_lines, reason = "it is only a list")]
fn rotor<'a>(spec: &'a mut RotorSpec, paths: &ElementPaths) -> Vec<Field<'a>> {
    let RotorSpec {
        name: _,
        actuator,
        place,
        spin,
        command,
        diameter,
        inertia,
        thrust,
        power,
        drive,
    } = spec;
    let actuator = Place::Fixed(found(paths.actuators.get(*actuator)));
    let mut fields = vec![
        field(
            "actuator",
            "",
            Never,
            actuator,
            "The actuator whose control value commands it; it also has the place, unless the \
             rotor has its own",
        ),
        field("spin", "", AtStart, Place::Spin(spin), "Which way it turns: cw or ccw"),
        field(
            "command",
            "",
            AtStart,
            Place::Command(command),
            "What the control value means: thrust, speed or throttle",
        ),
        field("diameter", "m", AtStart, Place::Number(diameter), "Diameter of the propeller"),
        field(
            "inertia",
            "kg*m2",
            Always,
            Place::Number(inertia),
            "Moment of inertia of all that turns, about its axis",
        ),
        field(
            "thrust_coefficient",
            "1",
            Always,
            Place::Curve(thrust),
            "Thrust / (density * turns per second^2 * diameter^4), as a number or a table \
             over the advance ratio",
        ),
        field(
            "power_coefficient",
            "1",
            Always,
            Place::Curve(power),
            "Power / (density * turns per second^3 * diameter^5), as a number or a table \
             over the advance ratio",
        ),
    ];
    if let Some(place) = place {
        fields.extend(mount(place, paths, ["body", "position", "attitude"]));
    }
    match drive {
        RotorDrive::Lag(time) => fields.push(field(
            "time_constant",
            "s",
            Always,
            Place::Number(time),
            "Time constant with which the speed follows the command",
        )),
        RotorDrive::Motor { motor, battery } => {
            let battery = found(paths.batteries.get(*battery));
            let Motor { speed_constant, resistance, no_load_current, current_limit } = motor;
            fields.extend([
                field("battery", "", Never, Place::Fixed(battery), "What feeds its motor"),
                field(
                    "motor_speed_constant",
                    "rad/s/V",
                    Always,
                    Place::Number(speed_constant),
                    "Speed of the motor for each volt without load",
                ),
                field(
                    "motor_resistance",
                    "Ohm",
                    Always,
                    Place::Number(resistance),
                    "Resistance of the windings of the motor",
                ),
                field(
                    "motor_no_load_current",
                    "A",
                    Always,
                    Place::Number(no_load_current),
                    "Current that the motor needs to turn without load",
                ),
                field(
                    "motor_current_limit",
                    "A",
                    Always,
                    Place::Limit(current_limit),
                    "Largest current through the windings of the motor",
                ),
            ]);
        }
    }
    fields
}

fn battery(spec: &mut BatterySpec) -> Vec<Field<'_>> {
    let BatterySpec { name: _, full_voltage, empty_voltage, capacity, resistance } = spec;
    vec![
        field(
            "full_voltage",
            "V",
            Always,
            Place::Number(full_voltage),
            "Voltage without current when it is full",
        ),
        field(
            "empty_voltage",
            "V",
            Always,
            Place::Number(empty_voltage),
            "Voltage without current right before it is empty",
        ),
        field("capacity", "C", Always, Place::Number(capacity), "How much charge it holds"),
        field("resistance", "Ohm", Always, Place::Number(resistance), "Its internal resistance"),
    ]
}

fn drag<'a>(spec: &'a mut DragSpec, paths: &ElementPaths) -> Vec<Field<'a>> {
    let DragSpec { body, area, coefficient } = spec;
    let body = Place::Fixed(found(paths.bodies.get(body)));
    vec![
        field("body", "", Never, body, "The body that the air holds back"),
        field(
            "area",
            "m2",
            Always,
            Place::Vector(area),
            "Area that air along each axis of the body meets",
        ),
        field("coefficient", "1", Always, Place::Number(coefficient), "Drag coefficient"),
    ]
}
