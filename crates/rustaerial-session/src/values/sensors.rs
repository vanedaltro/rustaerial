//! What a sensor shows, and its parameters: what it is attached to, its errors and its
//! timing.

use rustaerial::model::{
    ContactFields, ContactReading, ContactReduction, JointKind, ModelBuilder, RayFields,
    SensorErrors, SensorForm, SensorKind, SensorObjectSpec, SensorSpec, SensorTargetSpec,
    SensorTiming, TendonPathSpec, ZoneSpec,
};

use super::When::{Always, AtStart, Never};
use super::fields::{ElementPaths, Field, Labels, Place, WXYZ, XYZ, field, found, mount, sizes};
use super::units::{ForceUnits, UNKNOWN, is_turning};

/// The words for what can be wrong with a sensor, and the number of each in the state.
pub(crate) const FAULTS: &[(&str, f64)] =
    &[("none", 0.0), ("frozen", 1.0), ("dropped", 2.0), ("biased", 3.0)];

/// Numbers of a reading that belong together.
pub(crate) struct Part {
    /// `value` for a sensor that shows only one thing.
    pub name: String,
    pub unit: &'static str,
    /// Empty for a single number.
    pub components: Labels,
    /// The place of the first of them in the reading.
    pub first: usize,
}

impl Part {
    pub fn count(&self) -> usize {
        self.components.len().max(1)
    }
}

/// The parts of a reading, in their order.
pub(crate) fn parts(builder: &ModelBuilder, spec: &SensorSpec) -> Vec<Part> {
    let mut parts = Vec::new();
    let mut first = 0;
    let mut add = |name: String, unit, components: Labels| {
        let part = Part { name, unit, components, first };
        first += part.count();
        parts.push(part);
    };
    let unit = unit(builder, spec);
    match spec.kind {
        SensorKind::RangeFinderData(fields) => {
            let RayFields { distance, direction, origin, point, normal, depth } = fields;
            for (is_there, name, unit, components) in [
                (distance, "distance", "m", &[][..]),
                (direction, "direction", "1", XYZ),
                (origin, "origin", "m", XYZ),
                (point, "point", "m", XYZ),
                (normal, "normal", "1", XYZ),
                (depth, "depth", "m", &[]),
            ] {
                if is_there {
                    add(name.into(), unit, components);
                }
            }
        }
        SensorKind::Contact(ContactReading { fields, count, reduction: _ }) => {
            for contact in 0..count {
                let before = if count == 1 { String::new() } else { format!("contact_{contact}/") };
                for (is_there, name, unit, components) in contact_parts(fields) {
                    if is_there {
                        add(format!("{before}{name}"), unit, components);
                    }
                }
            }
        }
        SensorKind::DistancePoints => {
            add("first_point".into(), unit, XYZ);
            add("second_point".into(), unit, XYZ);
        }
        SensorKind::OpticalFlow => add("value".into(), unit, &["x", "y"]),
        kind => {
            let components: Labels = match kind.info().form {
                SensorForm::Attitude => WXYZ,
                SensorForm::Vectors | SensorForm::Direction => XYZ,
                SensorForm::Numbers | SensorForm::Distances => &[],
            };
            add("value".into(), unit, components);
        }
    }
    parts
}

type ContactPart = (bool, &'static str, &'static str, Labels);

fn contact_parts(fields: ContactFields) -> [ContactPart; 9] {
    let ContactFields {
        found,
        force,
        torque,
        distance,
        position,
        normal,
        tangent,
        velocity,
        angular_velocity,
    } = fields;
    [
        (found, "found", "1", &[]),
        (force, "force", "N", XYZ),
        (torque, "torque", "N*m", XYZ),
        (distance, "distance", "m", &[]),
        (position, "position", "m", XYZ),
        (normal, "normal", "1", XYZ),
        (tangent, "tangent", "1", XYZ),
        (velocity, "velocity", "m/s", XYZ),
        (angular_velocity, "angular_velocity", "rad/s", XYZ),
    ]
}

/// The unit of a reading, as this crate writes it.
fn unit(builder: &ModelBuilder, spec: &SensorSpec) -> &'static str {
    let info = spec.kind.info();
    match (info.unit, spec.target) {
        // Otherwise it is whatever the model file means.
        ("T", _) if builder.options.place.is_none_or(|place| place.year.is_none()) => UNKNOWN,
        ("rad or m" | "rad/s or m/s" | "N*m or N", SensorTargetSpec::Joint { body, joint }) => {
            let mut bodies = builder.bodies();
            let body = bodies.find(|(handle, _)| *handle == body).map(|(_, body)| body);
            let joint = body.and_then(|body| body.joints.get(joint));
            of_motion(info.unit, joint.map(|joint| joint.kind != JointKind::Slide))
        }
        ("rad or m" | "rad/s or m/s" | "N*m or N", SensorTargetSpec::Tendon(tendon)) => {
            // One that adds up joints can add up angles and distances.
            let path = builder.tendons().get(tendon).map(|tendon| &tendon.path);
            let is_way = matches!(path, Some(TendonPathSpec::Spatial(_)));
            of_motion(info.unit, is_way.then_some(false))
        }
        ("N*m or N", SensorTargetSpec::Actuator(actuator)) => {
            ForceUnits::of_actuator(builder, actuator).force
        }
        ("rad or m" | "rad/s or m/s", SensorTargetSpec::Actuator(actuator)) => {
            let actuator = builder.actuators().get(actuator);
            of_motion(info.unit, actuator.and_then(|actuator| is_turning(builder, actuator)))
        }
        ("m/s^2", _) => "m/s2",
        ("rad/s^2", _) => "rad/s2",
        ("kg*m^2/s", _) => "kg*m2/s",
        ("", _) if matches!(spec.kind, SensorKind::Contact(_) | SensorKind::RangeFinderData(_)) => {
            UNKNOWN
        }
        ("", _) => "1",
        (unit, _) => unit,
    }
}

fn of_motion(unit: &str, turns: Option<bool>) -> &'static str {
    match (unit, turns) {
        ("rad or m", Some(true)) => "rad",
        ("rad or m", Some(false)) => "m",
        ("rad/s or m/s", Some(true)) => "rad/s",
        ("rad/s or m/s", Some(false)) => "m/s",
        (_, Some(true)) => "N*m",
        (_, Some(false)) => "N",
        (_, None) => UNKNOWN,
    }
}

/// The units of the errors of a sensor.
pub(crate) struct ErrorUnits {
    reading: &'static str,
    /// Of what is added to a reading.
    pub error: &'static str,
    density: &'static str,
    drift: &'static str,
    /// Whether the errors turn the reading a little, instead of adding to it.
    turns: bool,
    /// The names of the numbers that each error has.
    pub components: Labels,
}

/// This unit divided by the roots of a frequency and of a time.
macro_rules! by_roots {
    ($unit:expr, $($known:literal)*) => {
        match $unit {
            $($known => (concat!($known, "/sqrt(Hz)"), concat!($known, "/sqrt(s)")),)*
            _ => (UNKNOWN, UNKNOWN),
        }
    };
}

impl ErrorUnits {
    pub fn new(builder: &ModelBuilder, spec: &SensorSpec) -> Self {
        let form = spec.kind.info().form;
        let reading = unit(builder, spec);
        let turns = matches!(form, SensorForm::Attitude | SensorForm::Direction);
        let error = if turns { "rad" } else { reading };
        let (density, drift) = by_roots!(error, "1" "m" "m/s" "m/s2" "rad" "rad/s" "rad/s2" "N"
            "N*m" "kg*m2/s" "T" "Pa" "V" "A" "C" "s" "J");
        let has_axes = turns || form == SensorForm::Vectors;
        let components: Labels = if has_axes { XYZ } else { &[] };
        Self { reading, error, density, drift, turns, components }
    }
}

/// The parameters of a sensor.
pub(super) fn sensor<'a>(
    spec: &'a mut SensorSpec,
    units: &ErrorUnits,
    paths: &ElementPaths,
) -> Vec<Field<'a>> {
    let SensorSpec { name: _, kind, target: on, errors, timing } = spec;
    let name = Place::Fixed(kind.info().name.into());
    let mut fields = vec![field("kind", "", Never, name, "What it measures")];
    if let SensorKind::Contact(ContactReading { reduction, fields: _, count: _ }) = kind {
        let word = match reduction {
            ContactReduction::First => "first",
            ContactReduction::Nearest => "nearest",
            ContactReduction::Strongest => "strongest",
            ContactReduction::Total => "total",
        };
        let description =
            "Which contacts it shows: the first, nearest or strongest, or their total";
        fields.push(field("reduction", "", Never, Place::Fixed(word.into()), description));
    }
    fields.extend(target(on, paths));
    fields.extend(self::errors(errors, units));
    fields.extend(self::timing(timing));
    fields
}

fn target<'a>(target: &'a mut SensorTargetSpec, paths: &ElementPaths) -> Vec<Field<'a>> {
    let element = |name, path: Option<&String>| {
        vec![field(name, "", Never, Place::Fixed(found(path)), "What it is attached to")]
    };
    match target {
        SensorTargetSpec::Model => Vec::new(),
        SensorTargetSpec::Site { site, reference } => {
            let mut fields = Vec::from(mount(site, paths, ["body", "position", "attitude"]));
            if let Some(reference) = reference {
                let names = ["reference", "reference_position", "reference_attitude"];
                fields.extend(mount(reference, paths, names));
            }
            fields
        }
        SensorTargetSpec::Body(body) => element("body", paths.bodies.get(body)),
        SensorTargetSpec::Joint { body, joint } => {
            element("joint", paths.joints.get(&(*body, *joint)))
        }
        SensorTargetSpec::Actuator(number) => element("actuator", paths.actuators.get(*number)),
        SensorTargetSpec::Tendon(number) => element("tendon", paths.tendons.get(*number)),
        SensorTargetSpec::Rotor(number) => element("rotor", paths.rotors.get(*number)),
        SensorTargetSpec::Battery(number) => element("battery", paths.batteries.get(*number)),
        SensorTargetSpec::Zone(zone) => self::zone(zone, paths, ZONE),
        SensorTargetSpec::SiteInZone { site, zone } => {
            let mut fields = Vec::from(mount(site, paths, ["body", "position", "attitude"]));
            fields.extend(self::zone(zone, paths, ZONE));
            fields
        }
        SensorTargetSpec::Contact { first, second } => {
            let mut fields = object(first, paths, FIRST);
            fields.extend(object(second, paths, SECOND));
            fields
        }
        SensorTargetSpec::Between { first, second, reach } => {
            let mut fields = object(first, paths, FIRST);
            fields.extend(object(second, paths, SECOND));
            let description = "Distance up to which it looks, and which it shows if there is more";
            fields.push(field("reach", "m", AtStart, Place::Number(reach), description));
            fields
        }
    }
}

/// The body of a zone, its place there, and its radius, half length and half lengths.
type ZoneNames = [&'static str; 6];
const ZONE: ZoneNames = [
    "zone_body",
    "zone_position",
    "zone_attitude",
    "zone_radius",
    "zone_half_length",
    "zone_half_lengths",
];
const FIRST: ZoneNames = [
    "first",
    "first_position",
    "first_attitude",
    "first_radius",
    "first_half_length",
    "first_half_lengths",
];
const SECOND: ZoneNames = [
    "second",
    "second_position",
    "second_attitude",
    "second_radius",
    "second_half_length",
    "second_half_lengths",
];

fn zone<'a>(spec: &'a mut ZoneSpec, paths: &ElementPaths, names: ZoneNames) -> Vec<Field<'a>> {
    let ZoneSpec { place, solid } = spec;
    let [body, position, attitude, radius, half_length, half_lengths] = names;
    let mut fields = Vec::from(mount(place, paths, [body, position, attitude]));
    fields.extend(sizes(solid, [radius, half_length, half_lengths]));
    fields
}

/// One of two things that touch or have a distance.
fn object<'a>(
    spec: &'a mut SensorObjectSpec,
    paths: &ElementPaths,
    names: ZoneNames,
) -> Vec<Field<'a>> {
    let what = match spec {
        SensorObjectSpec::Zone(zone) => return self::zone(zone, paths, names),
        SensorObjectSpec::Anything => "anything".into(),
        SensorObjectSpec::Shape(shape) => found(paths.shapes.get(*shape)),
        SensorObjectSpec::Body(body) => found(paths.bodies.get(body)),
        SensorObjectSpec::Subtree(body) => {
            format!("{} and all that hangs on it", found(paths.bodies.get(body)))
        }
    };
    vec![field(names[0], "", Never, Place::Fixed(what), "One of the two things that it watches")]
}

fn errors<'a>(errors: &'a mut SensorErrors, units: &ErrorUnits) -> Vec<Field<'a>> {
    let SensorErrors {
        scale,
        misalignment,
        bias,
        bias_deviation,
        noise,
        noise_density,
        instability,
        drift,
        range,
        resolution,
    } = errors;
    let has_axes = !units.components.is_empty();
    // A sensor without axes uses only the first number.
    let place = |value: &'a mut rustaerial::math::Vec3<f64>| {
        if has_axes { Place::Vector(value) } else { Place::Number(&mut value.x) }
    };
    let mut fields = Vec::new();
    if !units.turns {
        let description = "Factor on the truth";
        fields.push(field("scale", "1", Always, place(scale), description));
        let description = "Limits of what it can show";
        fields.push(field("range", units.reading, Always, Place::Range(range), description));
    }
    if has_axes {
        let description = "How it is turned against its place, as a rotation vector";
        fields.push(field("misalignment", "rad", Always, place(misalignment), description));
    }
    fields.extend([
        field(
            "bias",
            units.error,
            AtStart,
            place(bias),
            "What is added to every reading; the present bias begins with it",
        ),
        field(
            "bias_deviation",
            units.error,
            AtStart,
            place(bias_deviation),
            "Standard deviation of the part of the bias that each copy gets at the start",
        ),
        field(
            "noise",
            units.error,
            Always,
            place(noise),
            "White noise, as the standard deviation of a reading at any rate",
        ),
        field(
            "noise_density",
            units.density,
            Always,
            place(noise_density),
            "White noise, as its Allan deviation at 1 s: the density of a data sheet divided by \
             the root of 2; both kinds add up",
        ),
        // Whether there is any decides what the sensor remembers.
        field(
            "instability",
            units.error,
            AtStart,
            place(instability),
            "Bias instability B of IEEE Std 952: 1/f noise whose lowest Allan deviation is 0.664 B",
        ),
        field(
            "drift",
            units.drift,
            Always,
            place(drift),
            "Random walk of the bias: its standard deviation after one second",
        ),
        field(
            "resolution",
            units.reading,
            Always,
            Place::Number(resolution),
            "Distance between two readings that it can tell apart; 0 is as fine as possible",
        ),
    ]);
    fields
}

/// They decide how many readings a copy keeps, so none can change after the start.
fn timing(timing: &mut SensorTiming) -> Vec<Field<'_>> {
    let SensorTiming { period, phase, delay, interpolation, history } = timing;
    vec![
        field(
            "period",
            "s",
            AtStart,
            Place::Number(period),
            "Time from one measurement to the next; 0 measures in every step",
        ),
        field(
            "phase",
            "s",
            AtStart,
            Place::Number(phase),
            "When the last measurement before the start was due, from minus the period to 0",
        ),
        field(
            "delay",
            "s",
            AtStart,
            Place::Number(delay),
            "How long after its measurement a reading arrives",
        ),
        field(
            "interpolation",
            "",
            AtStart,
            Place::Interpolation(interpolation),
            "What it shows if the delay ends between two measurements: hold, linear or cubic",
        ),
        field(
            "history",
            "1",
            AtStart,
            Place::Most(history),
            "The most measurements that wait for their arrival; none is as many as needed",
        ),
    ]
}

/// What a sensor shows. All of them show zero before the first step.
#[allow(clippy::too_many_lines, reason = "it is only a list")]
pub(crate) fn description(kind: SensorKind) -> &'static str {
    match kind {
        SensorKind::Accelerometer => {
            "Reading of an accelerometer: acceleration without gravity's own, in its axes"
        }
        SensorKind::Gyroscope => "Reading of a gyroscope: angular velocity, in its axes",
        SensorKind::Velocimeter => "Reading of a velocity sensor, in its axes",
        SensorKind::Magnetometer => "Reading of a magnetometer (compass), in its axes",
        SensorKind::RangeFinder => {
            "Reading of a range finder: distance along its z axis, or -1 without a hit"
        }
        SensorKind::RangeFinderData(_) => "Reading of a range finder about the point that it hits",
        SensorKind::OpticalFlow => "Reading of an optical flow sensor that looks along its z axis",
        SensorKind::Barometer => "Reading of a barometer: pressure of the still air",
        SensorKind::Airspeed => "Reading of an airspeed sensor: air from the front, along x",
        SensorKind::GpsPosition => "Position from GPS, in world axes",
        SensorKind::GpsVelocity => "Velocity from GPS, in world axes",
        SensorKind::FramePosition => "Measured position of a place",
        SensorKind::FrameAttitude => "Measured attitude of a place, as a quaternion",
        SensorKind::FrameXAxis => "Measured direction of the x axis of a place",
        SensorKind::FrameYAxis => "Measured direction of the y axis of a place",
        SensorKind::FrameZAxis => "Measured direction of the z axis of a place",
        SensorKind::FrameVelocity => "Measured velocity of a place",
        SensorKind::FrameAngularVelocity => "Measured angular velocity of a place",
        SensorKind::FrameAcceleration => "Measured acceleration of a place, without gravity's own",
        SensorKind::FrameAngularAcceleration => "Measured angular acceleration of a place",
        SensorKind::SubtreeCenter => "Measured centre of mass of a body and all that hangs on it",
        SensorKind::SubtreeVelocity => "Measured velocity of that centre of mass",
        SensorKind::SubtreeAngularMomentum => "Measured angular momentum about that centre of mass",
        SensorKind::JointPosition => "Measured position of a joint",
        SensorKind::JointVelocity => "Measured velocity of a joint",
        SensorKind::JointActuatorForce => "Measured force of all actuators on a joint",
        SensorKind::BallAttitude => "Measured attitude of a ball joint, as a quaternion",
        SensorKind::BallAngularVelocity => "Measured angular velocity of a ball joint",
        SensorKind::ActuatorLength => "Measured length of an actuator",
        SensorKind::ActuatorVelocity => "Measured velocity of an actuator",
        SensorKind::ActuatorForce => "Measured force of an actuator, before its gear",
        SensorKind::JointLimitPosition => "Measured distance to the limit of a joint that pushes",
        SensorKind::JointLimitVelocity | SensorKind::TendonLimitVelocity => {
            "How fast the distance to that limit changes, measured"
        }
        SensorKind::JointLimitForce => "Measured force of the limit of a joint",
        SensorKind::TendonLength => "Measured length of a tendon",
        SensorKind::TendonVelocity => "How fast the length of a tendon changes, measured",
        SensorKind::TendonActuatorForce => {
            "Measured force of all actuators on a tendon, before their gears"
        }
        SensorKind::TendonLimitPosition => "Measured distance to the limit of a tendon that pulls",
        SensorKind::TendonLimitForce => "Measured force of the limit of a tendon",
        SensorKind::Force => "Reading of a load cell: force from the parent body, in its axes",
        SensorKind::Torque => "Reading of a load cell: torque from the parent body, in its axes",
        SensorKind::Touch => "Reading of a touch sensor: sum of the normal forces in its zone",
        SensorKind::InsideZone => "Whether a place is in a zone: 1 or 0",
        SensorKind::Contact(_) => "What a contact sensor says about the contacts of two things",
        SensorKind::Distance => "Measured distance between two things",
        SensorKind::DistanceDirection => "Measured direction from one thing to another",
        SensorKind::DistancePoints => "Measured nearest point of one of two things",
        SensorKind::RotorSpeed => "Measured speed of a rotor",
        SensorKind::BatteryVoltage => "Measured voltage of a battery",
        SensorKind::BatteryCurrent => "Measured current of a battery",
        SensorKind::BatteryCharge => "Measured charge that was taken from a battery",
        SensorKind::Clock => "Measured time",
        SensorKind::PotentialEnergy => "Potential energy of the model",
        SensorKind::KineticEnergy => "Kinetic energy of the model",
    }
}
