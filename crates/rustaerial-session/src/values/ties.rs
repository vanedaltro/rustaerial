//! The parameters of what ties bodies and joints together, equalities and tendons, and of the
//! controllers inside of actuators.

use rustaerial::model::{
    Bristles, DcMotor, EqualityKindSpec, EqualitySpec, FrictionLoss, Heat, Law, Limit, Pid,
    TendonPathSpec, TendonPointSpec, TendonSpec,
};

use super::When::{Always, AtStart, Never};
use super::fields::{ElementPaths, Field, Labels, Place, field, found, mount, softness};

/// Tendons can add up angles and distances.
const LENGTH: &str = "m or rad";
const FORCE: &str = "N or N*m";
const POLYNOMIAL: Labels = &["constant", "linear", "square", "cube", "fourth"];
const CONTROLLER: Labels = &["position", "integral", "velocity"];
const COGGING: Labels = &["amplitude", "repeats", "phase"];

pub(super) fn equality<'a>(spec: &'a mut EqualitySpec, paths: &ElementPaths) -> Vec<Field<'a>> {
    let EqualitySpec { name: _, kind, softness, is_active } = spec;
    let word = match kind {
        EqualityKindSpec::Connect(_) => "connect",
        EqualityKindSpec::Weld { .. } => "weld",
        EqualityKindSpec::Joints { .. } => "joint",
        EqualityKindSpec::Tendons { .. } => "tendon",
    };
    let mut fields = vec![
        field("kind", "", Never, Place::Fixed(word.into()), "What it holds together"),
        field(
            "active_at_start",
            "",
            AtStart,
            Place::Flag(is_active),
            "Whether it holds when the simulation begins",
        ),
    ];
    fields.extend(self::softness(softness, ["reference", "impedance"]));
    let fixed = |name, text| {
        field(name, "", Never, Place::Fixed(text), "What follows, and what it follows if any")
    };
    match kind {
        EqualityKindSpec::Connect(places) => fields.extend(both(places, paths)),
        EqualityKindSpec::Weld { places, torque_scale } => {
            fields.extend(both(places, paths));
            fields.push(field(
                "torque_scale",
                "m",
                AtStart,
                Place::Number(torque_scale),
                "How much an error of the attitude counts against one of the position",
            ));
        }
        EqualityKindSpec::Joints { follower, leader, polynomial } => {
            let path = |place: &rustaerial::model::JointPlace| {
                paths.joints.get(&(place.body, place.joint))
            };
            fields.push(fixed("follower", found(path(follower))));
            fields.push(fixed("leader", found(leader.as_ref().and_then(path))));
            fields.push(self::polynomial(polynomial));
        }
        EqualityKindSpec::Tendons { follower, leader, polynomial } => {
            fields.push(fixed("follower", found(paths.tendons.get(*follower))));
            let leader = leader.and_then(|leader| paths.tendons.get(leader));
            fields.push(fixed("leader", found(leader)));
            fields.push(self::polynomial(polynomial));
        }
    }
    fields
}

fn both<'a>(
    [first, second]: &'a mut [rustaerial::model::MountSpec; 2],
    paths: &ElementPaths,
) -> impl Iterator<Item = Field<'a>> {
    let first = mount(first, paths, ["first_body", "first_position", "first_attitude"]);
    first.into_iter().chain(mount(
        second,
        paths,
        ["second_body", "second_position", "second_attitude"],
    ))
}

fn polynomial(values: &mut [f64; 5]) -> Field<'_> {
    field(
        "polynomial",
        "",
        AtStart,
        Place::List(values, POLYNOMIAL),
        "Where the follower should be, from how far the leader is from its reference",
    )
}

pub(super) fn tendon<'a>(spec: &'a mut TendonSpec, paths: &ElementPaths) -> Vec<Field<'a>> {
    let TendonSpec {
        name: _,
        path,
        stiffness,
        damping,
        rest,
        limit,
        friction_loss,
        armature,
        actuator_force_range,
    } = spec;
    let FrictionLoss { force: loss, softness: loss_softness } = friction_loss;
    let mut fields = vec![
        field("path", "", Never, Place::Fixed(described(path, paths)), "What it goes through"),
        field(
            "stiffness",
            "N/m or N*m/rad",
            AtStart,
            Place::Number(stiffness),
            "Force of its spring for each unit of length",
        ),
        field(
            "damping",
            "N*s/m or N*m*s/rad",
            AtStart,
            Place::Number(damping),
            "Force against each unit of velocity",
        ),
        field(
            "rest_length",
            LENGTH,
            AtStart,
            Place::Range(rest),
            "Between these lengths its spring does nothing; none takes the length at the start",
        ),
        field(
            "armature",
            "kg or kg*m2",
            AtStart,
            Place::Number(armature),
            "Inertia of the change of its length",
        ),
        field(
            "actuator_force_range",
            FORCE,
            AtStart,
            Place::Range(actuator_force_range),
            "Limits of the sum of all actuator forces on it",
        ),
        field(
            "friction_loss",
            FORCE,
            AtStart,
            Place::Number(loss),
            "Largest force with which dry friction holds it",
        ),
    ];
    fields.extend(softness(loss_softness, ["friction_loss_reference", "friction_loss_impedance"]));
    if let Some(Limit { range, margin, softness }) = limit {
        fields.extend([
            field("limits", LENGTH, AtStart, Place::Bounds(range), "How long it can be"),
            field(
                "limit_margin",
                LENGTH,
                AtStart,
                Place::Number(margin),
                "How far before its limits the force begins",
            ),
        ]);
        fields.extend(self::softness(softness, ["limit_reference", "limit_impedance"]));
    }
    fields
}

/// What a tendon goes through, in one line.
fn described(path: &TendonPathSpec, paths: &ElementPaths) -> String {
    let parts: Vec<_> = match path {
        TendonPathSpec::Fixed(joints) => joints
            .iter()
            .map(|(place, factor)| {
                format!("{factor} {}", found(paths.joints.get(&(place.body, place.joint))))
            })
            .collect(),
        TendonPathSpec::Spatial(points) => points
            .iter()
            .map(|point| match point {
                TendonPointSpec::Site(place) => found(paths.bodies.get(&place.body)),
                TendonPointSpec::Around { place, .. } => {
                    format!("around {}", found(paths.bodies.get(&place.body)))
                }
                TendonPointSpec::Pulley { divisor } => format!("pulley {divisor}"),
            })
            .collect(),
    };
    parts.join(", ")
}

/// Whether there are activations decides what a state holds, so this only changes at the start.
pub(super) fn law(law: &mut Law<f64>) -> Vec<Field<'_>> {
    let number = |name, unit, place, description| {
        field(name, unit, AtStart, Place::Number(place), description)
    };
    match law {
        Law::Affine | Law::Orientation(_) => Vec::new(),
        Law::Pid(pid) => {
            let Pid {
                inputs: _,
                integral_gain,
                integral_limit,
                slew_rate,
                velocity_range,
                input_force_range,
            } = pid;
            let range = |name, place, description| {
                field(name, "", Always, Place::Range(place), description)
            };
            vec![
                number("integral_gain", "", integral_gain, "Force for each unit of the integral"),
                number(
                    "integral_limit",
                    "",
                    integral_limit,
                    "How large the integral can get; 0 is no limit",
                ),
                number(
                    "slew_rate",
                    "",
                    slew_rate,
                    "How fast the wanted position can change; 0 is no limit",
                ),
                range("control_velocity_range", velocity_range, "Limits of the wanted velocity"),
                range("control_force_range", input_force_range, "Limits of the added force"),
            ]
        }
        Law::DcMotor(motor) => {
            let DcMotor {
                inputs: _,
                resistance,
                constant,
                controller,
                slew_rate,
                integral_limit,
                voltage_limit,
                electrical_time,
                current_rate,
                heat,
                cogging,
                friction,
            } = motor;
            let Heat { resistance: thermal_resistance, capacity, coefficient, reference, ambient } =
                heat;
            let Bristles { stiffness, damping, sliding, static_friction, speed } = friction;
            let of_controller = "Torque for each unit of error";
            let of_magnets = "Torque of the magnets without a current";
            vec![
                number("resistance", "ohm", resistance, "Electrical resistance"),
                number("motor_constant", "N*m/A", constant, "Torque for each ampere"),
                field(
                    "controller_gains",
                    "",
                    AtStart,
                    Place::List(controller, CONTROLLER),
                    of_controller,
                ),
                number("slew_rate", "", slew_rate, "How fast the wanted position can change"),
                number("integral_limit", "", integral_limit, "How large the integral can get"),
                number("voltage_limit", "V", voltage_limit, "Largest voltage; 0 is no limit"),
                number("electrical_time", "s", electrical_time, "Inductance over resistance"),
                number("current_rate", "A/s", current_rate, "How fast the current can change"),
                number("thermal_resistance", "K/W", thermal_resistance, "How badly it cools"),
                number("heat_capacity", "J/K", capacity, "Energy that makes it warmer"),
                number(
                    "temperature_coefficient",
                    "1/K",
                    coefficient,
                    "How its resistance grows with the temperature",
                ),
                number(
                    "reference_temperature",
                    "K",
                    reference,
                    "Where its resistance was measured",
                ),
                number("ambient_temperature", "K", ambient, "Temperature around it"),
                field("cogging", "", AtStart, Place::List(cogging, COGGING), of_magnets),
                number("bristle_stiffness", "N*m/rad", stiffness, "Of the friction at rest"),
                number("bristle_damping", "N*m*s/rad", damping, "Of the friction at rest"),
                number("sliding_friction", "N*m", sliding, "Friction when it turns fast"),
                number("static_friction", "N*m", static_friction, "Friction before it turns"),
                number("friction_speed", "rad/s", speed, "Where one becomes the other"),
            ]
        }
    }
}
