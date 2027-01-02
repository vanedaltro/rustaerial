//! The points of an aircraft that touch the ground, as `docs/notes/jsbsim-ground.md`
//! describes them.

use rustaerial_math::{Mat3, Quat, Vec3};
use rustaerial_model::aircraft::{
    AircraftSpec, ContactKind, ContactSpec, Damping, GroundValue, Layer, Operation, Program,
    Register, Source, View,
};

use super::read::{contents, first, location, measure, measure_or, number, text};
use super::units::Quantity;
use super::{Compiler, POUND_FORCE, function};
use crate::document::Element;

const DEGREE: f64 = std::f64::consts::PI / 180.0;

/// What a contact can have, besides what is only for people.
const PARTS: [&str; 15] = [
    "location",
    "orientation",
    "static_friction",
    "dynamic_friction",
    "rolling_friction",
    "spring_coeff",
    "damping_coeff",
    "damping_coeff_rebound",
    "max_steer",
    "brake_group",
    "retractable",
    "castered",
    "strut_force",
    "table",
    "documentation",
];

/// Reads the points of the `ground_reactions` section. It comes before all functions, because
/// they can use values of the points.
pub(super) fn declare(section: Element<'_>, compiler: &mut Compiler<'_>) {
    for element in contents(section) {
        match element.name() {
            "contact" => {
                let contact = contact(element, compiler);
                compiler.aircraft.add_contact(contact);
            }
            "function" | "property" | "documentation" | "description" => {}
            _ => {
                let text = "ground reactions do not have this, so it has no effect";
                compiler.report.warn(element, text);
            }
        }
    }
}

/// Reads the functions of the section, when all names are known.
pub(super) fn read(section: Element<'_>, compiler: &mut Compiler<'_>) {
    let mut program = Program::default();
    let mut contact = 0;
    for element in contents(section) {
        if element.name() == "function" {
            function::compile(element, &mut program, compiler);
        } else if element.name() == "contact" {
            let parts: Vec<_> = element.children().collect();
            if let Some(strut) = first(&parts, "strut_force") {
                let force = strut_force(strut, &mut program, compiler);
                compiler.aircraft.ground.contacts[contact].strut_force = force;
            }
            if let Some(table) = first(&parts, "table") {
                let friction = cornering(table, contact, &mut program, compiler);
                compiler.aircraft.ground.contacts[contact].side_friction = friction;
            }
            contact += 1;
        }
    }
    compiler.aircraft.ground.program = program;
}

/// The force of a strut in N, away from the ground. The function gives it in pounds and in the
/// other direction.
fn strut_force(
    strut: Element<'_>,
    program: &mut Program,
    compiler: &mut Compiler<'_>,
) -> Option<Register> {
    let Some(element) = strut.children().find(|part| part.name() == "function") else {
        compiler.report.error(strut, "the force of the strut needs a <function>");
        return None;
    };
    let pounds = function::compile(element, program, compiler)?;
    let registers = &mut compiler.aircraft.registers;
    let size = registers.constant(-POUND_FORCE);
    Some(program.compute(registers, Operation::Multiply, &[pounds, size]))
}

/// How much of its load a wheel carries across its rolling direction, from a table of the slip
/// angle in degrees. Unlike the tables of functions it names no input.
fn cornering(
    table: Element<'_>,
    contact: usize,
    program: &mut Program,
    compiler: &mut Compiler<'_>,
) -> Option<Register> {
    if table.value("name").map(str::trim) != Some("CORNERING_COEFF") {
        let text = "only the table 'CORNERING_COEFF' counts here, so this has no effect";
        compiler.report.warn(table, text);
        return None;
    }
    let Some(data) = table.children().find(|part| part.name() == "tableData") else {
        compiler.report.error(table, "the table has no <tableData>");
        return None;
    };
    let text = text(data);
    let numbers: Result<Vec<f64>, _> = text.split_whitespace().map(str::parse).collect();
    let numbers = numbers.unwrap_or_default();
    let (rows, values): (Vec<_>, Vec<_>) =
        numbers.as_chunks::<2>().0.iter().map(|&[row, value]| (row, value)).unzip();
    let rises = rows.windows(2).all(|pair| pair[0] < pair[1]);
    let is_finite = numbers.iter().all(|number| number.is_finite());
    if rows.is_empty() || 2 * rows.len() != numbers.len() || !rises || !is_finite {
        let text = "it needs lines with a slip angle in degrees, which must rise, and a number";
        compiler.report.error(data, text);
        return None;
    }
    let layer = Layer { rows, values, ..Layer::default() };
    let AircraftSpec { tables, registers, .. } = &mut compiler.aircraft;
    let table = tables.add(vec![layer]);
    let slip = View {
        factor: 1.0 / DEGREE,
        ..View::plain(Source::Ground(contact, GroundValue::SlipAngle))
    };
    let slip = registers.view(slip);
    Some(program.compute(registers, Operation::Table(table), &[slip]))
}

fn contact(element: Element<'_>, compiler: &mut Compiler<'_>) -> ContactSpec {
    let Compiler { aircraft, report, .. } = compiler;
    let parts: Vec<_> = element.children().collect();
    for part in &parts {
        if !PARTS.contains(&part.name()) {
            report.warn(*part, "a contact does not have this, so it has no effect");
        }
    }
    let name = element.value("name").unwrap_or_default().trim().to_owned();
    let kind = match element.value("type").map(str::trim) {
        Some("BOGEY") => ContactKind::Wheel,
        Some("STRUCTURE") => ContactKind::Point,
        kind => {
            let text = format!(
                "the type '{}' is not known, so this is a bare point, 'STRUCTURE'; a wheel is a \
                 'BOGEY'",
                kind.unwrap_or_default()
            );
            report.warn_at(element, "type", text);
            ContactKind::Point
        }
    };
    let is_wheel = kind == ContactKind::Wheel;
    let part = |name| first(&parts, name);

    let place = if let Some(place) = part("location") {
        location(place, report)
    } else {
        report.error(element, "the contact needs a <location>");
        Vec3::ZERO
    };
    let strut_axes = part("orientation").filter(|_| is_wheel).map(|e| orientation(e, report));

    let spring = part("spring_coeff");
    if spring.is_none() && part("strut_force").is_none() {
        let text = "without a <spring_coeff> the ground does not push this contact away";
        report.warn(element, text);
    }
    let stiffness = spring.and_then(|e| measure(e, Quantity::Stiffness, report));
    let mut damping = |name, otherwise| {
        let Some(element) = part(name) else { return otherwise };
        let is_square = element.value("type").is_some_and(|kind| kind.trim() == "SQUARE");
        let quantity = if is_square { Quantity::SquareDamping } else { Quantity::Damping };
        let coefficient = measure(element, quantity, report).unwrap_or_default();
        Damping { coefficient, is_square }
    };
    let pressed = damping("damping_coeff", Damping::default());
    let rebound = damping("damping_coeff_rebound", pressed);

    let mut share = |name, otherwise| {
        part(name).map_or(Some(otherwise), |e| number(e, report)).unwrap_or_default()
    };
    let grip = if is_wheel { 0.0 } else { 1.0 };
    let static_friction = share("static_friction", grip);
    let dynamic_friction = share("dynamic_friction", grip);
    let rolling_friction = share("rolling_friction", 0.0);
    let is_retractable = share("retractable", 0.0) >= 1.0;
    let castered = part("castered").map(|_| share("castered", 0.0) != 0.0);

    let angle = part("max_steer").map(|e| measure_or(e, Quantity::Angle, DEGREE, report));
    let angle = angle.flatten().unwrap_or_default();
    // A full turn means that the wheel is free, unless the file says otherwise.
    let is_free = (angle - 360.0 * DEGREE).abs() < 1e-9;
    let is_castered = is_wheel && castered.unwrap_or(is_free);
    let has_steering = is_wheel && !is_castered && angle != 0.0;
    // All of these names are known, so looking them up adds the number if it is new.
    let mut control = |name, factor| {
        let view = aircraft.properties.find(name, &[]).ok()?;
        let view = View { factor: view.factor * factor, ..view };
        Some(aircraft.registers.view(view))
    };
    let steering = has_steering.then(|| control("fcs/steer-cmd-norm", angle)).flatten();
    let brake = match part("brake_group") {
        Some(group) if is_wheel => match &*text(group) {
            "LEFT" => control("fcs/left-brake-cmd-norm", 1.0),
            "RIGHT" => control("fcs/right-brake-cmd-norm", 1.0),
            "CENTER" | "NOSE" | "TAIL" => control("fcs/center-brake-cmd-norm", 1.0),
            "NONE" | "" => None,
            other => {
                let text = format!(
                    "the brake group '{other}' is not known, so this wheel has no brake; use \
                     LEFT, RIGHT, CENTER or NONE"
                );
                report.warn(group, text);
                None
            }
        },
        _ => None,
    };
    ContactSpec {
        name,
        kind,
        place,
        strut_axes: strut_axes.unwrap_or(Mat3::IDENTITY),
        stiffness: stiffness.unwrap_or_default(),
        damping: pressed,
        rebound,
        static_friction,
        dynamic_friction,
        rolling_friction,
        steering,
        is_castered,
        brake,
        is_retractable,
        ..ContactSpec::default()
    }
}

/// Turns the axes of a strut into those of the body. The angles are those of the aircraft as
/// seen from the strut.
fn orientation(element: Element<'_>, report: &mut crate::report::Report) -> Mat3<f64> {
    attitude(angles(element, report)).transpose()
}

/// Roll, pitch and yaw in radians.
pub(super) fn angles(element: Element<'_>, report: &mut crate::report::Report) -> Vec3<f64> {
    let mut angles = Vec3::ZERO;
    for child in element.children() {
        let angle = match child.name() {
            "roll" | "x" => &mut angles.x,
            "pitch" | "y" => &mut angles.y,
            "yaw" | "z" => &mut angles.z,
            _ => {
                let text = "an orientation has only roll, pitch and yaw, so this has no effect";
                report.warn(child, text);
                continue;
            }
        };
        *angle = number(child, report).unwrap_or_default();
    }
    angles * super::read::unit(element, Quantity::Angle, report)
}

/// Turns body axes, x forward, y left and z up, into level axes of the same kind for a roll to
/// the right, a pitch up and a heading to the right.
pub(super) fn attitude(Vec3 { x: roll, y: pitch, z: heading }: Vec3<f64>) -> Mat3<f64> {
    let about = |x, y, z, angle| Quat::from_axis_angle(Vec3::new(x, y, z), angle);
    let turn = about(0.0, 0.0, 1.0, -heading) * about(0.0, 1.0, 0.0, -pitch);
    (turn * about(1.0, 0.0, 0.0, roll)).to_matrix()
}
