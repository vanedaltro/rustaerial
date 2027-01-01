//! The forces of the air.

use std::collections::HashMap;

use rustaerial_model::aircraft::{
    AeroAxis, AeroFrame, AeroTerm, Content, Operation, Program, Register, Signal, Source,
};

use super::function::Phase;
use super::read::{contents, measure};
use super::units::Quantity;
use super::{Compiler, FOOT, POUND_FORCE, function};
use crate::document::Element;
use crate::report::{Message, Report};

/// A name of an axis, and what it is.
struct Axis(&'static str, System, AeroAxis);

/// Axes that belong together.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum System {
    /// Drag and lift, in the axes of the wind.
    Wind,
    /// Axial and normal, in those of the body.
    AxialNormal,
    /// Side, which goes with both of them.
    Side,
    /// x, y and z, in the axes that the file says.
    Xyz,
    Torques,
}

use AeroAxis::{Drag, Lift, Pitch, Roll, Side, Yaw};
const AXES: &[Axis] = &[
    Axis("DRAG", System::Wind, Drag),
    Axis("SIDE", System::Side, Side),
    Axis("LIFT", System::Wind, Lift),
    Axis("AXIAL", System::AxialNormal, Drag),
    Axis("NORMAL", System::AxialNormal, Lift),
    Axis("X", System::Xyz, Drag),
    Axis("Y", System::Xyz, Side),
    Axis("Z", System::Xyz, Lift),
    Axis("ROLL", System::Torques, Roll),
    Axis("PITCH", System::Torques, Pitch),
    Axis("YAW", System::Torques, Yaw),
];

/// An axis of the file.
struct Found<'a> {
    element: Element<'a>,
    axis: &'static Axis,
    frame: AeroFrame,
    /// How much one of its unit is in SI units, with the sign of the axis.
    size: f64,
}

/// Reads the `aerodynamics` section. Its names must be announced.
pub(super) fn read(section: Element<'_>, compiler: &mut Compiler<'_>) {
    let contents = contents(section);
    let mut program = Program::default();
    let (mut before, mut after, mut axes) = (Vec::new(), Vec::new(), Vec::new());
    let mut shift = None;
    for element in contents {
        match element.name() {
            "axis" => axes.extend(axis(element, compiler)),
            "function" => match element.value("type").map_or("pre", str::trim) {
                "pre" | "" => before.push(element),
                "post" => after.push(element),
                "template" => {}
                kind => {
                    let text = format!("type '{kind}' is unknown; use pre, post or template");
                    compiler.report.error_at(element, "type", text);
                }
            },
            "alphalimits" => {
                if let Some([low, high]) = limits(element, compiler.report) {
                    let properties = &mut compiler.aircraft.properties;
                    properties.set_start("aero/alpha-min-rad", low);
                    properties.set_start("aero/alpha-max-rad", high);
                }
            }
            "hysteresis_limits" => {
                compiler.aircraft.aerodynamics.hysteresis = limits(element, compiler.report);
            }
            "aero_ref_pt_shift_x" => shift = Some(element),
            "documentation" | "description" | "property" => {}
            // See `part::read`.
            "metrics" if section.document().root().name() != "fdm_config" => {}
            _ => compiler
                .report
                .warn(element, "the aerodynamics do not have this, so it has no effect"),
        }
    }
    let axes = fitting(axes, compiler);

    // The order of JSBSim, which is not that of the file.
    compiler.functions.phase = Phase::BeforeAxes;
    for function in before {
        function::compile(function, &mut program, compiler);
    }
    compiler.functions.phase = Phase::Axes;
    for axis in [Drag, Side, Lift] {
        add_up(axis, &axes, &mut program, compiler);
    }
    compiler.aircraft.aerodynamics.before_torques = program.instructions.len();
    let contents = compiler.aircraft.registers.contents();
    program.forget(|register| is_force(contents[register.index()]));
    if let Some(element) = shift {
        move_point(element, &mut program, compiler);
    }
    for axis in [Roll, Pitch, Yaw] {
        add_up(axis, &axes, &mut program, compiler);
    }
    compiler.functions.phase = Phase::Other;
    let mut last = Program::default();
    for function in after {
        function::compile(function, &mut last, compiler);
    }
    let aerodynamics = &mut compiler.aircraft.aerodynamics;
    (aerodynamics.program, aerodynamics.after) = (program, last);
}

/// Whether a register changes when the forces are known.
fn is_force(content: Content) -> bool {
    let Content::View(view) = content else { return false };
    let first = Signal::AeroForceX as usize;
    matches!(view.source, Source::Signal(signal) if signal as usize >= first)
}

/// What an `axis` is.
fn axis<'a>(element: Element<'a>, compiler: &mut Compiler<'_>) -> Option<Found<'a>> {
    let report = &mut *compiler.report;
    let Some(name) = element.value("name").map(str::trim) else {
        report.error(element, "attribute 'name' is missing, such as LIFT");
        return None;
    };
    let Some(axis) = AXES.iter().find(|axis| axis.0 == name) else {
        let suggestion = report.suggest(name, AXES.iter().map(|axis| axis.0));
        let place = element.attribute("name").map_or(element.place(), |found| &found.place);
        let text = format!("there is no axis '{name}'");
        let message = Message::error(place.clone(), text).about(element.name());
        report.add(message.suggesting(suggestion));
        return None;
    };
    let Axis(_, system, _) = *axis;
    let written = element.value("frame").map(str::trim).filter(|frame| !frame.is_empty());
    let fixed = match system {
        System::Wind | System::Side => Some(AeroFrame::Wind),
        System::AxialNormal => Some(AeroFrame::Body),
        System::Xyz | System::Torques => None,
    };
    let frame = match (fixed, written) {
        (Some(fixed), _) => {
            if written.is_some() {
                let text = format!("the axis {name} has its own axes, so this has no effect");
                report.warn_at(element, "frame", text);
            }
            fixed
        }
        (None, None | Some("BODY")) => AeroFrame::Body,
        (None, Some("STABILITY")) => AeroFrame::Stability,
        (None, Some("WIND")) => AeroFrame::Wind,
        (None, Some(frame)) => {
            let text = format!("unknown axes '{frame}'; use BODY, STABILITY or WIND");
            report.error_at(element, "frame", text);
            AeroFrame::Body
        }
    };
    let size = unit(element, system == System::Torques, compiler);
    // X and Z point like drag and lift in all axes but those of the body, where they point
    // forward and down.
    let is_opposite = system == System::Xyz && frame == AeroFrame::Body && axis.2 != Side;
    let size = if is_opposite { -size } else { size };
    Some(Found { element, axis, frame, size })
}

/// How much one of the unit of an axis is in SI units.
fn unit(element: Element<'_>, is_torque: bool, compiler: &mut Compiler<'_>) -> f64 {
    let pounds = if is_torque { POUND_FORCE * FOOT } else { POUND_FORCE };
    let written = element.value("unit").map(|unit| unit.trim().to_uppercase());
    let is_si = compiler.functions.is_si;
    match (written.as_deref(), is_torque) {
        (None | Some(""), _) => {
            if is_si {
                1.0
            } else {
                pounds
            }
        }
        (Some("LBS" | "LBF"), false) | (Some("LBS*FT" | "LBSFT" | "FT*LBS"), true) => pounds,
        (Some("N"), false) | (Some("N*M"), true) if is_si => 1.0,
        (Some(unit), _) if is_si => {
            let known = if is_torque { "N*M or LBS*FT" } else { "N or LBS" };
            compiler.report.error_at(
                element,
                "unit",
                format!("unknown unit '{unit}'; use {known}"),
            );
            1.0
        }
        (Some(_), _) => {
            let text = "JSBSim takes pounds and feet whatever this says, so it has no effect";
            compiler.report.warn_at(element, "unit", text);
            pounds
        }
    }
}

/// Sorts out the axes that count, and sets the axes of forces and torques.
fn fitting<'a>(axes: Vec<Found<'a>>, compiler: &mut Compiler<'_>) -> Vec<(Found<'a>, bool)> {
    let report = &mut *compiler.report;
    let aerodynamics = &mut compiler.aircraft.aerodynamics;
    // `SIDE` alone belongs to the wind.
    let is_side = |found: &&Found<'_>| found.axis.1 == System::Side;
    let forces = || axes.iter().filter(|found| found.axis.1 != System::Torques);
    let torques = || axes.iter().filter(|found| found.axis.1 == System::Torques);
    if let Some(first) = forces().find(|found| !is_side(found)) {
        aerodynamics.force_frame = first.frame;
        for other in forces() {
            let (one, two) = (first.axis.1, other.axis.1);
            let fits = match two {
                System::Side => one != System::Xyz,
                _ => one == two && first.frame == other.frame,
            };
            if !fits {
                mixed(first, other, report);
            }
        }
    }
    if let Some(first) = torques().next() {
        aerodynamics.torque_frame = first.frame;
        if let Some(other) = torques().find(|other| other.frame != first.frame) {
            mixed(first, other, report);
        }
    }
    let last: HashMap<_, _> =
        axes.iter().enumerate().map(|(number, found)| (found.axis.0, number)).collect();
    let again = |number: usize, found: &Found<'_>| {
        last.get(found.axis.0).copied().filter(|last| *last != number)
    };
    for (number, found) in axes.iter().enumerate() {
        if let Some(last) = again(number, found) {
            let (name, place) = (found.axis.0, axes[last].element.place());
            let text =
                format!("the axis {name} is there again at {place}, and only the last one counts");
            report.warn(found.element, text);
        }
    }
    let counts: Vec<_> =
        axes.iter().enumerate().map(|(number, found)| again(number, found).is_none()).collect();
    axes.into_iter().zip(counts).collect()
}

fn mixed(first: &Found<'_>, other: &Found<'_>, report: &mut Report) {
    let text = format!(
        "{} and {} at {} do not have the same axes, so their forces would not fit together; use \
         DRAG, SIDE and LIFT, or AXIAL, SIDE and NORMAL, or X, Y and Z with one 'frame', and one \
         'frame' for ROLL, PITCH and YAW",
        other.axis.0,
        first.axis.0,
        first.element.place()
    );
    report.error(other.element, text);
}

/// Adds up the functions of one force or torque.
fn add_up(
    axis: AeroAxis,
    axes: &[(Found<'_>, bool)],
    program: &mut Program,
    compiler: &mut Compiler<'_>,
) {
    let is_torque = matches!(axis, Roll | Pitch | Yaw);
    for (found, counts) in axes.iter().filter(|(found, _)| found.axis.2 == axis) {
        let mut sums: [Option<Register>; 2] = [None; 2];
        // Those at the centre of mass come last.
        for is_at_center in [false, true] {
            for part in found.element.children() {
                match part.name() {
                    "function" => {}
                    "description" | "documentation" => continue,
                    _ => {
                        if !is_at_center {
                            compiler
                                .report
                                .warn(part, "an axis does not have this, so it has no effect");
                        }
                        continue;
                    }
                }
                if (part.value("apply_at_cg") == Some("true")) != is_at_center {
                    continue;
                }
                let value = function::compile(part, program, compiler);
                if is_torque && is_at_center {
                    let text = "a torque acts at no point, and JSBSim leaves it out with this";
                    compiler.report.warn_at(part, "apply_at_cg", text);
                    continue;
                }
                let sum = &mut sums[usize::from(is_at_center)];
                let registers = &mut compiler.aircraft.registers;
                let Some(value) = value else { continue };
                *sum = Some(match *sum {
                    Some(sum) => program.compute(registers, Operation::Add, &[sum, value]),
                    None => value,
                });
            }
        }
        if !counts {
            continue;
        }
        for (sum, is_at_center) in sums.into_iter().zip([false, true]) {
            let Some(sum) = sum else { continue };
            let registers = &mut compiler.aircraft.registers;
            let size = registers.constant(found.size);
            let value = program.compute(registers, Operation::Multiply, &[sum, size]);
            let term = AeroTerm { axis, value, is_at_center };
            compiler.aircraft.aerodynamics.terms.push(term);
        }
    }
}

/// The function that moves the reference point, as a share of the chord.
fn move_point(element: Element<'_>, program: &mut Program, compiler: &mut Compiler<'_>) {
    let Some(function) = element.children_named("function").next() else {
        compiler.report.error(element, "it needs a function");
        return;
    };
    if let Some(share) = function::compile(function, program, compiler) {
        let chord = compiler.aircraft.properties.geometry().chord;
        let registers = &mut compiler.aircraft.registers;
        let chord = registers.constant(chord);
        let shift = program.compute(registers, Operation::Multiply, &[share, chord]);
        compiler.aircraft.aerodynamics.shift = Some(shift);
    }
}

/// The smallest and the largest angle of an element, in radians.
fn limits(element: Element<'_>, report: &mut Report) -> Option<[f64; 2]> {
    let unit = super::read::unit(element, Quantity::Angle, report);
    let mut limit = |name: &str| {
        let Some(found) = element.children_named(name).next() else {
            report.error(element, format!("<{name}> is missing in it"));
            return None;
        };
        // A unit of its own is unusual, but says what it means.
        if found.value("unit").is_some() {
            return measure(found, Quantity::Angle, report);
        }
        super::read::number(found, report).map(|angle| angle * unit)
    };
    let (low, high) = (limit("min"), limit("max"));
    Some([low?, high?])
}
