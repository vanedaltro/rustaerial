//! Sensors.
//!
//! `docs/notes/jsbsim-filters-and-sensors.md` says what they do, and in which order.

use rustaerial_math::Vec3;
use rustaerial_model::aircraft::{Operation as O, Register};

use super::super::read::text;
use super::super::units::Quantity;
use super::component::Component;
use super::filters::{State, lag, product, sum, without};
use super::{Kind, name_of_step};
use crate::document::{Document, Element};

const FAIL_LOW: &str = "malfunction/fail_low";
const FAIL_HIGH: &str = "malfunction/fail_high";
const FAIL_STUCK: &str = "malfunction/fail_stuck";
/// Others can write the last one, but random numbers follow from the seed of the simulation.
const NUMBERS: &[&str] = &[FAIL_LOW, FAIL_HIGH, FAIL_STUCK, "randomseed"];

/// What a broken sensor shows. In JSBSim it is infinite, but states have only finite numbers.
const ENDLESS: f64 = 1e38;

pub(super) const KINDS: &[Kind] = &[
    Kind { name: "sensor", numbers: NUMBERS, read: sensor },
    Kind { name: "gyro", numbers: NUMBERS, read: gyro },
    Kind { name: "accelerometer", numbers: NUMBERS, read: accelerometer },
    Kind { name: "magnetometer", numbers: NUMBERS, read: magnetometer },
];

/// Names of the values along the three axes: x forward, y right and z down.
const RATES: [&str; 3] =
    ["velocities/pi-rad_sec", "velocities/qi-rad_sec", "velocities/ri-rad_sec"];
const ANGULAR_ACCELERATIONS: [&str; 3] = [
    "accelerations/pidot-rad_sec2",
    "accelerations/qidot-rad_sec2",
    "accelerations/ridot-rad_sec2",
];
const FORCES: [&str; 3] = ["forces/fbx-total-lbs", "forces/fby-total-lbs", "forces/fbz-total-lbs"];
const CENTER: [&str; 3] = ["inertia/cg-x-in", "inertia/cg-y-in", "inertia/cg-z-in"];

/// What all of them have.
const ERRORS: [&str; 6] = ["lag", "noise", "quantization", "drift_rate", "gain", "bias"];

/// Shows its input with the errors of a real sensor.
fn sensor(component: &mut Component<'_, '_, '_>) -> Option<()> {
    component.allow(&ERRORS);
    let input = component.input()?;
    show(component, input)
}

/// Measures an angular velocity.
fn gyro(component: &mut Component<'_, '_, '_>) -> Option<()> {
    allow(component, &["axis", "orientation"]);
    let axis = axis(component)?;
    let value = along(component, axis, |component, number| value(component, RATES[number]))?;
    show(component, value)
}

/// Measures what a mass feels at its place.
fn accelerometer(component: &mut Component<'_, '_, '_>) -> Option<()> {
    allow(component, &["axis", "orientation", "location"]);
    let axis = axis(component)?;
    let Some(location) = component.part("location") else {
        component.error(component.element, "it needs a <location>");
        return None;
    };
    // Like all places, it is in inches without a unit.
    let place = triplet(component, location, Quantity::Length, 0.0254)?;
    let arm = arm(component, place)?;
    let rates = each(component, RATES)?;
    let turns = each(component, ANGULAR_ACCELERATIONS)?;
    let squares = rates.map(|rate| component.compute(O::Multiply, &[rate, rate]));
    let mass = value(component, "inertia/mass-slugs")?;
    let value = along(component, axis, |component, x| {
        // The axes that follow after this one.
        let (y, z) = ((x + 1) % 3, (x + 2) % 3);
        // The force for each mass. There is none in the first run, and no mass is known.
        let force = value(component, FORCES[x])?;
        let zero = component.constant(0.0);
        let has_mass = component.compute(O::Less, &[zero, mass]);
        let felt = component.compute(O::Divide, &[force, mass]);
        let felt = component.compute(O::Choose, &[has_mass, felt, zero]);
        // The turning acceleration times the arm.
        let one = component.compute(O::Multiply, &[turns[y], arm[z]]);
        let other = component.compute(O::Multiply, &[turns[z], arm[y]]);
        // What points to the axis of the rotation.
        let across = [y, z].map(|axis| product(component, &[rates[x], rates[axis], arm[axis]]));
        let square = component.compute(O::Add, &[squares[y], squares[z]]);
        let inward = component.compute(O::Multiply, &[square, arm[x]]);
        let more = sum(component, &[felt, one, across[0], across[1]]);
        let less = component.compute(O::Add, &[other, inward]);
        Some(component.compute(O::Subtract, &[more, less]))
    })?;
    show(component, value)
}

/// Measures the magnetic field, in nT.
fn magnetometer(component: &mut Component<'_, '_, '_>) -> Option<()> {
    allow(component, &["axis", "orientation", "location"]);
    let axis = axis(component)?;
    // JSBSim wants a place, but the field is the same all over an aircraft.
    if component.part("location").is_none() {
        component.error(component.element, "it needs a <location>");
        return None;
    }
    let value = along(component, axis, |component, number| {
        // Ours has y left and z up.
        let factor = if number == 0 { 1e9 } else { -1e9 };
        Some(component.magnetic(u8::try_from(number).ok()?, factor))
    })?;
    show(component, value)
}

/// Where a place is from the centre of mass, in feet along the axes of the body.
fn arm(component: &mut Component<'_, '_, '_>, place: Vec3<f64>) -> Option<[Register; 3]> {
    let center = each(component, CENTER)?;
    let foot = component.constant(1.0 / 12.0);
    let mut number = 0;
    // The axes of the drawing point aft, right and up.
    Some(place.to_array().map(|place| {
        let place = component.constant(place / 0.0254);
        let both = [place, center[number]];
        let inputs = if number == 1 { both } else { [both[1], both[0]] };
        number += 1;
        let inches = component.compute(O::Subtract, &inputs);
        component.compute(O::Multiply, &[inches, foot])
    }))
}

// What those without an input have in common.

fn allow(component: &mut Component<'_, '_, '_>, own: &[&str]) {
    let all: Vec<_> = ERRORS.iter().chain(own).copied().collect();
    component.allow(&all);
    without(component, &["input"]);
}

/// The value of a property of the aircraft.
fn value(component: &mut Component<'_, '_, '_>, name: &str) -> Option<Register> {
    component.property_with_name(component.element, name)
}

fn each(component: &mut Component<'_, '_, '_>, names: [&str; 3]) -> Option<[Register; 3]> {
    let [x, y, z] = names.map(|name| value(component, name));
    Some([x?, y?, z?])
}

/// The part of a vector along an axis. Only the coordinates that matter are computed.
fn along<'a, 'c, 'w>(
    component: &mut Component<'a, 'c, 'w>,
    axis: Vec3<f64>,
    coordinate: impl Fn(&mut Component<'a, 'c, 'w>, usize) -> Option<Register>,
) -> Option<Register> {
    let mut parts = Vec::new();
    for (number, share) in axis.to_array().into_iter().enumerate() {
        if share != 0.0 {
            let (value, share) = (coordinate(component, number)?, component.constant(share));
            parts.push(component.compute(O::Multiply, &[value, share]));
        }
    }
    Some(sum(component, &parts))
}

/// The direction in which a sensor measures, in the axes of the body: x forward, y right and z
/// down.
fn axis(component: &mut Component<'_, '_, '_>) -> Option<Vec3<f64>> {
    let written = component.part("axis").map(text);
    let axis = match written.as_deref() {
        Some("X" | "x") => Vec3::new(1.0, 0.0, 0.0),
        Some("Y" | "y") => Vec3::new(0.0, 1.0, 0.0),
        Some("Z" | "z") => Vec3::new(0.0, 0.0, 1.0),
        _ => {
            let element = component.part("axis").unwrap_or(component.element);
            component.warn(element, "it needs an <axis> with X, Y or Z, so it measures along X");
            Vec3::new(1.0, 0.0, 0.0)
        }
    };
    let Some(part) = component.part("orientation") else { return Some(axis) };
    let angles = triplet(component, part, Quantity::Angle, 1.0)?;
    let [(sin_r, cos_r), (sin_p, cos_p), (sin_y, cos_y)] = angles.to_array().map(f64::sin_cos);
    // The sensor was turned by yaw, pitch and roll, so the way back begins with the roll.
    let Vec3 { x, y, z } = axis;
    let (y, z) = (y * cos_r - z * sin_r, y * sin_r + z * cos_r);
    let (x, z) = (x * cos_p + z * sin_p, z * cos_p - x * sin_p);
    Some(Vec3::new(x * cos_y - y * sin_y, x * sin_y + y * cos_y, z))
}

/// Three numbers in SI units. Those that are missing are zero. `otherwise` is the size of the unit
/// of an element that names none.
fn triplet(
    component: &mut Component<'_, '_, '_>,
    element: Element<'_>,
    quantity: Quantity,
    otherwise: f64,
) -> Option<Vec3<f64>> {
    let size = match element.value("unit").map(str::trim) {
        None => Some(otherwise),
        Some(unit) => quantity.size_of(unit).or_else(|| {
            let names: Vec<_> = quantity.units().iter().map(|(name, _)| *name).collect();
            component.error(element, format!("unknown unit '{unit}'; use {}", names.join(", ")));
            None
        }),
    };
    let mut numbers = Vec3::ZERO;
    for part in element.children() {
        let number = match part.name() {
            "x" | "roll" => &mut numbers.x,
            "y" | "pitch" => &mut numbers.y,
            "z" | "yaw" => &mut numbers.z,
            _ => {
                component.warn(part, "this has only three numbers, so it has no effect");
                continue;
            }
        };
        *number = finite(component, part)?;
    }
    Some(numbers * size?)
}

/// The number that an element has, which cannot be a property.
fn finite(component: &mut Component<'_, '_, '_>, element: Element<'_>) -> Option<f64> {
    let written = text(element);
    let number = written.parse().ok().filter(|number: &f64| number.is_finite());
    if number.is_none() {
        component.error(element, format!("'{written}' is not a finite number"));
    }
    number
}

// The errors of a sensor.

/// Gives the value with the errors of the sensor to its outputs.
fn show(component: &mut Component<'_, '_, '_>, value: Register) -> Option<()> {
    let [lag_rate, drift, gain, bias] =
        ["lag", "drift_rate", "gain", "bias"].map(|name| component.number_or(name, 0.0));
    let zero = component.constant(0.0);
    let [is_low, is_high, is_stuck] = [FAIL_LOW, FAIL_HIGH, FAIL_STUCK].map(|name| {
        let fault = component.named(name);
        component.compute(O::Less, &[zero, fault])
    });
    let state = State { is_stuck: Some(is_stuck), is_first: None };
    let mut value = value;
    // Like JSBSim, this takes zero for a number that is not there, also for the gain.
    if let Some(rate) = lag_rate.filter(|rate| *rate != 0.0) {
        let rate = component.constant(rate);
        value = lag(component, state, rate, value);
    }
    value = noisy(component, value)?;
    if let Some(rate) = drift.filter(|rate| *rate != 0.0) {
        let (memory, rate, step) =
            (component.memory(0.0), component.constant(rate), component.growth_step());
        let more = component.compute(O::Multiply, &[rate, step]);
        let drift = component.compute(O::Add, &[memory, more]);
        state.keep(component, memory, drift);
        value = component.compute(O::Add, &[value, drift]);
    }
    if let Some(gain) = gain.filter(|gain| *gain != 0.0 && *gain != 1.0) {
        let gain = component.constant(gain);
        value = component.compute(O::Multiply, &[value, gain]);
    }
    if let Some(bias) = bias.filter(|bias| *bias != 0.0) {
        let bias = component.constant(bias);
        value = component.compute(O::Add, &[value, bias]);
    }
    value = component.delayed(value, Some(is_stuck))?;
    for (is_broken, end) in [(is_low, -ENDLESS), (is_high, ENDLESS)] {
        let end = component.constant(end);
        value = component.compute(O::Choose, &[is_broken, end, value]);
    }
    value = quantized(component, value, is_stuck)?;
    value = component.limited(value);
    let last = component.memory(0.0);
    value = component.compute(O::Choose, &[is_stuck, last, value]);
    component.keep(last, value);
    component.output(value)
}

/// The value with a random number in it.
fn noisy(component: &mut Component<'_, '_, '_>, value: Register) -> Option<Register> {
    let Some(part) = component.part("noise") else { return Some(value) };
    let size = finite(component, part)?;
    if size == 0.0 {
        return Some(value);
    }
    let mut which = |name: &str, [usual, other]: [&str; 2]| {
        let written = part.value(name).map(str::trim);
        if written.is_some_and(|written| written != usual && written != other) {
            let text =
                format!("the {name} is not known, so it is {usual}; the other one is {other}");
            component.warn(part, text);
        }
        written == Some(other)
    };
    let is_added = which("variation", ["PERCENT", "ABSOLUTE"]);
    let is_normal = which("distribution", ["UNIFORM", "GAUSSIAN"]);
    // Functions have the same two: one from -1 to 1, and one with the standard deviation 1.
    let mut function = Document::new("function", part.place().clone());
    let name = if is_normal { "random" } else { "urandom" };
    function.add_element(function.root_id(), name, part.place().clone());
    let drawn = component.function(function.root())?;
    let size = component.constant(size);
    let noise = component.compute(O::Multiply, &[drawn, size]);
    Some(if is_added {
        component.compute(O::Add, &[value, noise])
    } else {
        let one = component.constant(1.0);
        let factor = component.compute(O::Add, &[one, noise]);
        component.compute(O::Multiply, &[value, factor])
    })
}

/// The value as a converter with a few bits gives it. The number of its step can have a name.
fn quantized(
    component: &mut Component<'_, '_, '_>,
    value: Register,
    is_stuck: Register,
) -> Option<Register> {
    let Some(part) = component.part("quantization") else { return Some(value) };
    let [mut bits, mut low, mut high] = [0.0, 0.0, 0.0];
    for child in part.children() {
        let number = match child.name() {
            "bits" => &mut bits,
            "min" => &mut low,
            "max" => &mut high,
            _ => {
                component.warn(
                    child,
                    "a quantization has only bits, min and max, so this has no effect",
                );
                continue;
            }
        };
        *number = finite(component, child)?;
    }
    let bits = bits.trunc();
    if bits == 0.0 {
        component.warn(part, "it needs <bits>, so it has no effect");
        return Some(value);
    }
    if !(1.0..=30.0).contains(&bits) {
        component.error(part, format!("{bits} bits are not possible; use 1 to 30"));
        return None;
    }
    if low >= high {
        component.error(part, "its <max> must be above its <min>");
        return None;
    }
    let size = component.constant((high - low) / bits.exp2());
    let (low, high) = (component.constant(low), component.constant(high));
    let value = component.compute(O::Maximum, &[value, low]);
    let value = component.compute(O::Minimum, &[value, high]);
    let above = component.compute(O::Subtract, &[value, low]);
    let steps = component.compute(O::Divide, &[above, size]);
    let steps = component.compute(O::Floor, &[steps]);
    if let Some(name) = name_of_step(part) {
        let last = component.property_with_name(part, &name)?;
        let steps = component.compute(O::Choose, &[is_stuck, last, steps]);
        component.write(part, &name, steps);
    }
    let above = component.compute(O::Multiply, &[steps, size]);
    Some(component.compute(O::Add, &[above, low]))
}
