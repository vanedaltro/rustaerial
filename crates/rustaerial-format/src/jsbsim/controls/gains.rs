//! Sums, gains and functions.

use rustaerial_model::aircraft::Operation;

use super::super::read::text;
use super::Kind;
use super::component::Component;
use crate::document::Element;

pub(super) const KINDS: &[Kind] = &[
    Kind { name: "summer", numbers: &[], read: summer },
    Kind { name: "pure_gain", numbers: &[], read: pure_gain },
    Kind { name: "scheduled_gain", numbers: &[], read: scheduled_gain },
    Kind { name: "aerosurface_scale", numbers: &[], read: scale },
    Kind { name: "fcs_function", numbers: &[], read: function },
];

/// The sum of all inputs and of `bias`, which is a number.
fn summer(component: &mut Component<'_, '_, '_>) -> Option<()> {
    component.allow(&["bias"]);
    let bias = component.number_or("bias", 0.0)?;
    let inputs = component.inputs()?;
    // Without inputs, JSBSim gives the bias alone.
    let sum = inputs.into_iter().reduce(|sum, one| component.compute(Operation::Add, &[sum, one]));
    let bias = component.constant(bias);
    let sum = sum.map_or(bias, |sum| component.compute(Operation::Add, &[sum, bias]));
    component.finish(sum)
}

/// The input times `gain`, which can be a property, and is 1 if it is not there.
fn pure_gain(component: &mut Component<'_, '_, '_>) -> Option<()> {
    component.allow(&["gain"]);
    let input = component.input()?;
    let gain = component.value_or("gain", 1.0)?;
    let value = component.compute(Operation::Multiply, &[gain, input]);
    component.finish(value)
}

/// The same, and times the value of a table.
fn scheduled_gain(component: &mut Component<'_, '_, '_>) -> Option<()> {
    component.allow(&["gain", "table"]);
    let input = component.input()?;
    let gain = component.value_or("gain", 1.0)?;
    let Some(table) = component.part("table") else {
        component.error(component.element, "it needs a <table>");
        return None;
    };
    let scheduled = component.table(table)?;
    let gain = component.compute(Operation::Multiply, &[gain, scheduled]);
    let value = component.compute(Operation::Multiply, &[gain, input]);
    component.finish(value)
}

/// Brings a command from the numbers of `domain` to those of `range`, such as the angles of a
/// surface. Zero stays zero, and each side has its own gain, unless `zero_centered` is 0.
fn scale(component: &mut Component<'_, '_, '_>) -> Option<()> {
    component.allow(&["gain", "domain", "range", "zero_centered"]);
    let input = component.input();
    let mut domain = Some((-1.0, 1.0));
    if let Some(part) = component.part("domain") {
        if let Some(ends) = ends(part) {
            domain = numbers(component, ends);
        } else {
            component.warn(part, "it needs <min> and <max>, so it has no effect");
        }
    }
    let Some(part) = component.part("range") else {
        component.error(component.element, "it needs a <range>");
        return None;
    };
    let Some(ends) = ends(part) else {
        component.error(part, "it needs <min> and <max>");
        return None;
    };
    let range = numbers(component, ends);
    let (input, (in_low, in_high), (out_low, out_high)) = (input?, domain?, range?);
    let is_centered = component
        .part("zero_centered")
        .is_none_or(|part| !matches!(text(part).as_str(), "0" | "false"));
    let mut value = if is_centered {
        // Without a domain on one side, JSBSim has no number there. Here it stays at zero.
        let side = |to: f64, from: f64| if from == 0.0 { 0.0 } else { to / from };
        let (below, above) = (side(out_low, in_low), side(out_high, in_high));
        let [below, above] = [below, above].map(|gain| component.constant(gain));
        let zero = component.constant(0.0);
        let is_below = component.compute(Operation::Less, &[input, zero]);
        let gain = component.compute(Operation::Choose, &[is_below, below, above]);
        component.compute(Operation::Multiply, &[gain, input])
    } else {
        if in_low == in_high {
            component.error(component.element, "the ends of its <domain> are the same");
            return None;
        }
        let [in_low, out_low, gain] = [in_low, out_low, (out_high - out_low) / (in_high - in_low)]
            .map(|number| component.constant(number));
        let distance = component.compute(Operation::Subtract, &[input, in_low]);
        let value = component.compute(Operation::Multiply, &[distance, gain]);
        component.compute(Operation::Add, &[out_low, value])
    };
    if let Some(gain) = component.part("gain") {
        let gain = component.value(gain)?;
        value = component.compute(Operation::Multiply, &[value, gain]);
    }
    component.finish(value)
}

/// The parts `min` and `max` of an element, if it has both.
fn ends(element: Element<'_>) -> Option<[Element<'_>; 2]> {
    let find = |name| element.children_named(name).next();
    Some([find("min")?, find("max")?])
}

fn numbers(component: &mut Component<'_, '_, '_>, ends: [Element<'_>; 2]) -> Option<(f64, f64)> {
    let [low, high] = ends.map(|end| component.number(end));
    Some((low?, high?))
}

/// The value of a function, times the first input if there is one.
fn function(component: &mut Component<'_, '_, '_>) -> Option<()> {
    component.allow(&["function"]);
    let Some(function) = component.part("function") else {
        component.error(component.element, "it needs a <function>");
        return None;
    };
    let mut value = component.function(function)?;
    if component.part("input").is_some() {
        let input = component.input()?;
        value = component.compute(Operation::Multiply, &[value, input]);
    }
    component.finish(value)
}
