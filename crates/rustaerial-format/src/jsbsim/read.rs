//! Reads the numbers and texts inside elements.

use rustaerial_math::Vec3;

use super::units::Quantity;
use crate::document::{Element, Node};
use crate::report::Report;

/// What a section holds itself, and then what is in its file. If the root of that file has
/// the name of the section, what it holds belongs to the section. Otherwise it is one more
/// element in it.
pub(super) fn contents(section: Element<'_>) -> Vec<Element<'_>> {
    match section.block() {
        Some(root) if root.name() == section.name() => {
            section.children().chain(root.children()).collect()
        }
        root => section.children().chain(root).collect(),
    }
}

/// The text of an element without spaces around it.
pub(super) fn text(element: Element<'_>) -> String {
    let mut text = String::new();
    for node in element.nodes() {
        if let Node::Text { text: part, .. } = node {
            text.push_str(part);
        }
    }
    text.trim().to_owned()
}

/// The number that an element holds.
pub(super) fn number(element: Element<'_>, report: &mut Report) -> Option<f64> {
    let text = text(element);
    match text.parse::<f64>() {
        Ok(number) if number.is_finite() => Some(number),
        _ if text.is_empty() => {
            report.error(element, "a number is missing in it");
            None
        }
        _ => {
            report.error(element, format!("'{text}' is not a finite number"));
            None
        }
    }
}

/// The first element with this name. JSBSim does not look at others.
pub(super) fn first<'a>(elements: &[Element<'a>], name: &str) -> Option<Element<'a>> {
    elements.iter().find(|element| element.name() == name).copied()
}

/// How large one of the unit of an element is in SI units.
pub(super) fn unit(element: Element<'_>, quantity: Quantity, report: &mut Report) -> f64 {
    unit_or(element, quantity, quantity.units()[0].1, report)
}

/// The same, with the size of the unit that counts if the element does not name one.
pub(super) fn unit_or(
    element: Element<'_>,
    quantity: Quantity,
    first: f64,
    report: &mut Report,
) -> f64 {
    let Some(unit) = element.value("unit") else { return first };
    quantity.size_of(unit.trim()).unwrap_or_else(|| {
        let names: Vec<_> = quantity.units().iter().map(|(name, _)| *name).collect();
        let text = format!("unknown unit '{unit}'; use {}", names.join(", "));
        report.error_at(element, "unit", text);
        first
    })
}

/// The number that an element holds, in SI units.
pub(super) fn measure(
    element: Element<'_>,
    quantity: Quantity,
    report: &mut Report,
) -> Option<f64> {
    measure_or(element, quantity, quantity.units()[0].1, report)
}

/// The same, with the size of the unit that counts if the element does not name one.
pub(super) fn measure_or(
    element: Element<'_>,
    quantity: Quantity,
    first: f64,
    report: &mut Report,
) -> Option<f64> {
    let size = unit_or(element, quantity, first, report);
    number(element, report).map(|number| number * size)
}

/// The coordinates of a `location` in SI units. One that is missing is zero.
pub(super) fn location(element: Element<'_>, report: &mut Report) -> Vec3<f64> {
    // Unlike other lengths, a place without a unit is in inches.
    let size = unit_or(element, Quantity::Length, 0.0254, report);
    let mut place = Vec3::ZERO;
    for child in element.children() {
        let coordinate = match child.name() {
            "x" => &mut place.x,
            "y" => &mut place.y,
            "z" => &mut place.z,
            _ => {
                report.warn(child, "a location has only x, y and z, so this has no effect");
                continue;
            }
        };
        *coordinate = number(child, report).unwrap_or_default() * size;
    }
    place
}
