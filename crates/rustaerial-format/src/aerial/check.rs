//! Compares an aerial block with the table of its elements.
//!
//! Everything is checked here, also defaults that nothing uses. What reads the
//! block afterwards can skip wrong values, because they are reported already.

use std::collections::HashMap;

use super::table::{AERIAL, DEFAULT, Entry, Field, LATER, Need, Sign, VERSION, Value};
use super::units::{self, Problem, Quantity, short};
use crate::document::{Attribute, Element, Node};
use crate::report::{Message, Report};

/// Whether this program can read the version of a block. If not, looking at the
/// rest makes no sense.
pub(super) fn has_known_version(block: Element<'_>, report: &mut Report) -> bool {
    // Without the attribute, the check of attributes reports it.
    let Some(written) = block.value("version") else { return true };
    let number = |digits: &str| {
        let is_number = digits.bytes().all(|byte| byte.is_ascii_digit());
        digits.parse::<u32>().ok().filter(|_| is_number)
    };
    let (major, minor) = written.split_once('.').unwrap_or((written, "0"));
    let (Some(major), Some(_)) = (number(major), number(minor)) else {
        report.error_at(block, "version", "attribute 'version' must be a number such as 1 or 1.2");
        return true;
    };
    if major != VERSION {
        let written = short(written);
        let text = if major > VERSION {
            format!(
                "version {written} of the block is newer than version {VERSION}, which this \
                 program reads"
            )
        } else {
            format!(
                "there is no version {written} of the block; this program reads version {VERSION}"
            )
        };
        report.error_at(block, "version", text);
    }
    major == VERSION
}

/// Reports everything that is wrong in a block without looking at other parts of
/// the model.
pub(super) fn check(block: Element<'_>, report: &mut Report) {
    let mut waiting = vec![(block, &AERIAL, false)];
    while let Some((element, entry, in_defaults)) = waiting.pop() {
        check_attributes(element, entry, in_defaults, report);
        if entry.is_foreign() {
            continue;
        }
        // Also what an `include` brings, with the `include` itself.
        let mut nodes: Vec<_> = element.nodes().collect();
        while let Some(node) = nodes.pop() {
            match node {
                Node::Text { place, .. } => {
                    let message = Message::error(place.clone(), "text has no meaning here");
                    report.add(message.about(element.name()));
                }
                Node::Element(include) if include.name() == "include" => {
                    check_include(include, report);
                    nodes.extend(include.nodes());
                }
                _ => {}
            }
        }
        let in_defaults = in_defaults || entry.name == DEFAULT.name;
        let mut first = HashMap::new();
        for child in element.children() {
            let Some(known) = entry.children.iter().find(|known| known.name == child.name()) else {
                report_unknown(child, element, entry, report);
                continue;
            };
            // A class cannot have two defaults for the same element.
            let is_single =
                known.is_single || (entry.name == DEFAULT.name && known.name != DEFAULT.name);
            if is_single && let Some(place) = first.insert(known.name, child.place()) {
                let name = element.name();
                report.error(child, format!("<{name}> can have only one, and has one at {place}"));
            }
            waiting.push((child, known, in_defaults));
        }
    }
}

/// Reading the files has reported an `include` without a file.
fn check_include(include: Element<'_>, report: &mut Report) {
    for attribute in include.attributes().iter().filter(|attribute| attribute.name != "file") {
        let text = format!("unknown attribute '{}'", attribute.name);
        report.add(Message::error(attribute.place.clone(), text).about(include.name()));
    }
}

fn report_unknown(child: Element<'_>, around: Element<'_>, entry: &Entry, report: &mut Report) {
    if let Some((_, change)) = LATER.iter().find(|(name, _)| *name == child.name())
        && entry.name == AERIAL.name
    {
        report.error(child, format!("this element is not supported yet; {change} brings it"));
        return;
    }
    let names = entry.children.iter().map(|known| known.name).chain(["include"]);
    let suggestion = report.suggest(child.name(), names);
    let text = format!("this element is unknown inside <{}>", around.name());
    let message = Message::error(child.place().clone(), text).about(child.name());
    report.add(message.suggesting(suggestion));
}

fn check_attributes(
    element: Element<'_>,
    entry: &'static Entry,
    in_defaults: bool,
    report: &mut Report,
) {
    for attribute in element.attributes() {
        let problem = if let Some(field) = entry.field(&attribute.name, in_defaults) {
            let problem = check_value(field, attribute).err();
            problem.map(|problem| Problem {
                text: format!("attribute '{}' {}", attribute.name, problem.text),
                ..problem
            })
        } else if entry.name == AERIAL.name && attribute.name.contains(':') {
            // Editors find the schema with these.
            None
        } else if entry.name == AERIAL.name && attribute.name == "xmlns" {
            // For XML, the elements would be others with the same names.
            let is_none = attribute.value.is_empty();
            (!is_none).then(|| Problem::new("the block has no XML namespace"))
        } else {
            let names = entry.fields(in_defaults).map(|field| field.name).collect();
            let text = format!("unknown attribute '{}'", attribute.name);
            Some(Problem { text, word: Some((attribute.name.clone(), names)) })
        };
        let Some(Problem { text, word }) = problem else { continue };
        let suggestion = word.and_then(|(word, words)| report.suggest(&word, words));
        let message = Message::error(attribute.place.clone(), text).about(element.name());
        report.add(message.suggesting(suggestion));
    }
    for field in entry.fields(in_defaults).filter(|field| field.need == Need::Here) {
        if element.attribute(field.name).is_none() {
            report.error(element, format!("attribute '{}' is missing", field.name));
        }
    }
}

pub(super) fn check_value(field: &Field, attribute: &Attribute) -> Result<(), Problem> {
    let value = attribute.value.as_str();
    match field.value {
        // Names are looked up when the block is read.
        Value::File if value.trim().is_empty() => Err(Problem::new("must name a file")),
        Value::File
        | Value::Version
        | Value::Name
        | Value::Class
        | Value::Battery
        | Value::Rotor
        | Value::Reference(_) => Ok(()),
        Value::Word(words) if words.contains(&value) => Ok(()),
        Value::Word(words) => {
            let all: Vec<_> = words.iter().map(|word| format!("'{word}'")).collect();
            let text = format!("must be {}", all.join(" or "));
            Err(Problem { text, word: Some((value.to_owned(), words.to_vec())) })
        }
        Value::Whole(..) => whole(field, value).map(|_| ()),
        Value::Numbers(..) | Value::Vector(..) => numbers(field, value).map(|_| ()),
        // Which unit is right depends on the sensor.
        Value::Measured(per, counts, sign) => {
            units::parse_measured(value, per, counts).and_then(|found| signed(found, sign))?;
            Ok(())
        }
    }
}

/// The whole number that an attribute gives.
pub(super) fn whole(field: &Field, value: &str) -> Result<u32, Problem> {
    let Value::Whole(least, most) = field.value else {
        return Err(Problem::new("is not a whole number"));
    };
    let found = value.trim().parse().ok().filter(|number| (least..=most).contains(number));
    found.ok_or_else(|| Problem::new(format!("must be a whole number from {least} to {most}")))
}

/// The numbers that an attribute gives, in SI units.
pub(super) fn numbers(field: &Field, value: &str) -> Result<Vec<f64>, Problem> {
    let (quantity, counts, sign): (_, &[usize], _) = match field.value {
        Value::Numbers(quantity, count, sign) => (quantity, &[count], sign),
        Value::Vector(quantity, sign) => (quantity, &[1, 3], sign),
        _ => return Err(Problem::new("is not a number")),
    };
    signed(units::parse(value, quantity, counts)?, sign)
}

/// The numbers that an attribute gives for a sensor that measures `quantity`.
pub(super) fn measured(
    field: &Field,
    value: &str,
    quantity: Quantity,
) -> Result<Vec<f64>, Problem> {
    let Value::Measured(per, counts, sign) = field.value else { return numbers(field, value) };
    signed(units::parse_per(value, quantity, per, counts)?, sign)
}

fn signed(numbers: Vec<f64>, sign: Sign) -> Result<Vec<f64>, Problem> {
    match sign {
        Sign::Positive if numbers.iter().any(|number| *number <= 0.0) => {
            Err(Problem::new("must be greater than 0"))
        }
        Sign::NotNegative if numbers.iter().any(|number| *number < 0.0) => {
            Err(Problem::new("must not be negative"))
        }
        _ => Ok(numbers),
    }
}
