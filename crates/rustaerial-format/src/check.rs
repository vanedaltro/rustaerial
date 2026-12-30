//! Compares a description with the table of known elements.
//!
//! What we do not support gives a warning here, so that the code that compiles
//! the model only has to look at what it uses.

use std::collections::{HashMap, HashSet};

use crate::document::{Attribute, Element};
use crate::known::{Attributes, Count, Known, Status};
use crate::report::{Message, Report};

/// How strictly the inside of an element is checked.
#[derive(Clone, Copy, Default)]
struct Around {
    /// The element around gave a warning, which covers what is inside.
    is_covered: bool,
    /// MuJoCo does not check attributes inside `frame` and `replicate`. Files
    /// that it accepts must load, so wrong names there only give a warning.
    is_unchecked: bool,
    /// Other programs add their own elements and attributes to files of this
    /// format, so unknown names only give a warning.
    is_extensible: bool,
}

/// Reports what is wrong or not supported in this element and inside it.
pub(crate) fn check(root: Element<'_>, known: &'static Known, report: &mut Report) {
    check_in(root, known, Around::default(), report);
}

/// The same for a format to which other programs add names of their own.
pub(crate) fn check_extensible(root: Element<'_>, known: &'static Known, report: &mut Report) {
    check_in(root, known, Around { is_extensible: true, ..Around::default() }, report);
}

/// Reports a file whose root element is not that of a model.
pub(crate) fn wrong_root(root: Element<'_>, report: &mut Report) {
    let text = match root.name() {
        "fdm_config" => "JSBSim files are not supported yet; add-jsbsim-models brings them",
        "aerial" => {
            "an aerial block is a part of a model: put it into <mujoco>, or name this file in a \
             custom text there"
        }
        name => {
            let suggestion = report.suggest(name, ["mujoco", "robot"]);
            let text = "a model begins with <mujoco>, or with <robot> in URDF";
            let message = Message::error(root.place().clone(), text).about(name);
            report.add(message.suggesting(suggestion));
            return;
        }
    };
    report.error(root, text);
}

fn check_in(root: Element<'_>, known: &'static Known, around: Around, report: &mut Report) {
    // Names of other programs that were reported. Some occur in every element.
    let mut added = HashSet::new();
    let mut waiting = vec![(root, known, around)];
    while let Some((element, known, around)) = waiting.pop() {
        if !known.is_foreign {
            let around = check_attributes(element, known, around, report);
            check_children(element, known, around, &mut waiting, &mut added, report);
        }
    }
}

/// Checks everything but the inside of an element. Returns what holds there.
fn check_attributes(
    element: Element<'_>,
    known: &'static Known,
    mut around: Around,
    report: &mut Report,
) -> Around {
    around.is_unchecked |= matches!(known.name, "frame" | "replicate");
    if !around.is_covered
        && let Some(consequence) = consequence(known.status)
    {
        report.warn(element, format!("this element {consequence}"));
        around.is_covered = true;
    }
    let is_root = element.parent().is_none();
    for attribute in element.attributes() {
        match known.attribute(&attribute.name) {
            Some(group) if !around.is_covered => {
                check_attribute(element, attribute, group, report);
            }
            Some(_) => {}
            // Names of XML namespaces. MuJoCo ignores them here.
            None if is_root && (attribute.name.contains(':') || attribute.name == "xmlns") => {}
            None => {
                let suggestion = report.suggest(&attribute.name, known.attribute_names());
                let text = format!("unknown attribute '{}'", attribute.name);
                let message = Message::error(attribute.place.clone(), text)
                    .about(element.name())
                    .suggesting(suggestion);
                let is_warning = around.is_unchecked || around.is_extensible;
                report.add(if is_warning { message.as_warning() } else { message });
            }
        }
    }

    around
}

/// Checks which elements are inside another. They still have to be checked
/// themselves.
fn check_children<'a>(
    element: Element<'a>,
    known: &'static Known,
    around: Around,
    waiting: &mut Vec<(Element<'a>, &'static Known, Around)>,
    added: &mut HashSet<&'a str>,
    report: &mut Report,
) {
    let mut once = HashMap::new();
    for child in element.children() {
        let Some(known_child) = known.child(child.name()) else {
            if around.is_extensible {
                if added.insert(child.name()) {
                    let names = known.children.iter().map(|child| child.name);
                    let suggestion = report.suggest(child.name(), names);
                    let text = "elements of this name are not read here and have no effect";
                    let message = Message::error(child.place().clone(), text).about(child.name());
                    report.add(message.suggesting(suggestion).as_warning());
                }
                continue;
            }
            let names = known.children.iter().map(|child| child.name).chain(["include"]);
            let suggestion = report.suggest(child.name(), names);
            let text = format!("this element is unknown inside <{}>", element.name());
            let message = Message::error(child.place().clone(), text).about(child.name());
            report.add(message.suggesting(suggestion));
            continue;
        };
        if known_child.count == Count::AtMostOnce
            && let Some(first) = once.insert(known_child.name, child.place())
        {
            let name = element.name();
            report.error(child, format!("<{name}> can have only one, and has one at {first}"));
        }
        waiting.push((child, known_child, around));
    }
}

fn check_attribute(
    element: Element<'_>,
    attribute: &Attribute,
    group: &Attributes,
    report: &mut Report,
) {
    let Some(consequence) = consequence(group.status) else { return };
    if attribute.value.trim().is_empty() || is_harmless(&attribute.value, group.harmless) {
        return;
    }
    let text = format!("attribute '{}' {consequence}", attribute.name);
    let message = Message::error(attribute.place.clone(), text).about(element.name());
    report.add(message.as_warning());
}

/// What the user is told, if anything.
fn consequence(status: Status) -> Option<String> {
    match status {
        Status::Used | Status::Quiet(_) => None,
        Status::Later(change) => {
            Some(format!("is not supported yet and has no effect; {change} brings it"))
        }
        Status::NotPlanned => Some("is not supported and has no effect".into()),
    }
}

/// Whether a value is one of those that change nothing.
fn is_harmless(value: &str, harmless: &str) -> bool {
    let mut parts = value.split_ascii_whitespace();
    parts.all(|part| {
        harmless.split('|').any(|allowed| {
            let same = |a: f64| allowed.parse::<f64>().is_ok_and(|b| a == b);
            part == allowed || part.parse().is_ok_and(same)
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::known::MUJOCO;
    use crate::report::Place;
    use crate::xml;

    /// The messages for what stands in `<mujoco>` in line 2 and after.
    fn messages(inside: &str) -> Vec<String> {
        let text = format!("<mujoco xmlns:a='b' a:c='d'>\n{inside}</mujoco>");
        let mut report = Report::default();
        let document = xml::parse(&text, &Place::start_of("m"), &mut report).unwrap();
        check(document.root(), &MUJOCO, &mut report);
        // This sorts them.
        let report = match report.finish(false) {
            Ok(report) => report,
            Err(error) => error.report,
        };
        report.messages().iter().map(ToString::to_string).collect()
    }

    #[test]
    fn unknown_names_are_mistakes_with_a_suggestion() {
        let found = messages(
            "<worldbody><body nmae='a'><joints/><frame><joint dampnig='1'/></frame></body>\
             </worldbody><default><joint name='a'/></default><bodyworld/>",
        );
        assert_eq!(
            found,
            [
                "m:2:18: error: <body>: unknown attribute 'nmae'; did you mean 'name'?",
                "m:2:27: error: <joints>: this element is unknown inside <body>; did you mean 'joint'?",
                "m:2:50: warning: <joint>: unknown attribute 'dampnig'; did you mean 'damping'?",
                "m:2:106: error: <joint>: unknown attribute 'name'",
                "m:2:126: error: <bodyworld>: this element is unknown inside <mujoco>",
            ]
        );
    }

    #[test]
    fn what_is_not_supported_gives_one_warning() {
        let found = messages(
            "<tendon><fixed name='a'><joint coef='1' joint='b'/></fixed></tendon>\n\
             <visual><map znear='1'/></visual>\n\
             <worldbody><body gravcomp='0.0'><joint frictionloss='0' margin='1'/></body>\n\
             <body gravcomp='1'><joint frictionloss='0.1'/></body></worldbody>",
        );
        assert_eq!(
            found,
            [
                "m:2:9: warning: <fixed>: this element is not supported yet and has no effect; \
                 add-aerial-manipulation brings it",
                "m:5:7: warning: <body>: attribute 'gravcomp' is not supported and has no effect",
                "m:5:27: warning: <joint>: attribute 'frictionloss' is not supported yet and has \
                 no effect; add-contact brings it",
            ]
        );
    }

    #[test]
    fn elements_that_occur_once_say_where_the_first_is() {
        let found = messages("<option><flag/>\n<flag/></option>");
        assert_eq!(
            found,
            ["m:3:1: error: <flag>: <option> can have only one, and has one at m:2:9"]
        );
    }
}
