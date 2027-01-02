//! Switches, distributors, dead bands and kinematics.

use rustaerial_model::aircraft::{Logic, Operation as O, Register};

use super::super::read::text;
use super::component::Component;
use super::{Kind, name_of};
use crate::document::{Element, Node};

pub(super) const KINDS: &[Kind] = &[
    Kind { name: "switch", numbers: &[], read: switch },
    Kind { name: "distributor", numbers: &[], read: distributor },
    Kind { name: "deadband", numbers: &[], read: deadband },
    Kind { name: "kinematic", numbers: &[], read: kinematic },
];

/// The value of the first `test` that is true, or else that of `default`, or else zero. What is
/// wrong with a test takes its effect away, as in JSBSim.
fn switch(component: &mut Component<'_, '_, '_>) -> Option<()> {
    component.allow(&["default", "test"]);
    // All are looked at, so that one run finds every mistake.
    let mut choices = Vec::new();
    let mut is_right = true;
    for test in component.element.children_named("test") {
        let Some(value) = value_of(component, test) else { continue };
        match Condition::read(test) {
            Ok(condition) => {
                let is_true = condition.add(component);
                let value = component.value_of(test, value);
                is_right &= is_true.is_some() && value.is_some();
                choices.extend(is_true.zip(value));
            }
            Err(problem) => {
                component
                    .warn(problem.element, format!("{}; the test has no effect", problem.text));
            }
        }
    }
    let mut result = component.constant(0.0);
    if let Some(part) = component.part("default")
        && let Some(value) = value_of(component, part)
    {
        result = component.value_of(part, value)?;
    }
    if !is_right {
        return None;
    }
    for (is_true, value) in choices.into_iter().rev() {
        result = component.compute(O::Choose, &[is_true, value, result]);
    }
    let result = component.delayed(result, None)?;
    component.finish(result)
}

/// The attribute `value` of a part of a switch. Without it, the part has no effect.
fn value_of<'a>(component: &mut Component<'_, '_, '_>, part: Element<'a>) -> Option<&'a str> {
    let value = part.value("value").filter(|value| !value.trim().is_empty());
    if value.is_none() {
        component.warn(part, "it needs a value, so it has no effect");
    }
    value
}

/// Gives values to the properties of each `case` whose test is true, or that has none. If it is
/// `exclusive`, only the first test that is true counts.
fn distributor(component: &mut Component<'_, '_, '_>) -> Option<()> {
    component.allow(&["case"]);
    let is_exclusive = match component.element.value("type").map(str::trim) {
        Some("exclusive") => true,
        Some("inclusive") => false,
        _ => {
            component.error(component.element, "its type must be inclusive or exclusive");
            return None;
        }
    };
    let mut is_done: Option<Register> = None;
    for case in component.element.children_named("case") {
        let mut is_on = None;
        if let Some(test) = case.children_named("test").next() {
            let condition = Condition::read(test);
            let condition =
                condition.map_err(|problem| component.error(problem.element, problem.text)).ok()?;
            let mut is_true = condition.add(component)?;
            if is_exclusive {
                let done = is_done.unwrap_or_else(|| component.constant(0.0));
                let is_open = component.compute(O::Not, &[done]);
                is_true = component.compute(O::And, &[is_open, is_true]);
                is_done = Some(component.compute(O::Or, &[done, is_true]));
            }
            is_on = Some(is_true);
        }
        for part in case.children() {
            match part.name() {
                "property" => set(component, part, is_on),
                "test" | "description" => {}
                _ => component.warn(part, "a case does not have this, so it has no effect"),
            }
        }
    }
    Some(())
}

/// Gives a property of a distributor its value, if the condition is true.
fn set(component: &mut Component<'_, '_, '_>, part: Element<'_>, is_on: Option<Register>) {
    let Some(written) = part.value("value") else {
        component.error(part, "it needs a value");
        return;
    };
    component.reserve(part, 1);
    // JSBSim makes no property here, so something else has to define it.
    let (before, value) = (component.property(part), component.value_of(part, written));
    let (Some(before), Some(mut value)) = (before, value) else { return };
    if let Some(is_on) = is_on {
        value = component.compute(O::Choose, &[is_on, value, before]);
    }
    component.write(part, &text(part), value);
}

/// What is wrong with a condition, and where.
struct Problem<'a> {
    element: Element<'a>,
    text: String,
}

/// A `test`: conditions of which all must be true, or one. Each has a line of its own, and there
/// can be more tests within.
struct Condition<'a> {
    element: Element<'a>,
    is_any: bool,
    lines: Vec<(&'a str, Comparison, &'a str)>,
    inner: Vec<Condition<'a>>,
}

/// An operation that compares two numbers.
struct Comparison {
    operation: O,
    is_swapped: bool,
    is_opposite: bool,
}

impl Comparison {
    fn named(name: &str) -> Option<Self> {
        let (operation, is_swapped, is_opposite) = match name {
            "==" | "eq" | "EQ" => (O::Equal, false, false),
            "!=" | "ne" | "NE" => (O::Equal, false, true),
            "<" | "lt" | "LT" => (O::Less, false, false),
            "<=" | "le" | "LE" => (O::LessOrEqual, false, false),
            ">" | "gt" | "GT" => (O::Less, true, false),
            ">=" | "ge" | "GE" => (O::LessOrEqual, true, false),
            _ => return None,
        };
        Some(Self { operation, is_swapped, is_opposite })
    }
}

impl<'a> Condition<'a> {
    /// Reads it without looking at the names in it.
    fn read(element: Element<'a>) -> Result<Self, Problem<'a>> {
        let problem = |element, text: String| Err(Problem { element, text });
        let is_any = match element.value("logic").map(str::trim) {
            None | Some("" | "AND") => false,
            Some("OR") => true,
            Some(other) => {
                return problem(
                    element,
                    format!("the logic '{other}' is not known; use AND or OR"),
                );
            }
        };
        let (mut lines, mut inner) = (Vec::new(), Vec::new());
        for node in element.nodes() {
            match node {
                Node::Comment(_) => {}
                Node::Element(part) if part.name() == element.name() => {
                    inner.push(Self::read(part)?);
                }
                Node::Element(part) => {
                    return problem(part, "only tests can be in a test".to_owned());
                }
                Node::Text { text, .. } => {
                    for line in text.lines().map(str::trim).filter(|line| !line.is_empty()) {
                        // Only spaces count, as in JSBSim.
                        let words = line.split(' ').map(str::trim);
                        let words: Vec<_> = words.filter(|word| !word.is_empty()).collect();
                        let &[first, name, second] = words.as_slice() else {
                            let text = format!(
                                "'{line}' is not a condition; write each in its own line with \
                                 spaces, as in 'gear/gear-pos-norm gt 0.5'"
                            );
                            return problem(element, text);
                        };
                        let Some(comparison) = Comparison::named(name) else {
                            let text =
                                format!("'{name}' does not compare; use eq, ne, lt, le, gt or ge");
                            return problem(element, text);
                        };
                        lines.push((first, comparison, second));
                    }
                }
            }
        }
        if lines.is_empty() && inner.is_empty() {
            return problem(element, "there is no condition in it".to_owned());
        }
        Ok(Self { element, is_any, lines, inner })
    }

    /// Adds its operations, and gives whether it is true.
    fn add(&self, component: &mut Component<'_, '_, '_>) -> Option<Register> {
        for attribute in self.element.attributes() {
            if !matches!(&*attribute.name, "name" | "logic" | "value") {
                let text = format!("a test has no '{}', so that has no effect", attribute.name);
                component.warn(self.element, text);
            }
        }
        component.reserve(self.element, self.lines.len() + 1)?;
        let mut all = Vec::with_capacity(self.lines.len() + self.inner.len());
        for (first, comparison, second) in &self.lines {
            let first = component.property_with_name(self.element, first);
            let second = component.value_of(self.element, second);
            all.push(first.zip(second).map(|(first, second)| {
                let inputs = if comparison.is_swapped { [second, first] } else { [first, second] };
                let is_true = component.compute(comparison.operation, &inputs);
                if comparison.is_opposite { component.compute(O::Not, &[is_true]) } else { is_true }
            }));
        }
        for inner in &self.inner {
            all.push(inner.add(component));
        }
        let all: Option<Vec<_>> = all.into_iter().collect();
        let both = if self.is_any { O::Or } else { O::And };
        all?.into_iter().reduce(|one, other| component.compute(both, &[one, other]))
    }
}

/// By how much the input is outside of a band around zero that is `width` wide, times `gain`.
fn deadband(component: &mut Component<'_, '_, '_>) -> Option<()> {
    component.allow(&["width", "gain"]);
    let input = component.input()?;
    let width = component.value_or("width", 0.0)?;
    let gain = component.number_or("gain", 1.0)?;
    let [half, gain] = [0.5, gain].map(|number| component.constant(number));
    let half = component.compute(O::Multiply, &[width, half]);
    let value = component.compute(O::Logic(Logic::Outside), &[input, half]);
    let value = component.compute(O::Multiply, &[value, gain]);
    component.finish(value)
}

/// Follows its input through the positions of `traverse`, with a time for each part of the way.
/// It goes on from what its first output has, so others can move it too.
fn kinematic(component: &mut Component<'_, '_, '_>) -> Option<()> {
    component.allow(&["noscale", "traverse"]);
    let input = component.input();
    let Some(traverse) = component.part("traverse") else {
        component.error(component.element, "it needs a <traverse>");
        return None;
    };
    let (positions, times) = settings(component, traverse)?;
    let (first, last) = (*positions.first()?, *positions.last()?);
    let mut goal = input?;
    if component.part("noscale").is_none() {
        goal = component.compute(O::Multiply, &[goal, last]);
    }
    goal = component.compute(O::Logic(Logic::Limit), &[goal, first, last]);

    let output = component.part("output").map(text).or_else(|| name_of(component.element));
    // Without any, it has to remember that itself.
    let memory = output.is_none().then(|| component.memory(0.0));
    let start = match output {
        Some(name) => component.property_with_name(component.element, &name)?,
        None => memory?,
    };
    let count = u32::try_from(positions.len()).ok()?;
    let row: Vec<_> = [component.step()].into_iter().chain(positions).chain(times).collect();
    let row = component.row(&row);
    let value = component.compute(O::Logic(Logic::Travel(count)), &[goal, start, row]);
    let value = component.limited(value);
    if let Some(memory) = memory {
        component.keep(memory, value);
    }
    component.output(value)
}

/// The positions of a kinematic, and the times to each from the one before.
fn settings(
    component: &mut Component<'_, '_, '_>,
    traverse: Element<'_>,
) -> Option<(Vec<Register>, Vec<Register>)> {
    let settings: Vec<_> = traverse.children_named("setting").collect();
    if settings.len() < 2 {
        component.error(traverse, "it needs at least two <setting> elements");
        return None;
    }
    component.reserve(traverse, settings.len())?;
    let (mut positions, mut times) = (Vec::new(), Vec::new());
    let (mut before, mut is_right) = (f64::NEG_INFINITY, true);
    for setting in settings {
        let mut read = |name: &str| {
            let part = setting.children_named(name).next();
            if part.is_none() {
                component.error(setting, format!("it needs a <{name}>"));
            }
            component.number(part?)
        };
        let (Some(position), Some(time)) = (read("position"), read("time")) else {
            is_right = false;
            continue;
        };
        if position < before {
            component.error(setting, "its position is below that of the setting before");
            is_right = false;
        }
        before = position;
        positions.push(component.constant(position));
        times.push(component.constant(time));
    }
    is_right.then_some((positions, times))
}
