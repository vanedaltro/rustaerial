//! Filters, integrators and controllers.
//!
//! `docs/notes/jsbsim-filters-and-sensors.md` has their formulas.

use rustaerial_model::aircraft::{Operation as O, Register};

use super::Kind;
use super::component::Component;
use crate::document::Element;

/// The integral of a controller. Whoever writes it sets the integral.
const INTEGRAL: &str = "initial-integrator-value";

pub(super) const KINDS: &[Kind] = &[
    Kind { name: "lag_filter", numbers: &[], read: lag_filter },
    Kind { name: "washout_filter", numbers: &[], read: washout_filter },
    Kind { name: "lead_lag_filter", numbers: &[], read: lead_lag_filter },
    Kind { name: "second_order_filter", numbers: &[], read: second_order_filter },
    Kind { name: "integrator", numbers: &[INTEGRAL], read: integrator },
    Kind { name: "pid", numbers: &[INTEGRAL], read: pid },
];

// Parts of formulas, which other components use too.

/// The sum of all.
pub(super) fn sum(component: &mut Component<'_, '_, '_>, parts: &[Register]) -> Register {
    let sum = parts.iter().copied().reduce(|sum, one| component.compute(O::Add, &[sum, one]));
    sum.unwrap_or_else(|| component.constant(0.0))
}

/// The product of all.
pub(super) fn product(component: &mut Component<'_, '_, '_>, parts: &[Register]) -> Register {
    let product =
        parts.iter().copied().reduce(|size, one| component.compute(O::Multiply, &[size, one]));
    product.unwrap_or_else(|| component.constant(1.0))
}

/// Warns about parts that other components have, but not this one.
pub(super) fn without(component: &mut Component<'_, '_, '_>, names: &[&str]) {
    for name in names {
        if let Some(part) = component.part(name) {
            let text =
                format!("a {} does not have this, so it has no effect", component.element.name());
            component.warn(part, text);
        }
    }
}

/// What holds while a component runs.
#[derive(Clone, Copy, Default)]
pub(super) struct State {
    /// While this is true, nothing in it moves.
    pub is_stuck: Option<Register>,
    /// Whether it begins at rest at its input. Otherwise it begins at zero.
    pub is_first: Option<Register>,
}

impl State {
    /// Keeps a number for the next run, unless the component is stuck.
    pub fn keep(self, component: &mut Component<'_, '_, '_>, memory: Register, value: Register) {
        let value = match self.is_stuck {
            Some(is_stuck) => component.compute(O::Choose, &[is_stuck, memory, value]),
            None => value,
        };
        component.keep(memory, value);
    }

    /// The value, or in the first run where it begins.
    pub fn begin(
        self,
        component: &mut Component<'_, '_, '_>,
        start: Register,
        value: Register,
    ) -> Register {
        match self.is_first {
            Some(is_first) => component.compute(O::Choose, &[is_first, start, value]),
            None => value,
        }
    }
}

/// A first order lag. `rate` is one divided by its time constant in seconds.
pub(super) fn lag(
    component: &mut Component<'_, '_, '_>,
    state: State,
    rate: Register,
    input: Register,
) -> Register {
    let (two, step) = (component.constant(2.0), component.step());
    let share = component.compute(O::Multiply, &[step, rate]);
    let whole = component.compute(O::Add, &[two, share]);
    let rest = component.compute(O::Subtract, &[two, share]);
    let [new, old] = [share, rest].map(|part| component.compute(O::Divide, &[part, whole]));
    let (last_input, last_output) = (component.memory(0.0), component.memory(0.0));
    let both = component.compute(O::Add, &[input, last_input]);
    let new = component.compute(O::Multiply, &[new, both]);
    let old = component.compute(O::Multiply, &[last_output, old]);
    let value = component.compute(O::Add, &[new, old]);
    let value = state.begin(component, input, value);
    state.keep(component, last_input, input);
    state.keep(component, last_output, value);
    value
}

// Filters.

/// The input of a filter, and its coefficients from `c1` on.
fn filter<const COUNT: usize>(
    component: &mut Component<'_, '_, '_>,
) -> Option<(Register, [Register; COUNT])> {
    const NAMES: [&str; 6] = ["c1", "c2", "c3", "c4", "c5", "c6"];
    component.allow(&NAMES[..COUNT]);
    without(component, &["delay"]);
    let mut coefficients = [Register::default(); COUNT];
    let mut is_right = true;
    for (name, coefficient) in NAMES.into_iter().zip(&mut coefficients) {
        let found = if let Some(part) = component.part(name) {
            component.value(part)
        } else {
            component.error(component.element, format!("it needs a <{name}>"));
            None
        };
        is_right &= found.is_some();
        *coefficient = found.unwrap_or_default();
    }
    let input = component.input()?;
    // Like JSBSim, it does not look at the input in the first run. All that it remembers is zero
    // then, and so is its output.
    let (is_first, zero) = (component.is_first(), component.constant(0.0));
    let input = component.compute(O::Choose, &[is_first, zero, input]);
    is_right.then_some((input, coefficients))
}

/// Reports coefficients that are all zero, by which the filter divides.
fn divides(component: &mut Component<'_, '_, '_>, names: &str, parts: &[Register]) -> Option<()> {
    let zero = component.constant(0.0);
    if parts.iter().all(|part| *part == zero) {
        let text = format!("it divides by zero, because {names} are zero");
        component.error(component.element, text);
        return None;
    }
    Some(())
}

/// c1 / (s + c1)
fn lag_filter(component: &mut Component<'_, '_, '_>) -> Option<()> {
    let (input, [rate]) = filter(component)?;
    let value = lag(component, State::default(), rate, input);
    component.finish(value)
}

/// s / (s + c1)
fn washout_filter(component: &mut Component<'_, '_, '_>) -> Option<()> {
    let (input, [rate]) = filter(component)?;
    let (one, zero) = (component.constant(1.0), component.constant(0.0));
    let (upper, lower) = (first_order(component, one, zero), first_order(component, one, rate));
    let value = recurrence(component, input, upper, lower);
    component.finish(value)
}

/// (c1 s + c2) / (c3 s + c4)
fn lead_lag_filter(component: &mut Component<'_, '_, '_>) -> Option<()> {
    let (input, [a, b, c, d]) = filter(component)?;
    divides(component, "<c3> and <c4>", &[c, d])?;
    let (upper, lower) = (first_order(component, a, b), first_order(component, c, d));
    let value = recurrence(component, input, upper, lower);
    component.finish(value)
}

/// (c1 s^2 + c2 s + c3) / (c4 s^2 + c5 s + c6)
fn second_order_filter(component: &mut Component<'_, '_, '_>) -> Option<()> {
    let (input, [a, b, c, d, e, f]) = filter(component)?;
    divides(component, "<c4>, <c5> and <c6>", &[d, e, f])?;
    let upper = second_order(component, [a, b, c]);
    let lower = second_order(component, [d, e, f]);
    let value = recurrence(component, input, upper, lower);
    component.finish(value)
}

/// What `a s + b` becomes with Tustin's rule, which makes 2/h (1 - z) / (1 + z) of s: the factors
/// of the value now and of the one before, both times h (1 + z).
fn first_order(component: &mut Component<'_, '_, '_>, a: Register, b: Register) -> [Register; 2] {
    let (two, step) = (component.constant(2.0), component.step());
    let fast = component.compute(O::Multiply, &[two, a]);
    let slow = component.compute(O::Multiply, &[step, b]);
    [component.compute(O::Add, &[slow, fast]), component.compute(O::Subtract, &[slow, fast])]
}

/// The same for `a s^2 + b s + c`, with a third factor for two runs before, and times the square.
fn second_order(component: &mut Component<'_, '_, '_>, [a, b, c]: [Register; 3]) -> [Register; 3] {
    let [two, four] = [2.0, 4.0].map(|number| component.constant(number));
    let step = component.step();
    let square = component.compute(O::Multiply, &[step, step]);
    let fast = component.compute(O::Multiply, &[four, a]);
    let middle = product(component, &[two, step, b]);
    let slow = component.compute(O::Multiply, &[square, c]);
    let ends = component.compute(O::Add, &[fast, slow]);
    let change = component.compute(O::Subtract, &[slow, fast]);
    [
        component.compute(O::Add, &[ends, middle]),
        component.compute(O::Multiply, &[two, change]),
        component.compute(O::Subtract, &[ends, middle]),
    ]
}

/// The output whose sum with the factors `lower` is that of the input with the factors `upper`.
/// The first factor is for now, and each other one for a run further back.
fn recurrence<const COUNT: usize>(
    component: &mut Component<'_, '_, '_>,
    input: Register,
    upper: [Register; COUNT],
    lower: [Register; COUNT],
) -> Register {
    let mut sum = component.compute(O::Multiply, &[upper[0], input]);
    let mut kept = Vec::new();
    for (upper, lower) in upper.into_iter().zip(lower).skip(1) {
        let (last_input, last_output) = (component.memory(0.0), component.memory(0.0));
        let new = component.compute(O::Multiply, &[upper, last_input]);
        let old = component.compute(O::Multiply, &[lower, last_output]);
        sum = component.compute(O::Add, &[sum, new]);
        sum = component.compute(O::Subtract, &[sum, old]);
        kept.push((last_input, last_output));
    }
    let value = component.compute(O::Divide, &[sum, lower[0]]);
    // The oldest first, because each gets what the one after it has.
    for place in (0..kept.len()).rev() {
        let (new, old) = if place == 0 { (input, value) } else { kept[place - 1] };
        component.keep(kept[place].0, new);
        component.keep(kept[place].1, old);
    }
    value
}

// Controllers.

/// The `c1` of an integrator is the `ki` of a controller, but its type is another if it has none.
fn integrator(component: &mut Component<'_, '_, '_>) -> Option<()> {
    if component.part("c1").is_none() {
        component.error(component.element, "it needs a <c1>");
        return None;
    }
    controller(component, "c1", "trap")
}

fn pid(component: &mut Component<'_, '_, '_>) -> Option<()> {
    controller(component, "ki", "ab2")
}

/// The sum of the input, its integral and its slope, each times a number. `growth` is the name of
/// the one of the integral, and `method` how it is integrated if the file does not say so.
fn controller(component: &mut Component<'_, '_, '_>, growth: &str, method: &str) -> Option<()> {
    component.allow(&["kp", "kd", "pvdot", "trigger", growth]);
    without(component, &["delay"]);
    let input = component.input()?;
    let gain = component.value_or("kp", 0.0)?;
    let trigger = match component.part("trigger") {
        Some(part) => Some(component.property(part)?),
        None => None,
    };
    let last = component.memory(0.0);
    let slope = match component.part("kd") {
        Some(part) => Some(slope(component, part, input, last)?),
        None => None,
    };
    let integral = integral(component, [growth, method], trigger, input, last)?;
    component.keep(last, input);

    let is_standard = match component.element.value("type").map(str::trim) {
        Some("standard") => true,
        None | Some("" | "ideal" | "parallel") => false,
        Some(other) => {
            let text = format!("the type '{other}' is not known, so it has no effect");
            component.warn(component.element, text);
            false
        }
    };
    let value = if is_standard {
        let all = sum(component, &[input, integral]);
        let all = slope.map_or(all, |slope| sum(component, &[all, slope]));
        component.compute(O::Multiply, &[gain, all])
    } else {
        let own = component.compute(O::Multiply, &[gain, input]);
        let all = sum(component, &[own, integral]);
        slope.map_or(all, |slope| sum(component, &[all, slope]))
    };
    component.finish(value)
}

/// How fast the input changes, or what the file gives for that, times `gain`.
fn slope(
    component: &mut Component<'_, '_, '_>,
    gain: Element<'_>,
    input: Register,
    last: Register,
) -> Option<Register> {
    let gain = component.value(gain)?;
    let slope = if let Some(part) = component.part("pvdot") {
        component.property(part)?
    } else {
        let (change, step) = (component.compute(O::Subtract, &[input, last]), component.step());
        component.compute(O::Divide, &[change, step])
    };
    Some(component.compute(O::Multiply, &[gain, slope]))
}

/// The integral of a controller after this run.
fn integral(
    component: &mut Component<'_, '_, '_>,
    [name, method]: [&str; 2],
    trigger: Option<Register>,
    input: Register,
    last: Register,
) -> Option<Register> {
    let (memory, zero) = (component.named(INTEGRAL), component.constant(0.0));
    // Below zero, it begins again.
    let is_over = trigger.map(|trigger| component.compute(O::Less, &[trigger, zero]));
    let begun = |component: &mut Component<'_, '_, '_>, value| match is_over {
        Some(is_over) => component.compute(O::Choose, &[is_over, zero, value]),
        None => value,
    };
    let mut value = begun(component, memory);
    if let Some(part) = component.part(name) {
        let gain = component.value(part)?;
        let written = part.value("type").map(str::trim).filter(|method| !method.is_empty());
        let mut factors: &[f64] = match written.unwrap_or(method) {
            "rect" => &[1.0],
            "trap" => &[0.5, 0.5],
            "ab2" => &[1.5, -0.5],
            "ab3" => &[23.0 / 12.0, -16.0 / 12.0, 5.0 / 12.0],
            _ => &[],
        };
        if factors.is_empty() {
            component.warn(part, "the type is not known, so it is ab2; use rect, trap, ab2 or ab3");
            factors = &[1.5, -0.5];
        }
        let mut inputs = vec![input, last];
        if factors.len() > 2 {
            let before = component.memory(0.0);
            inputs.push(component.compute(O::Copy, &[before]));
            let next = begun(component, last);
            component.keep(before, next);
        }
        let parts: Vec<_> = factors
            .iter()
            .zip(inputs)
            .map(|(factor, input)| {
                let factor = component.constant(*factor);
                component.compute(O::Multiply, &[factor, input])
            })
            .collect();
        let mut growth = sum(component, &parts);
        if let Some(trigger) = trigger {
            let least = component.constant(1e-6);
            let size = component.compute(O::Absolute, &[trigger]);
            let is_open = component.compute(O::Less, &[size, least]);
            growth = component.compute(O::Choose, &[is_open, growth, zero]);
        }
        let step = component.growth_step();
        component.note_integral(memory);
        let growth = product(component, &[gain, step, growth]);
        value = component.compute(O::Add, &[value, growth]);
    }
    component.keep(memory, value);
    Some(value)
}
