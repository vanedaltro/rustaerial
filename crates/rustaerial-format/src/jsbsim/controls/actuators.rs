//! Actuators.
//!
//! `docs/notes/jsbsim-controls.md` and `docs/notes/jsbsim-filters-and-sensors.md` say what they do.

use rustaerial_model::aircraft::{Operation as O, Register};

use super::super::read::text;
use super::Kind;
use super::component::Component;
use super::filters::{State, lag, product, sum, without};
use crate::document::Element;

const FAIL_ZERO: &str = "malfunction/fail_zero";
const FAIL_HARDOVER: &str = "malfunction/fail_hardover";
const FAIL_STUCK: &str = "malfunction/fail_stuck";
const SATURATED: &str = "saturated";

pub(super) const KINDS: &[Kind] = &[
    Kind {
        name: "actuator",
        numbers: &[FAIL_ZERO, FAIL_HARDOVER, FAIL_STUCK, SATURATED],
        read: actuator,
    },
    Kind { name: "linear_actuator", numbers: &[], read: linear_actuator },
];

/// Follows its input with the limits of a real one, one after the other. It can also fail.
fn actuator(component: &mut Component<'_, '_, '_>) -> Option<()> {
    component.allow(&["rate_limit", "lag", "deadband_width", "hysteresis_width", "bias"]);
    let input = component.input()?;
    let limits = component.limits();
    let none_below = |value: f64| if value < 0.0 { Err(0.0) } else { Ok(value) };
    let deadband = number_within(component, "deadband_width", 0.0, none_below)?;
    let hysteresis = number_within(component, "hysteresis_width", 0.0, none_below)?;
    let bias = component.number_or("bias", 0.0)?;

    let zero = component.constant(0.0);
    let is_zero = component.switch(FAIL_ZERO);
    let mut value = component.compute(O::Choose, &[is_zero, zero, input]);
    let is_hard_over = component.switch(FAIL_HARDOVER);
    // Without limits both ends are at zero, as in JSBSim.
    let end = match limits {
        Some((low, high, _)) => {
            let is_negative = component.compute(O::Less, &[value, zero]);
            component.compute(O::Choose, &[is_negative, low, high])
        }
        None => zero,
    };
    value = component.compute(O::Choose, &[is_hard_over, end, value]);
    // While it is stuck, nothing in it moves.
    let (is_stuck, is_first) = (component.switch(FAIL_STUCK), component.is_first());
    let state = State { is_stuck: Some(is_stuck), is_first: Some(is_first) };
    if let Some(part) = component.part("lag") {
        let rate = component.value(part)?;
        value = lag(component, state, rate, value);
    }
    value = rate_limited(component, state, value)?;
    if deadband != 0.0 {
        value = without_middle(component, 0.5 * deadband, value);
    }
    if hysteresis != 0.0 {
        value = with_hysteresis(component, state, 0.5 * hysteresis, value);
    }
    if bias != 0.0 {
        let bias = component.constant(bias);
        value = component.compute(O::Add, &[value, bias]);
    }
    value = component.delayed(value, Some(is_stuck))?;
    let last = component.memory(0.0);
    value = component.compute(O::Choose, &[is_stuck, last, value]);
    component.keep(last, value);

    let value = component.limited(value);
    if let Some((low, high, _)) = limits {
        let is_high = component.compute(O::LessOrEqual, &[high, value]);
        let is_low = component.compute(O::LessOrEqual, &[value, low]);
        // JSBSim does not count an end at zero.
        let [is_high, is_low] = [(is_high, high), (is_low, low)].map(|(is_there, end)| {
            let counts = component.is_on(end);
            component.compute(O::And, &[is_there, counts])
        });
        let is_saturated = component.compute(O::Or, &[is_high, is_low]);
        let saturated = component.named(SATURATED);
        component.keep(saturated, is_saturated);
    }
    component.output(value)
}

/// The value, which moves from that of the run before by at most `rate_limit` a second. With a
/// `sense`, a limit is only for values that rise or only for those that fall.
fn rate_limited(
    component: &mut Component<'_, '_, '_>,
    state: State,
    input: Register,
) -> Option<Register> {
    let limits: Vec<_> = component.element.children_named("rate_limit").collect();
    if limits.is_empty() {
        return Some(input);
    }
    let (mut rising, mut falling) = (None, None);
    for limit in limits {
        let value = component.value(limit)?;
        match limit.value("sense").map(str::trim) {
            None => (rising, falling) = (Some(value), Some(value)),
            Some(sense) if sense.starts_with("incr") => rising = Some(value),
            Some(sense) if sense.starts_with("decr") => falling = Some(value),
            Some(_) => {
                let text = "the sense is not known, so this has no effect; use incr or decr";
                component.warn(limit, text);
            }
        }
    }
    let (step, last) = (component.step(), component.memory(0.0));
    let change = component.compute(O::Subtract, &[input, last]);
    let mut value = input;
    if let Some(rate) = rising {
        let most = component.compute(O::Multiply, &[step, rate]);
        let is_fast = component.compute(O::Less, &[most, change]);
        let highest = component.compute(O::Add, &[last, most]);
        value = component.compute(O::Choose, &[is_fast, highest, value]);
    }
    if let Some(rate) = falling {
        let most = component.compute(O::Multiply, &[step, rate]);
        let minus = component.constant(-1.0);
        let least = component.compute(O::Multiply, &[most, minus]);
        let is_fast = component.compute(O::Less, &[change, least]);
        let lowest = component.compute(O::Add, &[last, least]);
        value = component.compute(O::Choose, &[is_fast, lowest, value]);
    }
    let value = state.begin(component, input, value);
    state.keep(component, last, value);
    Some(value)
}

/// Zero near zero, and nearer to it by this much elsewhere.
fn without_middle(component: &mut Component<'_, '_, '_>, half: f64, input: Register) -> Register {
    let (zero, half) = (component.constant(0.0), component.constant(half));
    let above = component.compute(O::Subtract, &[input, half]);
    let below = component.compute(O::Add, &[input, half]);
    let is_above = component.compute(O::Less, &[half, input]);
    let is_below = component.compute(O::Less, &[below, zero]);
    let value = component.compute(O::Choose, &[is_below, below, zero]);
    component.compute(O::Choose, &[is_above, above, value])
}

/// Moves only once the input is further away than this, and then stays as far behind it.
fn with_hysteresis(
    component: &mut Component<'_, '_, '_>,
    state: State,
    half: f64,
    input: Register,
) -> Register {
    let (half, last) = (component.constant(half), component.memory(0.0));
    let lowest = component.compute(O::Subtract, &[input, half]);
    let highest = component.compute(O::Add, &[input, half]);
    let value = component.compute(O::Maximum, &[last, lowest]);
    let value = component.compute(O::Minimum, &[value, highest]);
    let value = state.begin(component, input, value);
    state.keep(component, last, value);
    value
}

/// Turns an input that jumps back after each turn into one that goes on.
fn linear_actuator(component: &mut Component<'_, '_, '_>) -> Option<()> {
    component.allow(&[
        "set",
        "reset",
        "versus",
        "bias",
        "module",
        "hysteresis",
        "rate",
        "gain",
        "lag",
    ]);
    without(component, &["clipto", "delay"]);
    let input = component.input()?;
    let least = |value: f64| (value >= 0.0).then_some(value);
    let module = number_within(component, "module", 1.0, |value| least(value).ok_or(1.0))?;
    let hysteresis = number_within(component, "hysteresis", 0.1, |value| least(value).ok_or(0.0))?;
    let rate = number_within(component, "rate", 0.3, |rate| {
        if rate > 0.0 && rate <= 1.0 { Ok(rate) } else { Err(0.5) }
    })?;
    let lag_rate = number_within(component, "lag", 0.0, |value| least(value).ok_or(0.0))?;
    let gain = component.number_or("gain", 1.0)?;
    let bias = component.value_or("bias", 0.0)?;

    let [zero, one, minus, half] = [0.0, 1.0, -1.0, 0.5].map(|number| component.constant(number));
    let set = component.value_or("set", 1.0)?;
    let is_set = component.compute(O::LessOrEqual, &[half, set]);
    let reset = component.value_or("reset", 0.0)?;
    let is_reset = component.compute(O::LessOrEqual, &[half, reset]);

    // The input that it took last, and how many turns there were.
    let (taken, turns) = (component.memory(0.0), component.memory(0.0));
    let (jump, hysteresis) = (component.constant(module * rate), component.constant(hysteresis));
    let ways = match component.part("versus") {
        Some(part) => Some(ways(component, part)?),
        None => None,
    };
    let input = match &ways {
        Some(ways) => component.compute(O::Subtract, &[input, ways.zero]),
        None => input,
    };
    let change = component.compute(O::Subtract, &[input, taken]);
    let size = component.compute(O::Absolute, &[change]);
    let is_enough = component.compute(O::LessOrEqual, &[hysteresis, size]);
    let mut moves = component.compute(O::And, &[is_set, is_enough]);
    if let Some(ways) = ways {
        moves = ways.filter(component, moves, [change, size, jump], is_reset);
    }
    let is_jump = component.compute(O::LessOrEqual, &[jump, size]);
    let is_turn = component.compute(O::And, &[moves, is_jump]);
    let is_falling = component.compute(O::Less, &[change, zero]);
    let turn = component.compute(O::Choose, &[is_falling, one, minus]);
    let more = component.compute(O::Add, &[turns, turn]);
    let next_turns = component.compute(O::Choose, &[is_turn, more, turns]);
    let next_taken = component.compute(O::Choose, &[moves, input, taken]);
    let [next_taken, next_turns] = [next_taken, next_turns]
        .map(|value| component.compute(O::Choose, &[is_reset, zero, value]));
    component.keep(taken, next_taken);
    component.keep(turns, next_turns);

    let (module, gain) = (component.constant(module), component.constant(gain));
    let whole = product(component, &[module, next_turns]);
    let all = sum(component, &[bias, next_taken, whole]);
    let value = product(component, &[gain, all]);
    let mut value = component.compute(O::Choose, &[is_reset, zero, value]);
    if lag_rate > 0.0 {
        let rate = component.constant(lag_rate);
        value = lag(component, State::default(), rate, value);
    }
    component.output(value)
}

/// A number, or what JSBSim takes in its place if it is not possible.
fn number_within(
    component: &mut Component<'_, '_, '_>,
    name: &str,
    otherwise: f64,
    check: impl Fn(f64) -> Result<f64, f64>,
) -> Option<f64> {
    let value = component.number_or(name, otherwise)?;
    Some(check(value).unwrap_or_else(|instead| {
        if let Some(part) = component.part(name) {
            component.warn(part, format!("{value} is not possible here, so it is {instead}"));
        }
        instead
    }))
}

/// For a linear actuator that only moves one way.
struct Ways {
    /// Which way: 1, -1 or 0 for both.
    wanted: Register,
    /// The way of the last change that was no jump.
    last: Register,
    /// Where its input counts from. What goes the wrong way moves it.
    zero: Register,
}

fn ways(component: &mut Component<'_, '_, '_>, part: Element<'_>) -> Option<Ways> {
    let number = text(part).parse::<f64>().ok().filter(|number| number.is_finite());
    let wanted = if let Some(number) = number {
        // JSBSim leaves out what is after the point, and then compares only with 1 and -1.
        component.constant(number.trunc())
    } else {
        let value = component.value(part)?;
        let [one, zero, minus] = [1.0, 0.0, -1.0].map(|number| component.constant(number));
        let is_up = component.compute(O::LessOrEqual, &[one, value]);
        let is_down = component.compute(O::LessOrEqual, &[value, minus]);
        let wanted = component.compute(O::Choose, &[is_down, minus, zero]);
        component.compute(O::Choose, &[is_up, one, wanted])
    };
    Some(Ways { wanted, last: component.memory(0.0), zero: component.memory(0.0) })
}

impl Ways {
    /// Whether it still moves, and what it remembers.
    fn filter(
        self,
        component: &mut Component<'_, '_, '_>,
        moves: Register,
        [change, size, jump]: [Register; 3],
        is_reset: Register,
    ) -> Register {
        let [one, zero, minus] = [1.0, 0.0, -1.0].map(|number| component.constant(number));
        let is_rising = component.compute(O::Less, &[zero, change]);
        let is_falling = component.compute(O::Less, &[change, zero]);
        let way = component.compute(O::Choose, &[is_falling, minus, self.last]);
        let way = component.compute(O::Choose, &[is_rising, one, way]);
        let is_slow = component.compute(O::LessOrEqual, &[size, jump]);
        let has_way = component.compute(O::And, &[moves, is_slow]);
        let way = component.compute(O::Choose, &[has_way, way, self.last]);

        let is_free = component.compute(O::Equal, &[self.wanted, zero]);
        let is_right = component.compute(O::Equal, &[self.wanted, way]);
        let is_right = component.compute(O::Or, &[is_free, is_right]);
        let has_none = component.compute(O::Equal, &[way, zero]);
        let is_fine = component.compute(O::Or, &[is_right, has_none]);
        let moved = component.compute(O::Add, &[self.zero, change]);
        let moved = component.compute(O::Choose, &[is_fine, self.zero, moved]);
        let moved = component.compute(O::Choose, &[moves, moved, self.zero]);

        for (memory, value) in [(self.last, way), (self.zero, moved)] {
            let value = component.compute(O::Choose, &[is_reset, zero, value]);
            component.keep(memory, value);
        }
        component.compute(O::And, &[moves, is_right])
    }
}
