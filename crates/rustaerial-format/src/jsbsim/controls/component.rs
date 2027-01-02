//! What all components of control systems have in common: inputs, parameters, memory, limits,
//! delays and outputs.

use rustaerial_model::aircraft::{
    Age, ControlSpec, GroundValue, Logic, Missing, Operation, Register, Source, Timed, View,
};

use super::super::read::{first, number, text};
use super::super::{Compiler, function, table};
use super::{expression, function_value, name_of};
use crate::document::Element;
use crate::memory;

/// How many bytes a component needs besides its parts, estimated from above.
const COMPONENT: usize = 6000;
/// The same for each element in it.
const PART: usize = 1500;
/// For each number of a delay: in the description, the model, and a copy.
const DELAYED: usize = 250;

/// A component that is being read. Its methods add operations to the control system.
///
/// Those that return an `Option` report what is wrong and then give `None`.
pub(super) struct Component<'a, 'c, 'w> {
    /// Its element.
    pub element: Element<'a>,
    compiler: &'w mut Compiler<'c>,
}

impl<'a, 'c, 'w> Component<'a, 'c, 'w> {
    /// `None` if there is not enough memory for it.
    pub fn new(element: Element<'a>, compiler: &'w mut Compiler<'c>) -> Option<Self> {
        let size = COMPONENT + PART * element.children().count();
        if let Err(problem) = memory::reserve(compiler.files, size, 1) {
            compiler.report.error(element, problem);
            return None;
        }
        Some(Self { element, compiler })
    }

    /// The first element in it with this name.
    pub fn part(&self, name: &str) -> Option<Element<'a>> {
        first(&self.element.children().collect::<Vec<_>>(), name)
    }

    /// Warns about elements that no component has, and that are not among `own`.
    pub fn allow(&mut self, own: &[&str]) {
        const ALWAYS: [&str; 7] =
            ["input", "output", "clipto", "init", "description", "documentation", "delay"];
        for part in self.element.children() {
            if !own.contains(&part.name()) && !ALWAYS.contains(&part.name()) {
                let name = self.element.name();
                let article = if name.starts_with(['a', 'i']) { "an" } else { "a" };
                let text = format!("{article} {name} does not have this, so it has no effect");
                self.warn(part, text);
            }
        }
    }

    /// Asks for the memory of this many parts more, for a component that can have many of them
    /// further inside. `None` if there is not enough, which is reported.
    pub fn reserve(&mut self, element: Element<'_>, parts: usize) -> Option<()> {
        let asked = memory::reserve(self.compiler.files, parts, PART);
        asked.map_err(|problem| self.error(element, problem)).ok()
    }

    pub fn error(&mut self, element: Element<'_>, text: impl Into<String>) {
        self.compiler.report.error(element, text);
    }

    pub fn warn(&mut self, element: Element<'_>, text: impl Into<String>) {
        self.compiler.report.warn(element, text);
    }

    // Values.

    /// All inputs, in the order of the file.
    pub fn inputs(&mut self) -> Option<Vec<Register>> {
        // All are looked at, so that one run finds every mistake.
        let inputs: Vec<_> = self.element.children_named("input").collect();
        let values: Vec<_> = inputs.into_iter().map(|input| self.property(input)).collect();
        values.into_iter().collect()
    }

    /// The only input. Others have no effect, as in JSBSim.
    pub fn input(&mut self) -> Option<Register> {
        let inputs: Vec<_> = self.element.children_named("input").collect();
        let Some(input) = inputs.first() else {
            self.error(self.element, "it needs an <input>");
            return None;
        };
        if let Some(second) = inputs.get(1) {
            self.warn(*second, "only the first input counts");
        }
        self.property(*input)
    }

    /// The value of the property that an element names, maybe with a minus before it.
    pub fn property(&mut self, element: Element<'_>) -> Option<Register> {
        let written = text(element);
        self.property_with_name(element, &written)
    }

    /// The same for a name that does not stand alone in its element.
    pub fn property_with_name(&mut self, element: Element<'_>, written: &str) -> Option<Register> {
        let (is_negative, name) = match written.trim().strip_prefix('-') {
            Some(name) => (true, name),
            None => (false, written.trim()),
        };
        let value = function::in_controls(element, name, self.compiler)?;
        Some(if is_negative {
            let minus = self.constant(-1.0);
            self.compute(Operation::Multiply, &[value, minus])
        } else {
            value
        })
    }

    /// A number or the value of a property, whichever an element has.
    pub fn value(&mut self, element: Element<'_>) -> Option<Register> {
        let written = text(element);
        self.value_of(element, &written)
    }

    /// The same for a text of this element, such as that of an attribute.
    pub fn value_of(&mut self, element: Element<'_>, written: &str) -> Option<Register> {
        match written.trim().parse::<f64>() {
            Ok(value) if value.is_finite() => Some(self.constant(value)),
            Ok(_) => {
                self.error(element, format!("'{written}' is not a finite number"));
                None
            }
            Err(_) if written.trim().is_empty() => {
                self.error(element, "a number or the name of a property is missing in it");
                None
            }
            Err(_) => self.property_with_name(element, written),
        }
    }

    /// The value of the part with this name, or else this number.
    pub fn value_or(&mut self, name: &str, otherwise: f64) -> Option<Register> {
        match self.part(name) {
            Some(part) => self.value(part),
            None => Some(self.constant(otherwise)),
        }
    }

    /// The number in an element, which cannot be a property.
    pub fn number(&mut self, element: Element<'_>) -> Option<f64> {
        number(element, self.compiler.report)
    }

    /// The number of the part with this name, which cannot be a property, or else this one.
    pub fn number_or(&mut self, name: &str, otherwise: f64) -> Option<f64> {
        match self.part(name) {
            Some(part) => self.number(part),
            None => Some(otherwise),
        }
    }

    /// The value of a `function` in it. Names in it get theirs too.
    pub fn function(&mut self, element: Element<'_>) -> Option<Register> {
        function_value(element, self.compiler)
    }

    /// The value of a `table` with an `independentVar`.
    pub fn table(&mut self, element: Element<'_>) -> Option<Register> {
        let inputs: Vec<_> = element.children_named("independentVar").collect();
        let inputs: Vec<_> = inputs.into_iter().map(|input| self.property(input)).collect();
        let inputs: Option<Vec<_>> = inputs.into_iter().collect();
        expression(self.compiler, |program, compiler| {
            table::compile(element, inputs.as_deref(), false, program, compiler)
        })
    }

    // Operations.

    /// A register with a number that never changes.
    pub fn constant(&mut self, value: f64) -> Register {
        self.compiler.aircraft.registers.constant(value)
    }

    /// Adds an operation and gives its result.
    pub fn compute(&mut self, operation: Operation, inputs: &[Register]) -> Register {
        let aircraft = &mut self.compiler.aircraft;
        aircraft.control.compute(&mut aircraft.registers, operation, inputs)
    }

    /// Puts values into registers in a row, for an operation with many inputs, and gives the first.
    pub fn row(&mut self, values: &[Register]) -> Register {
        let aircraft = &mut self.compiler.aircraft;
        aircraft.registers.row(&mut aircraft.control.program, values)
    }

    /// The magnetic field now, along the body axis x forward, y left or z up with this number.
    /// `factor` is one tesla in the unit that it gets.
    pub fn magnetic(&mut self, axis: u8, factor: f64) -> Register {
        let aircraft = &mut self.compiler.aircraft;
        let view = View { source: Source::Magnetic(axis), factor, takes_size: false };
        aircraft.control.read(&mut aircraft.registers, view, Age::Now)
    }

    /// The time in seconds from one run of this component to the next. It is the same in the
    /// first runs, as in JSBSim.
    pub fn step(&mut self) -> Register {
        self.check_time();
        ControlSpec::step(&mut self.compiler.aircraft.registers, self.compiler.controls.rate)
    }

    /// The same for what adds up over time without end, such as an integral.
    pub fn growth_step(&mut self) -> Register {
        self.check_time();
        ControlSpec::growth_step(&mut self.compiler.aircraft.registers, self.compiler.controls.rate)
    }

    /// Notes that one of its numbers is an integral.
    pub fn note_integral(&mut self, memory: Register) {
        self.compiler.aircraft.control.note_integral(memory);
    }

    /// Warns where time in JSBSim is another one than here.
    fn check_time(&mut self) {
        if std::mem::take(&mut self.compiler.controls.is_below_one) {
            let text = "the execrate of its channel is below 1, which means 1 here; in JSBSim, time \
                        would stand still or run back in it";
            self.warn(self.element, text);
        }
    }

    // Memory.

    /// A number that the component keeps from one run to the next, and that begins with `start`.
    /// The register has the new number as soon as [`keep`](Self::keep) gave it one.
    pub fn memory(&mut self, start: f64) -> Register {
        let aircraft = &mut self.compiler.aircraft;
        aircraft.control.remember(&mut aircraft.registers, start)
    }

    /// Gives a new number to a memory, or to one of its [named](Self::named) numbers.
    pub fn keep(&mut self, memory: Register, value: Register) {
        self.compiler.aircraft.control.write_slot(memory, value);
    }

    /// Whether this is the first run.
    pub fn is_first(&mut self) -> Register {
        let (memory, no) = (self.memory(1.0), self.constant(0.0));
        let is_first = self.compute(Operation::Copy, &[memory]);
        self.keep(memory, no);
        is_first
    }

    /// The number with this name below that of the component, which others can read and change.
    /// Its [`Kind`](super::Kind) must list it. A component without a name has a memory instead.
    pub fn named(&mut self, name: &str) -> Register {
        let own = name_of(self.element).map(|own| format!("{own}/{name}"));
        let view = own.and_then(|own| self.compiler.aircraft.properties.look_up(&own, &[]));
        let Some(Source::Stored(place)) = view.map(|view| view.source) else {
            return self.memory(0.0);
        };
        let aircraft = &mut self.compiler.aircraft;
        let kept = rustaerial_model::aircraft::Keeps::Stored(place);
        aircraft.control.slot(&mut aircraft.registers, kept)
    }

    /// Whether a number is not zero, as JSBSim understands a switch.
    pub fn is_on(&mut self, value: Register) -> Register {
        let zero = self.constant(0.0);
        let is_off = self.compute(Operation::Equal, &[value, zero]);
        self.compute(Operation::Not, &[is_off])
    }

    /// Whether the [named](Self::named) number is not zero.
    pub fn switch(&mut self, name: &str) -> Register {
        let value = self.named(name);
        self.is_on(value)
    }

    // The end of a component.

    /// The value after the `delay` of the component, if it has one. JSBSim has it only in some.
    /// Nothing moves in it while `is_held` is not zero.
    pub fn delayed(&mut self, value: Register, is_held: Option<Register>) -> Option<Register> {
        let Some(part) = self.part("delay") else { return Some(value) };
        let written = text(part);
        let delay = match written.parse::<f64>() {
            Ok(delay) => delay,
            Err(_) => self.start_of(part, &written)?,
        };
        let (timestep, rate) = (self.compiler.timestep, self.compiler.controls.rate);
        let is_time = match part.value("type").map(str::trim) {
            Some("frames") => false,
            None | Some("time") => true,
            Some(other) => {
                let text = format!("the type '{other}' is not known; use time or frames");
                self.compiler.report.error_at(part, "type", text);
                return None;
            }
        };
        if is_time {
            self.check_time();
        }
        let frames = if is_time { delay / (timestep * f64::from(rate)) } else { delay };
        if !(0.0..1e15).contains(&frames) {
            self.error(part, format!("a delay of {frames} steps is not possible"));
            return None;
        }
        // Like JSBSim, this leaves out what is after the point.
        let frames = frames.floor();
        if let Err(problem) = self.compiler.aircraft.control.add_delay(frames) {
            self.error(part, problem);
            return None;
        }
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "few enough")]
        let length = frames as u32;
        // A short time can be a whole run with another timestep.
        if length == 0 && !(is_time && delay > 0.0) {
            return Some(value);
        }
        if let Err(problem) = memory::reserve(self.compiler.files, length as usize, DELAYED) {
            self.error(part, problem);
            return None;
        }
        let aircraft = &mut self.compiler.aircraft;
        let starts = vec![0.0; length as usize + 1];
        let row = aircraft.control.remember_row(&mut aircraft.registers, &starts)?;
        let is_held = is_held.unwrap_or_else(|| self.constant(0.0));
        let delayed = self.compute(Operation::Timed(Timed::Delay(length)), &[value, row, is_held]);
        if is_time {
            self.compiler.aircraft.control.note_delay(delay, timestep, rate);
        }
        Some(delayed)
    }

    /// What a property has at the start, for what has to be known while loading.
    fn start_of(&mut self, element: Element<'_>, name: &str) -> Option<f64> {
        let Compiler { aircraft, .. } = &mut *self.compiler;
        match aircraft.properties.find(name, &aircraft.ground.contacts) {
            Ok(view) => match view.source {
                Source::Stored(place) => {
                    return Some(view.of(aircraft.properties.stored()[place].start));
                }
                Source::Constant(value) => return Some(view.of(value)),
                _ => self.error(element, format!("'{name}' is not known before the flight")),
            },
            Err(Missing::Later(_) | Missing::Unknown) => {
                self.error(element, format!("nothing defines '{name}'"));
            }
        }
        None
    }

    /// The smallest and largest output, if the component has both. The third says whether what
    /// is outside comes in again on the other side. What is wrong with them is reported.
    pub fn limits(&mut self) -> Option<(Register, Register, bool)> {
        let part = self.part("clipto")?;
        let parts: Vec<_> = part.children().collect();
        let (Some(low), Some(high)) = (first(&parts, "min"), first(&parts, "max")) else {
            self.warn(part, "it needs <min> and <max>, so it has no effect");
            return None;
        };
        let (low, high) = (self.value(low), self.value(high));
        let is_cyclic = part.value("type").map(str::trim) == Some("cyclic");
        Some((low?, high?, is_cyclic))
    }

    /// The value within the limits of the component, if it has some.
    pub fn limited(&mut self, value: Register) -> Register {
        let Some((low, high, is_cyclic)) = self.limits() else { return value };
        let logic = if is_cyclic { Logic::Turn } else { Logic::Limit };
        self.compute(Operation::Logic(logic), &[value, low, high])
    }

    /// Writes the value to every output and to the name of the component.
    pub fn output(&mut self, value: Register) -> Option<()> {
        let outputs: Vec<_> = self.element.children_named("output").collect();
        let outputs = outputs.into_iter().map(|output| (output, text(output)));
        let name = name_of(self.element).map(|name| (self.element, name));
        let all: Vec<_> = outputs.chain(name).collect();
        let mut value = value;
        if all.len() > 1 && self.compiler.aircraft.control.is_slot(value) {
            // An output can be this number in another unit, and the others must not see the change.
            value = self.compute(Operation::Copy, &[value]);
        }
        let mut is_right = true;
        for (element, name) in all {
            is_right &= self.write(element, &name, value);
        }
        is_right.then_some(())
    }

    /// Writes a value to a property, which must have been declared. Returns whether it can.
    pub fn write(&mut self, element: Element<'_>, name: &str, value: Register) -> bool {
        let Compiler { aircraft, controls, .. } = &mut *self.compiler;
        let mut view = aircraft.properties.look_up(name, &aircraft.ground.contacts);
        if let Some(Source::Ground(contact, GroundValue::Steering)) = view.map(|view| view.source) {
            if aircraft.ground.contacts[contact].is_castered {
                self.warn(element, "this wheel turns by itself, so an angle for it has no effect");
                return true;
            }
            view = controls.steered.get(&contact).copied();
        }
        if name.starts_with("inertia/pointmass-") && view.is_some() {
            let text = format!("'{name}' stays as it is so far; add-engine-library changes that");
            self.warn(element, text);
            return true;
        }
        let is_written =
            view.is_some_and(|view| aircraft.control.write(&mut aircraft.registers, view, value));
        if !is_written {
            let text = if name.is_empty() {
                "the name of a property is missing in it".to_owned()
            } else {
                format!("'{name}' is computed, so a component cannot give it a value")
            };
            self.error(element, text);
        }
        is_written
    }

    /// The end of most components: the limits, then the outputs.
    pub fn finish(&mut self, value: Register) -> Option<()> {
        let value = self.limited(value);
        self.output(value)
    }
}
