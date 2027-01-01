//! Control systems: the sections `system`, `autopilot` and `flight_control`.
//! `docs/notes/jsbsim-controls.md` says in which order things run and what each means.
//!
//! Each component adds its operations to the one program of the control system. Its [`Kind`] says
//! how. To add one, write such a function with the methods of [`Component`], and put it into the
//! list of its file.

mod actuators;
mod component;
mod filters;
mod gains;
mod logic;
mod routes;
mod sensors;

use std::collections::HashMap;
use std::f64::consts::PI;

use component::Component;
use rustaerial_model::aircraft::{
    Age, AircraftSpec, GroundValue, Missing, Program, Register, Source, View, tidy,
};

use super::read::{contents, first, text};
use super::{Compiler, function};
use crate::document::Element;
use crate::report::Message;

/// A kind of component.
pub(super) struct Kind {
    /// The name of its element.
    name: &'static str,
    /// The numbers that it has below its own name, which others can read and change, such as
    /// `malfunction/fail_stuck`.
    numbers: &'static [&'static str],
    /// Adds its operations. What is wrong is reported, and then it can stop with `None`.
    read: fn(&mut Component<'_, '_, '_>) -> Option<()>,
}

/// The lists of all files.
const KINDS: [&[Kind]; 6] =
    [gains::KINDS, logic::KINDS, routes::KINDS, filters::KINDS, actuators::KINDS, sensors::KINDS];

fn kind_of(element: Element<'_>) -> Option<&'static Kind> {
    KINDS.iter().copied().flatten().find(|kind| kind.name == element.name())
}

/// What the reader of functions needs to know while it reads for a control system.
#[derive(Default)]
pub(crate) struct Scope {
    /// Whether it does. Values are then read when their turn comes, because components change
    /// them.
    pub is_open: bool,
    /// Steps between two runs of the channel.
    rate: u32,
    /// Whether the file says less than 1, and nobody was told yet what this means for time.
    is_below_one: bool,
    /// Values of functions that come later in the file, with the registers that wait for them.
    wanted: Vec<(String, Register)>,
    /// The angles of wheels that components set, by the number of the contact. Nothing else
    /// steers these.
    pub steered: HashMap<usize, View>,
    /// What gets the results of the function that is read.
    named: Vec<(View, Register)>,
}

/// The sections of control systems in the order in which JSBSim loads and runs them. Only
/// systems can be there several times.
pub(super) fn sections(root: Element<'_>) -> Vec<Element<'_>> {
    let all = |name: &'static str| root.children().filter(move |part| part.name() == name);
    all("system").chain(all("autopilot").take(1)).chain(all("flight_control").take(1)).collect()
}

/// The name of a component as a property. Without a folder, it is in that of the controls and in
/// small letters.
pub(super) fn name_of(element: Element<'_>) -> Option<String> {
    let name = element.value("name").map(str::trim).filter(|name| !name.is_empty())?;
    Some(if name.contains('/') {
        tidy(name).into_owned()
    } else {
        format!("fcs/{}", name.to_lowercase().replace(char::is_whitespace, "-"))
    })
}

/// The name of the number of the step that a sensor shows. With a folder, nothing gets it.
fn name_of_step(quantization: Element<'_>) -> Option<String> {
    quantization.value("name").filter(|name| !name.contains('/'))?;
    name_of(quantization)
}

/// Gives names to the numbers of all components, so that everything can use them, also what comes
/// before. Those that the file defines must have theirs already.
pub(super) fn declare(root: Element<'_>, compiler: &mut Compiler<'_>) {
    for section in sections(root) {
        for part in contents(section) {
            match part.name() {
                "function" => function::announce_in_controls(part, compiler),
                "channel" => {
                    declare_channel(part, compiler);
                    for element in part.children() {
                        declare_component(element, compiler);
                    }
                }
                _ => {}
            }
        }
    }
}

/// Gives a channel a switch if it has none, so that something else can take its place: what
/// switches it off writes the outputs instead. This is an extension of ours.
fn declare_channel(channel: Element<'_>, compiler: &mut Compiler<'_>) {
    if switch_of(channel).is_none()
        && let Some(name) = own_switch(channel)
    {
        compiler.aircraft.properties.define(&name, 1.0);
    }
}

/// The number that the file names for a channel: it runs only while this is not zero.
fn switch_of(channel: Element<'_>) -> Option<&str> {
    channel.value("execute").map(str::trim).filter(|name| !name.is_empty())
}

/// The name of the switch of a channel for which the file names none. Channels with the same
/// name share it.
fn own_switch(channel: Element<'_>) -> Option<String> {
    let name = channel.value("name").map(str::trim).filter(|name| !name.is_empty())?;
    let is_part = |letter: char| letter.is_alphanumeric() || letter == '_';
    let name = name.to_lowercase().replace(|letter| !is_part(letter), "-");
    Some(format!("channel/{name}/execute"))
}

fn declare_component(element: Element<'_>, compiler: &mut Compiler<'_>) {
    let Some(kind) = kind_of(element) else { return };
    function::announce_in_controls(element, compiler);
    for output in element.children_named("output") {
        give(output, &text(output), compiler);
        steer(&text(output), compiler);
    }
    if let Some(step) = first(&element.children().collect::<Vec<_>>(), "quantization")
        && let Some(name) = name_of_step(step)
    {
        give(step, &name, compiler);
    }
    let Some(name) = name_of(element) else { return };
    give(element, &name, compiler);
    for number in kind.numbers {
        compiler.aircraft.properties.define(&format!("{name}/{number}"), 0.0);
    }
}

/// Lets a number steer a wheel, if this is the name of its angle. The command of the pilot then
/// acts only through the control system.
fn steer(name: &str, compiler: &mut Compiler<'_>) {
    let Compiler { aircraft, controls, .. } = compiler;
    let view = aircraft.properties.look_up(name, &aircraft.ground.contacts);
    let Some(Source::Ground(contact, GroundValue::Steering)) = view.map(|view| view.source) else {
        return;
    };
    let wheel = &mut aircraft.ground.contacts[contact];
    if wheel.is_castered {
        return;
    }
    let own = format!("fcs/steer-order-deg[{contact}]");
    aircraft.properties.define(&own, 0.0);
    if let Some(order) = aircraft.properties.look_up(&own, &[]) {
        let in_radians = View { factor: PI / 180.0, ..order };
        wheel.steering = Some(aircraft.registers.view(in_radians));
        controls.steered.insert(contact, order);
    }
}

/// Makes a number with this name, unless there is one.
pub(super) fn give(element: Element<'_>, name: &str, compiler: &mut Compiler<'_>) {
    if name.is_empty() {
        // Whatever writes it says so.
        return;
    }
    let Compiler { aircraft, report, .. } = compiler;
    if let Err(missing) = aircraft.properties.find(name, &aircraft.ground.contacts) {
        if let Missing::Later(change) = missing {
            let text = format!("nothing uses '{name}' yet, so it has no effect; {change} does");
            report.warn(element, text);
        }
        aircraft.properties.define(name, 0.0);
    }
}

/// Reads all channels, when all names are known.
pub(super) fn read(root: Element<'_>, compiler: &mut Compiler<'_>) {
    let sections = sections(root);
    let parts: Vec<_> = sections.into_iter().flat_map(contents).collect();
    let is_of = |part: &Element<'_>, kind: &str| {
        part.name() == "function" && part.value("type").map_or("pre", str::trim) == kind
    };
    compiler.controls.is_open = true;
    pass_throttles_on(compiler);
    functions(parts.iter().filter(|part| is_of(part, "pre")), compiler);
    for part in &parts {
        match part.name() {
            "channel" => channel(*part, compiler),
            "function" | "property" | "documentation" | "description" => {}
            _ => {
                compiler.report.warn(
                    *part,
                    "a control system has only channels, functions and properties, so this has no \
                     effect",
                );
            }
        }
    }
    functions(parts.iter().filter(|part| is_of(part, "post")), compiler);
    let aircraft = &mut compiler.aircraft;
    aircraft.control.finish(&mut aircraft.registers);
    compiler.controls.is_open = false;
}

/// Lets each engine have the throttle that the pilot wants, unless a channel says something else.
fn pass_throttles_on(compiler: &mut Compiler<'_>) {
    let numbers: Vec<_> = compiler.aircraft.engines.iter().map(|engine| engine.number).collect();
    if numbers.is_empty() {
        return;
    }
    begin_channel(1, None, compiler);
    let AircraftSpec { properties, registers, control, .. } = &mut compiler.aircraft;
    for number in numbers {
        let view = |kind| properties.look_up(&format!("fcs/throttle-{kind}-norm[{number}]"), &[]);
        if let (Some(wanted), Some(reached)) = (view("cmd"), view("pos")) {
            let wanted = control.read(registers, wanted, Age::Now);
            control.write(registers, reached, wanted);
        }
    }
    control.close();
}

/// Gives the values that came later in the file to those that wait for them.
pub(super) fn settle(root: Element<'_>, compiler: &mut Compiler<'_>) {
    for (name, register) in std::mem::take(&mut compiler.controls.wanted) {
        let aircraft = &mut compiler.aircraft;
        if let Some(view) = aircraft.properties.look_up(&name, &[]) {
            aircraft.control.settle(register, view);
        } else if !compiler.report.has_errors() {
            let text = format!("the function '{name}' has no effect, so what uses it gets zero");
            compiler.report.warn(root, text);
        }
    }
}

/// Functions that run in every step, before or after the channels.
fn functions<'a>(list: impl Iterator<Item = &'a Element<'a>>, compiler: &mut Compiler<'_>) {
    let mut list = list.peekable();
    if list.peek().is_none() {
        return;
    }
    begin_channel(1, None, compiler);
    for element in list {
        function_value(*element, compiler);
    }
    compiler.aircraft.control.close();
}

fn begin_channel(rate: u32, switch: Option<Register>, compiler: &mut Compiler<'_>) {
    compiler.controls.rate = rate;
    let aircraft = &mut compiler.aircraft;
    aircraft.control.open(&mut aircraft.registers, rate, switch);
}

fn channel(element: Element<'_>, compiler: &mut Compiler<'_>) {
    for attribute in element.attributes() {
        if !matches!(&*attribute.name, "name" | "execrate" | "execute") {
            let text = "a channel does not have this attribute, so it has no effect";
            compiler.report.warn_at(element, &attribute.name, text);
        }
    }
    let rate = rate(element, compiler);
    let own = own_switch(element);
    let switch = match switch_of(element).or(own.as_deref()) {
        None => None,
        Some(name) => {
            let Some(switch) = switch(element, name, compiler) else { return };
            Some(switch)
        }
    };
    begin_channel(rate, switch, compiler);
    let written = element.value("execrate").and_then(|text| text.trim().parse::<f64>().ok());
    compiler.controls.is_below_one = written.is_some_and(|rate| rate < 1.0);
    for part in element.children() {
        component(part, compiler);
    }
    compiler.aircraft.control.close();
}

/// In how many steps a channel runs once.
fn rate(element: Element<'_>, compiler: &mut Compiler<'_>) -> u32 {
    let Some(text) = element.value("execrate").filter(|text| !text.trim().is_empty()) else {
        return 1;
    };
    match text.trim().parse::<f64>() {
        // Like JSBSim, this leaves out what is after the point, and takes at least 1.
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "as intended")]
        Ok(rate) if rate.is_finite() && rate < 1e9 => rate.max(1.0) as u32,
        _ => {
            let text = format!("'{text}' is not a number of steps");
            compiler.report.error_at(element, "execrate", text);
            1
        }
    }
}

/// The register with the number that lets a channel run.
fn switch(element: Element<'_>, name: &str, compiler: &mut Compiler<'_>) -> Option<Register> {
    let Compiler { aircraft, report, .. } = compiler;
    let found = aircraft.properties.find(name, &aircraft.ground.contacts);
    let view = match found {
        Ok(view) => view,
        Err(Missing::Later(change)) => {
            let text = format!(
                "'{name}' is not simulated yet, so the channel never runs unless it is changed; \
                 {change} brings it"
            );
            report.warn_at(element, "execute", text);
            aircraft.properties.define(name, 0.0);
            aircraft.properties.find(name, &[]).ok()?
        }
        Err(Missing::Unknown) => {
            let text = format!(
                "nothing defines '{name}', which says when the channel runs: it never does unless \
                 something changes it"
            );
            let suggestion = report.suggest(name, aircraft.properties.all_names());
            let place = element.attribute("execute").map_or(element.place(), |found| &found.place);
            let message = Message::error(place.clone(), text).about(element.name()).as_warning();
            report.add(message.suggesting(suggestion));
            aircraft.properties.define(name, 0.0);
            aircraft.properties.find(name, &[]).ok()?
        }
    };
    // Only zero matters, whatever the unit. A factor would need an operation of its own, which
    // belongs to no channel.
    let (view, age) = (View::plain(view.source), Age::of(&tidy(name)));
    Some(aircraft.control.read(&mut aircraft.registers, view, age))
}

fn component(element: Element<'_>, compiler: &mut Compiler<'_>) {
    if matches!(element.name(), "documentation" | "description") {
        return;
    }
    if let Some(kind) = kind_of(element) {
        if let Some(mut component) = Component::new(element, compiler) {
            (kind.read)(&mut component);
        }
        return;
    }
    let names = KINDS.iter().copied().flatten().map(|kind| kind.name);
    let suggestion = compiler.report.suggest(element.name(), names);
    let text = "channels do not have this component, so it has no effect";
    let message = Message::error(element.place().clone(), text).about(element.name());
    compiler.report.add(message.suggesting(suggestion).as_warning());
}

/// Adds a function to the program, and gives its value to the names that it has.
pub(super) fn function_value(
    element: Element<'_>,
    compiler: &mut Compiler<'_>,
) -> Option<Register> {
    expression(compiler, |program, compiler| function::compile(element, program, compiler))
}

/// Adds what `compile` puts into a program of its own. What it reads comes before all of it, and
/// what it names is written after all of it.
fn expression<'c>(
    compiler: &mut Compiler<'c>,
    compile: impl FnOnce(&mut Program, &mut Compiler<'c>) -> Option<Register>,
) -> Option<Register> {
    let mut program = Program::default();
    // What a template gave before can have changed.
    function::forget_templates(compiler);
    let result = compile(&mut program, compiler);
    let aircraft = &mut compiler.aircraft;
    aircraft.control.program.instructions.append(&mut program.instructions);
    for (view, register) in compiler.controls.named.drain(..) {
        aircraft.control.write(&mut aircraft.registers, view, register);
    }
    result
}

impl Scope {
    /// Notes that a function gives its value to this name.
    pub fn name(&mut self, view: View, register: Register) -> bool {
        let is_possible = matches!(view.source, Source::Stored(_)) && !view.takes_size;
        if is_possible {
            self.named.push((view, register));
        }
        is_possible
    }

    /// Notes that the value of a function of another section is needed.
    pub fn want(&mut self, name: String, register: Register) {
        self.wanted.push((name, register));
    }
}
