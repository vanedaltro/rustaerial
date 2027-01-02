//! Compiles functions into operations on registers. `docs/notes/jsbsim-functions.md` says
//! what they mean.

use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;
use std::rc::Rc;

use rustaerial_model::aircraft::{
    Age, GroundValue, Missing, Operation, Program, Register, Signal, Source, View, tidy,
};

use super::read::{number, text};
use super::table::{self, Table};
use super::{Compiler, controls};
use crate::document::{Element, Node, NodeId};
use crate::memory;
use crate::report::{Message, Report};

/// How much all uses of templates may have together, as [`size_of`] counts it. Each use is
/// compiled again, so a small file could ask for more than any memory has.
const MOST_IN_TEMPLATES: usize = 100_000;

/// What reading a value gives in a part of the calculation, where it differs from the value
/// of this moment.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Phase {
    /// Nothing differs.
    #[default]
    Other,
    /// The functions at the start of the aerodynamics, before JSBSim computes some values.
    BeforeAxes,
    /// The functions of the axes, while the forces along the path are zero.
    Axes,
}

/// What functions define, and what of it is compiled.
#[derive(Default)]
pub(crate) struct Names {
    /// Names that are not compiled yet.
    waiting: HashMap<String, Waiting>,
    /// Operations with a name that were compiled for a reader before their turn.
    done: HashMap<NodeId, Register>,
    templates: HashMap<String, NodeId>,
    /// What templates gave for an input, or nothing while that is being compiled.
    applied: HashMap<(NodeId, Register), Option<Register>>,
    /// How much they had, as [`size_of`] counts it.
    in_templates: usize,
    /// Whether there was not enough memory, so that nothing more is compiled.
    is_full: bool,
    /// The tables that were read, or nothing for one that is wrong. All uses of a template share
    /// them.
    pub tables: HashMap<NodeId, Option<Rc<Table>>>,
    /// Names whose functions are wrong. One message is enough: those who use them are not
    /// wrong too.
    broken: HashSet<String>,
    /// How many random numbers there are.
    randoms: u32,
    pub phase: Phase,
    /// Whether the names of values in SI units count too.
    pub is_si: bool,
}

/// A name that is not compiled yet.
#[derive(Clone, Copy)]
enum Waiting {
    /// A function that is computed when its turn comes. Who reads it before gets the value of
    /// the step before, in this register if there is a reader already.
    Turn(Option<Register>),
    /// An operation that is computed when it is read.
    AtOnce(NodeId),
    /// It is being compiled.
    Open,
}

/// Notes the names that the functions of a section define, so that others can use them before
/// they are compiled.
pub(super) fn announce(section: &[Element<'_>], compiler: &mut Compiler<'_>) {
    let mut inside: Vec<_> = section.iter().rev().map(|element| (*element, false)).collect();
    while let Some((element, is_in_function)) = inside.pop() {
        let is_function = element.name() == "function" && !is_in_function;
        let name = element.value("name").map(tidy).filter(|name| !name.is_empty());
        if is_function && element.value("type").map(str::trim) == Some("template") {
            if let Some(name) = name {
                compiler.functions.templates.insert(name.into_owned(), element.id());
            }
            continue;
        }
        // A property that the file defines gives way, but not what has another meaning.
        let mut note = |name: &str, waiting| {
            if compiler.aircraft.properties.is_free(name) {
                compiler.functions.waiting.entry(name.to_owned()).or_insert(waiting);
            }
        };
        if is_function {
            for name in name.into_iter().chain(element.value("copyto").map(tidy)) {
                note(&name, Waiting::Turn(None));
            }
        } else if let Some(name) = name
            && is_in_function
            && (known(element.name()).is_some() || is_table(element))
        {
            note(&name, Waiting::AtOnce(element.id()));
        }
        let children: Vec<_> = element.children().collect();
        let is_in_function = is_in_function || is_function;
        inside.extend(children.into_iter().rev().map(|child| (child, is_in_function)));
    }
}

/// The same for a part of a control system. Its functions give their values to numbers that stay,
/// because a channel does not run in every step.
pub(super) fn announce_in_controls(part: Element<'_>, compiler: &mut Compiler<'_>) {
    let mut inside = vec![(part, false)];
    while let Some((element, is_in_function)) = inside.pop() {
        let is_function = element.name() == "function" && !is_in_function;
        let name = element.value("name").map(tidy).filter(|name| !name.is_empty());
        if is_function && element.value("type").map(str::trim) == Some("template") {
            if let Some(name) = name {
                compiler.functions.templates.insert(name.into_owned(), element.id());
            }
            continue;
        }
        let is_named =
            is_function || is_in_function && (known(element.name()).is_some() || is_table(element));
        if let Some(name) = name.filter(|_| is_named) {
            controls::give(element, &name, compiler);
        }
        inside.extend(element.children().map(|child| (child, is_in_function || is_function)));
    }
}

/// Lets templates be compiled again for the same input, whose value can have changed.
pub(super) fn forget_templates(compiler: &mut Compiler<'_>) {
    compiler.functions.applied.clear();
}

/// The value of a name in a control system, as it is when the next operation runs.
pub(super) fn in_controls(
    element: Element<'_>,
    name: &str,
    compiler: &mut Compiler<'_>,
) -> Option<Register> {
    let key = tidy(name);
    if compiler.functions.broken.contains(&*key) {
        return None;
    }
    if compiler.functions.waiting.contains_key(&*key) {
        // A function of the forces, which come after the controls.
        let aircraft = &mut compiler.aircraft;
        let register = aircraft.control.promise(&mut aircraft.registers);
        compiler.controls.want(key.into_owned(), register);
        return Some(register);
    }
    property(element, name, compiler)
}

/// Says which names were used and never came.
pub(super) fn finish_names(root: Element<'_>, compiler: &mut Compiler<'_>) {
    let waiting = compiler.functions.waiting.drain();
    let mut left: Vec<_> = waiting
        .filter(|(_, waiting)| matches!(waiting, Waiting::Turn(Some(_))))
        .map(|(name, _)| name)
        .collect();
    left.sort_unstable();
    for name in left {
        let text = format!("the function '{name}' has no effect, so what uses it gets zero");
        compiler.report.warn(root, text);
    }
}

/// Compiles a `function` and returns the register that has its value after `program` ran.
///
/// `None` if something is wrong with it, which is reported.
pub(super) fn compile(
    function: Element<'_>,
    program: &mut Program,
    compiler: &mut Compiler<'_>,
) -> Option<Register> {
    let found =
        content(function, compiler.report).and_then(|first| value(first, program, compiler));
    let name = function.value("name").filter(|name| !name.trim().is_empty());
    let Some(register) = found else {
        compiler.functions.broken.extend(name.map(|name| tidy(name).into_owned()));
        return None;
    };
    if let Some(name) = name
        && !define(name, register, compiler)
    {
        let text = format!("the name '{}' stands for something else already", name.trim());
        compiler.report.warn_at(function, "name", text);
    }
    if let Some(name) = function.value("copyto") {
        let is_there = compiler.aircraft.properties.look_up(name, &[]).is_some();
        if !is_there || !define(name, register, compiler) {
            let text = format!("'{}' is not a property that the file defines", name.trim());
            compiler.report.error_at(function, "copyto", text);
        }
    }
    Some(register)
}

/// The value or operation that a function holds.
fn content<'a>(function: Element<'a>, report: &mut Report) -> Option<Element<'a>> {
    let mut parts = inputs_of(function);
    let Some(first) = parts.next() else {
        report.error(function, "the function is empty");
        return None;
    };
    if let Some(second) = parts.next() {
        report.error(second, "a function can hold only one value or operation");
        return None;
    }
    Some(first)
}

/// Descriptions can be anywhere.
fn inputs_of(element: Element<'_>) -> impl Iterator<Item = Element<'_>> {
    element.children().filter(|part| part.name() != "description")
}

/// Gives a name to what is in a register. Returns `false` if it stands for something else.
fn define(name: &str, register: Register, compiler: &mut Compiler<'_>) -> bool {
    let name = &*tidy(name);
    if compiler.controls.is_open {
        let Compiler { aircraft, controls, .. } = compiler;
        let view = aircraft.properties.look_up(name, &aircraft.ground.contacts);
        return view.is_some_and(|view| controls.name(view, register));
    }
    if !compiler.aircraft.properties.name_function(name, register) {
        return false;
    }
    if let Some(Waiting::Turn(Some(promised))) = compiler.functions.waiting.remove(name) {
        compiler.aircraft.registers.settle(promised, register);
    }
    true
}

/// An operation: its name, and the smallest and largest number of inputs.
struct Known(&'static str, usize, usize);

const MANY: usize = usize::MAX;

const KNOWN: &[Known] = &[
    Known("sum", 2, MANY),
    Known("product", 2, MANY),
    Known("difference", 2, MANY),
    Known("avg", 2, MANY),
    Known("min", 2, MANY),
    Known("max", 2, MANY),
    Known("and", 2, MANY),
    Known("or", 2, MANY),
    Known("quotient", 2, 2),
    Known("pow", 2, 2),
    Known("atan2", 2, 2),
    Known("fmod", 2, 2),
    Known("mod", 2, 2),
    Known("lt", 2, 2),
    Known("le", 2, 2),
    Known("gt", 2, 2),
    Known("ge", 2, 2),
    Known("eq", 2, 2),
    Known("nq", 2, 2),
    Known("not", 1, 1),
    Known("sqrt", 1, 1),
    Known("exp", 1, 1),
    Known("ln", 1, 1),
    Known("log2", 1, 1),
    Known("log10", 1, 1),
    Known("sin", 1, 1),
    Known("cos", 1, 1),
    Known("tan", 1, 1),
    Known("asin", 1, 1),
    Known("acos", 1, 1),
    Known("atan", 1, 1),
    Known("toradians", 1, 1),
    Known("todegrees", 1, 1),
    Known("abs", 1, 1),
    Known("sign", 1, 1),
    Known("floor", 1, 1),
    Known("ceil", 1, 1),
    Known("integer", 1, 1),
    Known("fraction", 1, 1),
    Known("roundmultiple", 1, 2),
    Known("ifthen", 3, 3),
    Known("switch", 2, MANY),
    Known("interpolate1d", 5, MANY),
    Known("random", 0, 0),
    Known("urandom", 0, 0),
    Known("rotation_alpha_local", 6, 6),
    Known("rotation_beta_local", 6, 6),
    Known("rotation_gamma_local", 6, 6),
    Known("rotation_bf_to_wf", 7, 7),
    Known("rotation_wf_to_bf", 7, 7),
];

/// Operations that take one input after the other. With only one, JSBSim gives that one.
const ROWS: [&str; 6] = ["sum", "product", "difference", "avg", "min", "max"];

fn known(name: &str) -> Option<&'static Known> {
    KNOWN.iter().find(|known| known.0 == name)
}

fn is_table(element: Element<'_>) -> bool {
    matches!(element.name(), "table" | "t")
}

/// Something whose inputs are not all compiled yet.
struct Open<'a> {
    kind: Kind<'a>,
    /// The inputs that are left, the first one last.
    waiting: Vec<Element<'a>>,
    inputs: Vec<Register>,
    /// Whether something is wrong with an input. The others are still looked at, so that
    /// one run finds every mistake.
    is_wrong: bool,
    /// The input of the template around it.
    argument: Option<Register>,
}

enum Kind<'a> {
    Operation(Element<'a>, &'static Known),
    Table(Element<'a>),
    /// Its only input, with the other sign if this is true.
    Same(bool),
    /// A template for this input.
    Template(NodeId, Register),
}

/// A value that is there, or what has to be compiled first.
enum Found<'a> {
    Register(Option<Register>),
    Open(Open<'a>),
}

/// Compiles a value or an operation. A list takes the place of recursion, because the
/// threads that load files can have small stacks.
fn value(
    first: Element<'_>,
    program: &mut Program,
    compiler: &mut Compiler<'_>,
) -> Option<Register> {
    let mut open: Vec<Open<'_>> = Vec::new();
    let mut next = first;
    loop {
        let argument = open.last().and_then(|around| around.argument);
        let mut found = match look_at(next, argument, program, compiler) {
            Found::Register(register) => register,
            Found::Open(mut operation) => {
                if let Some(input) = operation.waiting.pop() {
                    open.push(operation);
                    next = input;
                    continue;
                }
                finish(operation, program, compiler)
            }
        };
        // Give the result to the operation around it, which can then be complete too.
        loop {
            let Some(around) = open.last_mut() else { return found };
            match found {
                Some(register) => around.inputs.push(register),
                None => around.is_wrong = true,
            }
            if let Some(input) = around.waiting.pop() {
                next = input;
                break;
            }
            found = open.pop().and_then(|open| finish(open, program, compiler));
        }
    }
}

/// How much an element is without what is inside of its own elements: 1, and more if it has very
/// much text.
fn size_of(element: Element<'_>) -> usize {
    let sizes = element.nodes().map(|node| match node {
        Node::Text { text, .. } | Node::Comment(text) => 16 + text.len(),
        Node::Element(_) => 16,
    });
    1 + sizes.sum::<usize>() / 1000
}

/// Asks for what compiling something of this size needs. Returns `false` if it is too much, which
/// is reported once.
pub(super) fn take(
    element: Element<'_>,
    size: usize,
    is_in_template: bool,
    compiler: &mut Compiler<'_>,
) -> bool {
    let Compiler { files, report, functions, .. } = compiler;
    if functions.is_full || is_in_template && functions.in_templates > MOST_IN_TEMPLATES {
        return false;
    }
    if is_in_template {
        functions.in_templates += size;
        if functions.in_templates > MOST_IN_TEMPLATES {
            let text = format!(
                "templates are used so often that they have more than {MOST_IN_TEMPLATES} \
                 operations and inputs together"
            );
            report.error(element, text);
            return false;
        }
    }
    if let Err(problem) = memory::reserve(*files, size, memory::AIRCRAFT_PART) {
        report.error(element, problem);
        functions.is_full = true;
    }
    !functions.is_full
}

fn look_at<'a>(
    element: Element<'a>,
    argument: Option<Register>,
    program: &mut Program,
    compiler: &mut Compiler<'_>,
) -> Found<'a> {
    let is_in_template = argument.is_some();
    if !take(element, size_of(element), is_in_template, compiler) {
        return Found::Register(None);
    }
    let constants = &mut compiler.aircraft.registers;
    match element.name() {
        "value" | "v" => {
            let number = number(element, compiler.report);
            return Found::Register(number.map(|number| constants.constant(number)));
        }
        "pi" => return Found::Register(Some(constants.constant(PI))),
        "property" | "p" | "independentVar" => {
            return named(element, argument, program, compiler);
        }
        _ => {}
    }
    if let Some(register) = compiler.functions.done.get(&element.id()).copied()
        && !is_in_template
    {
        return Found::Register(Some(register));
    }
    let (kind, mut waiting): (_, Vec<_>) = if is_table(element) {
        (Kind::Table(element), element.children_named("independentVar").collect())
    } else if let Some(known) = known(element.name()) {
        (Kind::Operation(element, known), inputs_of(element).collect())
    } else {
        let others = ["value", "property", "table", "pi"];
        let names = KNOWN.iter().map(|known| known.0).chain(others);
        let suggestion = compiler.report.suggest(element.name(), names);
        let message =
            Message::error(element.place().clone(), "functions do not have this operation");
        compiler.report.add(message.about(element.name()).suggesting(suggestion));
        return Found::Register(None);
    };
    waiting.reverse();
    let inputs = Vec::with_capacity(waiting.len());
    Found::Open(Open { kind, waiting, inputs, is_wrong: false, argument })
}

/// The value of a property: one that is there, or one that has to be compiled first.
fn named<'a>(
    element: Element<'a>,
    argument: Option<Register>,
    program: &mut Program,
    compiler: &mut Compiler<'_>,
) -> Found<'a> {
    let written = text(element);
    let own = argument.filter(|_| written == "#");
    if let Some(argument) = own {
        let Some(template) = element.value("apply") else {
            return Found::Register(Some(argument));
        };
        return apply(element, &tidy(template), argument, compiler);
    }
    if written.contains('#') {
        compiler.report.error(element, "'#' stands for the input of a template, and is alone");
        return Found::Register(None);
    }
    let (is_negative, name) = match written.strip_prefix('-') {
        Some(name) => (true, name),
        None => (false, &*written),
    };
    if let Some(template) = element.value("apply") {
        if is_negative {
            compiler.report.error(element, "a name with 'apply' cannot have a minus");
            return Found::Register(None);
        }
        let input = match reading(element, name, compiler) {
            Found::Register(Some(input)) => input,
            Found::Register(None) => return Found::Register(None),
            Found::Open(_) => {
                let text = format!("'{name}' comes after this function, so 'apply' cannot use it");
                compiler.report.error(element, text);
                return Found::Register(None);
            }
        };
        return apply(element, &tidy(template), input, compiler);
    }
    match reading(element, name, compiler) {
        Found::Register(Some(register)) if is_negative => {
            Found::Register(Some(negative(register, program, compiler)))
        }
        Found::Open(open) => Found::Open(Open { kind: Kind::Same(is_negative), ..open }),
        found @ Found::Register(_) => found,
    }
}

fn negative(register: Register, program: &mut Program, compiler: &mut Compiler<'_>) -> Register {
    let registers = &mut compiler.aircraft.registers;
    let minus = registers.constant(-1.0);
    program.compute(registers, Operation::Multiply, &[register, minus])
}

/// Looks a name up, also among those that are not compiled yet.
fn reading<'a>(element: Element<'a>, name: &str, compiler: &mut Compiler<'_>) -> Found<'a> {
    if compiler.controls.is_open {
        return Found::Register(in_controls(element, name, compiler));
    }
    let key = tidy(name);
    if compiler.functions.broken.contains(&*key) {
        return Found::Register(None);
    }
    let Some(waiting) = compiler.functions.waiting.get_mut(&*key) else {
        return Found::Register(property(element, name, compiler));
    };
    match *waiting {
        Waiting::Turn(Some(promised)) => Found::Register(Some(promised)),
        Waiting::Turn(None) => {
            let promised = compiler.aircraft.registers.promise();
            *waiting = Waiting::Turn(Some(promised));
            Found::Register(Some(promised))
        }
        Waiting::AtOnce(id) => {
            *waiting = Waiting::Open;
            Found::Open(Open {
                kind: Kind::Same(false),
                waiting: element.document().element(id).into_iter().collect(),
                inputs: Vec::new(),
                is_wrong: false,
                argument: None,
            })
        }
        Waiting::Open => {
            let text = format!("'{key}' needs its own value to be computed");
            compiler.report.error(element, text);
            Found::Register(None)
        }
    }
}

fn apply<'a>(
    element: Element<'a>,
    template: &str,
    input: Register,
    compiler: &mut Compiler<'_>,
) -> Found<'a> {
    let functions = &mut compiler.functions;
    let Some(id) = functions.templates.get(template).copied() else {
        let names = functions.templates.keys().map(String::as_str);
        let suggestion = compiler.report.suggest(template, names);
        let text = format!("there is no function '{template}' with type=\"template\"");
        let place = element.attribute("apply").map_or(element.place(), |found| &found.place);
        let message = Message::error(place.clone(), text).about(element.name());
        compiler.report.add(message.suggesting(suggestion));
        return Found::Register(None);
    };
    match functions.applied.get(&(id, input)) {
        Some(Some(register)) => return Found::Register(Some(*register)),
        Some(None) => {
            let text = format!("the template '{template}' needs its own value to be computed");
            compiler.report.error(element, text);
            return Found::Register(None);
        }
        None => functions.applied.insert((id, input), None),
    };
    let body = element.document().element(id);
    let Some(first) = body.and_then(|body| content(body, compiler.report)) else {
        return Found::Register(None);
    };
    Found::Open(Open {
        kind: Kind::Template(id, input),
        waiting: vec![first],
        inputs: Vec::new(),
        is_wrong: false,
        argument: Some(input),
    })
}

/// Adds the instructions of something whose inputs are complete.
fn finish(open: Open<'_>, program: &mut Program, compiler: &mut Compiler<'_>) -> Option<Register> {
    let Open { kind, inputs, is_wrong, argument, .. } = open;
    let (element, register) = match kind {
        Kind::Same(is_negative) => {
            let register = inputs.first().copied()?;
            return Some(if is_negative {
                negative(register, program, compiler)
            } else {
                register
            });
        }
        Kind::Template(id, input) => {
            let register = inputs.first().copied()?;
            compiler.functions.applied.insert((id, input), Some(register));
            return Some(register);
        }
        Kind::Table(element) => {
            let inputs = (!is_wrong).then_some(&*inputs);
            let is_in_template = argument.is_some();
            (element, table::compile(element, inputs, is_in_template, program, compiler))
        }
        Kind::Operation(element, known) => {
            let is_right = has_right_count(element, known, compiler.report);
            let is_complete = is_right && !is_wrong;
            (element, is_complete.then(|| operation(element, &inputs, program, compiler)).flatten())
        }
    };
    // In a template, a name would be that of many values.
    let Some(name) = element.value("name").filter(|_| argument.is_none()) else { return register };
    let Some(register) = register else {
        let name = tidy(name).into_owned();
        compiler.functions.waiting.remove(&name);
        compiler.functions.broken.insert(name);
        return None;
    };
    if !define(name, register, compiler) {
        let text = format!("the name '{}' stands for something else already", name.trim());
        compiler.report.warn_at(element, "name", text);
    }
    compiler.functions.done.insert(element.id(), register);
    Some(register)
}

fn has_right_count(element: Element<'_>, known: &Known, report: &mut Report) -> bool {
    let Known(name, least, most) = *known;
    let count = inputs_of(element).count();
    if count == 1 && ROWS.contains(&name) {
        report.warn(element, "it has only one input, so it does nothing");
        return true;
    }
    let what = match (least, most) {
        _ if count >= least && count <= most => {
            if name == "interpolate1d" && count % 2 == 0 {
                let text = "it needs the value to look up and then pairs of numbers, so an odd \
                            number of inputs";
                report.error(element, text);
                return false;
            }
            return true;
        }
        (_, MANY) => format!("at least {least} inputs"),
        (0, 0) => "no inputs".into(),
        (1, 1) => "one input".into(),
        (1, _) => format!("one input or {most}"),
        _ => format!("{least} inputs"),
    };
    report.error(element, format!("it needs {what}, and has {count}"));
    false
}

/// The result of an operation. The number of inputs is right.
fn operation(
    element: Element<'_>,
    inputs: &[Register],
    program: &mut Program,
    compiler: &mut Compiler<'_>,
) -> Option<Register> {
    use Operation as O;
    let (name, registers) = (element.name(), &mut compiler.aircraft.registers);
    if let "random" | "urandom" = name {
        return random(element, program, compiler);
    }
    let mut one = |operation, inputs: &[Register]| program.compute(registers, operation, inputs);
    let in_a_row = |operation, program: &mut dyn FnMut(Operation, &[Register]) -> Register| {
        inputs.iter().copied().reduce(|sum, input| program(operation, &[sum, input]))
    };
    let result = match name {
        "sum" => return in_a_row(O::Add, &mut one),
        "product" => return in_a_row(O::Multiply, &mut one),
        "difference" => return in_a_row(O::Subtract, &mut one),
        "min" => return in_a_row(O::Minimum, &mut one),
        "max" => return in_a_row(O::Maximum, &mut one),
        "and" => return in_a_row(O::And, &mut one),
        "or" => return in_a_row(O::Or, &mut one),
        "avg" => {
            let sum = in_a_row(O::Add, &mut one)?;
            #[expect(clippy::cast_precision_loss, reason = "no file has so many")]
            let count = registers.constant(inputs.len() as f64);
            program.compute(registers, O::Divide, &[sum, count])
        }
        "quotient" => one(O::Divide, inputs),
        "pow" => one(O::Power, inputs),
        "atan2" => one(O::ArcTangent, inputs),
        "fmod" => one(O::Remainder, inputs),
        "mod" => one(O::WholeRemainder, inputs),
        "lt" => one(O::Less, inputs),
        "le" => one(O::LessOrEqual, inputs),
        "gt" => one(O::Less, &[inputs[1], inputs[0]]),
        "ge" => one(O::LessOrEqual, &[inputs[1], inputs[0]]),
        "eq" => one(O::Equal, inputs),
        "nq" => {
            let is_equal = one(O::Equal, inputs);
            one(O::Not, &[is_equal])
        }
        "not" => one(O::Not, inputs),
        "sqrt" => one(O::SquareRoot, inputs),
        "exp" => one(O::Exponential, inputs),
        "ln" => one(O::Logarithm, inputs),
        "sin" => one(O::Sine, inputs),
        "cos" => one(O::Cosine, inputs),
        "tan" => one(O::Tangent, inputs),
        "asin" => one(O::ArcSine, inputs),
        "acos" => one(O::ArcCosine, inputs),
        "abs" => one(O::Absolute, inputs),
        "sign" => one(O::Sign, inputs),
        "floor" => one(O::Floor, inputs),
        "ceil" => one(O::Ceiling, inputs),
        "integer" => one(O::Whole, inputs),
        "fraction" => one(O::Fraction, inputs),
        "ifthen" => one(O::Choose, inputs),
        "atan" => {
            let unit = registers.constant(1.0);
            program.compute(registers, O::ArcTangent, &[inputs[0], unit])
        }
        "log2" | "log10" => {
            let natural = one(O::Logarithm, inputs);
            let base: f64 = if name == "log2" { 2.0 } else { 10.0 };
            let size = registers.constant(base.ln().recip());
            program.compute(registers, O::Multiply, &[natural, size])
        }
        "toradians" | "todegrees" => {
            let size = if name == "toradians" { PI / 180.0 } else { 180.0 / PI };
            let size = registers.constant(size);
            program.compute(registers, O::Multiply, &[inputs[0], size])
        }
        "roundmultiple" if inputs.len() == 1 => one(O::Round, inputs),
        "roundmultiple" => {
            let times = one(O::Divide, inputs);
            let times = one(O::Round, &[times]);
            one(O::Multiply, &[times, inputs[1]])
        }
        "switch" => {
            let count = u32::try_from(inputs.len() - 1).ok()?;
            let row = registers.row(program, &inputs[1..]);
            program.compute(registers, O::Pick(count), &[inputs[0], row])
        }
        "interpolate1d" => {
            let count = u32::try_from(inputs.len() / 2).ok()?;
            let row = registers.row(program, &inputs[1..]);
            program.compute(registers, O::Interpolate(count), &[inputs[0], row])
        }
        _ => {
            let operation = match name {
                "rotation_alpha_local" => O::LocalAttack,
                "rotation_beta_local" => O::LocalSideslip,
                "rotation_gamma_local" => O::LocalRoll,
                "rotation_bf_to_wf" => O::ToFlow,
                _ => O::FromFlow,
            };
            let row = registers.row(program, inputs);
            program.compute(registers, operation, &[row])
        }
    };
    Some(result)
}

/// A random number with the range or distribution that the attributes say.
fn random(
    element: Element<'_>,
    program: &mut Program,
    compiler: &mut Compiler<'_>,
) -> Option<Register> {
    let Compiler { aircraft, report, functions, .. } = compiler;
    let mut attribute = |name: &str, otherwise: f64| {
        let Some(value) = element.value(name) else { return Some(otherwise) };
        let found = value.trim().parse().ok().filter(|number: &f64| number.is_finite());
        if found.is_none() {
            report.error_at(element, name, format!("'{value}' is not a finite number"));
        }
        found
    };
    let is_normal = element.name() == "random";
    let (start, size) = if is_normal {
        (attribute("mean", 0.0), attribute("stddev", 1.0))
    } else {
        let (lower, upper) = (attribute("lower", -1.0), attribute("upper", 1.0));
        (lower, upper.zip(lower).map(|(upper, lower)| upper - lower))
    };
    let registers = &mut aircraft.registers;
    let [start, size] = [start?, size?].map(|number| registers.constant(number));
    let number = functions.randoms;
    functions.randoms += 1;
    let drawn = registers.view(View::plain(Source::Random { number, is_normal }));
    let scaled = program.compute(registers, Operation::Multiply, &[drawn, size]);
    Some(program.compute(registers, Operation::Add, &[scaled, start]))
}

/// The register with the value of a property. One that a part of the file gives that is not
/// simulated is zero, with a warning.
pub(super) fn property(
    element: Element<'_>,
    name: &str,
    compiler: &mut Compiler<'_>,
) -> Option<Register> {
    let Compiler { aircraft, report, missing, functions, controls, .. } = compiler;
    if name.is_empty() {
        report.error(element, "the name of a property is missing in it");
        return None;
    }
    if functions.is_si
        && let Some(view) = aircraft.properties.find_si(name)
    {
        return Some(aircraft.registers.view(view));
    }
    match aircraft.properties.find(name, &aircraft.ground.contacts) {
        Ok(view) if controls.is_open => {
            let age = Age::of(&tidy(name));
            let steered = match view.source {
                Source::Ground(contact, GroundValue::Steering) => controls.steered.get(&contact),
                _ => None,
            };
            let view = steered.copied().unwrap_or(view);
            Some(aircraft.control.read(&mut aircraft.registers, view, age))
        }
        Ok(view) => {
            let registers = &mut aircraft.registers;
            let (phase, signal) = (functions.phase, view.source);
            Some(match signal {
                Source::Signal(signal) if phase == Phase::BeforeAxes && is_late(signal) => {
                    registers.view_before(view)
                }
                Source::Signal(Signal::Drag | Signal::SideForce | Signal::Lift)
                    if phase == Phase::Axes =>
                {
                    let text =
                        format!("'{name}' is zero here, as in JSBSim: it is known after all axes");
                    report.warn(element, text);
                    registers.constant(0.0)
                }
                _ => registers.view(view),
            })
        }
        Err(Missing::Later(change)) => {
            if missing.insert(name.to_owned()) {
                let text = format!(
                    "'{name}' is not simulated yet and stays at its start, zero unless changed; \
                     {change} brings it"
                );
                report.warn(element, text);
            }
            aircraft.properties.define(name, 0.0);
            let view = aircraft.properties.find(name, &[]).ok()?;
            let registers = &mut aircraft.registers;
            Some(if controls.is_open {
                aircraft.control.read(registers, view, Age::Now)
            } else {
                registers.view(view)
            })
        }
        Err(Missing::Unknown) => {
            let mut around = element.parent();
            while let Some(function) = around.filter(|around| around.name() != "function") {
                around = function.parent();
            }
            let user = around.and_then(|function| function.value("name"));
            let other = if around.is_some() { "the function" } else { "this" };
            let user = user.map_or_else(|| other.into(), |name| format!("function '{name}'"));
            let text = format!("{user} uses the property '{name}', which nothing defines");
            // Looking through all names each time would take minutes in a large wrong file.
            let is_early = report.messages().len() < 1000;
            let others = Signal::ALL.iter().filter(|_| functions.is_si).map(|signal| signal.name());
            let names = aircraft.properties.all_names().chain(others);
            let suggestion = is_early.then(|| report.suggest(name, names)).flatten();
            let place = element.place().clone();
            if !controls.is_open {
                let message = Message::error(place, text).about(element.name());
                report.add(message.suggesting(suggestion));
                return None;
            }
            // Programs around JSBSim define names that some control systems read. Without such a
            // program JSBSim loads them too, but cannot make a step.
            let text = format!("{text}: it is zero unless something changes it");
            let message = Message::error(place, text).about(element.name()).as_warning();
            report.add(message.suggesting(suggestion));
            aircraft.properties.define(name, 0.0);
            let view = aircraft.properties.find(name, &[]).ok()?;
            Some(aircraft.control.read(&mut aircraft.registers, view, Age::Now))
        }
    }
}

/// Whether JSBSim computes a value only after the first functions of the aerodynamics.
fn is_late(signal: Signal) -> bool {
    matches!(
        signal,
        Signal::WingAlpha
            | Signal::SpanTime
            | Signal::ChordTime
            | Signal::DynamicForce
            | Signal::StallHysteresis
            | Signal::StallWarning
    )
}
