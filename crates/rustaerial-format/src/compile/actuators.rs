//! `actuator`.
//!
//! Every way to write an actuator sets the same values in MuJoCo, and a default
//! class can be written in another way than the actuator that uses it. Which
//! values are then taken over, and the checks, are those of `OneActuator`,
//! `xml_shortcut.cc` and `mjCActuator::Compile` in MuJoCo 4.2.0, see
//! THIRD-PARTY.md.

mod servos;

use std::rc::Rc;

use rustaerial_model::{ActuatorSpec, BodyHandle, Dynamics, JointKind, Law, Range, TargetSpec};

use super::joints::first_of_polynomial;
use super::{Context, JointPlace, Origin, Scope, Source};
use crate::document::Element;
use crate::known::{MUJOCO, Status};
use crate::names::{Affixes, Kind, Named, Names};
use crate::report::Report;
use crate::value::Layers;

/// How a force depends on length and velocity.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Shape {
    /// Not at all. A bias of this shape is zero.
    Plain,
    Affine,
    Pid,
    DcMotor,
    Orientation,
    /// Something that we do not simulate, by its name.
    Other(&'static str),
}

/// How the control value becomes the input.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Flow {
    Direct,
    Integrator,
    Filter,
    ExactFilter,
    Pid,
    DcMotor,
    Other(&'static str),
}

const GAINS: [(&str, Shape); 7] = [
    ("fixed", Shape::Plain),
    ("affine", Shape::Affine),
    ("muscle", Shape::Other("muscle")),
    ("dcmotor", Shape::DcMotor),
    ("so3", Shape::Orientation),
    ("pid", Shape::Pid),
    ("user", Shape::Other("user")),
];
const BIASES: [(&str, Shape); 6] = [
    ("none", Shape::Plain),
    ("affine", Shape::Affine),
    ("muscle", Shape::Other("muscle")),
    ("dcmotor", Shape::DcMotor),
    ("so3", Shape::Orientation),
    ("user", Shape::Other("user")),
];
const FLOWS: [(&str, Flow); 8] = [
    ("none", Flow::Direct),
    ("integrator", Flow::Integrator),
    ("filter", Flow::Filter),
    ("filterexact", Flow::ExactFilter),
    ("muscle", Flow::Other("muscle")),
    ("dcmotor", Flow::DcMotor),
    ("pid", Flow::Pid),
    ("user", Flow::Other("user")),
];
pub(super) const LIMITED: [(&str, Option<bool>); 3] =
    [("false", Some(false)), ("true", Some(true)), ("auto", None)];

/// Two numbers that may be limits.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Limits {
    pub values: [f64; 2],
    /// `None` leaves it to the numbers.
    pub limited: Option<bool>,
}

impl Limits {
    /// Takes over what an element says. `name` is that of the range without the
    /// ending.
    pub(super) fn read(&mut self, layers: &Layers<'_>, name: &str, report: &mut Report) {
        self.values = layers.numbers(&format!("{name}range"), report).unwrap_or(self.values);
        self.limited =
            layers.word(&format!("{name}limited"), &LIMITED, report).unwrap_or(self.limited);
    }

    /// The range if it counts.
    pub(super) fn resolve(
        self,
        element: Element<'_>,
        name: &str,
        source: &Source<'_>,
        report: &mut Report,
    ) -> Option<Range<f64>> {
        let [lower, upper] = self.values;
        let attribute = format!("{name}range");
        if self.limited.is_none() && self.values != [0.0; 2] && !source.settings.automatic_limits {
            let text =
                format!("'{attribute}' also needs '{name}limited', because 'autolimits' is false");
            report.error_at(element, &attribute, text);
        }
        if !self.limited.unwrap_or(lower < upper) {
            return None;
        }
        if lower >= upper {
            let text = format!("'{attribute}' needs two numbers, the smaller one first");
            report.error_at(element, &attribute, text);
            return None;
        }
        Some(Range { lower, upper })
    }
}

/// What an actuator is made of, as far as the ways to write it change it.
#[derive(Clone, Debug)]
struct Control<'a> {
    /// How it was written.
    tag: &'a str,
    gain_shape: Shape,
    gain: [f64; 10],
    bias_shape: Shape,
    /// The third number is the damping. As in MuJoCo, it is positive if it is
    /// relative to critical damping.
    bias: [f64; 10],
    flow: Flow,
    time: [f64; 10],
    /// The value of `input`.
    input: &'a str,
    /// Which part of the range of the joint the input has.
    inherited_range: f64,
    activations: i32,
    acts_early: bool,
    inputs: Limits,
    activation: Limits,
    force: Limits,
    /// The limits of the other inputs of a controller.
    velocities: [f64; 2],
    input_forces: [f64; 2],
    /// That of the motor itself.
    damping: f64,
}

/// `general` without attributes.
impl Default for Control<'_> {
    fn default() -> Self {
        Self {
            tag: "general",
            gain_shape: Shape::Plain,
            gain: first(1.0),
            bias_shape: Shape::Plain,
            bias: first(0.0),
            flow: Flow::Direct,
            time: first(1.0),
            input: "",
            inherited_range: 0.0,
            activations: -1,
            acts_early: false,
            inputs: Limits::default(),
            activation: Limits::default(),
            force: Limits::default(),
            velocities: [0.0; 2],
            input_forces: [0.0; 2],
            damping: 0.0,
        }
    }
}

fn first(value: f64) -> [f64; 10] {
    let mut values = [0.0; 10];
    values[0] = value;
    values
}

/// Whether an actuator that is written with `tag` starts from the values of a
/// class whose last actuator is this.
fn inherits(from: &Control<'_>, tag: &str) -> bool {
    let shape = match tag {
        "damper" => Shape::Affine,
        "pid" => Shape::Pid,
        "orientation" => Shape::Orientation,
        "dcmotor" => Shape::DcMotor,
        _ => Shape::Plain,
    };
    from.tag == tag || (from.tag == "general" && from.gain_shape == shape)
}

impl<'a> Control<'a> {
    /// Reads an actuator with its defaults.
    fn read(layers: &Layers<'a>, report: &mut Report) -> Self {
        // The values of each class on the way, as they are after all its actuators.
        let mut classes = vec![Self::default()];
        let mut last = None;
        for &element in layers.elements() {
            // There can be several sections at the top. All of them are `main`.
            let holder = element.holder();
            let is_main = holder.is_some_and(|holder| {
                holder.name() == "default" && holder.holder().is_some_and(|p| p.name() != "default")
            });
            let class = holder.filter(|_| !is_main).map(|holder| holder.id());
            let is_first = last.is_none();
            if last != Some(class) && !(is_first && is_main) {
                classes.extend(classes.last().cloned());
            }
            last = Some(class);
            let next = Self::after(&classes, element, report);
            if let Some(slot) = classes.last_mut() {
                *slot = next;
            }
        }
        classes.pop().unwrap_or_default()
    }

    /// The values that an element makes from those of its class, the last of
    /// these.
    fn after(classes: &[Self], element: Element<'a>, report: &mut Report) -> Self {
        let layers = Layers::only(element);
        let mut next = classes.last().cloned().unwrap_or_default();
        let tag = element.name();
        next.force.read(&layers, "force", report);
        if element.attribute("damping").is_some() {
            next.damping = first_of_polynomial(&layers, "damping", report);
        }
        next.velocities = layers.numbers("velrange", report).unwrap_or(next.velocities);
        next.input_forces = layers.numbers("ffrange", report).unwrap_or(next.input_forces);
        match tag {
            "general" => next.read_general(&layers, report),
            "motor" | "position" | "velocity" | "intvelocity" | "damper" | "pid"
            | "orientation" | "dcmotor" | "adhesion" => {
                next.inputs.read(&layers, "ctrl", report);
                if tag == "intvelocity" {
                    next.activation.read(&layers, "act", report);
                }
                let standard = Self::standard(tag);
                let source = classes.iter().rev().find(|class| inherits(class, tag));
                next.set(tag, source.unwrap_or(&standard), element, report);
            }
            // The whole element has a warning.
            _ => next = Self { gain_shape: Shape::Other(""), ..next },
        }
        next.tag = tag;
        next
    }

    fn read_general(&mut self, layers: &Layers<'a>, report: &mut Report) {
        self.inputs.read(layers, "ctrl", report);
        self.activation.read(layers, "act", report);
        let gain_shape = layers.word("gaintype", &GAINS, report).unwrap_or(self.gain_shape);
        if gain_shape != self.gain_shape {
            self.input = "";
        }
        self.gain_shape = gain_shape;
        self.bias_shape = layers.word("biastype", &BIASES, report).unwrap_or(self.bias_shape);
        self.flow = layers.word("dyntype", &FLOWS, report).unwrap_or(self.flow);
        self.gain = layers.some_numbers("gainprm", self.gain, report);
        self.bias = layers.some_numbers("biasprm", self.bias, report);
        self.time = layers.some_numbers("dynprm", self.time, report);
        self.activations = layers.integer("actdim", report).unwrap_or(self.activations);
        self.acts_early = layers.boolean("actearly", report).unwrap_or(self.acts_early);
        self.inherited_range =
            layers.number("inheritrange", report).unwrap_or(self.inherited_range);
        for element in layers.elements() {
            if let Some(input) = element.value("input") {
                self.input = if check_input(input, *element, report) { input } else { "" };
            }
        }
    }

    /// Where the short ways to write an actuator start if no class has fitting
    /// values.
    fn standard(tag: &'a str) -> Self {
        let standard = Self { tag, ..Self::default() };
        match tag {
            "damper" => Self { gain: first(0.0), ..standard },
            "pid" => {
                let mut bias = [0.0; 10];
                bias[1] = -1.0;
                Self { gain: first(0.0), bias, time: first(0.0), ..standard }
            }
            "dcmotor" => Self { gain: first(0.0), time: first(0.0), ..standard },
            _ => standard,
        }
    }

    /// What is left of the values before one of the short ways decides the others.
    fn cleared(&self) -> Self {
        Self {
            tag: self.tag,
            inputs: self.inputs,
            activation: Limits { limited: None, ..self.activation },
            inherited_range: self.inherited_range,
            force: self.force,
            velocities: self.velocities,
            input_forces: self.input_forces,
            damping: self.damping,
            ..Self::default()
        }
    }

    /// Sets everything that one of the short ways decides. What it leaves out
    /// comes from `source`.
    fn set(&mut self, tag: &str, source: &Self, element: Element<'a>, report: &mut Report) {
        let layers = Layers::only(element);
        if matches!(tag, "pid" | "orientation" | "dcmotor" | "adhesion") {
            *self = self.cleared();
            self.set_servo(tag, source, element, report);
            return;
        }
        let mut number = |name: &str, otherwise: f64| {
            let given = layers.number(name, report);
            (given.unwrap_or(otherwise), given.is_some())
        };
        let mut damping = source.bias[2];
        let (kv, has_kv) = number("kv", 0.0);
        let (ratio, has_ratio) = number("dampratio", 0.0);
        if has_kv || has_ratio {
            damping = if has_kv { -kv } else { ratio };
        }
        let (kp, _) = number("kp", source.gain[0]);
        let (time, has_time) = number("timeconst", source.time[0]);
        let has_time = has_time || source.flow == Flow::ExactFilter;
        let (part, has_part) = number("inheritrange", source.inherited_range);
        *self = self.cleared();

        let mut mistake = |name: &str, text: &str| report.error_at(element, name, text);
        if matches!(tag, "position" | "intvelocity") {
            if has_kv && has_ratio {
                mistake("dampratio", "only one of 'kv' and 'dampratio' can give the damping");
            }
            if ratio < 0.0 {
                mistake("dampratio", "'dampratio' must not be negative");
            }
            if time < 0.0 && has_time {
                mistake("timeconst", "'timeconst' must not be negative");
            }
        }
        if kv < 0.0 && matches!(tag, "position" | "intvelocity" | "damper") {
            mistake("kv", "'kv' must not be negative");
        }
        match tag {
            "position" | "intvelocity" => {
                self.gain = first(kp);
                self.bias_shape = Shape::Affine;
                (self.bias[1], self.bias[2]) = (-kp, damping);
                let is_position = tag == "position";
                if !is_position {
                    self.flow = Flow::Integrator;
                } else if has_time && time > 0.0 {
                    (self.flow, self.time) = (Flow::ExactFilter, first(time));
                }
                let (name, limits) = if is_position {
                    ("ctrlrange", &mut self.inputs)
                } else {
                    ("actrange", &mut self.activation)
                };
                // What the element itself gives replaces the other one if that
                // comes from a class.
                self.inherited_range = part;
                let has_range = element.attribute(name).is_some();
                if has_range && !has_part {
                    self.inherited_range = 0.0;
                } else if has_part && part > 0.0 && !has_range {
                    limits.values = [0.0; 2];
                }
                if self.inherited_range > 0.0 && limits.values != [0.0; 2] {
                    let text =
                        format!("only one of '{name}' and 'inheritrange' can give the range");
                    mistake("inheritrange", &text);
                }
            }
            "velocity" => {
                let kv = if has_kv { kv } else { source.gain[0] };
                self.gain = first(kv);
                self.bias_shape = Shape::Affine;
                self.bias[2] = -kv;
            }
            "damper" => {
                let kv = if has_kv { -kv } else { source.gain[2] };
                self.gain_shape = Shape::Affine;
                self.gain = [0.0; 10];
                self.gain[2] = kv;
                self.inputs.limited = Some(true);
                if kv > 0.0 && !has_kv {
                    mistake("kv", "the damping from its default class must not be negative");
                }
                if self.inputs.values.iter().any(|&value| value < 0.0) {
                    mistake("ctrlrange", "the control value of a damper must not be negative");
                }
            }
            _ => {}
        }
    }

    /// What of this is not simulated, by the attribute that says so.
    fn unsupported(&self) -> impl Iterator<Item = (&'static str, &'static str)> {
        let shape = |shape| if let Shape::Other(name) = shape { Some(name) } else { None };
        let flow = if let Flow::Other(name) = self.flow { Some(name) } else { None };
        let all = [
            ("gaintype", shape(self.gain_shape)),
            ("biastype", shape(self.bias_shape)),
            ("dyntype", flow),
        ];
        all.into_iter().filter_map(|(attribute, name)| Some((attribute, name?)))
    }

    /// The checks that need all values.
    fn check(&self, element: Element<'_>, report: &mut Report) {
        // The others have checks of their own.
        if !matches!(self.gain_shape, Shape::Plain | Shape::Affine | Shape::Other(_)) {
            return;
        }
        let is_direct = self.flow == Flow::Direct;
        let single = matches!(self.input, "" | "pos" | "vel" | "pressure");
        if !single && !matches!(self.gain_shape, Shape::Other(_)) {
            let text = "with this gain, 'input' must be 'pos', 'vel' or 'pressure'";
            report.error_at(element, "input", text);
        }
        let problem = match (self.activations, self.flow) {
            (_, Flow::Other(_) | Flow::Pid | Flow::DcMotor) => return,
            (2.., _) => "only 'user', 'dcmotor' and 'pid' can have several activations",
            (1, Flow::Direct) => "an actuator without dynamics has no activation",
            (0, _) if !is_direct => "an actuator with dynamics has one activation",
            _ => return,
        };
        report.error_at(element, "actdim", problem);
    }
}

/// Whether `input` is one word or several in this order.
fn check_input(input: &str, element: Element<'_>, report: &mut Report) -> bool {
    const PARTS: [&str; 5] = ["pos", "vel", "ff", "voltage", "pressure"];
    if matches!(input, "none" | "expmap" | "quat") {
        return true;
    }
    let mut parts = PARTS.iter();
    // Each search goes on where the last one stopped.
    let is_ordered = input.split_ascii_whitespace().all(|part| parts.any(|other| *other == part));
    let is_valid = is_ordered && !input.trim().is_empty();
    if !is_valid {
        let text = "attribute 'input' must be 'none', 'expmap', 'quat', or some of 'pos', 'vel', \
                    'ff', 'voltage' and 'pressure' in this order";
        report.error_at(element, "input", text);
    }
    is_valid
}

pub(super) fn check_default(layers: &Layers<'_>, report: &mut Report) {
    Control::read(layers, report);
    Common::read(layers, report);
}

/// What all actuators have and take over from their classes one by one.
struct Common {
    gear: [f64; 6],
    damping: f64,
    armature: f64,
    group: i32,
}

impl Common {
    fn read(layers: &Layers<'_>, report: &mut Report) -> Self {
        Self {
            gear: layers.some_numbers("gear", [1.0, 0.0, 0.0, 0.0, 0.0, 0.0], report),
            damping: first_of_polynomial(layers, "damping", report),
            armature: layers.number("armature", report).unwrap_or(0.0),
            group: layers.integer("group", report).unwrap_or(0),
        }
    }
}

/// An actuator that acts on one copy of its target.
struct Item<'a> {
    element: Element<'a>,
    /// Its names are those of the copy.
    scope: Scope,
    /// The number of the joint or site, and that of the reference site.
    target: Option<usize>,
    reference: Option<usize>,
}

pub(super) fn compile(context: &mut Context<'_, '_>) {
    let handles = context.body_handles();
    let joints = context.joints();
    let items = items(context);
    for item in items {
        add(context, &item, &handles, &joints);
    }
}

/// The attribute that says what an actuator acts on. If there are several,
/// MuJoCo takes the last of this list.
fn target_of(element: Element<'_>) -> Option<(&'static str, &str)> {
    const TARGETS: [&str; 6] = ["joint", "jointinparent", "tendon", "cranksite", "site", "body"];
    let mut given = TARGETS.into_iter().filter_map(|name| Some((name, element.value(name)?)));
    given.rfind(|(_, target)| !target.is_empty())
}

/// All actuators, in MuJoCo's order.
///
/// If the target was copied, there is one for each copy. MuJoCo adds those to its
/// list whenever `replicate` or `attach` has made a copy, and then goes through the
/// list as it is at that moment. So each copy has the order of its original:
/// first what was not copied there, then the copies inside it.
fn items<'a>(context: &mut Context<'a, '_>) -> Vec<Item<'a>> {
    // With the names of the copy that decides where it stands.
    let mut items: Vec<(Rc<Affixes>, Item<'a>)> = Vec::new();
    for (number, source) in context.sources.iter().enumerate() {
        for element in source.section("actuator") {
            // Copies of it count again. There can be more than fit into memory.
            if !context.count(element) {
                return Vec::new();
            }
            let scope = Scope::new(number);
            let original = Rc::clone(&scope.affixes);
            let mut item = Item { element, scope, target: None, reference: None };
            let Some((attribute, name)) = target_of(element) else {
                items.push((original, item));
                continue;
            };
            let kind = match attribute {
                "joint" | "jointinparent" => Kind::Joint,
                "site" | "cranksite" => Kind::Site,
                "tendon" => Kind::Tendon,
                _ => Kind::Body,
            };
            if kind == Kind::Body && name == "world" && number == 0 {
                items.push((original, Item { target: Some(0), ..item }));
                continue;
            }
            let copies = context.names.copies(kind, number, name).to_vec();
            if copies.is_empty() && number != 0 {
                // What it acts on was not attached, so neither is the actuator.
                continue;
            }
            if copies.is_empty() {
                // It can also be the name of one copy.
                let names = &context.names;
                let named = names.find(kind, name, element, attribute, context.report);
                item.target = named.map(|named| named.index);
                let reference = reference_of(names, element, number, None, context.report);
                if let Ok(reference) = reference {
                    let reference = reference.map(|named| named.index);
                    items.push((original, Item { reference, ..item }));
                }
                continue;
            }
            for (at, copy) in copies.iter().enumerate() {
                if at > 0 && !context.count(element) {
                    return Vec::new();
                }
                let names = &context.names;
                let Some(named) = names.find(kind, copy, element, attribute, context.report) else {
                    continue;
                };
                let affixes = Rc::clone(&named.affixes);
                let copy = (affixes.letters() > 0).then_some(&*affixes);
                let Ok(reference) = reference_of(names, element, number, copy, context.report)
                else {
                    continue;
                };
                // Two copies can have the same prefix. Then MuJoCo adds the actuator
                // when the second one brings what is missing.
                let last = [Some(named), reference].into_iter().flatten().map(|n| &n.affixes);
                let last = last.max_by(|a, b| a.copies.cmp(&b.copies)).unwrap_or(&affixes);
                let last = Rc::clone(last);
                let (target, reference) = (Some(named.index), reference.map(|named| named.index));
                let scope = Scope { affixes, ..Scope::new(number) };
                items.push((last, Item { element, scope, target, reference }));
            }
        }
    }
    // Those that are no copies come first. Sorting keeps the order of equal ones.
    items.sort_by(|(a, _), (b, _)| a.copies.cmp(&b.copies));
    items.into_iter().map(|(_, item)| item).collect()
}

/// An actuator is not part of the model, although nothing is wrong.
struct LeftOut;

/// The reference site, if there is one. `copy` is what the copy of the actuator
/// adds to names.
fn reference_of<'n>(
    names: &'n Names,
    element: Element<'_>,
    source: usize,
    copy: Option<&Affixes>,
    report: &mut Report,
) -> Result<Option<&'n Named>, LeftOut> {
    let Some(name) = element.value("refsite").filter(|name| !name.is_empty()) else {
        return Ok(None);
    };
    let named = match copy {
        Some(copy) => {
            let full = names.get(Kind::Site, &copy.name(name));
            full.filter(|named| named.affixes.has_names_of(copy))
        }
        None => names.get(Kind::Site, name),
    };
    // Of an attached model, maybe only a part without the site is attached.
    let is_elsewhere = source != 0
        || !names.copies(Kind::Site, source, name).is_empty()
        || names.get(Kind::Site, name).is_some();
    if named.is_none() && is_elsewhere {
        let text = "the site and its reference are not copied together, so this actuator is left \
                    out, as in MuJoCo";
        report.warn_at(element, "refsite", text);
        return Err(LeftOut);
    }
    Ok(named.or_else(|| names.find(Kind::Site, name, element, "refsite", report)))
}

fn add<'a>(
    context: &mut Context<'a, '_>,
    item: &Item<'a>,
    handles: &[BodyHandle],
    joints: &[JointPlace],
) {
    let Item { element, scope, target, reference } = item;
    let errors = context.report.errors();
    let number = context.builder.actuators().len();
    let layers = context.layers(*element, scope);
    let name = context.names.add(Kind::Actuator, *element, scope, number, context.report);
    let mut control = Control::read(&layers, context.report);
    let source = &context.sources[scope.source];
    let common = Common::read(&layers, context.report);

    let mut spec = ActuatorSpec {
        name,
        gear: common.gear,
        damping: common.damping,
        armature: common.armature,
        acts_early: control.acts_early,
        ..ActuatorSpec::default()
    };
    let is_known = is_read(element.name());
    let mut has_effect = false;
    if is_known {
        control.check(*element, context.report);
        for (attribute, name) in control.unsupported() {
            warn_unsupported(*element, attribute, name, context.report);
        }
        let place = Place { target: *target, reference: *reference, joints, handles };
        spec.target = place.target(*element, context);
        let joint = target.and_then(|joint| joints.get(joint)).map(|(_, _, kind)| *kind);
        inherit_range(context, *element, &mut control, *target, joint);
        let report = &mut *context.report;
        spec.control_range = control.inputs.resolve(*element, "ctrl", source, report);
        spec.force_range = control.force.resolve(*element, "force", source, report);
        spec.activation_range = control.activation.resolve(*element, "act", source, report);
        if spec.activation_range.is_some() && control.flow == Flow::Direct {
            let text = "an actuator without dynamics has no activation to limit";
            report.error_at(*element, "actrange", text);
        }
        match control.law(&spec) {
            _ if control.unsupported().next().is_some() => {}
            Ok(law) => {
                has_effect = true;
                spec.law = law;
            }
            Err(problem) => report.error(*element, problem),
        }
    }
    if has_effect {
        set_affine(context, number, &control, &mut spec);
    } else {
        // It only keeps its place, so that the control values are those of the
        // file. Damping and armature do not depend on what it does.
        spec.is_enabled = false;
        context.has_other_actuators = true;
    }
    // Not that of something else, because the builder explains what is wrong then.
    if !is_known {
        (spec.damping, spec.armature) = (0.0, 0.0);
    }
    if common.group >= 0 && context.disabled_groups.contains(&common.group) {
        spec.is_enabled = false;
    }
    context.origins.actuators.push(Origin::new(*element, errors, context.report));
    context.builder.add_actuator(spec);
}

/// Takes over gain, bias and dynamics.
fn set_affine(
    context: &mut Context<'_, '_>,
    number: usize,
    control: &Control<'_>,
    spec: &mut ActuatorSpec,
) {
    let [a, b, c, ..] = control.gain;
    let [d, e, f, ..] = control.bias;
    spec.gain = match control.gain_shape {
        Shape::Affine => [a, b, c],
        Shape::Plain | Shape::Orientation => [a, 0.0, 0.0],
        _ => [0.0; 3],
    };
    spec.bias = match control.bias_shape {
        Shape::Affine | Shape::Orientation => [d, e, f],
        _ => [0.0; 3],
    };
    // Such damping depends on the inertia, which is known only later.
    if (a == -e || control.gain_shape == Shape::Pid) && spec.bias[2] > 0.0 {
        context.tuning.actuators.push((number, spec.bias[2]));
        spec.bias[2] = 0.0;
    }
    if spec.law != Law::Affine {
        return;
    }
    let time = control.time[0];
    spec.dynamics = match control.flow {
        Flow::Direct | Flow::Pid | Flow::DcMotor | Flow::Other(_) => Dynamics::None,
        Flow::Integrator => Dynamics::Integrator,
        // MuJoCo takes the smallest time for negative ones too.
        Flow::Filter => Dynamics::Filter(time.max(0.0)),
        Flow::ExactFilter => Dynamics::ExactFilter(time.max(0.0)),
    };
}

/// Whether actuators with this name are read. The others give a warning.
fn is_read(tag: &str) -> bool {
    let actuators = MUJOCO.child("actuator");
    let known = actuators.and_then(|all| all.child(tag));
    known.is_some_and(|known| matches!(known.status, Status::Used))
}

fn warn_unsupported(element: Element<'_>, attribute: &str, name: &str, report: &mut Report) {
    let text = format!("actuators with '{name}' are not supported and have no effect");
    report.warn_at(element, attribute, text);
}

/// What an actuator acts on, by number.
struct Place<'j> {
    target: Option<usize>,
    reference: Option<usize>,
    joints: &'j [JointPlace],
    handles: &'j [BodyHandle],
}

impl Place<'_> {
    fn target(&self, element: Element<'_>, context: &mut Context<'_, '_>) -> TargetSpec {
        let report = &mut *context.report;
        let Some((attribute, _)) = target_of(element) else {
            let text = "an actuator needs something to act on, such as 'joint' or 'site'";
            report.error(element, text);
            return TargetSpec::Nothing;
        };
        if attribute != "cranksite" {
            for name in ["cranklength", "slidersite"] {
                if element.attribute(name).is_some() {
                    let text = format!("'{name}' is only possible together with 'cranksite'");
                    report.error_at(element, name, text);
                }
            }
        }
        if attribute != "site" && element.attribute("refsite").is_some() {
            let text = "'refsite' is only possible together with 'site'";
            report.error_at(element, "refsite", text);
        }
        if attribute == "body" && element.attribute("body").is_some() {
            let body = self.target.and_then(|body| self.handles.get(body));
            return body.map_or(TargetSpec::Nothing, |body| TargetSpec::Body(*body));
        }
        let mount = |site| context.mount(site, self.handles);
        // Names that were not found are reported already.
        match (attribute, self.target) {
            ("joint" | "jointinparent", Some(joint)) => match self.joints.get(joint) {
                Some(&(body, joint, _)) => {
                    TargetSpec::Joint { body, joint, in_parent: attribute == "jointinparent" }
                }
                None => TargetSpec::Nothing,
            },
            ("site", Some(site)) => match mount(site) {
                Some(site) => TargetSpec::Site { site, reference: self.reference.and_then(mount) },
                None => TargetSpec::Nothing,
            },
            ("tendon", Some(tendon)) => TargetSpec::Tendon(tendon),
            _ => TargetSpec::Nothing,
        }
    }
}

/// `inheritrange`: the range of the input is that of the joint, or a part of it.
fn inherit_range(
    context: &mut Context<'_, '_>,
    element: Element<'_>,
    control: &mut Control<'_>,
    target: Option<usize>,
    kind: Option<JointKind>,
) {
    let part = control.inherited_range;
    let is_position = match control.gain_shape {
        Shape::Plain => control.gain[0] == -control.bias[1],
        shape => shape == Shape::Pid,
    };
    let is_servo = is_position && control.bias_shape == Shape::Affine;
    let Some((attribute, _)) = target_of(element) else { return };
    if !is_servo || part <= 0.0 {
        return;
    }
    let mut mistake = |text: &str| context.report.error_at(element, "inheritrange", text);
    let limits = match control.flow {
        Flow::Direct | Flow::ExactFilter | Flow::Pid => &mut control.inputs,
        Flow::Integrator => &mut control.activation,
        Flow::Filter => {
            mistake("'inheritrange' is not possible with the dynamics 'filter'");
            return;
        }
        Flow::DcMotor | Flow::Other(_) => return,
    };
    let mut inherit = |range: Range<f64>| {
        let (middle, half) = (range.lower.midpoint(range.upper), 0.5 * (range.upper - range.lower));
        limits.values = [middle - half * part, middle + half * part];
    };
    if attribute == "tendon" {
        let Some(tendon) = target else { return };
        match context.builder.tendons().get(tendon).and_then(|tendon| tendon.limit) {
            Some(limit) => inherit(limit.range),
            None => mistake("the tendon has no range to inherit"),
        }
        return;
    }
    if attribute != "joint" {
        mistake("'inheritrange' is only possible together with 'joint' or 'tendon'");
        return;
    }
    let Some(joint) = target else { return };
    if !matches!(kind, Some(JointKind::Hinge | JointKind::Slide)) {
        mistake("'inheritrange' is only possible for a hinge or slide joint");
        return;
    }
    let Some(Some(range)) = context.scene.joint_limits.get(joint) else {
        mistake("the joint has no range to inherit");
        return;
    };
    inherit(Range { lower: range.lower, upper: range.upper });
}
