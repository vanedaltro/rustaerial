//! `option`: the settings of the simulation.

use rustaerial_math::Vec3;
use rustaerial_model::{
    Cone, ConstraintOptions, ContactMode, ContactOverride, FrictionMix, Integrator, Law, Options,
    PairSpec, SoftnessMix,
};

use super::{Context, Origin, contact};
use crate::document::Element;
use crate::report::Report;
use crate::value::Layers;

const INTEGRATORS: [(&str, Integrator); 5] = [
    ("Euler", Integrator::Euler),
    ("RK4", Integrator::RungeKutta4),
    ("implicit", Integrator::ImplicitFast),
    ("implicitfast", Integrator::ImplicitFast),
    ("discrete", Integrator::ImplicitFast),
];

/// The values of a `flag`.
const SWITCH: [(&str, bool); 2] = [("enable", true), ("disable", false)];

pub(super) fn compile(context: &mut Context<'_, '_>) {
    let main = context.sources[0].document.root();
    let sizes = Layers::new(main.children_named("size").collect());
    // Others mean "as much as needed", and some files give a very large number for that.
    let capacity = sizes.integer("nconmax", context.report).unwrap_or(-1);
    if capacity < -1 {
        error_at_last(&sizes, "nconmax", "'nconmax' cannot be below -1", context.report);
    }
    let capacity =
        usize::try_from(capacity).ok().filter(|&most| most > 0).map(|most| most.min(1 << 20));
    context.builder.options.constraints.contact_capacity = capacity;
    let elements: Vec<_> = main.children_named("option").collect();
    let flags = elements.iter().flat_map(|option| option.children_named("flag"));
    let flags = Layers::new(flags.collect());
    // What shapes there are depends on it, so it is needed before all other flags.
    context.has_sensors = flags.word("sensor", &SWITCH, context.report).unwrap_or(true);
    let Some(&last) = elements.last() else { return };
    for &element in &elements {
        disabled_groups(context, element);
    }
    let report = &mut *context.report;
    let errors = report.errors();
    for &element in &elements {
        if let Some(name @ ("implicit" | "discrete")) = element.value("integrator") {
            let text =
                format!("the integrator '{name}' is not supported, 'implicitfast' is used instead");
            report.warn_at(element, "integrator", text);
        }
    }

    // Several sections act like layers: later ones replace what they give.
    let layers = Layers::new(elements);
    let standard = Options::default();
    let mut number = |name, standard| layers.number(name, report).unwrap_or(standard);
    let timestep = number("timestep", standard.timestep);
    let density = number("density", standard.density);
    let viscosity = number("viscosity", standard.viscosity);
    let mut vector =
        |name, standard| layers.numbers(name, report).map_or(standard, Vec3::from_array);
    let gravity = vector("gravity", standard.gravity);
    let wind = vector("wind", standard.wind);
    let magnetic_field = vector("magnetic", standard.magnetic_field);
    let integrator = layers.word("integrator", &INTEGRATORS, report).unwrap_or(standard.integrator);
    let constraints =
        ConstraintOptions { contact_capacity: capacity, ..constraints(&layers, report) };
    // Without a density, MuJoCo has no air. Propellers still need some.
    let air_density = if density > 0.0 { density } else { standard.air_density };
    context.builder.options = Options {
        timestep,
        gravity,
        integrator,
        wind,
        magnetic_field,
        density,
        viscosity,
        air_density,
        constraints,
        ..Options::default()
    };
    context.origins.options = Some(Origin::new(last, errors, report));
}

/// Reports a mistake in the value that counts: that of the last element with one.
fn error_at_last(layers: &Layers<'_>, name: &str, text: &str, report: &mut Report) {
    if let Some(element) = layers.elements().iter().rev().find(|e| e.value(name).is_some()) {
        report.error_at(*element, name, text);
    }
}

/// The settings for contacts, joint limits and friction loss, but not those of `flag`.
fn constraints(layers: &Layers<'_>, report: &mut Report) -> ConstraintOptions<f64> {
    const CONES: [(&str, Cone); 2] = [("pyramidal", Cone::Pyramidal), ("elliptic", Cone::Elliptic)];
    const FRICTION: [(&str, FrictionMix); 3] = [
        ("max", FrictionMix::Max),
        ("geometric", FrictionMix::Geometric),
        ("min", FrictionMix::Min),
    ];
    const SOFTNESS: [(&str, SoftnessMix); 2] =
        [("average", SoftnessMix::Average), ("series", SoftnessMix::Series)];
    let standard = ConstraintOptions::default();
    let mut count = |name, standard| {
        let Some(count) = layers.integer(name, report) else { return standard };
        usize::try_from(count).unwrap_or_else(|_| {
            error_at_last(layers, name, &format!("'{name}' cannot be below zero"), report);
            standard
        })
    };
    let iterations = count("iterations", standard.iterations);
    let line_iterations = count("ls_iterations", standard.line_iterations);
    let convex_iterations = count("ccd_iterations", standard.convex_iterations);
    let mut number = |name, standard| layers.number(name, report).unwrap_or(standard);
    ConstraintOptions {
        friction_ratio: number("impratio", standard.friction_ratio),
        tolerance: number("tolerance", standard.tolerance),
        line_tolerance: number("ls_tolerance", standard.line_tolerance),
        convex_tolerance: number("ccd_tolerance", standard.convex_tolerance),
        // `flag` decides whether it is used.
        replace: Some(ContactOverride {
            margin: number("o_margin", 0.0),
            softness: contact::softness(layers, ["o_solref", "o_solimp"], report),
            friction: layers.some_numbers(
                "o_friction",
                PairSpec::default().parameters.friction,
                report,
            ),
        }),
        cone: layers.word("cone", &CONES, report).unwrap_or(standard.cone),
        friction_mix: layers.word("fricmix", &FRICTION, report).unwrap_or(standard.friction_mix),
        softness_mix: layers.word("solmix", &SOFTNESS, report).unwrap_or(standard.softness_mix),
        iterations,
        line_iterations,
        convex_iterations,
        ..standard
    }
}

/// `actuatorgroupdisable`. The groups of several sections add up.
fn disabled_groups(context: &mut Context<'_, '_>, element: Element<'_>) {
    let name = "actuatorgroupdisable";
    let Some(text) = element.value(name) else { return };
    for word in text.split_ascii_whitespace() {
        let Ok(group @ 0..=30) = word.parse() else {
            let text = format!("attribute '{name}' must be whole numbers from 0 to 30");
            context.report.error_at(element, name, text);
            return;
        };
        if !context.disabled_groups.contains(&group) {
            context.disabled_groups.push(group);
        }
    }
}

/// Turns off what `flag` disables. The engine has switches for actuators, constraints
/// and for the way in which Euler's method treats damping. Of the rest, it gets a model
/// without these parts.
pub(super) fn apply_flags(context: &mut Context<'_, '_>) {
    let main = context.sources[0].document.root();
    let flags = main.children_named("option").flat_map(|option| option.children_named("flag"));
    let layers = Layers::new(flags.collect());
    let mut has = |name| layers.word(name, &SWITCH, context.report).unwrap_or(true);
    let (gravity, spring, damper) = (has("gravity"), has("spring"), has("damper"));
    let (clamps, actuation, implicit) = (has("clampctrl"), has("actuation"), has("eulerdamp"));

    let has_constraints = has("constraint");
    let (contact, limits) = (has("contact"), has("limit"));
    let (friction_loss, equalities) = (has("frictionloss"), has("equality"));
    let (warm_start, skip_parents) = (has("warmstart"), has("filterparent"));
    let (safe_reference, several_contacts) = (has("refsafe"), has("multiccd"));
    // This one is off if it is not given.
    let replaces = layers.has("override") && has("override");

    let builder = &mut context.builder;
    let options = &mut builder.options;
    options.implicit_damping = implicit;
    options.actuation = actuation;
    let standard = options.constraints;
    options.constraints = ConstraintOptions {
        contact: if has_constraints && contact { ContactMode::Solve } else { ContactMode::Off },
        limits: has_constraints && limits,
        friction_loss: has_constraints && friction_loss,
        equalities: has_constraints && equalities,
        skip_parents,
        several_contacts,
        safe_reference,
        warm_start,
        replace: standard.replace.filter(|_| replaces),
        ..standard
    };
    if !gravity {
        options.gravity = Vec3::ZERO;
    }
    if !spring && !damper {
        // MuJoCo then leaves out all passive forces, and air is one of them.
        (options.density, options.viscosity) = (0.0, 0.0);
    }
    for actuator in builder.actuators_mut() {
        if !clamps {
            actuator.control_range = None;
            if let Law::Pid(pid) = &mut actuator.law {
                (pid.velocity_range, pid.input_force_range) = (None, None);
            }
        }
        if !damper {
            actuator.damping = 0.0;
        }
    }
    if spring && damper {
        return;
    }
    for tendon in builder.tendons_mut() {
        tendon.stiffness = if spring { tendon.stiffness } else { 0.0 };
        tendon.damping = if damper { tendon.damping } else { 0.0 };
    }
    let bodies: Vec<_> = builder.bodies().map(|(body, _)| body).collect();
    for body in bodies {
        for joint in builder.body_mut(body).into_iter().flat_map(|body| &mut body.joints) {
            joint.stiffness = if spring { joint.stiffness } else { 0.0 };
            joint.damping = if damper { joint.damping } else { 0.0 };
        }
    }
}
