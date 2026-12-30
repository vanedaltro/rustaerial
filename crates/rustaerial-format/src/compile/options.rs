//! `option`: the settings of the simulation.

use rustaerial_math::Vec3;
use rustaerial_model::{Integrator, Options};

use super::{Context, Origin};
use crate::document::Element;
use crate::value::Layers;

const INTEGRATORS: [(&str, Integrator); 5] = [
    ("Euler", Integrator::Euler),
    ("RK4", Integrator::RungeKutta4),
    ("implicit", Integrator::ImplicitFast),
    ("implicitfast", Integrator::ImplicitFast),
    ("discrete", Integrator::ImplicitFast),
];

pub(super) fn compile(context: &mut Context<'_, '_>) {
    let main = context.sources[0].document.root();
    let elements: Vec<_> = main.children_named("option").collect();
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
    let integrator = layers.word("integrator", &INTEGRATORS, report).unwrap_or(standard.integrator);
    // Without a density, MuJoCo has no air. Propellers still need some.
    let air_density = if density > 0.0 { density } else { standard.air_density };
    context.builder.options = Options {
        timestep,
        gravity,
        integrator,
        wind,
        density,
        viscosity,
        air_density,
        ..Options::default()
    };
    context.origins.options = Some(Origin::new(last, errors, report));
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

/// Turns off what `flag` disables. The engine has switches for actuators and
/// for the way in which Euler's method treats damping. Of the rest, it gets a model
/// without these parts.
pub(super) fn apply_flags(context: &mut Context<'_, '_>) {
    const WORDS: [(&str, bool); 2] = [("enable", true), ("disable", false)];
    let main = context.sources[0].document.root();
    let flags = main.children_named("option").flat_map(|option| option.children_named("flag"));
    let layers = Layers::new(flags.collect());
    let mut has = |name| layers.word(name, &WORDS, context.report).unwrap_or(true);
    let (gravity, spring, damper) = (has("gravity"), has("spring"), has("damper"));
    let (clamps, actuation, implicit) = (has("clampctrl"), has("actuation"), has("eulerdamp"));

    let builder = &mut context.builder;
    let options = &mut builder.options;
    options.implicit_damping = implicit;
    options.actuation = actuation;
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
        }
        if !damper {
            actuator.damping = 0.0;
        }
    }
    if spring && damper {
        return;
    }
    let bodies: Vec<_> = builder.bodies().map(|(body, _)| body).collect();
    for body in bodies {
        for joint in builder.body_mut(body).into_iter().flat_map(|body| &mut body.joints) {
            joint.stiffness = if spring { joint.stiffness } else { 0.0 };
            joint.damping = if damper { joint.damping } else { 0.0 };
        }
    }
}
