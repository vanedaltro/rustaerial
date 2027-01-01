//! `tendon`. The checks are those of `OneTendon`, `mjCTendon::Compile` and `mjCWrap` in MuJoCo
//! 4.2.0, see THIRD-PARTY.md.

use rustaerial_model::scene::{ShapeKind, TendonLook};
use rustaerial_model::{
    BodyHandle, Drum, JointPlace, Limit, MountSpec, Range, TendonPathSpec, TendonPointSpec,
    TendonSpec,
};

use super::actuators::Limits;
use super::assets::reference;
use super::bodies::Item;
use super::copies::{self, Copy, Reference};
use super::joints::first_of_polynomial;
use super::{Context, Origin, Source, contact};
use crate::document::Element;
use crate::names::Kind;
use crate::report::Report;
use crate::value::Layers;

/// The width of tendons that give none, and their colour.
const WIDTH: f64 = 0.003;
const COLOR: [f64; 4] = [0.5, 0.5, 0.5, 1.0];

pub(super) fn check_default(layers: &Layers<'_>, source: &Source<'_>, report: &mut Report) {
    read(layers, source, report);
    look(layers, report);
}

/// Compiles the tendons. Joints, sites and shapes must be there.
pub(super) fn compile(context: &mut Context<'_, '_>) {
    let mut all = Vec::new();
    let sources = context.sources;
    'files: for (number, source) in sources.iter().enumerate() {
        for element in source.section("tendon") {
            let Some(references) = references(element, context.report) else { continue };
            if !copies::add(context, number, element, &references, &mut all) {
                break 'files;
            }
        }
    }
    if all.is_empty() {
        return;
    }
    copies::sort(&mut all);
    let (handles, joints) = (context.body_handles(), context.joints());
    for copy in &all {
        add(context, copy, &handles, &joints);
    }
}

/// What the parts of a tendon name, in their order.
fn references<'a>(tendon: Element<'a>, report: &mut Report) -> Option<Vec<Reference<'a>>> {
    let errors = report.errors();
    let mut all = Vec::new();
    for element in tendon.children() {
        let (kind, attribute, needed) = match element.name() {
            "site" => (Kind::Site, "site", &["site"][..]),
            "geom" => (Kind::Geom, "geom", &["geom"][..]),
            "joint" => (Kind::Joint, "joint", &["joint", "coef"][..]),
            "pulley" => {
                Layers::only(element).require(&["divisor"], report);
                continue;
            }
            _ => continue,
        };
        if Layers::only(element).require(needed, report) {
            all.push(Reference { kind, element, attribute });
        }
        if element.value("sidesite").is_some_and(|site| !site.is_empty()) {
            all.push(Reference { kind: Kind::Site, element, attribute: "sidesite" });
        }
    }
    if tendon.children().next().is_none() {
        report.error(tendon, "its path is empty");
    }
    (report.errors() == errors).then_some(all)
}

fn add<'a>(
    context: &mut Context<'a, '_>,
    copy: &Copy<'a>,
    handles: &[BodyHandle],
    joints: &[super::JointPlace],
) {
    let Copy { element, scope, .. } = copy;
    let errors = context.report.errors();
    let number = context.builder.tendons().len();
    let name = context.names.add(Kind::Tendon, *element, scope, number, context.report);
    let layers = context.layers(*element, scope);
    let spec = read(&layers, &context.sources[scope.source], context.report);
    let mut look = look(&layers, context.report);
    if element.name() == "spatial" && (look.width.is_nan() || look.width <= 0.0) {
        context.report.error_at(*element, "width", "'width' must be above zero");
    }
    let item = Item { element: *element, scope: scope.clone() };
    look.material = reference(context, &item, &layers, Kind::Material, "material");
    // `discardvisual` leaves none.
    match look.material.map(|material| context.scene.materials.get(material)) {
        Some(Some(material)) if look.color == COLOR => look.color = material.color,
        Some(None) => look.material = None,
        _ => {}
    }
    let path = path(context, copy, handles, joints);
    context.origins.tendons.push(Origin::new(*element, errors, context.report));
    context.scene.tendons.push(look);
    context.builder.add_tendon(TendonSpec { name, path, ..spec });
}

/// Everything but the name, the path and the looks.
fn read(layers: &Layers<'_>, source: &Source<'_>, report: &mut Report) -> TendonSpec {
    let mut limits = [Limits::default(); 2];
    for (limits, name) in limits.iter_mut().zip(["", "actuatorfrc"]) {
        limits.read(layers, name, report);
    }
    let margin = layers.number("margin", report).unwrap_or(0.0);
    let softness = contact::softness(layers, ["solreflimit", "solimplimit"], report);
    let [range, forces] = match layers.elements() {
        [.., element] => [(limits[0], ""), (limits[1], "actuatorfrc")]
            .map(|(limits, name)| limits.resolve(*element, name, source, report)),
        [] => [None; 2],
    };
    // One number stands for both.
    let mut rest = [-1.0; 2];
    for element in layers.elements() {
        let layer = Layers::only(*element);
        let given: [f64; 2] = layer.some_numbers("springlength", [f64::NAN; 2], report);
        rest = match given {
            [lower, _] if lower.is_nan() => rest,
            [lower, upper] if upper.is_nan() => [lower; 2],
            both => both,
        };
    }
    let [lower, upper] = rest;
    let yields = layers.number("springyield", report).unwrap_or(0.0);
    if yields < 0.0
        && let Some(element) = layers.elements().last()
    {
        report.error_at(*element, "springyield", "'springyield' must not be negative");
    }
    TendonSpec {
        stiffness: first_of_polynomial(layers, "stiffness", report),
        damping: first_of_polynomial(layers, "damping", report),
        armature: layers.number("armature", report).unwrap_or(0.0),
        rest: (rest != [-1.0; 2]).then_some(Range { lower, upper }),
        limit: range.map(|range| Limit { range, margin, softness }),
        friction_loss: contact::friction_loss(layers, report),
        actuator_force_range: forces,
        ..TendonSpec::default()
    }
}

/// How it is drawn, without its material.
fn look(layers: &Layers<'_>, report: &mut Report) -> TendonLook {
    TendonLook {
        width: layers.number("width", report).unwrap_or(WIDTH),
        color: layers.some_numbers("rgba", COLOR, report),
        material: None,
    }
}

fn path(
    context: &mut Context<'_, '_>,
    Copy { element: tendon, targets, .. }: &Copy<'_>,
    handles: &[BodyHandle],
    joints: &[super::JointPlace],
) -> TendonPathSpec {
    let mut targets = targets.iter().copied();
    let mut next = || targets.next().unwrap_or(usize::MAX);
    if tendon.name() == "fixed" {
        let mut path = Vec::new();
        for element in tendon.children_named("joint") {
            let factor = Layers::only(element).number("coef", context.report).unwrap_or(0.0);
            if let Some(&(body, joint, _)) = joints.get(next()) {
                path.push((JointPlace { body, joint }, factor));
            }
        }
        return TendonPathSpec::Fixed(path);
    }
    let mut path = Vec::new();
    let mut last = None;
    for element in tendon.children() {
        let layers = Layers::only(element);
        let site = (element.name() == "site").then(|| element.value("site")).flatten();
        // Two sites at the same place are fine.
        if site.is_some() && site == last {
            context.report.error(element, "this site is also the one before it on the path");
        }
        last = site;
        path.extend(match element.name() {
            "site" => context.mount(next(), handles).map(TendonPointSpec::Site),
            "pulley" => {
                let divisor = layers.number("divisor", context.report).unwrap_or(1.0);
                Some(TendonPointSpec::Pulley { divisor })
            }
            "geom" => {
                let drum = drum(context, element, next(), handles);
                let has_side = element.value("sidesite").is_some_and(|site| !site.is_empty());
                let side = if has_side { context.mount(next(), handles) } else { None };
                drum.map(|(place, radius, drum)| TendonPointSpec::Around {
                    place,
                    radius,
                    drum,
                    side,
                })
            }
            _ => None,
        });
    }
    TendonPathSpec::Spatial(path)
}

/// The shape that a tendon goes around.
fn drum(
    context: &mut Context<'_, '_>,
    element: Element<'_>,
    shape: usize,
    handles: &[BodyHandle],
) -> Option<(MountSpec, f64, Drum)> {
    // The scene leaves out shapes with a mistake, so the numbers of others are wrong.
    if context.report.has_errors() {
        return None;
    }
    let shape = context.scene.shapes.get(shape)?;
    let (radius, drum) = match shape.kind {
        ShapeKind::Sphere { radius } => (radius, Drum::Sphere),
        ShapeKind::Cylinder { radius, .. } => (radius, Drum::Cylinder),
        _ => {
            let text = "a tendon can only go around a shape of type 'sphere' or 'cylinder'";
            context.report.error_at(element, "geom", text);
            return None;
        }
    };
    let (position, attitude) = (shape.position, shape.attitude);
    Some((MountSpec { body: *handles.get(shape.body)?, position, attitude }, radius, drum))
}
