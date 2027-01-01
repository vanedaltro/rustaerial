//! What can touch: `contact` with its pairs and exclusions, and the shapes that the
//! engine needs for them. The checks are those of MuJoCo 4.2.0, see THIRD-PARTY.md.

use std::collections::{HashMap, HashSet};
use std::rc::Rc;

use rustaerial_model::scene::{Mesh, Shape, ShapeKind};
use rustaerial_model::{
    BodyHandle, ContactParameters, ConvexMesh, Dimensions, FrictionLoss, PairSpec, ShapeSpec,
    Softness, Solid, Visibility, most_contacts_between,
};

use super::{Context, Origin, Scope};
use crate::document::Element;
use crate::files::Files;
use crate::memory::{self, reserve};
use crate::names::{Kind, Named};
use crate::report::Report;
use crate::value::Layers;

/// What the engine needs to know about a shape for its contacts, besides its place.
#[derive(Clone, Debug)]
pub(super) struct Surface {
    pub dimensions: Dimensions,
    pub priority: i32,
    pub friction: [f64; 3],
    pub softness: Softness<f64>,
    pub margin: f64,
    pub gap: f64,
}

/// A shape of the scene that is not yet in the builder.
pub(crate) struct Candidate<'a> {
    element: Element<'a>,
    surface: Surface,
    origin: Origin,
}

impl<'a> Candidate<'a> {
    pub(super) fn new(element: Element<'a>, surface: Surface, report: &Report) -> Self {
        // Its mistakes left it out, so there are none.
        let origin = Origin::new(element, report.errors(), report);
        Self { element, surface, origin }
    }
}

impl Surface {
    pub(super) fn read(layers: &Layers<'_>, report: &mut Report) -> Self {
        let standard = ShapeSpec::default();
        Self {
            dimensions: dimensions(layers, report),
            priority: layers.integer("priority", report).unwrap_or(0),
            friction: layers.some_numbers("friction", standard.friction, report),
            softness: softness(layers, ["solref", "solimp"], report),
            margin: layers.number("margin", report).unwrap_or(0.0),
            gap: layers.number("gap", report).unwrap_or(0.0),
        }
    }
}

/// `condim`.
fn dimensions(layers: &Layers<'_>, report: &mut Report) -> Dimensions {
    let Some(count) = layers.integer("condim", report) else { return Dimensions::Sliding };
    Dimensions::with_count(count).unwrap_or_else(|| {
        let text = "'condim' must be 1, 3, 4 or 6";
        report.error_at(giver(layers, "condim"), "condim", text);
        Dimensions::Sliding
    })
}

/// The last element that gives an attribute, or the element itself.
fn giver<'a>(layers: &Layers<'a>, attribute: &str) -> Element<'a> {
    let all = layers.elements();
    let gives = |element: &&Element<'a>| element.attribute(attribute).is_some();
    // There is always one.
    *all.iter().rev().find(gives).unwrap_or(&all[all.len() - 1])
}

/// The softness that two attributes such as `solref` and `solimp` give.
pub(super) fn softness(
    layers: &Layers<'_>,
    [reference, impedance]: [&str; 2],
    report: &mut Report,
) -> Softness<f64> {
    let standard = Softness::default();
    let softness = Softness {
        reference: layers.some_numbers(reference, standard.reference, report),
        impedance: layers.some_numbers(impedance, standard.impedance, report),
    };
    warn_about_signs(layers, reference, softness.reference, report);
    softness
}

fn warn_about_signs(
    layers: &Layers<'_>,
    name: &str,
    [first, second]: [f64; 2],
    report: &mut Report,
) {
    if (first > 0.0) != (second > 0.0) {
        let text = format!(
            "only one of the two numbers of '{name}' is above zero, so both are replaced by the \
             default, as in MuJoCo"
        );
        report.warn_at(giver(layers, name), name, text);
    }
}

/// `frictionloss` of a joint.
pub(super) fn friction_loss(layers: &Layers<'_>, report: &mut Report) -> FrictionLoss<f64> {
    FrictionLoss {
        force: layers.number("frictionloss", report).unwrap_or(0.0),
        softness: softness(layers, ["solreffriction", "solimpfriction"], report),
    }
}

fn parameters(layers: &Layers<'_>, report: &mut Report) -> ContactParameters<f64> {
    let standard = PairSpec::default().parameters;
    let friction_reference = layers.some_numbers("solreffriction", [0.0; 2], report);
    if friction_reference != [0.0; 2] {
        warn_about_signs(layers, "solreffriction", friction_reference, report);
    }
    ContactParameters {
        dimensions: dimensions(layers, report),
        friction: layers.some_numbers("friction", standard.friction, report),
        softness: softness(layers, ["solref", "solimp"], report),
        friction_reference,
        margin: layers.number("margin", report).unwrap_or(0.0),
        gap: layers.number("gap", report).unwrap_or(0.0),
    }
}

/// Checks a `pair` in a default class.
pub(super) fn check_default(layers: &Layers<'_>, report: &mut Report) {
    parameters(layers, report);
}

pub(super) fn compile(context: &mut Context<'_, '_>) {
    let handles = context.body_handles();
    let pairs = pairs(context);
    add_shapes(context, &handles, &pairs);
    for Pair { name, shapes: [a, b], parameters, origin } in pairs {
        // One without a number has a mistake.
        if let (Some(a), Some(b)) = (context.solids.shapes[a], context.solids.shapes[b]) {
            context.origins.pairs.push(origin);
            context.builder.add_pair(PairSpec { name, shapes: [a, b], parameters });
        }
    }
    exclusions(context, &handles);
}

/// What the builder has of the scene already.
#[derive(Default)]
pub(crate) struct Solids {
    /// The numbers in the builder, by those in the scene.
    pub shapes: Vec<Option<usize>>,
    fields: HashMap<usize, usize>,
    /// Or what is wrong with the vertices.
    meshes: HashMap<usize, Result<usize, &'static str>>,
    /// Whether rays see all shapes.
    has_rays: bool,
    /// The meshes that rays see as another shape.
    hollow: HashSet<usize>,
}

/// The volume of a shape or site. The error completes the sentence "its vertices ...".
pub(super) fn solid(
    context: &mut Context<'_, '_>,
    kind: &ShapeKind,
) -> Result<Solid, &'static str> {
    let Context { scene, builder, solids, files, .. } = context;
    Ok(match *kind {
        ShapeKind::Plane { .. } => Solid::Plane,
        ShapeKind::HeightField { field } => {
            let add = || builder.add_height_field(scene.height_fields[field].grid.clone());
            Solid::HeightField(*solids.fields.entry(field).or_insert_with(add))
        }
        ShapeKind::Sphere { radius } => Solid::Sphere { radius },
        ShapeKind::Capsule { radius, half_length } => Solid::Capsule { radius, half_length },
        ShapeKind::Cylinder { radius, half_length } => Solid::Cylinder { radius, half_length },
        ShapeKind::Ellipsoid { semi_axes } => Solid::Ellipsoid { semi_axes },
        ShapeKind::Box { half_lengths } => Solid::Box { half_lengths },
        ShapeKind::Mesh { mesh } => {
            let add = || {
                let count = scene.meshes[mesh].vertices.len();
                let has_room = reserve(*files, count, memory::HULL);
                has_room.map_err(|_| "need too much memory or time for their convex hull")?;
                let convex = ConvexMesh::new(&scene.meshes[mesh].vertices)?;
                if solids.has_rays && has_hollows(&scene.meshes[mesh], &convex, *files) {
                    solids.hollow.insert(mesh);
                }
                Ok(builder.add_convex_mesh(convex))
            };
            Solid::Mesh((*solids.meshes.entry(mesh).or_insert_with(add))?)
        }
    })
}

/// Whether sensors need shapes that can touch nothing: for rays, and by their names.
fn watched_by_sensors(context: &Context<'_, '_>) -> (bool, bool) {
    let (mut by_rays, mut by_name) = (false, false);
    if !context.has_sensors {
        return (by_rays, by_name);
    }
    for element in context.sources.iter().flat_map(|source| source.document.elements()) {
        let is_sensor = || element.holder().is_some_and(|holder| holder.name() == "sensor");
        match element.name() {
            "optical_flow" => by_rays = true,
            "rangefinder" => by_rays |= is_sensor(),
            "distance" | "normal" | "fromto" | "contact" => by_name |= is_sensor(),
            _ => {}
        }
    }
    (by_rays, by_name)
}

/// Whether a ray of a sensor can hit the shapes of a body. Those of its own body never can.
fn is_in_a_ray(context: &Context<'_, '_>, body: usize) -> bool {
    let elements = context.sources.iter().flat_map(|source| source.document.elements());
    let mut rays = elements.filter(|own| matches!(own.name(), "optical_flow" | "rangefinder"));
    rays.any(|ray| {
        let site = ray.value("site").unwrap_or_default();
        let site = context.scene.sites.iter().find(|own| own.name == site);
        // A copied site has another name, and nobody knows here where it is.
        site.is_none_or(|site| site.body != body)
    })
}

/// Adds the shapes that can touch something, or that sensors need, to the builder.
fn add_shapes(context: &mut Context<'_, '_>, handles: &[BodyHandle], pairs: &[Pair]) {
    let mut is_paired = vec![false; context.scene.shapes.len()];
    for shape in pairs.iter().flat_map(|pair| pair.shapes) {
        is_paired[shape] = true;
    }
    let (by_rays, by_name) = watched_by_sensors(context);
    context.solids.has_rays = by_rays;
    context.solids.shapes = vec![None; is_paired.len()];
    let candidates = std::mem::take(&mut context.candidates);
    for (index, Candidate { element, surface, origin }) in candidates.into_iter().enumerate() {
        let shape = context.scene.shapes[index].clone();
        let touches =
            shape.collision_type != 0 || shape.collision_affinity != 0 || is_paired[index];
        let visibility = visibility(context, &shape);
        let is_seen = by_rays && visibility != Visibility::Hidden;
        if !touches && !is_seen && !by_name {
            continue;
        }
        let solid = match solid(context, &shape.kind) {
            Ok(solid) => solid,
            Err(problem) if touches => {
                let text = format!(
                    "nothing can touch this mesh: its vertices {problem}. Use another shape such \
                     as a thin box, or set 'contype' and 'conaffinity' to 0"
                );
                context.report.error_at(element, "mesh", text);
                continue;
            }
            Err(problem) => {
                let text = format!("sensors cannot notice this mesh: its vertices {problem}");
                context.report.warn_at(element, "mesh", text);
                continue;
            }
        };
        if let ShapeKind::Mesh { mesh } = shape.kind
            && is_seen
            && context.solids.hollow.contains(&mesh)
            && is_in_a_ray(context, shape.body)
        {
            let text = "the rays of sensors see this mesh without its hollows, as contacts do; \
                        several convex shapes describe it better";
            context.report.warn_at(element, "mesh", text);
        }
        let Surface { dimensions, priority, friction, softness, margin, gap } = surface;
        context.origins.shapes.push(origin);
        context.solids.shapes[index] = Some(context.builder.add_shape(ShapeSpec {
            name: shape.name,
            body: handles[shape.body],
            position: shape.position,
            attitude: shape.attitude,
            solid,
            collision_type: shape.collision_type,
            collision_affinity: shape.collision_affinity,
            dimensions,
            priority,
            friction,
            softness,
            margin,
            gap,
            visibility,
        }));
    }
}

/// What rays see of a shape. If it has a material, MuJoCo asks only for the opacity of
/// that.
fn visibility(context: &Context<'_, '_>, shape: &Shape) -> Visibility<f64> {
    let material = shape.material.and_then(|material| context.scene.materials.get(material));
    let [.., opacity] = material.map_or(shape.color, |material| material.color);
    match shape.kind {
        _ if opacity == 0.0 => Visibility::Hidden,
        ShapeKind::Plane { shown } if shown != [0.0; 2] => Visibility::Within(shown),
        _ => Visibility::Full,
    }
}

/// Whether a corner of the convex shape around a mesh lies clearly in front of one of the
/// triangles of the mesh.
///
/// This can take minutes for a very large one. If the loading has to end meanwhile, what it
/// says does not matter any more.
fn has_hollows(mesh: &Mesh, convex: &ConvexMesh, files: &dyn Files) -> bool {
    let corners = convex.vertices();
    let size = corners.iter().map(|corner| corner.norm()).fold(0.0, f64::max);
    let at = |index: u32| mesh.vertices.get(index as usize).map(|vertex| vertex.cast::<f64>());
    mesh.triangles.iter().any(|[a, b, c]| {
        if files.reserve(0).is_err() {
            return true;
        }
        let (Some(a), Some(b), Some(c)) = (at(*a), at(*b), at(*c)) else { return false };
        let across = (b - a).cross(c - a);
        let normal = across * (1.0 / across.norm());
        // One without an area has no normal, and this is never true.
        corners.iter().any(|corner| (*corner - a).dot(normal) > 1e-3 * size)
    })
}

struct Pair {
    name: String,
    /// By their numbers in the scene.
    shapes: [usize; 2],
    parameters: ContactParameters<f64>,
    origin: Origin,
}

fn pairs(context: &mut Context<'_, '_>) -> Vec<Pair> {
    let mut pairs = Vec::new();
    for (element, scope, shapes) in found(context, "pair", Kind::Geom, ["geom1", "geom2"]) {
        let errors = context.report.errors();
        let name = context.names.add(Kind::Pair, element, &scope, pairs.len(), context.report);
        let layers = context.layers(element, &scope);
        let parameters = parameters(&layers, context.report);
        // The scene leaves out shapes with a mistake, so the numbers of others are wrong.
        if context.report.has_errors() {
            continue;
        }
        let [a, b] = shapes.map(|shape| &context.scene.shapes[shape].kind);
        // MuJoCo accepts them, but finds nothing or something without a sense.
        let problem = if shapes[0] == shapes[1] {
            "a shape cannot touch itself, so this pair has no effect"
        } else if most_contacts_between(form(a), form(b), true) == 0 {
            "planes and height fields cannot touch each other, so this pair has no effect"
        } else {
            let origin = Origin::new(element, errors, context.report);
            pairs.push(Pair { name, shapes, parameters, origin });
            continue;
        };
        context.report.warn(element, problem);
    }
    pairs
}

fn form(kind: &ShapeKind) -> rustaerial_model::Form {
    use rustaerial_model::Form;
    match kind {
        ShapeKind::Plane { .. } => Form::Plane,
        ShapeKind::HeightField { .. } => Form::HeightField,
        ShapeKind::Sphere { .. } => Form::Sphere,
        ShapeKind::Capsule { .. } => Form::Capsule,
        ShapeKind::Ellipsoid { .. } => Form::Ellipsoid,
        ShapeKind::Cylinder { .. } => Form::Cylinder,
        ShapeKind::Box { .. } => Form::Box,
        ShapeKind::Mesh { .. } => Form::Mesh,
    }
}

fn exclusions(context: &mut Context<'_, '_>, handles: &[BodyHandle]) {
    let found = found(context, "exclude", Kind::Body, ["body1", "body2"]);
    for (index, (element, scope, bodies)) in found.into_iter().enumerate() {
        context.names.add(Kind::Exclusion, element, &scope, index, context.report);
        let [first, second] = bodies.map(|body| handles[body]);
        context.builder.add_exclusion(first, second);
    }
}

/// The elements of `contact` with this name, with the numbers of the two things that
/// they name.
///
/// If these were copied, so is the element: once for each copy that has both, or that
/// has one of them where the other is outside of it.
fn found<'a>(
    context: &mut Context<'a, '_>,
    name: &str,
    kind: Kind,
    attributes: [&str; 2],
) -> Vec<(Element<'a>, Scope, [usize; 2])> {
    let mut all = Vec::new();
    let sources = context.sources;
    for (source, content) in sources.iter().enumerate() {
        for element in content.section("contact").filter(|element| element.name() == name) {
            let layers = Layers::only(element);
            if !layers.require(&attributes, context.report) {
                continue;
            }
            let [first, second] =
                attributes.map(|attribute| meant(context, source, kind, element, attribute));
            let mut has_any = first.is_empty() || second.is_empty();
            for a in &first {
                for b in &second {
                    if !belong_together(a, b, source) {
                        continue;
                    }
                    if !context.count(element) {
                        return all;
                    }
                    has_any = true;
                    let inner = if a.affixes().letters() > b.affixes().letters() { a } else { b };
                    let scope =
                        Scope { affixes: inner.named.affixes.clone(), ..Scope::new(source) };
                    all.push((element, scope, [a.named.index, b.named.index]));
                }
            }
            if !has_any && source == 0 {
                let text = format!(
                    "'{}' and '{}' are the names of copies that <replicate> makes at different \
                     places; use the full names of two copies",
                    attributes[0], attributes[1]
                );
                context.report.error(element, text);
            }
        }
    }
    all
}

/// Something that a name in a file can mean.
pub(super) struct Meant {
    pub named: Named,
    /// Whether that is its full name, and not one that its copies share.
    pub is_full: bool,
}

impl Meant {
    /// Something by its full name. What names it is no copy.
    pub(super) fn full(index: usize, place: crate::report::Place) -> Self {
        Self { named: Named { index, affixes: Rc::default(), place }, is_full: true }
    }

    fn affixes(&self) -> &crate::names::Affixes {
        &self.named.affixes
    }
}

/// Whether an element that names both is copied for these two.
pub(super) fn belong_together(a: &Meant, b: &Meant, source: usize) -> bool {
    let (one, other) = (a.affixes(), b.affixes());
    a.is_full
        || b.is_full
        || one.is_inside(other)
        || other.is_inside(one)
        // Two parts of a model that were attached one by one.
        || (source != 0 && one.has_names_of(other))
}

/// What an attribute can mean. What was not attached is left out, but the main file must
/// name something that exists.
pub(super) fn meant(
    context: &mut Context<'_, '_>,
    source: usize,
    kind: Kind,
    element: Element<'_>,
    attribute: &str,
) -> Vec<Meant> {
    let name = element.value(attribute).unwrap_or_default();
    if kind == Kind::Body && name == "world" {
        return vec![Meant::full(0, element.place().clone())];
    }
    let names = &context.names;
    let copies = names.copies(kind, source, name).iter();
    let copies: Vec<_> = copies.filter_map(|copy| names.get(kind, copy)).cloned().collect();
    if copies.is_empty() && source == 0 {
        let named = names.find(kind, name, element, attribute, context.report);
        let full = named.map(|named| Meant::full(named.index, named.place.clone()));
        return full.into_iter().collect();
    }
    copies.into_iter().map(|named| Meant { named, is_full: false }).collect()
}
