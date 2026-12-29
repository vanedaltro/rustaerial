//! Removes shapes that are only seen, and bodies that never move. The rules are
//! those of `mjCModel::DiscardVisual` and `mjCModel::FuseStatic` of MuJoCo 4.2.0,
//! see THIRD-PARTY.md.

use std::collections::HashSet;

use rustaerial_model::scene::ShapeKind;

use super::{Body, Item};
use crate::compile::Context;
use crate::compile::assets::Assets;
use crate::compile::mass::{self, LEAST};
use crate::document::Element;
use crate::names::Kind;
use crate::settings::MassSource;
use crate::value::Layers;

/// The smallest mass of a body that counts. MuJoCo's `mjMINVAL`.
const LEAST_MASS: f64 = 1e-15;

/// What other elements name, which has to stay.
struct Referenced {
    /// The kind of each element and its full name.
    names: HashSet<(Kind, String)>,
    /// The bodies with a force or torque sensor, by their numbers in the tree.
    measured: HashSet<usize>,
}

impl Referenced {
    fn new(context: &Context<'_, '_>, bodies: &[Body<'_>]) -> Self {
        const SECTIONS: [&str; 8] = [
            "contact",
            "tendon",
            "equality",
            "actuator",
            "sensor",
            "custom",
            "deformable",
            "aerial",
        ];
        let mut all = Self { names: HashSet::new(), measured: HashSet::new() };
        let mut sites = HashSet::new();
        for (number, source) in context.sources.iter().enumerate() {
            let mut open: Vec<_> = SECTIONS
                .into_iter()
                .chain(["asset"])
                .flat_map(|name| source.document.root().children_named(name))
                .collect();
            while let Some(element) = open.pop() {
                open.extend(element.children());
                open.extend(element.block());
                for (kind, name) in names_in(element) {
                    all.names.extend(full_names(context, number, kind, name));
                }
                if matches!(element.name(), "force" | "torque") {
                    let site = element.value("site").unwrap_or_default();
                    sites.extend(full_names(context, number, Kind::Site, site));
                }
            }
        }
        for (number, body) in bodies.iter().enumerate() {
            let views = body.cameras.iter().map(|camera| &camera.item);
            for item in views.chain(body.lights.iter().map(|light| &light.item)) {
                let target = item.element.value("target").unwrap_or_default();
                all.names.insert((Kind::Body, item.scope.affixes.name(target)));
            }
            if body.sites.iter().any(|site| sites.contains(&(Kind::Site, site.name.clone()))) {
                all.measured.insert(number);
            }
        }
        all
    }

    fn has(&self, kind: Kind, name: &str) -> bool {
        !name.is_empty() && self.names.contains(&(kind, name.to_owned()))
    }
}

/// The bodies, geoms and meshes that the attributes of an element name.
fn names_in(element: Element<'_>) -> Vec<(Kind, &str)> {
    let mut found = Vec::new();
    for attribute in element.attributes() {
        let object = |of: &str| match element.value(of) {
            Some("body" | "xbody") => Some(Kind::Body),
            Some("geom") => Some(Kind::Geom),
            Some("mesh") => Some(Kind::Mesh),
            _ => None,
        };
        let kind = match attribute.name.as_str() {
            "body" | "body1" | "body2" => Some(Kind::Body),
            "geom" | "geom1" | "geom2" => Some(Kind::Geom),
            "objname" => object("objtype"),
            "refname" => object("reftype"),
            _ => None,
        };
        // Some take a list of names.
        let names = attribute.value.split_ascii_whitespace();
        found.extend(kind.into_iter().flat_map(|kind| names.clone().map(move |name| (kind, name))));
    }
    found
}

/// The compiled elements that a name in a source can mean: all copies of the one
/// there, or in the main file also one with this full name.
fn full_names(
    context: &Context<'_, '_>,
    number: usize,
    kind: Kind,
    name: &str,
) -> Vec<(Kind, String)> {
    let copies = context.names.copies(kind, number, name).iter().cloned();
    let itself = (number == 0).then(|| name.to_owned());
    copies.chain(itself).map(|name| (kind, name)).collect()
}

/// `discardvisual`: removes the shapes that nothing can touch, with their meshes
/// and all materials. The mass of the bodies stays the same.
pub(super) fn discard_visual(
    context: &mut Context<'_, '_>,
    bodies: &mut [Body<'_>],
    assets: &mut Assets,
) {
    let referenced = Referenced::new(context, bodies);
    let mut used = vec![false; context.scene.meshes.len()];
    for (used, mesh) in used.iter_mut().zip(&context.scene.meshes) {
        *used = referenced.has(Kind::Mesh, &mesh.name);
    }
    for body in &mut *bodies {
        let settings = body.item.as_ref().map(|item| &context.sources[item.scope.source].settings);
        let mut loses_mass = false;
        for mut solid in std::mem::take(&mut body.solids) {
            let shape = &mut solid.shape;
            if shape.collision_type != 0
                || shape.collision_affinity != 0
                || solid.fluid.is_some()
                || referenced.has(Kind::Geom, &shape.name)
            {
                (shape.material, shape.color) = (None, solid.own_color);
                // Also the mesh that another shape was only fitted to.
                if let Some(mesh) = solid.mesh {
                    used[mesh] = true;
                }
                body.solids.push(solid);
                continue;
            }
            context.names.remove(Kind::Geom, &shape.name);
            let counts = settings.is_some_and(|settings| {
                let [first, last] = settings.mass_groups;
                (first..=last).contains(&shape.group) && solid.mass.mass > LEAST
            });
            loses_mass |= counts;
        }
        if body.mass.is_from_shapes && loses_mass {
            if let (Some(settings), Some(item)) = (settings, &body.item)
                && settings.mass_source == MassSource::ShapesFirst
            {
                let text = "'discardvisual' would change the mass of this body, because with \
                            'inertiafromgeom' as 'true' it is always that of the shapes";
                context.report.error(item.element, text);
            }
            body.mass.is_from_shapes = false;
        }
        for site in &body.sites {
            if let ShapeKind::Mesh { mesh } = site.kind {
                used[mesh] = true;
            }
        }
    }
    let numbers = keep_meshes(context, assets, &used);
    for body in bodies {
        let shapes = body.solids.iter_mut().map(|solid| &mut solid.shape.kind);
        for kind in shapes.chain(body.sites.iter_mut().map(|site| &mut site.kind)) {
            if let ShapeKind::Mesh { mesh } = kind {
                *mesh = numbers[*mesh];
            }
        }
    }
}

/// Removes the meshes that are not used, and all materials. Returns the new
/// numbers of the meshes.
fn keep_meshes(context: &mut Context<'_, '_>, assets: &mut Assets, used: &[bool]) -> Vec<usize> {
    let mut numbers = Vec::new();
    let mut next = 0;
    for (mesh, &used) in context.scene.meshes.iter().zip(used) {
        numbers.push(next);
        if used {
            context.names.renumber(Kind::Mesh, &mesh.name, next);
            next += 1;
        } else {
            context.names.remove(Kind::Mesh, &mesh.name);
        }
    }
    let mut keep = used.iter();
    context.scene.meshes.retain(|_| keep.next() == Some(&true));
    let mut keep = used.iter();
    assets.extents.retain(|_| keep.next() == Some(&true));
    assets.materials.clear();
    context.scene.materials.clear();
    numbers
}

/// `fusestatic`: makes bodies without joints a part of the body around them, if
/// nothing names them and the result moves in the same way.
pub(super) fn fuse_static(context: &mut Context<'_, '_>, bodies: &mut [Body<'_>]) {
    let referenced = Referenced::new(context, bodies);
    let options = &context.builder.options;
    // The forces of a fluid depend on the bodies one by one.
    let has_fluid = options.density != 0.0 || options.viscosity != 0.0;
    let mut grown = Vec::new();
    for number in 1..bodies.len() {
        // The bodies come after those around them, so these are done already.
        let (before, after) = bodies.split_at_mut(number);
        let [body, ..] = after else { return };
        let around = &before[body.parent];
        if around.is_fused {
            body.pose = around.pose.then(body.pose);
            body.parent = around.parent;
        }
        let Some(item) = body.item.clone() else { continue };
        if body.is_moving()
            || !can_fuse(&item, context)
            || referenced.has(Kind::Body, &body.name)
            || referenced.measured.contains(&number)
        {
            continue;
        }

        let parent = &mut before[body.parent];
        let is_in_world = body.parent == 0;
        let mass = body.mass.properties.mass;
        let has_mass = !is_in_world && mass >= LEAST_MASS;
        if has_mass && carried_part(body, context) != carried_part(parent, context) {
            continue;
        }
        let has_ellipsoid = body.solids.iter().any(|solid| solid.fluid.is_some());
        if has_fluid && !is_in_world && (has_mass || has_ellipsoid) {
            continue;
        }
        let settings_of = |body: &Body<'_>| {
            let source = body.item.as_ref().map_or(0, |item| item.scope.source);
            &context.sources[source].settings
        };
        let (own, others) = (settings_of(body), settings_of(parent));
        // Then the mass can be found again from the shapes of both.
        let is_same_rule = [&body.mass, &parent.mass]
            .into_iter()
            .all(|mass| mass.is_from_shapes && !mass.is_adjusted)
            && own.mass_groups == others.mass_groups;
        // Otherwise new shapes without a mass that counts must not change it.
        let keeps_mass = !has_mass
            && !is_same_rule
            && !is_in_world
            && parent.mass.is_from_shapes
            && !body.solids.is_empty();
        let changes_rule = (has_mass || keeps_mass) && !is_same_rule;
        if changes_rule && others.mass_source == MassSource::ShapesFirst {
            continue;
        }
        if has_mass {
            let own = mass::in_frame(&body.pose, body.mass.properties);
            let sum = mass::sum(&[parent.mass.properties, own]);
            if sum.principal.z.is_nan() || sum.principal.z < LEAST {
                let text = "'fusestatic' cannot make this body a part of the one around it: \
                            together they have no moment of inertia about some axis";
                context.report.error(item.element, text);
            }
            parent.mass.properties = sum;
            parent.mass.is_adjusted |= body.mass.is_adjusted;
        }
        if changes_rule {
            parent.mass.is_from_shapes = false;
        }

        let pose = body.pose;
        body.move_content(&pose);
        parent.solids.append(&mut body.solids);
        parent.sites.append(&mut body.sites);
        parent.cameras.append(&mut body.cameras);
        parent.lights.append(&mut body.lights);
        parent.has_errors |= body.has_errors;
        body.is_fused = true;
        context.names.remove(Kind::Body, &body.name);
        grown.push(body.parent);
    }
    // With all shapes at once the sum has the same roundings as in MuJoCo.
    grown.sort_unstable();
    grown.dedup();
    for number in grown {
        let body = &mut bodies[number];
        if !body.is_fused && body.mass.is_from_shapes {
            body.mass = mass::of_body(context, body);
        }
    }
}

/// Whether a body without joints says nothing against it.
fn can_fuse(item: &Item<'_>, context: &mut Context<'_, '_>) -> bool {
    let element = item.element;
    let may = Layers::only(element).boolean("fuse", context.report).unwrap_or(true);
    let sleeps = element.value("sleep").is_some_and(|sleep| sleep != "auto");
    may && !sleeps && element.children_named("plugin").next().is_none()
}

/// How much of the weight of a body something carries, `gravcomp`. It has its own
/// warning.
fn carried_part(body: &Body<'_>, context: &mut Context<'_, '_>) -> f64 {
    let layers = body.item.as_ref().map(|item| Layers::only(item.element));
    layers.and_then(|layers| layers.number("gravcomp", context.report)).unwrap_or(0.0)
}
