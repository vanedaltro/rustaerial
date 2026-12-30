//! `worldbody`: the tree of bodies, and the frames in it.
//!
//! First the tree is made, with frames, replicas and attached models in place.
//! Then everything in it is compiled body by body. Some settings remove bodies
//! and shapes after that, so the parts get their numbers last.

mod reduce;

use std::collections::{HashMap, HashSet};

use rustaerial_math::Vec3;
use rustaerial_model::scene::{Camera, Light, Shape, ShapeKind, Site};
use rustaerial_model::{BodyHandle, BodySpec, JointKind, JointSpec};

use super::assets::{self, Assets};
use super::attach::{self, Library};
use super::mass::{self, Mass};
use super::shapes::{self, Solid};
use super::views::{self, View};
use super::{BodyOrigin, Context, Origin, Scope, joints, replicate, sites};
use crate::defaults::ClassId;
use crate::document::{Children, Element, NodeId};
use crate::names::Kind;
use crate::pose::Pose;
use crate::value::Layers;

/// An element of a body, with what is around it.
#[derive(Clone, Debug)]
pub(super) struct Item<'a> {
    pub element: Element<'a>,
    pub scope: Scope,
}

/// A body with what is directly in it, also inside frames, replicas and attached
/// models. The order is that of the file.
pub(super) struct Body<'a> {
    /// `None` for the world.
    pub item: Option<Item<'a>>,
    /// Its number in the [`Tree`].
    parent: usize,
    /// Its pose in its innermost frame, and in the body around it.
    pub own_pose: Pose,
    pose: Pose,
    name: String,
    is_guided: bool,
    pub inertials: Vec<Item<'a>>,
    joints: Vec<Item<'a>>,
    geoms: Vec<Item<'a>>,
    places: Vec<Item<'a>>,
    views: Vec<Item<'a>>,
    // What is compiled from these.
    mass: Mass,
    pub solids: Vec<Solid<'a>>,
    sites: Vec<Site>,
    cameras: Vec<View<'a, Camera>>,
    lights: Vec<View<'a, Light>>,
    /// Whether it has mistakes that are reported already.
    has_errors: bool,
    /// Whether it became a part of the body around it.
    is_fused: bool,
}

/// All bodies, each after the one around it, in the order of the file.
pub(super) struct Tree<'a> {
    pub bodies: Vec<Body<'a>>,
    /// The bodies and frames so far, by their names. Another `attach` can copy
    /// them.
    pub found: HashMap<(Kind, String), Item<'a>>,
    /// The attached models, with the scopes of their assets.
    pub models: Vec<Scope>,
    /// The elements that brought them, with what stands in front of the names. In
    /// a copy such an element brings nothing more.
    pub attached: HashSet<(NodeId, String)>,
    /// The number of the source whose world it is.
    pub source: usize,
}

/// Elements whose content still has to be put into a body.
pub(super) struct Level<'a> {
    pub children: Children<'a>,
    pub scope: Scope,
    /// The number of the body.
    pub body: usize,
    pub part: Part,
}

/// Where the content of a body comes from, not counting that of bodies inside it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Part {
    /// The body itself, also with a `frame` around it.
    Own,
    /// A `frame` of another body or model. MuJoCo leaves its `inertial` behind.
    Attached,
    /// A `replicate`. The mass and joints would be those of the body around all
    /// copies.
    Replica,
}

pub(super) fn compile(context: &mut Context<'_, '_>) {
    let library = attach::library(context);
    let mut tree = tree_of(context, 0, &library);

    let mut assets = Assets::default();
    assets::compile(context, &Scope::new(0), &mut assets);
    for scope in &tree.models {
        assets::compile(context, scope, &mut assets);
    }

    for number in 0..tree.bodies.len() {
        compile_body(context, &mut tree.bodies, number, &assets);
    }
    let settings = &context.sources[0].settings;
    if settings.discards_visual {
        reduce::discard_visual(context, &mut tree.bodies, &mut assets);
    }
    if settings.fuses_static {
        reduce::fuse_static(context, &mut tree.bodies);
    }
    finish(context, tree.bodies, &assets);
}

/// The bodies of a source. The names are registered only for the main one, since
/// the others count only where they are attached.
pub(super) fn tree_of<'a>(
    context: &mut Context<'a, '_>,
    source: usize,
    library: &Library<'a>,
) -> Tree<'a> {
    let scope = Scope::new(source);
    let mut tree = Tree {
        bodies: vec![Body::world()],
        found: HashMap::new(),
        models: Vec::new(),
        attached: HashSet::new(),
        source,
    };
    let sections: Vec<_> =
        context.sources[source].document.root().children_named("worldbody").collect();
    let level = |section: Element<'a>| Level {
        children: section.children(),
        scope: scope.clone(),
        body: 0,
        part: Part::Own,
    };
    // Not by calling itself, because all of this can be nested deeply.
    let mut open: Vec<_> = sections.into_iter().rev().map(level).collect();
    while let Some(Level { children, scope, body, part }) = open.last_mut() {
        let (body, part) = (*body, *part);
        let Some(element) = children.next() else {
            open.pop();
            continue;
        };
        if !context.count(element) {
            break;
        }
        let item = Item { element, scope: scope.clone() };
        let here = &mut tree.bodies[body];
        match element.name() {
            "body" => {
                let name = element.value("name").unwrap_or_default();
                open.push(add_body(context, &mut tree, item, body, name));
            }
            "frame" => open.push(in_frame(context, &mut tree, item, body, part)),
            "replicate" => open.extend(replicate::copies(context, &item, body)),
            "attach" => open.extend(attach::inside(context, &mut tree, &item, body, library)),
            "joint" | "freejoint" if part == Part::Replica => {
                let text = "a joint cannot be directly in <replicate>, only in a body inside it";
                context.report.error(element, text);
            }
            "inertial" if part != Part::Own => {
                let text = "directly in a <replicate> or an attached frame, this has no effect, as \
                            in MuJoCo";
                context.report.warn(element, text);
            }
            "joint" | "freejoint" | "inertial" if body == 0 => {
                // Those directly in the world are reported by `check`.
                if element.holder().is_some_and(|holder| holder.name() != "worldbody") {
                    context.report.error(element, "the world cannot have joints or mass");
                }
            }
            "joint" | "freejoint" => here.joints.push(item),
            "inertial" => here.inertials.push(item),
            "geom" => here.geoms.push(item),
            "site" => here.places.push(item),
            "camera" | "light" => here.views.push(item),
            // `check` has reported the others.
            _ => {}
        }
    }
    tree
}

impl Body<'_> {
    fn world() -> Self {
        Self {
            item: None,
            parent: 0,
            own_pose: Pose::HERE,
            pose: Pose::HERE,
            name: String::new(),
            is_guided: false,
            inertials: Vec::new(),
            joints: Vec::new(),
            geoms: Vec::new(),
            places: Vec::new(),
            views: Vec::new(),
            mass: Mass::default(),
            solids: Vec::new(),
            sites: Vec::new(),
            cameras: Vec::new(),
            lights: Vec::new(),
            has_errors: false,
            is_fused: false,
        }
    }

    /// Whether it moves against the body around it, or is meant to be moved.
    fn is_moving(&self) -> bool {
        !self.joints.is_empty() || self.is_guided
    }

    /// Changes the axes in which everything in the body is given: `frame` is where
    /// the old ones are in the new ones.
    fn move_content(&mut self, frame: &Pose) {
        for Solid { shape, mass, .. } in &mut self.solids {
            move_to(frame, &mut shape.position, &mut shape.attitude);
            *mass = mass::in_frame(frame, *mass);
        }
        for site in &mut self.sites {
            move_to(frame, &mut site.position, &mut site.attitude);
        }
        for View { it: camera, .. } in &mut self.cameras {
            move_to(frame, &mut camera.position, &mut camera.attitude);
        }
        for View { it: light, .. } in &mut self.lights {
            light.position = frame.point(light.position);
            light.direction = frame.attitude.rotate(light.direction);
        }
    }
}

fn move_to(frame: &Pose, position: &mut Vec3<f64>, attitude: &mut rustaerial_math::Quat<f64>) {
    let pose = frame.then(Pose { position: *position, attitude: *attitude });
    (*position, *attitude) = (pose.position, pose.attitude);
}

/// The class of what is inside a body, frame or replica.
pub(super) fn class_inside(context: &mut Context<'_, '_>, item: &Item<'_>) -> ClassId {
    let classes = &context.sources[item.scope.source].classes;
    classes.named(item.element, "childclass", item.scope.class, context.report)
}

/// Adds a body to the tree. Returns what is in it. `name` is that in the file.
pub(super) fn add_body<'a>(
    context: &mut Context<'a, '_>,
    tree: &mut Tree<'a>,
    item: Item<'a>,
    parent: usize,
    name: &str,
) -> Level<'a> {
    let Item { element, scope } = &item;
    let element = *element;
    let class = class_inside(context, &item);
    let scope_inside = Scope { class, frame: Pose::HERE, ..scope.clone() };
    let errors = context.report.errors();
    let layers = Layers::only(element);
    let settings = &context.sources[scope.source].settings;
    let own_pose = Pose::read(&layers, settings, context.report);
    let pose = scope.frame.then(own_pose);
    let is_guided = layers.boolean("mocap", context.report).unwrap_or(false);
    let number = tree.bodies.len();
    let name = add_name(context, tree, Kind::Body, name, &item, number);
    let has_errors = context.report.errors() > errors;
    let item = Some(item);
    let body = Body { item, parent, own_pose, pose, name, is_guided, has_errors, ..Body::world() };
    tree.bodies.push(body);
    Level { children: element.children(), scope: scope_inside, body: number, part: Part::Own }
}

/// What is in a `frame`.
pub(super) fn in_frame<'a>(
    context: &mut Context<'a, '_>,
    tree: &mut Tree<'a>,
    item: Item<'a>,
    body: usize,
    part: Part,
) -> Level<'a> {
    let class = class_inside(context, &item);
    let name = item.element.value("name").unwrap_or_default();
    add_name(context, tree, Kind::Frame, name, &item, 0);
    let Item { element, scope } = item;
    let settings = &context.sources[scope.source].settings;
    let pose = Pose::read(&Layers::only(element), settings, context.report);
    let frame = scope.frame.then(pose);
    Level { children: element.children(), scope: Scope { class, frame, ..scope }, body, part }
}

fn add_name<'a>(
    context: &mut Context<'a, '_>,
    tree: &mut Tree<'a>,
    kind: Kind,
    written: &str,
    item: &Item<'a>,
    number: usize,
) -> String {
    let Item { element, scope } = item;
    let name = if tree.source == 0 {
        context.names.add_as(kind, written, *element, scope, number, context.report)
    } else if context.names.has_room(
        scope.affixes.letters() + written.len(),
        *element,
        context.report,
    ) {
        scope.affixes.name(written)
    } else {
        String::new()
    };
    if !name.is_empty() {
        tree.found.entry((kind, name.clone())).or_insert_with(|| item.clone());
    }
    name
}

/// Compiles what is in a body, but not its joints.
fn compile_body<'a>(
    context: &mut Context<'a, '_>,
    bodies: &mut [Body<'a>],
    number: usize,
    assets: &Assets,
) {
    let errors = context.report.errors();
    let is_fixed = is_fixed(bodies, number);
    let body = &mut bodies[number];
    let source = body.item.as_ref().map(|item| item.scope.source);
    let has_mass = source.is_some_and(|source| {
        let source = context.sources[source].settings.mass_source;
        mass::is_from_shapes(source, !body.inertials.is_empty())
    });
    for item in std::mem::take(&mut body.geoms) {
        let Some(solid) = shapes::compile(context, &item, assets, has_mass) else { continue };
        if matches!(solid.shape.kind, ShapeKind::Plane { .. }) && !is_fixed {
            context.report.error(item.element, "a plane can only be in a body that never moves");
        }
        body.solids.push(solid);
    }
    body.mass = mass::of_body(context, body);
    if body.is_guided
        && let Some(Item { element, .. }) = body.item
    {
        if body.parent != 0 || !body.joints.is_empty() {
            let text = "a body with 'mocap' must be directly in the world and have no joints";
            context.report.error_at(element, "mocap", text);
        } else {
            let text = "nothing can move a body with 'mocap' yet, so it stays where it is";
            context.report.warn_at(element, "mocap", text);
        }
    }
    // Mistakes in what follows do not change what the engine gets.
    body.has_errors |= context.report.errors() > errors;
    for item in std::mem::take(&mut body.places) {
        body.sites.extend(sites::compile(context, &item));
    }
    for item in std::mem::take(&mut body.views) {
        if item.element.name() == "camera" {
            body.cameras.push(views::camera(context, &item));
        } else {
            body.lights.push(views::light(context, &item));
        }
    }
}

/// Whether nothing moves a body in a step. Those that a program moves count too.
fn is_fixed(bodies: &[Body<'_>], mut number: usize) -> bool {
    while number != 0 && !bodies[number].is_moving() {
        number = bodies[number].parent;
    }
    bodies[number].joints.is_empty()
}

/// Hands everything over to the builder and the scene, with its final numbers.
fn finish<'a>(context: &mut Context<'a, '_>, bodies: Vec<Body<'a>>, assets: &Assets) {
    let mut numbers = vec![0; bodies.len()];
    let mut next = 0;
    for (number, body) in numbers.iter_mut().zip(&bodies) {
        if !body.is_fused {
            *number = next;
            next += 1;
            context.names.renumber(Kind::Body, &body.name, *number);
        }
    }
    warn_about_contact(context, &bodies);
    let scale = mass_scale(context, &bodies);
    let mut has_children = vec![false; bodies.len()];
    for body in bodies.iter().skip(1).filter(|body| !body.is_fused) {
        has_children[body.parent] = true;
    }
    let mut handles = vec![BodyHandle::WORLD; bodies.len()];
    for (index, mut body) in bodies.into_iter().enumerate() {
        if body.is_fused {
            continue;
        }
        if let Some(Item { element, scope }) = body.item.clone() {
            let mut origins = Vec::new();
            let mut joints: Vec<JointSpec> = Vec::new();
            for item in &body.joints {
                let errors = context.report.errors();
                joints.push(joints::compile(context, item));
                origins.push(Origin::new(item.element, errors, context.report));
            }
            if let ([joint], [item]) = (&joints[..], &body.joints[..])
                && joint.kind == JointKind::Free
            {
                let words = [("false", Some(false)), ("true", Some(true)), ("auto", None)];
                let own = Layers::only(item.element).word("align", &words, context.report);
                let by_default = context.sources[scope.source].settings.aligns_free;
                if own.flatten().unwrap_or(by_default) && !has_children[index] {
                    align(&mut body);
                }
            }
            let errors = context.report.errors() - usize::from(body.has_errors);
            let origin = Origin::new(element, errors, context.report);
            context.origins.bodies.push(BodyOrigin { body: origin, joints: origins });
            if body.is_guided {
                context.scene.guided_bodies.push(numbers[index]);
            }
            let mut mass = body.mass.properties;
            mass.mass *= scale;
            mass.principal = mass.principal * scale;
            let ellipsoids =
                body.solids.iter().filter_map(|solid| shapes::ellipsoid(solid, assets)).collect();
            let Pose { position, attitude } = body.pose;
            let name = std::mem::take(&mut body.name);
            let spec = BodySpec { name, position, attitude, mass, joints, ellipsoids };
            handles[index] = context.builder.add_body(handles[body.parent], spec);
        }
        finish_content(context, body, numbers[index]);
    }
}

/// Moves the frame of a body to its centre of mass and principal axes. Then the
/// position of its free joint is that of its centre of mass.
fn align(body: &mut Body<'_>) {
    let mass = &mut body.mass.properties;
    let center = Pose { position: mass.center, attitude: mass.attitude };
    body.pose = body.pose.then(center);
    (mass.center, mass.attitude) = (Pose::HERE.position, Pose::HERE.attitude);
    let back = center.attitude.conjugate();
    body.move_content(&Pose { position: -back.rotate(center.position), attitude: back });
}

/// Adds what is fixed to a body to the scene.
fn finish_content(context: &mut Context<'_, '_>, body: Body<'_>, number: usize) {
    for solid in body.solids {
        let index = context.scene.shapes.len();
        context.names.renumber(Kind::Geom, &solid.shape.name, index);
        context.scene.shapes.push(Shape { body: number, ..solid.shape });
    }
    for site in body.sites {
        context.names.renumber(Kind::Site, &site.name, context.scene.sites.len());
        context.scene.sites.push(Site { body: number, ..site });
    }
    for View { item, it: camera } in body.cameras {
        context.names.renumber(Kind::Camera, &camera.name, context.scene.cameras.len());
        let aim = views::aim(context, &item, camera.aim);
        context.scene.cameras.push(Camera { body: number, aim, ..camera });
    }
    for View { item, it: light } in body.lights {
        context.names.renumber(Kind::Light, &light.name, context.scene.lights.len());
        let aim = views::aim(context, &item, light.aim);
        context.scene.lights.push(Light { body: number, aim, ..light });
    }
}

/// The factor for all masses that `settotalmass` asks for.
fn mass_scale(context: &Context<'_, '_>, bodies: &[Body<'_>]) -> f64 {
    const LEAST: f64 = 1e-15;
    let wanted = context.sources[0].settings.total_mass;
    if wanted <= 0.0 {
        return 1.0;
    }
    let bodies = bodies.iter().filter(|body| !body.is_fused);
    let total: f64 = bodies.map(|body| body.mass.properties.mass).sum();
    (wanted / total.max(LEAST)).max(LEAST)
}

/// Says once that shapes go through each other, if any could touch.
fn warn_about_contact(context: &mut Context<'_, '_>, bodies: &[Body<'_>]) {
    // For each bit two bodies with it, as one of them can be the same body.
    let mut types = [[None; 2]; 32];
    let mut affinities = [[None; 2]; 32];
    let add = |of_bit: &mut [Option<usize>; 2], body: usize| match of_bit {
        [None, _] => of_bit[0] = Some(body),
        [Some(first), second @ None] if *first != body => *second = Some(body),
        _ => {}
    };
    // The body that a body moves with.
    let mut roots = vec![0; bodies.len()];
    for (number, body) in bodies.iter().enumerate() {
        roots[number] = if body.is_moving() { number } else { roots[body.parent] };
        let root = roots[number];
        for solid in &body.solids {
            let Shape { collision_type, collision_affinity, .. } = solid.shape;
            for bit in 0..32 {
                let has_type = collision_type >> bit & 1 == 1;
                let has_affinity = collision_affinity >> bit & 1 == 1;
                let other = |found: [Option<usize>; 2]| {
                    found.into_iter().flatten().any(|other| other != root)
                };
                if has_type && other(affinities[bit]) || has_affinity && other(types[bit]) {
                    let text = "contact is not supported yet, so this shape and others go through \
                                each other; add-contact brings it";
                    context.report.warn(solid.item.element, text);
                    return;
                }
                if has_type {
                    add(&mut types[bit], root);
                }
                if has_affinity {
                    add(&mut affinities[bit], root);
                }
            }
        }
    }
}
