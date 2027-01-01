//! URDF files: turned into a description in the terms of MuJoCo XML.
//!
//! What a file means follows `xml_urdf.cc` of MuJoCo 4.2.0, see THIRD-PARTY.md.
//! The differences are listed in `docs/mjcf-support.md`: every link stays a body
//! of its own, one without `inertial` has no mass, visual shapes are kept, and
//! `package://` paths are found.

mod joints;
mod shapes;

use std::collections::HashMap;

use joints::Kind;
use shapes::Shapes;

use crate::check;
use crate::document::{Document, Element, Node, NodeId};
use crate::files::Files;
use crate::known::URDF;
use crate::pose::{self, Pose};
use crate::report::{OtherNames, Report};
use crate::settings::Settings;
use crate::value::Layers;
use crate::xml::MAX_DEPTH;
use rustaerial_math::{Quat, SymMat3, Vec3};

/// What the elements of the result are called in the URDF file.
const NAMES: OtherNames = &[("body", "link"), ("geom", "geometry")];

/// The attributes of `compiler` that do not reach the second stage: angles are
/// always in radians, and the paths of files are complete already.
const NOT_COPIED: [&str; 5] = ["angle", "strippath", "meshdir", "texturedir", "assetdir"];

struct Link<'a> {
    element: Element<'a>,
    name: &'a str,
    /// The joint that holds it. The root has none.
    joint: Option<Element<'a>>,
    children: Vec<usize>,
}

/// The same model as a `<mujoco>` description. Its elements keep the places that
/// they have in the URDF file, so that messages point there.
///
/// Mistakes are reported, and what is wrong is left out or replaced, so that the
/// second stage can look for more.
pub(crate) fn to_mujoco(
    robot: &Document,
    files: &dyn Files,
    report: &mut Report,
) -> Option<Document> {
    let robot = robot.root();
    if let Some(element) = robot.children().find(|child| child.name().starts_with("xacro:")) {
        report.error(element, "this is a xacro file; run the program 'xacro' on it first");
        return None;
    }
    // `check` looks through includes, and does not see them.
    for node in robot.nodes() {
        if let Node::Element(element) = node
            && element.name() == "include"
        {
            report.warn(element, "URDF has no includes, so this has no effect");
        }
    }
    check::check_extensible(robot, &URDF, report);
    report.rename(&robot.place().file, NAMES);

    let mut result = Document::new("mujoco", robot.place().clone());
    let root = result.root_id();
    copy_attribute(robot, "name", &mut result, root, "model");
    let compiler = result.add_element(root, "compiler", robot.place().clone());
    result.push_attribute(compiler, "angle", "radian".into(), robot.place().clone());
    // URDF says that a link without `inertial` has no mass. MuJoCo takes the
    // volume of its collision shapes times the density of water, and the robot
    // gets heavier than its file says.
    result.push_attribute(compiler, "inertiafromgeom", "false".into(), robot.place().clone());
    let has_mass_from_shapes = robot
        .children_named("mujoco")
        .flat_map(|extension| extension.children())
        .any(|element| matches!(element.value("inertiafromgeom"), Some("auto" | "true")));
    let settings = extension(robot, &mut result, report);
    let assets = result.add_element(root, "asset", robot.place().clone());
    let world = result.add_element(root, "worldbody", robot.place().clone());

    let links = links(robot, report);
    let shapes = Shapes::new(robot, files, &settings, assets, report);
    let mut converter = Converter { report, result, shapes, has_mass_from_shapes };
    converter.add_links(&links, world);
    joints::follow(robot, &mut converter.result, converter.report);
    Some(converter.result)
}

/// Copies what MuJoCo reads in the element `mujoco` of a URDF file, and returns
/// its settings, which say where meshes are.
fn extension(robot: Element<'_>, result: &mut Document, report: &mut Report) -> Settings {
    let root = result.root_id();
    // Only for reading the settings, with all attributes.
    let mut complete = Document::new("mujoco", robot.place().clone());
    for element in robot.children_named("mujoco").flat_map(|extension| extension.children()) {
        let name = element.name();
        if !["compiler", "option", "size"].contains(&name) {
            continue;
        }
        copy(element, result, root, &NOT_COPIED);
        if name == "compiler" {
            let root = complete.root_id();
            copy(element, &mut complete, root, &[]);
            if element.value("angle") == Some("degree") {
                report.warn_at(element, "angle", "angles in URDF are always in radians");
            }
        }
    }
    Settings::read(&complete, report)
}

/// Copies an element and those directly inside it.
fn copy(element: Element<'_>, into: &mut Document, parent: NodeId, without: &[&str]) {
    let mut add = |element: Element<'_>, parent| {
        let id = into.add_element(parent, element.name(), element.place().clone());
        for attribute in element.attributes() {
            if !without.contains(&attribute.name.as_str()) {
                let (value, place) = (attribute.value.clone(), attribute.place.clone());
                into.push_attribute(id, &attribute.name, value, place);
            }
        }
        id
    };
    let id = add(element, parent);
    for child in element.children() {
        add(child, id);
    }
}

/// Copies an attribute under another name.
fn copy_attribute(
    from: Element<'_>,
    name: &str,
    document: &mut Document,
    id: NodeId,
    new_name: &str,
) {
    if let Some(attribute) = from.attribute(name) {
        document.push_attribute(id, new_name, attribute.value.clone(), attribute.place.clone());
    }
}

/// The first element with this name. `check` reports the others.
fn only<'a>(element: Element<'a>, name: &str) -> Option<Element<'a>> {
    element.children_named(name).next()
}

/// The same for one that must be there.
fn required<'a>(element: Element<'a>, name: &str, report: &mut Report) -> Option<Element<'a>> {
    let found = only(element, name);
    if found.is_none() {
        report.error(element, format!("the element <{name}> is missing"));
    }
    found
}

fn numbers_text(numbers: &[f64]) -> String {
    // Rust writes as many digits as it needs to read the same number again.
    numbers.iter().map(f64::to_string).collect::<Vec<_>>().join(" ")
}

/// All links, connected by the joints. Only those that a root leads to are a part
/// of the tree; the others are reported.
fn links<'a>(robot: Element<'a>, report: &mut Report) -> Vec<Link<'a>> {
    let mut links: Vec<Link<'a>> = Vec::new();
    let mut numbers = HashMap::new();
    for element in robot.children_named("link") {
        if !Layers::only(element).require(&["name"], report) {
            continue;
        }
        let name = element.value("name").unwrap_or_default();
        if let Some(&first) = numbers.get(name) {
            let first: &Link<'_> = &links[first];
            let place = first.element.place();
            let text = format!("the name '{name}' is already that of the link at {place}");
            report.error_at(element, "name", text);
            continue;
        }
        numbers.insert(name, links.len());
        links.push(Link { element, name, joint: None, children: Vec::new() });
    }

    for joint in robot.children_named("joint") {
        // Here, because those that connect nothing are not looked at later.
        joints::kind(joint, report);
        let mut end = |name| {
            let element = required(joint, name, report)?;
            if !Layers::only(element).require(&["link"], report) {
                return None;
            }
            let link = element.value("link")?;
            if let Some(&number) = numbers.get(link) {
                return Some(number);
            }
            let names = links.iter().map(|link| link.name);
            report.unknown(element, "link", link, names, format!("there is no link '{link}'"));
            None
        };
        let (Some(parent), Some(child)) = (end("parent"), end("child")) else { continue };
        if let Some(first) = links[child].joint {
            let (name, place) = (links[child].name, first.place());
            let text = format!("the link '{name}' is already the child of the joint at {place}");
            report.error(joint, text);
            continue;
        }
        links[child].joint = Some(joint);
        links[parent].children.push(child);
    }
    links
}

struct Converter<'a, 'c> {
    report: &'c mut Report,
    result: Document,
    shapes: Shapes<'a, 'c>,
    has_mass_from_shapes: bool,
}

/// A link that waits to be added.
struct Waiting {
    link: usize,
    parent: NodeId,
    /// Where the link that holds it is in the world, if it cannot move.
    around: Option<Pose>,
    depth: usize,
}

impl<'a> Converter<'a, '_> {
    fn add_links(&mut self, links: &[Link<'a>], world: NodeId) {
        let roots: Vec<_> = (0..links.len()).filter(|&link| links[link].joint.is_none()).collect();
        // Without its joint, a link looks like a root, which is no mistake of its
        // own.
        if !self.report.has_errors() {
            for &root in roots.iter().skip(1) {
                let text = "no joint connects this link with the first one, so it is fixed to \
                            the world by itself";
                self.report.warn(links[root].element, text);
            }
        }
        let start = |&link| Waiting { link, parent: world, around: Some(Pose::HERE), depth: 1 };
        let mut waiting: Vec<_> = roots.iter().rev().map(start).collect();
        let mut is_reached = vec![false; links.len()];
        while let Some(Waiting { link: number, mut parent, around, depth }) = waiting.pop() {
            is_reached[number] = true;
            let link = &links[number];
            if depth > MAX_DEPTH {
                let text = format!("the robot has a chain of more than {MAX_DEPTH} links");
                self.report.error(link.element, text);
                return;
            }
            let kind = link.joint.map_or(Kind::Fixed, |joint| joints::kind(joint, self.report));
            let mut pose = link.joint.map_or(Pose::HERE, |joint| pose(joint, self.report));
            if kind == Kind::Floating
                && let Some(around) = around
            {
                // Only a body directly in the world can move freely. MuJoCo gets
                // there by joining what is fixed to the world with it.
                parent = world;
                pose = around.then(pose);
            }
            let here = around.filter(|_| kind == Kind::Fixed).map(|around| around.then(pose));
            let body = self.add_link(link, kind, pose, parent, here.is_some());
            waiting.extend(link.children.iter().rev().map(|&link| Waiting {
                link,
                parent: body,
                around: here,
                depth: depth + 1,
            }));
        }
        for (link, _) in links.iter().zip(is_reached).filter(|(_, is_reached)| !is_reached) {
            let text = "the joints of this link and those before it form a loop";
            self.report.error(link.element, text);
        }
    }

    /// Adds a link without those that it holds.
    fn add_link(
        &mut self,
        link: &Link<'a>,
        kind: Kind,
        pose: Pose,
        parent: NodeId,
        is_fixed: bool,
    ) -> NodeId {
        let element = link.element;
        if link.name == "world" {
            if let Some(joint) = link.joint {
                self.report.error(joint, "only the root can be the link 'world'");
            }
            if let Some(inertial) = only(element, "inertial") {
                let text = "the link 'world' is the world itself, so its mass has no effect";
                self.report.warn(inertial, text);
            }
            self.shapes.add(element, parent, &mut self.result, self.report);
            return parent;
        }
        let body = self.result.add_element(parent, "body", element.place().clone());
        copy_attribute(element, "name", &mut self.result, body, "name");
        if let Some(joint) = link.joint {
            add_pose(joint, pose, &mut self.result, body);
            joints::add(joint, kind, &mut self.result, body, self.report);
        }
        if let Some(inertial) = only(element, "inertial") {
            self.add_inertial(inertial, body);
        } else if !is_fixed && !self.has_mass_from_shapes && only(element, "collision").is_some() {
            let text = "this link has no <inertial>, so it has no mass. MuJoCo would take one \
                        from its collision shapes, as <compiler inertiafromgeom=\"auto\"/> in an \
                        element <mujoco> does here";
            self.report.warn(element, text);
        }
        self.shapes.add(element, body, &mut self.result, self.report);
        body
    }

    fn add_inertial(&mut self, inertial: Element<'a>, body: NodeId) {
        let report = &mut *self.report;
        let errors = report.errors();
        let mut number = |element: Option<Element<'a>>, name| {
            let layers = Layers::only(element?);
            layers.require(&[name], report);
            layers.number(name, report)
        };
        let mass_element = only(inertial, "mass");
        let mass = number(mass_element, "value");
        let inertia_element = only(inertial, "inertia");
        let inertia = ["ixx", "iyy", "izz", "ixy", "ixz", "iyz"]
            .map(|name| number(inertia_element, name).unwrap_or_default());
        for name in ["mass", "inertia"] {
            required(inertial, name, report);
        }

        let Pose { position, attitude } = pose(inertial, self.report);
        let new = self.result.add_element(body, "inertial", inertial.place().clone());
        let mut set = |name, value: &[f64], element: Option<Element<'a>>| {
            let place = element.unwrap_or(inertial).place().clone();
            self.result.push_attribute(new, name, numbers_text(value), place);
        };
        set("pos", &position.to_array(), only(inertial, "origin"));
        if self.report.errors() > errors {
            // Any possible body, so that nothing else is reported about it.
            set("mass", &[1.0], None);
            set("diaginertia", &[1.0; 3], None);
            return;
        }
        set("mass", &[mass.unwrap_or_default()], mass_element);
        // MuJoCo takes six zeros as no inertia at all.
        if inertia != [0.0; 6] {
            // MuJoCo looks for the principal axes of the turned tensor. A frame
            // around the inertia would turn the axes that it finds without. Where two
            // moments are equal these are others, and the air sees the difference.
            let [xx, yy, zz, xy, xz, yz] = inertia;
            let tensor = SymMat3 { xx, yy, zz, xy, xz, yz }.rotated(attitude.to_matrix());
            let SymMat3 { xx, yy, zz, xy, xz, yz } = tensor;
            set("fullinertia", &[xx, yy, zz, xy, xz, yz], inertia_element);
        }
    }
}

/// The `origin` of an element.
fn pose(from: Element<'_>, report: &mut Report) -> Pose {
    let Some(origin) = only(from, "origin") else { return Pose::HERE };
    let layers = Layers::only(origin);
    let position = finite(&layers, "xyz", report).map_or(Vec3::ZERO, Vec3::from_array);
    // Three turns around the axes of what is around it.
    let settings = Settings { degrees: false, euler_axes: ['X', 'Y', 'Z'], ..Settings::default() };
    let angles = finite(&layers, "rpy", report);
    let attitude = angles.map_or(Quat::IDENTITY, |angles| pose::euler(angles, &settings));
    Pose { position, attitude }
}

/// Gives an element the pose that comes from the `origin` of `from`.
fn add_pose(from: Element<'_>, pose: Pose, result: &mut Document, to: NodeId) {
    let place = only(from, "origin").unwrap_or(from).place();
    let mut set =
        |name, value: &[f64]| result.push_attribute(to, name, numbers_text(value), place.clone());
    set("pos", &pose.position.to_array());
    set("quat", &pose.attitude.to_array());
}

/// Numbers that are converted before the second stage sees them, so that it would
/// not know what to say about infinite ones.
fn finite<const N: usize>(
    layers: &Layers<'_>,
    name: &str,
    report: &mut Report,
) -> Option<[f64; N]> {
    let values: [f64; N] = layers.numbers(name, report)?;
    if values.iter().all(|value| value.is_finite()) {
        return Some(values);
    }
    if let Some(&element) = layers.elements().last() {
        report.error_at(element, name, format!("attribute '{name}' must be finite"));
    }
    None
}
