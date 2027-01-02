//! Writes an aircraft of JSBSim in our own format: a MuJoCo model with one free body, and the
//! sections of the aircraft in its aerial block.

use rustaerial_math::Vec3;
use rustaerial_model::scene::{Shape, ShapeKind};
use rustaerial_model::{Integrator, Options};

use super::read::contents;
use super::{Compiled, SECTIONS, sections};
use crate::document::{Document, Element, Node, NodeId};
use crate::known::Status;
use crate::report::{Place, Report};

/// The model as the content of a new file with the plain form of the aerial block.
///
/// Numbers are written so that they are read back exactly.
pub(crate) fn to_mujoco(aircraft: &Document, compiled: &Compiled, path: &str) -> Document {
    let Compiled { builder, scene, masses, declared } = compiled;
    let root = aircraft.root();
    let place = Place::start_of(path);
    let mut new = New { document: Document::new("mujoco", place.clone()), place };
    let main = new.document.root_id();
    new.set(main, "model", &scene.name);

    let options = &builder.options;
    let option = new.add(main, "option");
    new.set(option, "timestep", &options.timestep.to_string());
    new.set(option, "gravity", &vector(options.gravity));
    new.set(option, "integrator", integrator(options));
    if options.wind != Vec3::ZERO {
        new.set(option, "wind", &vector(options.wind));
    }

    let spec = &builder.aircraft()[0];
    // All of an aircraft is one body.
    let body = builder.bodies().next().map_or_default(|(_, body)| body.clone());
    let world = new.add(main, "worldbody");
    for shape in scene.shapes.iter().filter(|shape| shape.body == 0) {
        new.add_shape(world, shape);
    }
    let element = new.add(world, "body");
    new.set(element, "name", &body.name);
    new.add(element, "freejoint");
    let inertial = new.add(element, "inertial");
    new.set(inertial, "pos", &vector(body.mass.center));
    new.set(inertial, "quat", &numbers(&body.mass.attitude.to_array()));
    new.set(inertial, "mass", &body.mass.mass.to_string());
    new.set(inertial, "diaginertia", &vector(body.mass.principal));
    for shape in scene.shapes.iter().filter(|shape| shape.body != 0) {
        new.add_shape(element, shape);
    }

    if let Some(start) = scene.keyframes.first() {
        let list = new.add(main, "keyframe");
        let key = new.add(list, "key");
        new.set(key, "name", &start.name);
        new.set(key, "qpos", &numbers(&start.positions));
        new.set(key, "qvel", &numbers(&start.velocities));
    }

    let block = new.add(main, "aerial");
    new.set(block, "version", "1");
    if let Some(earth) = options.place {
        let element = new.add(block, "place");
        new.set(element, "latitude", &format!("{} rad", earth.latitude));
        new.set(element, "longitude", &format!("{} rad", earth.longitude));
        new.set(element, "altitude", &format!("{} m", earth.altitude));
        new.set(element, "heading", &format!("{} rad", earth.heading));
        if let Some(year) = earth.year {
            new.set(element, "year", &year.to_string());
        }
    }
    if builder.air.atmosphere.is_some() {
        new.add(block, "atmosphere");
    }
    let element = new.add(block, "aircraft");
    new.set(element, "name", &spec.name);
    new.set(element, "body", &body.name);
    let origin = vector(spec.properties.geometry().body_origin);
    new.set(element, "origin", &format!("{origin} m"));

    // Who made the aircraft, and under which licence, often stands in comments.
    let (before, after) = aircraft.outer_comments(root.id());
    for comment in before.iter().chain(after) {
        new.comment(element, comment);
    }
    for node in root.nodes() {
        match node {
            Node::Comment(text) => new.comment(element, text),
            Node::Element(part) if is_for_people(part) => new.copy(element, part),
            _ => {}
        }
    }
    for (name, _, value) in masses {
        new.add_property(element, name, *value, true);
    }
    // Those of contacts and forces are there without this, unless the file changes them.
    let stored = spec.properties.stored().iter().enumerate();
    for (_, number) in stored.filter(|(place, number)| declared.get(*place) != Some(number)) {
        new.add_property(element, &number.name, number.start, false);
    }
    // What is wrong with them was reported when they were compiled.
    let found = sections(root, &mut Report::default());
    for name in ["metrics", "ground_reactions", "propulsion", "aerodynamics", "external_reactions"]
    {
        // Without a motor that is simulated, the engines would only give a warning.
        let has_effect = name != "propulsion" || !spec.engines.is_empty();
        if let Some(section) = found.get(name).filter(|_| has_effect) {
            new.add_section(element, *section);
        }
    }
    for section in super::controls::sections(root) {
        new.add_section(element, section);
    }
    new.document
}

/// Whether a part of an aircraft says something about it and not how it flies.
fn is_for_people(part: Element<'_>) -> bool {
    let known = SECTIONS.iter().find(|(name, _)| *name == part.name());
    known.is_some_and(|(_, status)| matches!(status, Status::Quiet(_)))
}

fn integrator(options: &Options<f64>) -> &'static str {
    match options.integrator {
        Integrator::Euler => "Euler",
        Integrator::RungeKutta4 => "RK4",
        Integrator::ImplicitFast => "implicitfast",
    }
}

fn vector(vector: Vec3<f64>) -> String {
    numbers(&vector.to_array())
}

/// The shortest texts that mean exactly these numbers.
fn numbers(numbers: &[f64]) -> String {
    let texts: Vec<_> = numbers.iter().map(f64::to_string).collect();
    texts.join(" ")
}

/// The new file.
struct New {
    document: Document,
    place: Place,
}

impl New {
    fn add(&mut self, around: NodeId, name: &str) -> NodeId {
        self.document.add_element(around, name, self.place.clone())
    }

    fn set(&mut self, element: NodeId, name: &str, value: &str) {
        self.document.push_attribute(element, name, value.to_owned(), self.place.clone());
    }

    fn comment(&mut self, around: NodeId, text: &str) {
        self.document.add_comment(around, text.to_owned(), self.place.clone());
    }

    fn add_property(&mut self, aircraft: NodeId, name: &str, start: f64, is_fixed: bool) {
        let property = self.add(aircraft, "property");
        self.set(property, "value", &start.to_string());
        if is_fixed {
            self.set(property, "fixed", "true");
        }
        self.document.add_text(property, name.to_owned(), false, self.place.clone());
    }

    /// Adds one of the shapes that aircraft have.
    fn add_shape(&mut self, body: NodeId, shape: &Shape) {
        let (kind, size) = match shape.kind {
            // The last number is only how far apart lines on it are.
            ShapeKind::Plane { shown: [x, y] } => ("plane", numbers(&[x, y, 1.0])),
            ShapeKind::Sphere { radius } => ("sphere", radius.to_string()),
            ShapeKind::Box { half_lengths } => ("box", vector(half_lengths)),
            _ => return,
        };
        let geom = self.add(body, "geom");
        if !shape.name.is_empty() {
            self.set(geom, "name", &shape.name);
        }
        self.set(geom, "type", kind);
        self.set(geom, "size", &size);
        self.set(geom, "pos", &vector(shape.position));
        self.set(geom, "rgba", &numbers(&shape.color));
        self.set(geom, "contype", "0");
        self.set(geom, "conaffinity", "0");
    }

    /// Adds a section with what its file holds. Its properties have a start already, and
    /// JSBSim does not look for them in other sections.
    fn add_section(&mut self, aircraft: NodeId, section: Element<'_>) {
        let element = self.add(aircraft, section.name());
        for attribute in section.attributes().iter().filter(|given| given.name != "file") {
            self.set(element, &attribute.name, &attribute.value);
        }
        for node in section.nodes() {
            match node {
                Node::Comment(text) => self.comment(element, text),
                Node::Element(part) if part.name() != "property" => self.copy(element, part),
                _ => {}
            }
        }
        for part in contents(section).into_iter().skip(section.children().count()) {
            if part.name() != "property" {
                self.copy(element, part);
            }
        }
    }

    /// Copies an element with everything in it.
    fn copy(&mut self, around: NodeId, element: Element<'_>) {
        // A list instead of a function that calls itself, which deep files could make too deep.
        let mut waiting = vec![(around, Node::Element(element))];
        while let Some((around, node)) = waiting.pop() {
            match node {
                Node::Comment(text) => self.comment(around, text),
                Node::Text { text, is_cdata, .. } => {
                    let place = self.place.clone();
                    self.document.add_text(around, text.to_owned(), is_cdata, place);
                }
                Node::Element(element) => {
                    let new = self.add(around, element.name());
                    // What is in a file of its own, such as an engine, comes into this one.
                    let file = element.block();
                    for attribute in element.attributes() {
                        if file.is_none() || attribute.name != "file" {
                            self.set(new, &attribute.name, &attribute.value);
                        }
                    }
                    let inside = element.nodes().chain(file.map(Node::Element));
                    let inside: Vec<_> = inside.collect();
                    waiting.extend(inside.into_iter().rev().map(|node| (new, node)));
                }
            }
        }
    }
}
