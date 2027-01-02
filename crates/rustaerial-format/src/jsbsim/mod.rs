//! Files of JSBSim: an `fdm_config` becomes one free body with an
//! [`AircraftSpec`].
//!
//! What a file means follows the notes in `docs/notes`, which say what was observed.
//! The axes of the body are x forward, y left and z up, and its origin is the centre of
//! mass at the start.

mod aerodynamics;
mod controls;
pub(crate) mod convert;
mod external;
pub(crate) mod files;
mod function;
mod ground;
mod looks;
mod mass;
mod metrics;
pub(crate) mod part;
mod properties;
mod propulsion;
mod read;
mod start;
mod table;
mod units;

use std::collections::{HashMap, HashSet};

use rustaerial_model::air::AtmosphereSpec;
use rustaerial_model::aircraft::{AircraftSpec, Source, Stored};
use rustaerial_model::scene::Scene;
use rustaerial_model::{
    BodyHandle, BodySpec, Element as Part, JointKind, JointSpec, MAGNETIC_YEARS, ModelBuilder,
};

use crate::document::{Document, Element};
use crate::files::Files;
use crate::known::Status::{self, Later, Quiet, Used};
use crate::report::{Message, Report};

const FOOT: f64 = 0.3048;
/// Newtons in a pound of force.
const POUND_FORCE: f64 = 0.453_592_37 * 9.806_65;

/// The sections of an aircraft, and what happens with them.
const SECTIONS: &[(&str, Status)] = &[
    ("fileheader", Quiet("it says who made the file")),
    ("documentation", Quiet("it is for people")),
    ("description", Quiet("it is for people")),
    ("metrics", Used),
    ("mass_balance", Used),
    ("ground_reactions", Used),
    ("external_reactions", Used),
    ("aerodynamics", Used),
    ("planet", Later("add-planet-model")),
    ("buoyant_forces", Later("add-lighter-than-air")),
    ("propulsion", Used),
    ("system", Used),
    ("autopilot", Used),
    ("flight_control", Used),
    ("input", Later("add-scripts-and-outputs")),
    ("output", Later("add-scripts-and-outputs")),
    ("child", Later("add-aerial-manipulation")),
];

/// What all parts of the reader share.
pub(super) struct Compiler<'c> {
    /// The aircraft so far.
    pub aircraft: AircraftSpec,
    /// Where memory is asked for.
    pub files: &'c dyn Files,
    pub report: &'c mut Report,
    /// The properties that are not simulated and for which there was a warning.
    pub missing: HashSet<String>,
    /// What functions define.
    pub functions: function::Names,
    /// What is known while control systems are read.
    pub controls: controls::Scope,
    /// The time between two steps in seconds.
    pub timestep: f64,
}

impl<'c> Compiler<'c> {
    fn new(
        aircraft: AircraftSpec,
        timestep: f64,
        files: &'c dyn Files,
        report: &'c mut Report,
    ) -> Self {
        let (missing, functions) = (HashSet::new(), function::Names::default());
        let controls = controls::Scope::default();
        Self { aircraft, files, report, missing, functions, controls, timestep }
    }
}

/// An aircraft that became a model.
pub(crate) struct Compiled {
    pub builder: ModelBuilder,
    pub scene: Scene,
    /// The masses of its parts, with their names and units.
    masses: Vec<(String, &'static str, f64)>,
    /// The numbers that each copy keeps because of its sizes, contacts and forces, before the
    /// file set any.
    declared: Vec<Stored>,
}

/// Compiles an aircraft. What is returned has no meaning if there are errors in the
/// report.
///
/// `start` are its initial conditions, with the name by which the user asked for them.
pub(crate) fn compile(
    document: &Document,
    start: Option<(&str, &Document)>,
    files: &dyn Files,
    report: &mut Report,
) -> Compiled {
    let root = document.root();
    let sections = sections(root, report);
    for name in ["metrics", "mass_balance", "ground_reactions"] {
        if !sections.contains_key(name) {
            report.error(root, format!("the aircraft needs a <{name}> section"));
        }
    }
    let section = |name: &str| sections.get(name).copied();
    let geometry = section("metrics").map(|element| metrics::read(element, report));
    let propulsion = root.children().find(|element| element.name() == "propulsion");
    let masses =
        section("mass_balance").map_or_default(|element| mass::read(element, propulsion, report));
    let mut geometry = geometry.unwrap_or_default();
    geometry.body_origin = masses.center;

    let mut builder = ModelBuilder::new();
    let start = start.map_or_else(start::world, |(name, file)| start::read(name, file, report));
    builder.options = start.options;
    // JSBSim lets every aircraft change its weather.
    builder.air.atmosphere = Some(AtmosphereSpec::default());
    let name = root.value("name").map(str::trim).filter(|name| !name.is_empty());
    let name = name.unwrap_or("aircraft");
    let body = builder.add_body(
        BodyHandle::WORLD,
        BodySpec {
            // The world has this name already.
            name: if name == "world" { "aircraft" } else { name }.to_owned(),
            mass: masses.total,
            joints: vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }],
            ..BodySpec::default()
        },
    );
    let aircraft = AircraftSpec::new(name, body, geometry);
    let mut compiler = Compiler::new(aircraft, builder.options.timestep, files, report);
    let masses = masses.named();
    for (name, unit, value) in &masses {
        compiler.aircraft.properties.name_constant(name, unit, *value);
    }
    let mut declared = Vec::new();
    read_sections(root, &sections, &mut compiler, |compiler| {
        declared = compiler.aircraft.properties.stored().to_vec();
        properties::read(root, &mut compiler.aircraft.properties, compiler.report);
    });
    let Compiler { aircraft, report, .. } = compiler;
    // JSBSim takes the date of the computer, but a flight must not depend on that.
    let mut seen = aircraft.control.seen.iter();
    let measures_field = seen.any(|seen| matches!(seen.view.source, Source::Magnetic(_)));
    if let Some(place) = &mut builder.options.place
        && measures_field
    {
        place.year = Some(MAGNETIC_YEARS[0]);
    }
    builder.add_aircraft(aircraft);
    // Mistakes that are reported already can cause others here.
    if !report.has_errors() {
        for problem in builder.problems::<f64>() {
            let element = match problem.element() {
                Part::Body(_) => section("mass_balance"),
                _ => None,
            };
            let element = element.unwrap_or(root);
            let place = element.place().clone();
            report.add(Message::error(place, problem.problem()).about(element.name()));
        }
    }
    // The free joint has no limit.
    let scene = Scene {
        name: name.to_owned(),
        joint_limits: vec![None],
        shapes: looks::shapes(&builder.aircraft()[0]),
        keyframes: start.keyframe.into_iter().collect(),
        ..Scene::default()
    };
    Compiled { builder, scene, masses, declared }
}

/// Reads the sections with names and forces. `define` gives names to the numbers that the file
/// sets, after those of contacts and forces.
fn read_sections<'c>(
    root: Element<'_>,
    sections: &HashMap<&str, Element<'_>>,
    compiler: &mut Compiler<'c>,
    define: impl FnOnce(&mut Compiler<'c>),
) {
    let section = |name: &str| sections.get(name).copied();
    // Functions can use names of every part, so all names come first.
    if let Some(element) = section("ground_reactions") {
        ground::declare(element, compiler);
    }
    if let Some(element) = section("propulsion") {
        propulsion::read(element, compiler);
    }
    let external = section("external_reactions").map(|element| {
        let forces = external::declare(element, &mut compiler.aircraft.properties, compiler.report);
        (element, forces)
    });
    define(compiler);
    controls::declare(root, compiler);
    // What an earlier section needs of a later one is known from the step before.
    for name in ["ground_reactions", "aerodynamics", "external_reactions"] {
        let parts = section(name).map_or_default(read::contents);
        function::announce(&parts, compiler);
    }
    controls::read(root, compiler);
    if let Some(element) = section("ground_reactions") {
        ground::read(element, compiler);
    }
    if let Some(element) = section("aerodynamics") {
        aerodynamics::read(element, compiler);
    }
    if let Some((element, forces)) = external {
        external::read(element, forces, compiler);
    }
    function::finish_names(root, compiler);
    controls::settle(root, compiler);
}

/// Finds the sections, and says which of them have no effect. If there are several of one
/// name, the first counts, except for those that a file may have often.
fn sections<'a>(root: Element<'a>, report: &mut Report) -> HashMap<&'a str, Element<'a>> {
    let mut sections = HashMap::new();
    for element in root.children() {
        let name = element.name();
        // Only in our own format. JSBSim reads those inside of sections.
        if name == "property" && root.name() == "aircraft" {
            continue;
        }
        let known = SECTIONS.iter().find(|(known, _)| *known == name);
        match known.map(|(_, status)| *status) {
            None => {
                let names = SECTIONS.iter().map(|(name, _)| *name);
                let suggestion = report.suggest(name, names);
                let text = "an aircraft does not have this section, so it has no effect";
                let message = Message::error(element.place().clone(), text).about(name);
                report.add(message.suggesting(suggestion).as_warning());
            }
            Some(Later(change))
                if element.children().next().is_some() || element.value("file").is_some() =>
            {
                let text = format!("this is not simulated yet; {change} brings it");
                report.warn(element, text);
            }
            Some(Used) => {
                // Each system adds to the others.
                if sections.contains_key(name) && name != "system" {
                    report.warn(element, "only the first of these sections counts");
                } else {
                    sections.insert(name, element);
                }
            }
            Some(_) => {}
        }
    }
    sections
}
