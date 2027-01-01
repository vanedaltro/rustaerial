//! Finds the files that parts of an aircraft are in.
//!
//! The folders follow `docs/notes/jsbsim-files.md`.

use std::collections::HashMap;

use super::read::contents;
use crate::document::{Document, Element, NodeId};
use crate::files::{Files, why_missing};
use crate::include::to_text;
use crate::memory::{self, reserve_xml};
use crate::paths;
use crate::report::{Message, Place, Report};
use crate::xml::{self, MAX_NODES};

/// The sections that can be in a file of their own, and whether they are simulated. The
/// file of one that is not may be missing.
const SECTIONS: [(&str, bool); 10] = [
    ("metrics", true),
    ("mass_balance", true),
    ("ground_reactions", true),
    ("external_reactions", true),
    ("aerodynamics", true),
    ("buoyant_forces", false),
    ("propulsion", false),
    ("system", false),
    ("autopilot", false),
    ("flight_control", false),
];

/// Where files can be, as seen from the folder of the aircraft.
const BESIDE: &[&str] = &[""];
const SYSTEMS: &[&str] = &["", "Systems/", "systems/", "../../systems/"];
const ENGINES: &[&str] = &["Engines/", "engines/", "Engine/", "engine/", "../../engine/"];

/// Reads the files that the sections name, and puts each into its element, where
/// [`Element::block`](crate::Element::block) finds it.
pub(crate) fn attach(document: &mut Document, files: &dyn Files, report: &mut Report) {
    let folder = paths::folder(&document.root().place().file).to_owned();
    let root = document.root_id();
    let mut reader =
        Reader { document, files, report, folder: &folder, known: HashMap::new(), shared: 0 };
    for section in reader.document.child_ids(root).to_vec() {
        let Some(element) = reader.document.element(section) else { continue };
        let name = element.name().to_owned();
        let Some((_, is_simulated)) = SECTIONS.iter().find(|(known, _)| *known == name) else {
            continue;
        };
        let folders = if name == "system" { SYSTEMS } else { BESIDE };
        reader.read(section, folders, *is_simulated);
        if name == "propulsion" {
            reader.engines(section);
        }
    }
}

/// Reads initial conditions, which are in a file beside the aircraft. `.xml` can be missing in
/// the name.
pub(crate) fn start(
    aircraft: &Document,
    name: &str,
    files: &dyn Files,
    report: &mut Report,
) -> Option<Document> {
    let main = &aircraft.root().place().file;
    let has_ending = name.to_ascii_lowercase().ends_with(".xml");
    let file = if has_ending { name.to_owned() } else { format!("{name}.xml") };
    let path = paths::join(paths::folder(main), &file);
    let mut refuse = |text: String| report.add(Message::error(Place::whole_file(main), text));
    if name.is_empty() || !files.exists(&path) {
        let text = why_missing(files, &path);
        refuse(format!("the initial conditions '{name}' were not found: {text}"));
        return None;
    }
    let content = match files.read(&path) {
        Ok(content) => content,
        Err(error) => {
            refuse(format!("cannot read '{path}': {error}"));
            return None;
        }
    };
    let text = to_text(content, &path, report);
    if let Err(problem) = reserve_xml(files, &text) {
        report.add(Message::error(Place::whole_file(&path), problem));
        return None;
    }
    let document = xml::parse(&text, &Place::start_of(&path), report)?;
    let root = document.root();
    if root.name() != "initialize" {
        report.error(root, "initial conditions begin with <initialize>");
        return None;
    }
    Some(document)
}

struct Reader<'a> {
    document: &'a mut Document,
    files: &'a dyn Files,
    report: &'a mut Report,
    /// That of the aircraft.
    folder: &'a str,
    /// The root of each file that was read, and how many parts it has, by the name of the element
    /// that names it and its path. Engines of one kind share a file.
    ///
    /// The name keeps the file of an engine from being inside of itself, as that of its thruster.
    known: HashMap<(String, String), (NodeId, usize)>,
    /// How many parts there would be more if each element had a file of its own.
    shared: usize,
}

impl Reader<'_> {
    /// The engines of the propulsion, and the thruster of each.
    fn engines(&mut self, propulsion: NodeId) {
        for engine in self.inside(propulsion, "engine") {
            self.read(engine, ENGINES, false);
            for thruster in self.inside(engine, "thruster") {
                self.read(thruster, ENGINES, false);
            }
        }
    }

    /// The elements of this name in a section or in its file.
    fn inside(&self, section: NodeId, name: &str) -> Vec<NodeId> {
        let Some(section) = self.document.element(section) else { return Vec::new() };
        let parts = super::read::contents(section).into_iter();
        parts.filter(|part| part.name() == name).map(|part| part.id()).collect()
    }

    fn read(&mut self, id: NodeId, folders: &[&str], is_simulated: bool) {
        let Some(element) = self.document.element(id) else { return };
        let Some(file) = element.value("file").map(str::trim).filter(|file| !file.is_empty())
        else {
            return;
        };
        let has_ending = file.to_ascii_lowercase().ends_with(".xml");
        let file = if has_ending { file.to_owned() } else { format!("{file}.xml") };
        let paths =
            folders.iter().map(|folder| paths::join(self.folder, &format!("{folder}{file}")));
        let paths: Vec<_> = paths.collect();
        let Some(path) = paths.iter().find(|path| self.files.exists(path)) else {
            let mut text = why_missing(self.files, &paths[0]);
            if paths.len() > 1 {
                let others: Vec<_> = paths[1..].iter().map(|path| format!("'{path}'")).collect();
                text = format!("{text}, nor {}", others.join(", "));
            }
            if is_simulated {
                self.report.error_at(element, "file", text);
            } else {
                self.report.warn_at(element, "file", text);
            }
            return;
        };
        let key = (element.name().to_owned(), path.clone());
        if self.document.size() + self.shared > MAX_NODES {
            let text = format!("with its files, the aircraft has more than {MAX_NODES} parts");
            self.report.error_at(element, "file", text);
            return;
        }
        if let Some((root, size)) = self.known.get(&key).copied() {
            self.shared += size;
            self.document.move_block(id, root);
            return;
        }
        let content = match self.files.read(path) {
            Ok(content) => content,
            Err(error) => {
                // Also for parts that are not simulated, because the disk has a problem.
                let text = format!("cannot read '{path}': {error}");
                self.report.error_at(element, "file", text);
                return;
            }
        };
        let text = to_text(content, path, self.report);
        if let Err(problem) = reserve_xml(self.files, &text) {
            self.report.error_at(element, "file", problem);
            return;
        }
        let mut problems = Report::default();
        let part = xml::parse(&text, &Place::start_of(path), &mut problems);
        for problem in problems.messages() {
            // What is not simulated does not have to be understood.
            let problem = problem.clone();
            self.report.add(if is_simulated { problem } else { problem.as_warning() });
        }
        if let Some(part) = part {
            let size = part.size();
            self.document.set_block(id, part);
            let root = self.document.element(id).and_then(|element| element.block());
            self.known.extend(root.map(|root| (key, (root.id(), size))));
        }
    }
}

/// Asks for the memory that the parts of an aircraft with many named values need. They take
/// much more than their text. An error comes with the part for which there is none.
pub(crate) fn reserve<'a>(
    root: Element<'a>,
    files: &dyn Files,
) -> Result<(), (Element<'a>, String)> {
    for part in root.children().flat_map(contents) {
        let size = match part.name() {
            "contact" => 20_000,
            "force" | "moment" => 8000,
            _ => continue,
        };
        memory::reserve(files, 1, size).map_err(|problem| (part, problem))?;
    }
    Ok(())
}
