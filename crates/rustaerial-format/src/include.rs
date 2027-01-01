//! Reads a model file and the files that it includes.

use std::collections::HashSet;

use crate::document::{Document, Element, Node, NodeId};
use crate::files::Files;
use crate::jsbsim;
use crate::memory::reserve_xml;
use crate::paths;
use crate::report::{Message, Place, Report};
use crate::xml::{self, MAX_DEPTH, MAX_NODES};

/// Reads a file into a description, with its includes in place.
pub(crate) fn read_file(path: &str, files: &dyn Files, report: &mut Report) -> Option<Document> {
    let content = match files.read(path) {
        Ok(content) => content,
        Err(error) => {
            let problem = format!("the file cannot be read: {error}");
            report.add(Message::error(Place::whole_file(path), problem));
            return None;
        }
    };
    let text = to_text(content, path, report);
    if let Err(problem) = reserve_xml(files, &text) {
        report.add(Message::error(Place::whole_file(path), problem));
        return None;
    }
    read_text(&text, path, files, report)
}

/// The same for a text. `path` is where it would be, for the files that it
/// names, and can be empty.
pub(crate) fn read_text(
    text: &str,
    path: &str,
    files: &dyn Files,
    report: &mut Report,
) -> Option<Document> {
    let mut document = xml::parse(text, &Place::start_of(path), report)?;
    let mut included = HashSet::from([paths::reduce(path)]);
    let main_folder = paths::folder(path);
    let root = document.root_id();
    // An `include` in URDF belongs to another program and has another meaning.
    if document.root().name() == "robot" {
        return Some(document);
    }
    if document.root().name() == "fdm_config" {
        jsbsim::files::attach(&mut document, files, report);
        return Some(document);
    }
    // Elements that were not looked at yet, with their depth.
    let mut waiting = vec![(root, 1)];
    while let Some((id, depth)) = waiting.pop() {
        let is_include = document.element(id).is_some_and(|element| element.name() == "include");
        if is_include && id != root {
            include(&mut document, id, main_folder, &mut included, files, report);
        }
        if let Some(block) = block_of(&mut document, id, main_folder, &mut included, files, report)
        {
            waiting.push((block, depth + 1));
        }
        let children = document.child_ids(id);
        if children.is_empty() {
            continue;
        }
        if depth >= MAX_DEPTH || document.size() > MAX_NODES {
            let problem = format!(
                "with its includes, the model has more than {MAX_DEPTH} levels or {MAX_NODES} parts"
            );
            report.add(Message::error(Place::whole_file(path), problem));
            return None;
        }
        waiting.extend(children.iter().rev().map(|&child| (child, depth + 1)));
    }
    Some(document)
}

/// The aerial block of a custom text. It is read here if it has its own file.
fn block_of(
    document: &mut Document,
    id: NodeId,
    main_folder: &str,
    included: &mut HashSet<String>,
    files: &dyn Files,
    report: &mut Report,
) -> Option<NodeId> {
    let element = document.element(id)?;
    if let Some(block) = element.block() {
        return Some(block.id());
    }
    let file = xml::block_file(element)?;
    let mut problems = Vec::new();
    for path in candidates(file, element, main_folder) {
        if included.contains(&path) {
            let text = format!("the file '{path}' is already part of the model");
            report.error_at(element, "data", text);
            return None;
        }
        match files.read(&path) {
            Ok(content) => {
                included.insert(path.clone());
                let text = to_text(content, &path, report);
                if let Err(problem) = reserve_xml(files, &text) {
                    report.error_at(element, "data", problem);
                    return None;
                }
                let block = xml::parse_block(&text, &Place::start_of(&path), report)?;
                document.set_block(id, block);
                return document.element(id)?.block().map(|block| block.id());
            }
            Err(error) => problems.push(format!("cannot read '{path}': {error}")),
        }
    }
    report.error_at(element, "data", problems.join(", or "));
    None
}

/// Puts the content of the named file into an `include` element.
fn include(
    document: &mut Document,
    id: NodeId,
    main_folder: &str,
    included: &mut HashSet<String>,
    files: &dyn Files,
    report: &mut Report,
) {
    let Some(element) = document.element(id) else { return };
    if element.nodes().next().is_some() {
        report.error(element, "an include must be empty");
        return;
    }
    let Some(file) = element.value("file") else {
        report.error(element, "attribute 'file' is missing");
        return;
    };
    // MuJoCo looks beside the main file first, then beside the including one.
    let candidates = candidates(file, element, main_folder);
    let mut first_error = None;
    for path in &candidates {
        if included.contains(path) {
            report.error_at(element, "file", format!("the file '{path}' is already included"));
            return;
        }
        match files.read(path) {
            Ok(content) => {
                included.insert(path.clone());
                let text = to_text(content, path, report);
                if let Err(problem) = reserve_xml(files, &text) {
                    report.error_at(element, "file", problem);
                    return;
                }
                let Some(content) = xml::parse(&text, &Place::start_of(path), report) else {
                    return;
                };
                if !content.root().nodes().any(|node| matches!(node, Node::Element(_))) {
                    report.error_at(element, "file", format!("the file '{path}' has no elements"));
                }
                document.fill_include(id, content);
                return;
            }
            Err(error) => first_error = first_error.or(Some(error)),
        }
    }
    let reason = first_error.map_or_else(String::new, |error| format!(": {error}"));
    let tried = candidates.join("' or '");
    report.error_at(element, "file", format!("cannot read '{tried}'{reason}"));
}

/// Where a file can be that an element names: beside the main file, or beside the
/// file with the element.
pub(crate) fn candidates(file: &str, element: Element<'_>, main_folder: &str) -> Vec<String> {
    let mut candidates = vec![paths::join(main_folder, file)];
    let beside = paths::join(paths::folder(&element.place().file), file);
    if beside != candidates[0] {
        candidates.push(beside);
    }
    candidates
}

/// Files should be UTF-8. MuJoCo does not look, so a comment in an old encoding
/// must not keep a model from loading.
pub(crate) fn to_text(content: Vec<u8>, path: &str, report: &mut Report) -> String {
    match String::from_utf8(content) {
        Ok(text) => text,
        Err(error) => {
            let problem = "the file is not UTF-8, some letters were replaced";
            report.add(Message::error(Place::whole_file(path), problem).as_warning());
            String::from_utf8_lossy(error.as_bytes()).into_owned()
        }
    }
}
