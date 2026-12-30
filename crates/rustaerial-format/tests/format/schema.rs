//! Compares the table of known elements, and the one in `docs/mjcf-support.md`,
//! with the schema that MuJoCo prints. `tests/data/schema.py` stores it.

use std::collections::{BTreeMap, BTreeSet};

use rustaerial_format::known::{Count, Known, MUJOCO, Status};
use rustaerial_format::{Loader, Message, Severity};
use serde_json::Value;

const SCHEMA: &str = include_str!("../data/schema.json");
const DOCS: &str = include_str!("../../../../docs/mjcf-support.md");
const REQUIREMENTS: &str = include_str!("../../../../conformance/references/requirements.txt");

/// The printed schema has one element for the world and for bodies.
const BODY: &str = "(world)body";

/// What stands in `parent` in our table and is not printed.
fn not_printed(parent: &str) -> &'static [&'static str] {
    match parent {
        // Our own.
        "mujoco" => &["aerial"],
        // MuJoCo reads them, but its schema leaves them out.
        "worldbody" | "body" => &["body", "frame", "replicate"],
        "default" => &["default"],
        _ => &[],
    }
}

/// The elements of the stored schema: by path, the count and the attributes.
fn schema() -> BTreeMap<String, (String, BTreeSet<String>)> {
    let stored: Value = serde_json::from_str(SCHEMA).unwrap();
    let version = stored["origin"]["version"].as_str().unwrap();
    let pinned = format!("mujoco=={version}");
    assert!(
        REQUIREMENTS.lines().any(|line| line.trim() == pinned),
        "run schema.py for the version"
    );
    let elements = stored["elements"].as_object().unwrap().iter();
    elements
        .map(|(path, value)| {
            let mut words = value.as_str().unwrap().split(' ').map(str::to_owned);
            (path.clone(), (words.next().unwrap(), words.collect()))
        })
        .collect()
}

#[test]
fn the_table_is_the_schema_of_mujoco() {
    fn check(
        known: &'static Known,
        path: &str,
        schema: &BTreeMap<String, (String, BTreeSet<String>)>,
        seen: &mut BTreeSet<String>,
        differences: &mut Vec<String>,
    ) {
        let Some((count, attributes)) = schema.get(path) else {
            differences.push(format!("{path} is not in the schema"));
            return;
        };
        seen.insert(path.to_owned());
        let ours: BTreeSet<_> = known.attribute_names().map(str::to_owned).collect();
        // The schema gives the attributes of bodies also to the world.
        if known.name != "worldbody" && ours != *attributes {
            let differ: Vec<_> = ours.symmetric_difference(attributes).collect();
            differences.push(format!("{path}: attributes {differ:?}"));
        }
        let is_once = known.count == Count::AtMostOnce;
        if is_once != (count == "?") {
            differences.push(format!("{path}: {:?} against {count}", known.count));
        }
        for child in known.children {
            if not_printed(known.name).contains(&child.name) {
                continue;
            }
            // Plugins and the parts of a geom are the same wherever they stand.
            let name = if child.name == "worldbody" { BODY } else { child.name };
            check(child, &format!("{path}/{name}"), schema, seen, differences);
        }
    }

    let schema = schema();
    let mut differences = Vec::new();
    let mut seen = BTreeSet::new();
    check(&MUJOCO, "mujoco", &schema, &mut seen, &mut differences);
    let world = MUJOCO.child("worldbody").unwrap();
    for name in ["body", "frame", "replicate"] {
        let inside = world.child(name).unwrap();
        assert!(["body", "frame", "replicate"].iter().all(|name| inside.child(name).is_some()));
    }
    // What only bodies have.
    let body = world.child("body").unwrap();
    let path = format!("mujoco/{BODY}");
    check(body, &path, &schema, &mut seen, &mut differences);
    for path in schema.keys().filter(|path| !seen.contains(*path)) {
        differences.push(format!("{path} is not in our table"));
    }
    assert!(differences.is_empty(), "\n{}\n", differences.join("\n"));
}

/// Rows of the first table in the documentation: the section, or nothing for
/// elements that are named without one, the names, and which change reads them.
fn rows() -> Vec<(Option<&'static str>, Vec<&'static str>, &'static str)> {
    let names = |cell: &'static str| cell.split('`').skip(1).step_by(2).collect::<Vec<_>>();
    let table = DOCS.lines().skip_while(|line| !line.starts_with("|---")).skip(1);
    let mut rows = Vec::new();
    for line in table.take_while(|line| line.starts_with('|')) {
        let cells: Vec<_> = line.split('|').map(str::trim).collect();
        rows.push(match cells[1].split_once("`: ") {
            Some((section, elements)) => {
                (names(section).last().copied(), names(elements), cells[2])
            }
            None => (None, names(cells[1]), cells[2]),
        });
    }
    rows
}

#[test]
fn the_documentation_names_every_element_and_its_change() {
    let rows = rows();
    let find = |section: Option<&str>, name: &str| {
        let mut found = rows.iter().filter(|row| row.0 == section && row.1.contains(&name));
        let first = found.next().map(|row| row.2);
        assert!(found.next().is_none(), "{section:?} {name} is in two rows");
        first
    };
    let mut differences = Vec::new();
    let mut compare = |path: &str, status: Status, change: Option<&str>| {
        let agrees = match (status, change) {
            (_, None) => false,
            (Status::Later(name), Some(change)) => change == format!("`{name}`"),
            (Status::NotPlanned, Some(change)) => change == "Not planned",
            // Whether it is read already is not in the table.
            (Status::Used | Status::Quiet(_), Some(change)) => change != "Not planned",
        };
        if !agrees {
            differences.push(format!("{path}: {status:?}, but the documentation has {change:?}"));
        }
    };
    let sections = MUJOCO.children.iter().filter(|section| section.name != "aerial");
    for section in sections {
        let alone = find(None, section.name);
        match section.name {
            // Classes hold what is elsewhere in the table.
            "default" => compare("default", section.status, alone),
            "worldbody" => {
                compare("worldbody", section.status, alone);
                let body = section.child("body").unwrap();
                for child in body.children {
                    compare(child.name, child.status, find(None, child.name));
                }
            }
            _ if section.children.is_empty() || alone.is_some() => {
                // A section alone has no effect, so its elements decide.
                if section.children.is_empty() {
                    compare(section.name, section.status, alone);
                }
                for child in section.children {
                    let path = format!("{}/{}", section.name, child.name);
                    compare(&path, child.status, alone);
                }
            }
            _ => {
                for child in section.children {
                    let path = format!("{}/{}", section.name, child.name);
                    compare(&path, child.status, find(Some(section.name), child.name));
                }
            }
        }
    }
    // Names that MuJoCo does not know.
    let body = MUJOCO.child("worldbody").unwrap().child("body").unwrap();
    for (section, names, _) in &rows {
        for name in names {
            let is_known = match section {
                Some(section) => MUJOCO.child(section).is_some_and(|s| s.child(name).is_some()),
                None => MUJOCO.child(name).or(body.child(name)).is_some() || *name == "include",
            };
            if !is_known {
                differences.push(format!("{section:?} {name} is unknown"));
            }
        }
    }
    assert!(differences.is_empty(), "\n{}\n", differences.join("\n"));
}

/// One file for each element and attribute that the table does not call used or
/// harmless. Other mistakes in these small files do not matter.
#[test]
fn what_is_not_simulated_gives_a_warning_and_strict_mode_refuses_it() {
    fn check(known: &'static Known, around: &str, after: &str, depth: usize, count: &mut usize) {
        let has_no_effect = |status| matches!(status, Status::Later(_) | Status::NotPlanned);
        let name = known.name;
        let says = |inside: &str, text: &str| {
            let file = format!("{around}\n<{name}{inside}/>{after}");
            for (loader, severity) in
                [(Loader::new(), Severity::Warning), (Loader::new().strict(), Severity::Error)]
            {
                let report = match loader.load_text(&file, "") {
                    Ok(loaded) => loaded.warnings,
                    Err(error) => error.report,
                };
                let is_it = |message: &&Message| {
                    message.place.line == 2
                        && message.element == name
                        && message.text.contains(text)
                };
                let found = report.messages().iter().find(is_it);
                assert_eq!(found.map(|found| found.severity), Some(severity), "{file}\n{report}");
            }
        };
        if has_no_effect(known.status) {
            says("", "this element is not supported");
            *count += 1;
            // This covers what is inside.
            return;
        }
        for group in known.groups().filter(|group| has_no_effect(group.status)) {
            for attribute in group.names.split(' ') {
                says(
                    &format!(" {attribute}='7'"),
                    &format!("attribute '{attribute}' is not supported"),
                );
                *count += 1;
            }
        }
        // Bodies and classes contain themselves.
        if depth < 4 {
            let around = format!("{around}<{name}>");
            let after = format!("</{name}>{after}");
            known.children.iter().for_each(|child| check(child, &around, &after, depth + 1, count));
        }
    }
    let mut count = 0;
    check(&MUJOCO, "", "", 0, &mut count);
    assert!(count > 100, "only {count}");
}

/// The table is written by hand, and a name twice would hide a mistake.
#[test]
fn no_name_is_twice_in_the_table() {
    fn check(known: &'static Known, depth: usize) {
        let mut names: Vec<_> = known.attribute_names().collect();
        let mut children: Vec<_> = known.children.iter().map(|child| child.name).collect();
        for names in [&mut names, &mut children] {
            let count = names.len();
            names.sort_unstable();
            names.dedup();
            assert_eq!(names.len(), count, "<{}>", known.name);
        }
        // Bodies and classes contain themselves.
        if depth < 5 {
            known.children.iter().for_each(|child| check(child, depth + 1));
        }
    }
    check(&MUJOCO, 0);
}
