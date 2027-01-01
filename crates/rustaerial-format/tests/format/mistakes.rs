//! What is said about wrong files.
//!
//! Each file in `tests/mistakes` has examples in this form:
//!
//! ```text
//! # What is wrong
//! <mujoco>...</mujoco>
//! @ part.xml
//! another file, which the first one can include
//! > main.xml:1:1: error: <joint>: what our reader says, all lines of it
//! ```
//!
//! `tests/data/compile.py` stores what MuJoCo says about them. Titles end with
//! `(accepted by MuJoCo)` where we are stricter. Strict mode refuses every example
//! with a message, also those with warnings only.

use std::collections::BTreeMap;
use std::fs;

use rustaerial_format::{Loader, Memory};

const FOLDER: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/mistakes");

/// An example, with its title.
#[derive(Default)]
pub struct Example {
    pub title: String,
    pub files: Vec<(String, String)>,
    pub messages: Vec<String>,
}

pub fn examples(text: &str) -> Vec<Example> {
    let mut examples = Vec::new();
    for line in text.lines() {
        if let Some(title) = line.strip_prefix("# ") {
            let files = vec![("main.xml".to_owned(), String::new())];
            examples.push(Example { title: title.to_owned(), files, messages: Vec::new() });
            continue;
        }
        let example = examples.last_mut().expect("a file must begin with a title");
        if let Some(name) = line.strip_prefix("@ ") {
            example.files.push((name.to_owned(), String::new()));
        } else if let Some(message) = line.strip_prefix("> ") {
            example.messages.push(message.to_owned());
        } else {
            let (_, content) = example.files.last_mut().unwrap();
            content.push_str(line);
            content.push('\n');
        }
    }
    examples
}

#[test]
fn every_mistake_is_explained() {
    let mut failures = Vec::new();
    let mut files: Vec<_> = fs::read_dir(FOLDER).unwrap().map(|e| e.unwrap().path()).collect();
    files.retain(|path| path.extension().is_some_and(|extension| extension == "txt"));
    assert!(files.len() > 2, "{files:?}");
    for path in files {
        let stored = fs::read_to_string(path.with_extension("json")).unwrap();
        let mujoco: BTreeMap<String, Option<String>> = serde_json::from_str(&stored).unwrap();
        for Example { title, files, messages } in examples(&fs::read_to_string(&path).unwrap()) {
            let mut memory = Memory::new();
            for (name, content) in files {
                memory = memory.with(&name, content);
            }
            let loader = Loader::new().with_files(&memory);
            let result = loader.load_file("main.xml");
            let (is_error, report) = match result {
                Ok(loaded) => (false, loaded.warnings),
                Err(error) => (true, error.report),
            };
            let found: Vec<_> = report.messages().iter().map(ToString::to_string).collect();
            if found != messages {
                failures.push(format!("# {title}\n> {}", found.join("\n> ")));
            }
            let is_refused = loader.strict().load_file("main.xml").is_err();
            if is_refused == messages.is_empty() {
                failures.push(format!("# {title}\nstrict mode refuses it: {is_refused}"));
            }
            let says = mujoco.get(&title);
            let says = says.unwrap_or_else(|| panic!("run compile.py for the new '{title}'"));
            let is_stricter = title.ends_with("(accepted by MuJoCo)");
            if is_error != (says.is_some() || is_stricter) || (is_stricter && says.is_some()) {
                failures.push(format!("# {title}\nMuJoCo says {says:?}"));
            }
        }
    }
    assert!(failures.is_empty(), "\n{}\n", failures.join("\n"));
}
