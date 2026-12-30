//! Compares results with independent references: `JSBSim`, `MuJoCo` and
//! closed-form solutions.
//!
//! `conformance/README.md` describes the files that are read here.

mod attitude;
mod case;
mod compare;
mod engine;
mod expr;
mod features;
mod model;
mod propulsion;
mod report;
mod table;
#[cfg(test)]
mod tests;

use std::collections::BTreeSet;
use std::fs;
use std::path::Path;

pub use report::Report;

/// Runs every case in the folder `suite`, in the order of their names.
///
/// Nothing stops the run: whatever cannot be read is part of the report, which
/// then does not pass.
#[must_use]
pub fn run(suite: &Path) -> Report {
    run_with(suite, engine::run)
}

fn run_with(suite: &Path, engine: engine::Engine) -> Report {
    let mut problems = Vec::new();
    let features = features::load(suite).map_err(|problem| problems.push(problem)).ok();
    let known: Option<BTreeSet<&str>> =
        features.as_ref().map(|list| list.iter().map(|feature| feature.id.as_str()).collect());
    let mut cases = Vec::new();
    match case_names(&suite.join("cases")) {
        Ok(names) if names.is_empty() => problems.push("cases: there are no cases".to_owned()),
        Ok(names) => {
            for name in names {
                let folder = suite.join("cases").join(&name);
                if folder.is_dir() {
                    cases.push(case::run(&folder, name, known.as_ref(), engine));
                } else {
                    problems.push(format!("cases/{name}: a case must be a folder"));
                }
            }
        }
        Err(error) => problems.push(format!("cases: {error}")),
    }
    Report::new(problems, cases, features.unwrap_or_default())
}

/// Sorted, because the order of a folder differs between systems.
fn case_names(folder: &Path) -> std::io::Result<Vec<String>> {
    let mut names = Vec::new();
    for entry in fs::read_dir(folder)? {
        let name = entry?.file_name().to_string_lossy().into_owned();
        // Hidden files come from editors and file managers.
        if !name.starts_with('.') {
            names.push(name);
        }
    }
    names.sort();
    Ok(names)
}
