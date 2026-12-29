//! Runs the conformance cases and writes the compatibility report.

use std::path::{Path, PathBuf};
use std::process::ExitCode;

const USAGE: &str = "usage: rustaerial-conformance [SUITE_FOLDER] [REPORT_FOLDER]";

fn main() -> ExitCode {
    let arguments: Vec<PathBuf> = std::env::args_os().skip(1).map(PathBuf::from).collect();
    if arguments.len() > 2 || arguments.iter().any(|a| a.to_string_lossy().starts_with('-')) {
        eprintln!("{USAGE}");
        return ExitCode::from(2);
    }
    // Found from the source, so that the command works in any folder.
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join("..");
    let mut arguments = arguments.into_iter();
    let suite = arguments.next().unwrap_or_else(|| root.join("conformance"));
    let output = arguments.next().unwrap_or_else(|| root.join("target").join("conformance"));

    let report = rustaerial_conformance::run(&suite);
    print!("{}", report.to_text());
    if let Err(error) = report.write(&output) {
        eprintln!("error: the report cannot be written: {error}");
        return ExitCode::FAILURE;
    }
    if report.passed() { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}
