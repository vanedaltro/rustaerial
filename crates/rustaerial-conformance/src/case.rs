//! Reads a case folder and compares it with its references.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::Path;

use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};

use crate::compare::{Comparison, compare};
use crate::expr::Expr;
use crate::table::Table;

/// The content of `case.toml`.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct CaseFile {
    description: String,
    features: Vec<String>,
    subject: Subject,
    #[serde(default, rename = "reference")]
    references: Vec<Reference>,
}

/// What is tested.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Subject {
    kind: SubjectKind,
    #[serde(default)]
    parameters: BTreeMap<String, f64>,
    signals: BTreeMap<String, String>,
}

/// Where our side of the comparison comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum SubjectKind {
    /// Formulas in the case file. They test the references and this harness,
    /// but no simulation code.
    ClosedForm,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Reference {
    program: String,
    file: String,
    #[serde(default, rename = "tolerance")]
    tolerances: BTreeMap<String, Tolerance>,
}

/// How much one signal may differ from the reference.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tolerance {
    /// In the unit of the signal.
    pub absolute: f64,
    /// As a share of the reference value.
    pub relative: f64,
    /// Why this size is right.
    pub reason: String,
}

/// The part of an origin file that is needed here. The generator script reads
/// the rest.
#[derive(Debug, Deserialize)]
struct Origin {
    program: String,
    version: String,
    /// Rows in the CSV file, so that lost ones are noticed.
    samples: usize,
}

/// How a case ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum Outcome {
    /// Every value is within its tolerance.
    Passed,
    /// A value is outside its tolerance.
    Failed,
    /// Something could not be read or compared.
    Error,
}

/// The result of one case.
#[derive(Debug, Serialize)]
pub struct CaseResult {
    /// Folder name.
    pub name: String,
    /// How the case ended.
    pub outcome: Outcome,
    /// What the case shows; empty if `case.toml` cannot be read.
    pub description: String,
    /// What was tested, if `case.toml` can be read.
    pub subject: Option<SubjectKind>,
    /// Features that the case covers.
    pub features: Vec<String>,
    /// Comparison with each reference that could be read.
    pub references: Vec<ReferenceResult>,
    /// Everything that is wrong with the case files.
    pub problems: Vec<String>,
}

/// The comparison with one reference.
#[derive(Debug, Serialize)]
pub struct ReferenceResult {
    /// The program that made the reference.
    pub program: String,
    /// Its version.
    pub version: String,
    /// The comparison itself.
    #[serde(flatten)]
    pub comparison: Comparison,
}

/// Reads TOML, naming the file and line of an error on a single line.
pub fn read_toml<T: DeserializeOwned>(folder: &Path, name: &str) -> Result<T, String> {
    let text = read(folder, name)?;
    toml::from_str(&text).map_err(|error| {
        let start = error.span().map_or(0, |span| span.start);
        let line = text.bytes().take(start).filter(|byte| *byte == b'\n').count() + 1;
        format!("{name}: line {line}: {}", error.message().replace('\n', " "))
    })
}

fn read(folder: &Path, name: &str) -> Result<String, String> {
    fs::read_to_string(folder.join(name)).map_err(|error| format!("{name}: {error}"))
}

/// Runs the case in `folder`. `known` holds the listed features, or nothing if
/// that list cannot be read, which is reported elsewhere.
pub fn run(folder: &Path, name: String, known: Option<&BTreeSet<&str>>) -> CaseResult {
    let mut result = CaseResult {
        name,
        outcome: Outcome::Error,
        description: String::new(),
        subject: None,
        features: Vec::new(),
        references: Vec::new(),
        problems: Vec::new(),
    };
    match read_toml::<CaseFile>(folder, "case.toml") {
        Ok(case) => fill(&mut result, folder, case, known),
        Err(problem) => result.problems.push(problem),
    }
    result.outcome = if !result.problems.is_empty() {
        Outcome::Error
    } else if result.references.iter().any(|r| !r.comparison.violations.is_empty()) {
        Outcome::Failed
    } else {
        Outcome::Passed
    };
    result
}

fn fill(result: &mut CaseResult, folder: &Path, case: CaseFile, known: Option<&BTreeSet<&str>>) {
    let problems = &mut result.problems;
    if case.description.trim().is_empty() {
        problems.push("case.toml: the description is empty".to_owned());
    }
    if case.features.is_empty() {
        problems.push("case.toml: the case names no feature".to_owned());
    }
    for feature in &case.features {
        if known.is_some_and(|known| !known.contains(feature.as_str())) {
            problems.push(format!("case.toml: feature `{feature}` is not in features.toml"));
        }
    }
    if case.references.is_empty() {
        problems.push("case.toml: the case has no reference".to_owned());
    }
    problems.extend(unlisted_references(folder, &case.references));

    match formulas(&case.subject) {
        Ok(formulas) => {
            let mut programs = BTreeSet::new();
            for reference in &case.references {
                if !programs.insert(&reference.program) {
                    problems.push(format!(
                        "case.toml: reference program `{}` appears twice",
                        reference.program
                    ));
                    continue;
                }
                match check_reference(folder, &case.subject, &formulas, reference) {
                    Ok(done) => result.references.push(done),
                    Err(problem) => problems.push(problem),
                }
            }
        }
        Err(problem) => problems.push(format!("case.toml: {problem}")),
    }
    result.description = case.description;
    result.subject = Some(case.subject.kind);
    result.features = case.features;
}

/// Finds stored references that the case does not use, which would otherwise
/// go unnoticed.
fn unlisted_references(folder: &Path, references: &[Reference]) -> Vec<String> {
    let entries = match fs::read_dir(folder).and_then(Iterator::collect::<Result<Vec<_>, _>>) {
        Ok(entries) => entries,
        Err(error) => return vec![format!("the case folder cannot be listed: {error}")],
    };
    let mut names: Vec<String> = entries
        .iter()
        .map(|entry| entry.file_name().to_string_lossy().into_owned())
        .filter(|name| name.starts_with("reference-"))
        .filter(|name| Path::new(name).extension().is_some_and(|end| end == "csv"))
        .filter(|name| references.iter().all(|reference| reference.file != *name))
        .collect();
    names.sort();
    names.iter().map(|name| format!("{name} is not listed in case.toml")).collect()
}

fn formulas(subject: &Subject) -> Result<BTreeMap<String, Expr>, String> {
    for (name, value) in &subject.parameters {
        if name == "t" || name == "pi" {
            return Err(format!("parameter `{name}` has a fixed meaning in formulas"));
        }
        if !value.is_finite() {
            return Err(format!("parameter `{name}` is not a finite number"));
        }
    }
    if subject.signals.is_empty() {
        return Err("the subject has no signals".to_owned());
    }
    subject
        .signals
        .iter()
        .map(|(signal, source)| match Expr::parse(source, &subject.parameters) {
            Ok(formula) => Ok((signal.clone(), formula)),
            Err(error) => Err(format!("signal `{signal}`: {error}")),
        })
        .collect()
}

fn check_reference(
    folder: &Path,
    subject: &Subject,
    formulas: &BTreeMap<String, Expr>,
    reference: &Reference,
) -> Result<ReferenceResult, String> {
    let program = &reference.program;
    // The name becomes part of a file name, so it may not contain a path.
    let plain = |c: char| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-';
    if program.is_empty() || !program.chars().all(plain) {
        return Err(format!("case.toml: `{program}` is not a program name"));
    }
    let file = format!("reference-{program}.csv");
    if reference.file != file {
        return Err(format!("case.toml: the file of `{program}` must be `{file}`"));
    }

    let origin_file = format!("reference-{program}.toml");
    let origin: Origin = read_toml(folder, &origin_file)?;
    if origin.program != *program {
        return Err(format!("{origin_file}: program is `{}`, not `{program}`", origin.program));
    }
    if origin.version.trim().is_empty() {
        return Err(format!("{origin_file}: the version is empty"));
    }

    let table = Table::parse(&read(folder, &file)?).map_err(|e| format!("{file}: {e}"))?;
    if table.times.len() != origin.samples {
        return Err(format!(
            "{file}: {} samples, but {origin_file} says {}",
            table.times.len(),
            origin.samples
        ));
    }
    let columns: BTreeSet<&str> = table.signals.iter().map(|(name, _)| name.as_str()).collect();
    same_signals(&columns, &file, formulas.keys(), "the subject")?;
    let toleranced = format!("the tolerances for `{program}`");
    same_signals(&columns, &file, reference.tolerances.keys(), &toleranced)?;
    for (signal, tolerance) in &reference.tolerances {
        let context = format!("case.toml: tolerance of `{signal}` for `{program}`");
        // Not a number, infinite or negative limits would make no sense.
        if [tolerance.absolute, tolerance.relative].iter().any(|v| !v.is_finite() || *v < 0.0) {
            return Err(format!("{context} must be finite and not negative"));
        }
        if tolerance.reason.trim().is_empty() {
            return Err(format!("{context} has no reason"));
        }
    }

    let actual = formulas
        .iter()
        .map(|(signal, formula)| {
            let at = |&time: &f64| formula.evaluate(time, &subject.parameters);
            (signal.clone(), table.times.iter().map(at).collect())
        })
        .collect();
    let comparison =
        compare(&table, &actual, &reference.tolerances).map_err(|e| format!("{program}: {e}"))?;
    Ok(ReferenceResult { program: program.clone(), version: origin.version, comparison })
}

/// Fails unless both name the same signals, so that none is left out unseen.
fn same_signals<'a>(
    columns: &BTreeSet<&str>,
    file: &str,
    others: impl Iterator<Item = &'a String>,
    owner: &str,
) -> Result<(), String> {
    let others: BTreeSet<&str> = others.map(String::as_str).collect();
    if let Some(signal) = columns.difference(&others).next() {
        return Err(format!("signal `{signal}` is in {file} but not in {owner}"));
    }
    if let Some(signal) = others.difference(columns).next() {
        return Err(format!("signal `{signal}` is in {owner} but not in {file}"));
    }
    Ok(())
}
