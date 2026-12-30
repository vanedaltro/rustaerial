//! The compatibility report, as Markdown and JSON.
//!
//! Adapted from rustscape (MIT), see `THIRD-PARTY.md`.

use std::fmt::Write as _;
use std::fs;
use std::path::Path;

use serde::Serialize;

use crate::case::{CaseResult, Outcome, ReferenceResult, SubjectKind};
use crate::compare::Sample;
use crate::features::{Feature, Origin};

/// What the cases prove about a feature.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "kebab-case")]
enum Status {
    /// No case covers the feature, or not all that do pass.
    Unverified,
    /// All cases pass, but they compare formulas with the references. That
    /// proves the harness and says nothing about our engine.
    HarnessOnly,
    /// All cases pass, and at least one of them runs our engine.
    Verified,
}

#[derive(Debug, Serialize)]
struct FeatureStatus {
    #[serde(flatten)]
    feature: Feature,
    status: Status,
    /// Cases that cover the feature, whether they pass or not.
    cases: Vec<String>,
}

/// The results of all cases.
#[derive(Debug, Serialize)]
pub struct Report {
    passed: bool,
    /// Problems that belong to no single case.
    problems: Vec<String>,
    cases: Vec<CaseResult>,
    features: Vec<FeatureStatus>,
}

impl Report {
    pub(crate) fn new(
        problems: Vec<String>,
        cases: Vec<CaseResult>,
        features: Vec<Feature>,
    ) -> Self {
        let features = features.into_iter().map(|feature| status(feature, &cases)).collect();
        let passed = problems.is_empty()
            && !cases.is_empty()
            && cases.iter().all(|case| case.outcome == Outcome::Passed);
        Self { passed, problems, cases, features }
    }

    /// Whether there are cases and all of them pass.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.passed
    }

    /// Writes `report.md` and `report.json` into `folder`.
    ///
    /// # Errors
    ///
    /// Returns a message that names the file that cannot be written.
    pub fn write(&self, folder: &Path) -> Result<(), String> {
        let json = serde_json::to_string_pretty(self).map_err(|e| e.to_string())? + "\n";
        fs::create_dir_all(folder).map_err(|e| format!("{}: {e}", folder.display()))?;
        for (name, text) in [("report.md", self.to_markdown()), ("report.json", json)] {
            let path = folder.join(name);
            fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
        }
        Ok(())
    }

    /// One line for each result and problem, for the terminal.
    #[must_use]
    pub fn to_text(&self) -> String {
        let mut out = String::new();
        for problem in &self.problems {
            let _ = writeln!(out, "error: {problem}");
        }
        for case in &self.cases {
            for problem in &case.problems {
                let _ = writeln!(out, "error: {}: {problem}", case.name);
            }
            for reference in &case.references {
                let title = format!("{}: {} {}", case.name, reference.program, reference.version);
                for sample in &reference.comparison.violations {
                    let _ = writeln!(out, "failed: {title}: {}", describe(sample));
                }
                let result = if reference.comparison.violations.is_empty() {
                    "within tolerance"
                } else {
                    "outside tolerance"
                };
                let largest = &reference.comparison.largest;
                let closest = &reference.comparison.closest_to_limit;
                let _ = writeln!(
                    out,
                    "{title}: {result}; largest error {}; closest to its limit {}",
                    place(largest),
                    place(closest)
                );
            }
        }
        let passing = self.cases.iter().filter(|case| case.outcome == Outcome::Passed).count();
        let _ = writeln!(out, "{passing} of {} cases pass", self.cases.len());
        out
    }

    fn to_markdown(&self) -> String {
        let mut out = "# Compatibility report\n".to_owned();
        if !self.problems.is_empty() {
            out.push_str("\n## Problems\n\n");
            for problem in &self.problems {
                let _ = writeln!(out, "- {}", plain(problem));
            }
        }
        out.push_str("\n## Cases\n\n");
        if self.cases.is_empty() {
            out.push_str("There are no cases.\n");
        } else {
            self.write_cases(&mut out);
        }
        self.write_features(&mut out);
        out
    }

    fn write_cases(&self, out: &mut String) {
        out.push_str(
            "Values are in SI units. The last column is the value that comes closest to its own \
             limit, which can be another one than the largest error.\n\n\
             | Case | Reference | Result | Compared values | Largest error | Closest to its limit |\n\
             |---|---|---|---|---|---|\n",
        );
        for case in &self.cases {
            if case.references.is_empty() {
                let _ = writeln!(out, "| {} | none | error | 0 | | |", plain(&case.name));
            }
            for ReferenceResult { program, version, comparison } in &case.references {
                let result = if comparison.violations.is_empty() { "passed" } else { "failed" };
                let _ = writeln!(
                    out,
                    "| {} | {} {} | {result} | {} | {} | {} |",
                    plain(&case.name),
                    plain(program),
                    plain(version),
                    comparison.compared,
                    plain(&place(&comparison.largest)),
                    plain(&place(&comparison.closest_to_limit)),
                );
            }
        }
        for case in &self.cases {
            let result = match case.outcome {
                Outcome::Passed => "passed",
                Outcome::Failed => "failed",
                Outcome::Error => "error",
            };
            let _ = writeln!(out, "\n### {}: {result}\n", plain(&case.name));
            if !case.description.is_empty() {
                let _ = writeln!(out, "{}\n", plain(&case.description));
            }
            out.push_str(match case.subject {
                Some(SubjectKind::ClosedForm) => {
                    "Compares a closed-form solution with the references, not our engine.\n"
                }
                Some(SubjectKind::Engine) => "Compares our engine with the references.\n",
                Some(SubjectKind::Propeller) => {
                    "Compares the propellers of our engine with the references. The time is \
                     the number of the condition.\n"
                }
                None => "",
            });
            let mut lines: Vec<String> =
                case.problems.iter().map(|problem| format!("Error: {problem}")).collect();
            for reference in &case.references {
                for sample in &reference.comparison.violations {
                    lines.push(format!(
                        "Outside tolerance for {} {}: {}",
                        reference.program,
                        reference.version,
                        describe(sample)
                    ));
                }
            }
            if !lines.is_empty() {
                out.push('\n');
            }
            for line in lines {
                let _ = writeln!(out, "- {}", plain(&line));
            }
        }
    }

    fn write_features(&self, out: &mut String) {
        out.push_str(
            "\n## Features\n\n\
             - **unverified**: no case covers it, or a case that does is not passing.\n\
             - **harness only**: the cases pass, but compare formulas with the references. This \
             tests the harness and proves nothing about the engine.\n\
             - **verified**: the cases pass, and at least one runs our engine.\n",
        );
        for (origin, title) in [
            (Origin::Jsbsim, "JSBSim"),
            (Origin::Mujoco, "MuJoCo"),
            (Origin::Rustaerial, "rustaerial"),
        ] {
            let mut rows = self.features.iter().filter(|f| f.feature.origin == origin).peekable();
            if rows.peek().is_none() {
                continue;
            }
            let _ = writeln!(out, "\n### {title}\n\n| Feature | Status | Cases |\n|---|---|---|");
            for FeatureStatus { feature, status, cases } in rows {
                let status = match status {
                    Status::Unverified => "unverified",
                    Status::HarnessOnly => "harness only",
                    Status::Verified => "verified",
                };
                let _ = writeln!(
                    out,
                    "| {} | {status} | {} |",
                    plain(&feature.name),
                    plain(&cases.join(", "))
                );
            }
        }
    }
}

fn status(feature: Feature, cases: &[CaseResult]) -> FeatureStatus {
    let covering: Vec<&CaseResult> =
        cases.iter().filter(|case| case.features.contains(&feature.id)).collect();
    let status = if covering.is_empty() || covering.iter().any(|c| c.outcome != Outcome::Passed) {
        Status::Unverified
    } else if covering.iter().any(|case| case.subject.is_some_and(SubjectKind::is_ours)) {
        Status::Verified
    } else {
        Status::HarnessOnly
    };
    let cases = covering.iter().map(|case| case.name.clone()).collect();
    FeatureStatus { feature, status, cases }
}

/// A difference with its place and its share of the tolerance.
fn place(sample: &Sample) -> String {
    let share = sample.share_of_tolerance.map_or_else(
        || "none is allowed".to_owned(),
        |share| format!("{} % of the tolerance", short(share * 100.0)),
    );
    format!("{} in {} at t = {} s ({share})", short(sample.difference), sample.signal, sample.time)
}

fn describe(sample: &Sample) -> String {
    format!(
        "{} at t = {} s: ours {}, reference {}, difference {}, allowed {}",
        sample.signal,
        sample.time,
        exact(sample.actual),
        exact(sample.expected),
        exact(sample.difference),
        exact(sample.allowed)
    )
}

/// About three digits, as `0`, `12.3` or `1.23e-9`.
fn short(value: f64) -> String {
    match value {
        0.0 => "0".to_owned(),
        0.01..1.0 => format!("{value:.3}"),
        1.0..10.0 => format!("{value:.2}"),
        10.0..1000.0 => format!("{value:.1}"),
        _ => format!("{value:.2e}"),
    }
}

/// Every digit, so that a value just outside its limit can be told apart.
fn exact(value: f64) -> String {
    if value == 0.0 || (1e-4..1e15).contains(&value.abs()) {
        value.to_string()
    } else {
        format!("{value:e}")
    }
}

/// Keeps text from a file on one line and inside its table cell.
fn plain(text: &str) -> String {
    text.split_whitespace().collect::<Vec<_>>().join(" ").replace('|', "\\|").replace('<', "&lt;")
}
