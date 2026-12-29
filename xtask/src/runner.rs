//! Runs checks and reports which of them failed.

use std::io::{self, Read, Write};
use std::process::{Command, ExitStatus, Stdio};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

pub struct Check {
    pub name: &'static str,
    pub summary: &'static str,
    /// Whether it builds the workspace. Cargo locks the target folder and
    /// already uses every core, so these run one after another.
    pub builds: bool,
    pub command: fn() -> Command,
    /// How to get the program, for when it is missing.
    pub install: &'static str,
}

struct Report {
    name: &'static str,
    output: Vec<u8>,
    result: Result<(), String>,
    time: Duration,
}

/// Runs one check with its output shown as it comes. Returns whether it passed.
pub fn run_one(check: &Check, out: &mut impl Write) -> io::Result<bool> {
    let result = describe(check, (check.command)().status());
    if let Err(message) = &result {
        writeln!(out, "{}: {message}", check.name)?;
    }
    Ok(result.is_ok())
}

/// Runs every check, also after a failure, so that one run shows all problems.
/// Returns whether all passed.
pub fn run_all(checks: &[Check], out: &mut impl Write) -> io::Result<bool> {
    let (building, light): (Vec<&Check>, Vec<&Check>) =
        checks.iter().partition(|check| check.builds);
    let names: Vec<&str> = checks.iter().map(|check| check.name).collect();
    writeln!(out, "running {}", names.join(", "))?;

    let (sender, reports) = mpsc::channel();
    let mut failed = Vec::new();
    thread::scope(|scope| {
        for lane in light.into_iter().map(|check| vec![check]).chain([building]) {
            let sender = sender.clone();
            scope.spawn(move || {
                for check in lane {
                    // Nobody listens only if writing the output failed.
                    let _ = sender.send(run_captured(check));
                }
            });
        }
        // The loop below ends when the last sender is gone.
        drop(sender);
        for report in reports {
            show(&report, out)?;
            if report.result.is_err() {
                failed.push(report.name);
            }
        }
        io::Result::Ok(())
    })?;

    if failed.is_empty() {
        writeln!(out, "\nall {} checks passed", checks.len())?;
    } else {
        // In the order of the list, not in the order they happened to end.
        failed.sort_by_key(|name| names.iter().position(|other| other == name));
        writeln!(
            out,
            "\n{} of {} checks failed: {}",
            failed.len(),
            checks.len(),
            failed.join(", ")
        )?;
    }
    Ok(failed.is_empty())
}

fn show(report: &Report, out: &mut impl Write) -> io::Result<()> {
    writeln!(out, "\n==> {} ({:.1} s)", report.name, report.time.as_secs_f64())?;
    out.write_all(&report.output)?;
    if report.output.last().is_some_and(|byte| *byte != b'\n') {
        writeln!(out)?;
    }
    match &report.result {
        Ok(()) => writeln!(out, "{}: passed", report.name)?,
        Err(message) => writeln!(out, "{}: {message}", report.name)?,
    }
    out.flush()
}

fn run_captured(check: &Check) -> Report {
    let start = Instant::now();
    let mut output = Vec::new();
    let status = capture((check.command)(), &mut output);
    Report { name: check.name, output, result: describe(check, status), time: start.elapsed() }
}

/// Errors and normal output share one pipe, which keeps their order.
fn capture(mut command: Command, output: &mut Vec<u8>) -> io::Result<ExitStatus> {
    let (mut reader, writer) = io::pipe()?;
    command.stdin(Stdio::null()).stdout(writer.try_clone()?).stderr(writer);
    let mut child = command.spawn()?;
    // It holds our ends for writing; the pipe closes only without them.
    drop(command);
    reader.read_to_end(output)?;
    child.wait()
}

fn describe(check: &Check, status: io::Result<ExitStatus>) -> Result<(), String> {
    match status {
        Ok(status) if status.success() => Ok(()),
        Ok(status) => Err(format!("failed ({status})")),
        Err(error) => {
            let program = (check.command)().get_program().to_string_lossy().into_owned();
            let hint = if error.kind() == io::ErrorKind::NotFound {
                format!("; to install it: {}", check.install)
            } else {
                String::new()
            };
            Err(format!("cannot run `{program}`: {error}{hint}"))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Cargo is the one program that is there on every system that runs this.
    fn cargo(argument: &str) -> Command {
        let mut command = Command::new(env!("CARGO"));
        command.arg(argument);
        command
    }

    const fn check(name: &'static str, builds: bool, command: fn() -> Command) -> Check {
        Check { name, summary: "", builds, command, install: "ask a friend" }
    }

    const PASSES: Check = check("passes", false, || cargo("--version"));
    const FAILS: Check = check("fails", false, || cargo("--no-such-option"));
    const MISSING: Check = check("missing", false, || Command::new("no-such-program-anywhere"));

    fn run(checks: &[Check]) -> (bool, String) {
        let mut out = Vec::new();
        let passed = run_all(checks, &mut out).unwrap();
        (passed, String::from_utf8(out).unwrap())
    }

    #[test]
    fn passes_when_every_check_passes() {
        let (passed, out) = run(&[PASSES, check("builds", true, || cargo("--version"))]);
        assert!(passed, "{out}");
        assert!(out.ends_with("\nall 2 checks passed\n"), "{out}");
    }

    #[test]
    fn names_every_failed_check_in_the_order_of_the_list() {
        let builds = check("builds", true, || cargo("--no-such-option"));
        let (passed, out) = run(&[builds, PASSES, MISSING, FAILS]);
        assert!(!passed, "{out}");
        assert!(out.ends_with("\n3 of 4 checks failed: builds, missing, fails\n"), "{out}");
    }

    #[test]
    fn continues_after_a_failed_build() {
        let (_, out) = run(&[
            check("first", true, || cargo("--no-such-option")),
            check("second", true, || cargo("--version")),
        ]);
        let first = out.find("first: failed").expect("the first check is reported");
        let second = out.find("second: passed").expect("the second check runs too");
        assert!(first < second, "{out}");
    }

    #[test]
    fn says_how_to_install_a_missing_program() {
        let (_, out) = run(&[MISSING]);
        assert!(out.contains("missing: cannot run `no-such-program-anywhere`: "), "{out}");
        assert!(out.contains("; to install it: ask a friend\n"), "{out}");
    }

    #[test]
    fn keeps_the_output_of_each_check_together() {
        let (_, out) = run(&[PASSES, FAILS]);
        // Up to the line that ends the block of the check.
        let block = |name: &str, end: &str| {
            let start = out.find(&format!("==> {name} (")).unwrap();
            let length = out[start..].find(&format!("{name}: {end}")).unwrap();
            &out[start..start + length]
        };
        let (passes, fails) = (block("passes", "passed"), block("fails", "failed"));
        assert!(passes.contains("cargo ") && !passes.contains("--no-such-option"), "{out}");
        assert!(fails.contains("--no-such-option") && !fails.contains("==> passes"), "{out}");
    }

    #[test]
    fn one_check_reports_its_result() {
        let mut out = Vec::new();
        assert!(run_one(&PASSES, &mut out).unwrap());
        assert!(!run_one(&FAILS, &mut out).unwrap());
        assert!(!run_one(&MISSING, &mut out).unwrap());
        let out = String::from_utf8(out).unwrap();
        assert!(out.starts_with("fails: failed ("), "{out}");
        assert!(out.contains("missing: cannot run"), "{out}");
    }
}
