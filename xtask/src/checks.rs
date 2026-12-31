//! The checks of this project.

use std::process::Command;

use crate::runner::Check;

pub const CHECKS: &[Check] = &[
    Check {
        name: "fmt",
        summary: "formatting",
        builds: false,
        command: || cargo(&["fmt", "--all", "--check"]),
        install: "rustup component add rustfmt",
    },
    Check {
        name: "clippy",
        summary: "lints, with warnings as errors",
        builds: true,
        command: || {
            strict(cargo(&["clippy", "--workspace", "--all-targets", "--all-features", "--locked"]))
        },
        install: "rustup component add clippy",
    },
    Check {
        name: "doc",
        summary: "documentation, with warnings as errors",
        builds: true,
        command: || {
            strict(cargo(&[
                "doc",
                "--workspace",
                "--no-deps",
                "--document-private-items",
                "--all-features",
                "--locked",
            ]))
        },
        install: RUST,
    },
    Check {
        name: "test",
        summary: "unit and integration tests",
        builds: true,
        command: || cargo(&["test", "--workspace", "--no-fail-fast", "--locked"]),
        install: RUST,
    },
    Check {
        name: "conformance",
        summary: "comparison with reference results",
        builds: true,
        command: || cargo(&["run", "--quiet", "--locked", "--package", "rustaerial-conformance"]),
        install: RUST,
    },
    Check {
        name: "deny",
        summary: "licences, advisories and sources of dependencies",
        builds: false,
        // Not through `cargo deny`, so that a missing program can be told from
        // a failed check.
        command: || command("cargo-deny", &["--locked", "check"]),
        install: "cargo install --locked cargo-deny@0.22.0",
    },
    Check {
        name: "studio-fmt",
        summary: "formatting of the desktop app",
        builds: false,
        command: || studio(cargo(&["fmt", "--check"])),
        install: "rustup component add rustfmt",
    },
    Check {
        name: "studio-clippy",
        summary: "lints of the desktop app",
        builds: true,
        command: || {
            studio(strict(cargo(&["clippy", "--all-targets", "--all-features", "--locked"])))
        },
        install: "rustup component add clippy",
    },
    Check {
        name: "studio-doc",
        summary: "documentation of the desktop app",
        builds: true,
        command: || {
            let options = ["--no-deps", "--document-private-items", "--all-features", "--locked"];
            studio(strict(cargo(&[&["doc"], &options[..]].concat())))
        },
        install: RUST,
    },
    Check {
        name: "studio-test",
        summary: "tests of the desktop app, without a window",
        builds: true,
        command: || studio(cargo(&["test", "--no-fail-fast", "--locked"])),
        install: RUST,
    },
    Check {
        name: "studio-deny",
        summary: "licences, advisories and sources of the desktop app",
        builds: false,
        // The same rules as for the engine.
        command: || {
            let policy = concat!(env!("CARGO_MANIFEST_DIR"), "/../deny.toml");
            studio(command("cargo-deny", &["--locked", "--config", policy, "check"]))
        },
        install: "cargo install --locked cargo-deny@0.22.0",
    },
    Check {
        name: "openspec",
        summary: "specification files",
        builds: false,
        command: || {
            // npm installs a batch file on Windows, which needs its full name.
            let program = if cfg!(windows) { "openspec.cmd" } else { "openspec" };
            let mut command = command(program, &["validate", "--all", "--strict"]);
            command.env("OPENSPEC_TELEMETRY", "0");
            command
        },
        install: "npm install -g @fission-ai/openspec@2.0.0",
    },
];

const RUST: &str = "see https://rustup.rs";

/// Runs it in the workspace of the desktop app, which is not a part of the other.
fn studio(mut command: Command) -> Command {
    command.current_dir("crates/rustaerial-studio");
    command
}

/// Also covers the warnings of Cargo itself, such as an unused dependency,
/// which `-D warnings` lets pass.
fn strict(mut command: Command) -> Command {
    command.env("CARGO_BUILD_WARNINGS", "deny");
    command
}

fn cargo(arguments: &[&str]) -> Command {
    // Cargo names itself here, which keeps the toolchain the caller chose.
    let program = std::env::var("CARGO").unwrap_or_else(|_| "cargo".into());
    command(&program, arguments)
}

fn command(program: &str, arguments: &[&str]) -> Command {
    let mut command = Command::new(program);
    command.args(arguments);
    command
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::Path;

    use super::*;

    const SPEC: &str = "\
# Spec Delta

## ADDED Requirements

### Requirement: Take-off
The drone SHALL take off.

#### Scenario: Button
- **WHEN** the button is pressed
- **THEN** the drone takes off
";

    fn write(root: &Path, name: &str, text: &str) {
        let path = root.join(name);
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(path, text).unwrap();
    }

    /// Runs a command in `folder` and returns whether it passed, with all it
    /// printed.
    fn run(mut command: Command, folder: &Path) -> (bool, String) {
        let output = command.current_dir(folder).output().expect("CONTRIBUTING.md lists the tools");
        let text = [output.stdout, output.stderr].concat();
        (output.status.success(), String::from_utf8_lossy(&text).into_owned())
    }

    /// Checks a small program with one dependency under this licence, listed in
    /// this section of its `Cargo.toml`, with our own policy. Only the licences, because advisories need the network.
    fn licence_check(section: &str, licence: &str) -> (bool, String) {
        let root = tempfile::tempdir().unwrap();
        let package = |name: &str, licence: &str| {
            format!(
                "[package]\nname = \"{name}\"\nversion = \"1.0.0\"\nedition = \"2024\"\n\
                 license = \"{licence}\"\n"
            )
        };
        let program = package("program", "MIT")
            + &format!("[{section}]\nlinked = {{ path = \"../linked\" }}\n");
        write(root.path(), "program/Cargo.toml", &program);
        write(root.path(), "program/src/lib.rs", "");
        // Beside the program, not inside: there it would be a workspace member,
        // which is checked even if nothing depends on it.
        write(root.path(), "linked/Cargo.toml", &package("linked", licence));
        write(root.path(), "linked/src/lib.rs", "");
        write(root.path(), "program/deny.toml", include_str!("../../deny.toml"));
        run(
            command("cargo-deny", &["--offline", "check", "licenses"]),
            &root.path().join("program"),
        )
    }

    #[test]
    fn a_copyleft_dependency_is_rejected_by_name() {
        for section in ["dependencies", "build-dependencies", "dev-dependencies"] {
            let (passed, out) = licence_check(section, "MIT");
            assert!(passed, "{section}: {out}");
            for licence in ["LGPL-2.1-or-later", "GPL-3.0-only"] {
                let (passed, out) = licence_check(section, licence);
                assert!(!passed, "{licence} passed in {section}: {out}");
                assert!(out.contains("linked") && out.contains(licence), "{out}");
            }
        }
    }

    #[test]
    fn a_broken_specification_is_rejected_by_name() {
        let check = CHECKS.iter().find(|check| check.name == "openspec").unwrap();
        for (spec, valid) in [(SPEC.to_owned(), true), (SPEC.replace("SHALL", "will"), false)] {
            let root = tempfile::tempdir().unwrap();
            let change = "openspec/changes/add-take-off";
            write(root.path(), "openspec/config.yaml", "schema: spec-driven\n");
            write(root.path(), &format!("{change}/proposal.md"), "# Proposal\n");
            write(root.path(), &format!("{change}/specs/flight/spec.md"), &spec);
            let (passed, out) = run((check.command)(), root.path());
            assert_eq!(passed, valid, "{out}");
            assert!(out.contains("add-take-off"), "{out}");
        }
    }
}
