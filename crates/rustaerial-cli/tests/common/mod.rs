// Each test program uses only some of it.
#![allow(dead_code)]

pub mod server;

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use serde_json::Value;
use tempfile::TempDir;

pub const EXAMPLE: &str = "examples/quadrotor.xml";
/// A drone with a controller that flies to places.
pub const WAYPOINTS: &str = "examples/waypoint_drone.xml";
/// A drawing without a model.
pub const DRAWING: &str = "examples/cad/quadcopter.step";
/// An aircraft of JSBSim, and a start for it.
pub const SAILPLANE: &str = "examples/aircraft/sailplane/sailplane.xml";
const LAUNCH: &str = "examples/aircraft/sailplane/launch.xml";
/// A drone with a wing and rotors that tilt.
pub const TILT_ROTOR: &str = "examples/tilt_rotor.xml";
/// The control value with which the example hovers: a quarter of its weight.
pub const HOVER: [&str; 3] = ["--set", "actuator/*/control=2.943", "--settle-rotors"];

pub fn repository() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// A folder of its own for a test, with the examples.
pub fn folder() -> TempDir {
    let folder = tempfile::tempdir().unwrap();
    fs::create_dir_all(folder.path().join("examples/cad")).unwrap();
    fs::create_dir_all(folder.path().join("examples/aircraft/sailplane")).unwrap();
    fs::create_dir_all(folder.path().join("examples/aircraft/courier/Engines")).unwrap();
    let courier = ["courier.xml", "launch.xml", "Engines/motor.xml", "Engines/propeller.xml"]
        .map(|file| format!("examples/aircraft/courier/{file}"));
    let files = [EXAMPLE, WAYPOINTS, TILT_ROTOR, DRAWING, SAILPLANE, LAUNCH].map(str::to_owned);
    for file in files.iter().chain(&courier) {
        fs::copy(repository().join(file), folder.path().join(file)).unwrap();
    }
    folder
}

pub fn program(folder: &Path) -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_rustaerial"));
    command.current_dir(folder).stdin(Stdio::null());
    // No command needs a display, so none may be found.
    command.env_remove("DISPLAY").env_remove("WAYLAND_DISPLAY");
    command
}

/// What a call of the program did.
#[derive(Debug)]
pub struct Outcome {
    pub code: i32,
    pub out: String,
    pub err: String,
}

impl Outcome {
    /// All of standard output must be JSON.
    pub fn json(&self) -> Value {
        serde_json::from_str(&self.out).unwrap_or_else(|error| panic!("{error}: {self:?}"))
    }
}

pub fn run(folder: &Path, arguments: &[&str]) -> Outcome {
    finish(program(folder).args(arguments))
}

pub fn finish(command: &mut Command) -> Outcome {
    let output = command.output().unwrap();
    let outcome = Outcome {
        code: output.status.code().unwrap(),
        out: String::from_utf8(output.stdout).unwrap(),
        err: String::from_utf8(output.stderr).unwrap(),
    };
    assert!(!outcome.err.contains("panicked"), "{outcome:?}");
    outcome
}

/// The words of a command as a terminal splits them. Only double quotes mean something.
pub fn words(line: &str) -> Vec<String> {
    let mut words = Vec::new();
    let mut word: Option<String> = None;
    let mut is_quoted = false;
    for c in line.chars() {
        match c {
            '"' => {
                is_quoted = !is_quoted;
                word.get_or_insert_default();
            }
            ' ' if !is_quoted => words.extend(word.take()),
            c => word.get_or_insert_default().push(c),
        }
    }
    assert!(!is_quoted, "{line}");
    words.extend(word);
    words
}

/// Whether this machine can draw. CI sets `REQUIRE_GPU`, so that nothing is left out there
/// without being noticed.
pub fn can_draw(folder: &Path) -> bool {
    let outcome = run(folder, &["render", EXAMPLE, "--output", "probe.png", "--overwrite"]);
    let is_missing = outcome.code == 1 && outcome.err.contains("there is no graphics card");
    if is_missing {
        assert!(std::env::var_os("REQUIRE_GPU").is_none(), "{outcome:?}");
        eprintln!("skipped: {}", outcome.err);
    }
    !is_missing
}
