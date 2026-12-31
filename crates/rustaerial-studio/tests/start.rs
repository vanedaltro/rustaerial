//! The program itself, from outside: what it says when it cannot start, and that it starts.

use std::process::{Command, Output, Stdio};
use std::thread::sleep;
use std::time::Duration;

const EXAMPLE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/race.xml");

fn program() -> Command {
    Command::new(env!("CARGO_BIN_EXE_rustaerial-studio"))
}

/// The exit code, and what it wrote as errors.
fn end(output: &Output) -> (Option<i32>, String) {
    (output.status.code(), String::from_utf8_lossy(&output.stderr).into_owned())
}

#[test]
fn wrong_arguments_are_explained_without_a_window() {
    let help = program().arg("--help").output().unwrap();
    assert!(help.status.success() && String::from_utf8_lossy(&help.stdout).contains("Usage:"));
    for (arguments, words) in [
        (&["--fast"][..], "there is no option '--fast'"),
        (&["a.xml", "b.xml"], "one model"),
        (&["a.csv", "b.csv"], "one"),
    ] {
        let (code, problem) = end(&program().args(arguments).output().unwrap());
        assert!(code == Some(2) && problem.starts_with("error: "), "{code:?} {problem}");
        assert!(problem.contains(words) && problem.contains("Usage:"), "{problem}");
    }
}

/// Other systems always have a display.
#[test]
#[cfg(target_os = "linux")]
fn a_missing_display_is_explained() {
    // None at all, and one where nobody answers.
    for (display, words) in [("", "there is no display"), (":4321", "cannot be opened")] {
        let mut command = program();
        command.env_remove("WAYLAND_DISPLAY").env_remove("WAYLAND_SOCKET");
        let output = command.env("DISPLAY", display).arg(EXAMPLE).output().unwrap();
        let (code, problem) = end(&output);
        assert_eq!(code, Some(1), "{problem}");
        assert!(problem.contains(words) && problem.contains("rustaerial render"), "{problem}");
        assert!(!problem.contains("panicked"), "{problem}");
    }
}

/// With a display, but without any driver for graphics. Both kinds that GPUI can use are told
/// to look for theirs in files that do not exist.
#[test]
#[ignore = "needs a display"]
#[cfg(target_os = "linux")]
fn a_missing_graphics_card_is_explained() {
    let mut command = program();
    command.env("VK_DRIVER_FILES", "/none").env("VK_ICD_FILENAMES", "/none");
    command.env("__EGL_VENDOR_LIBRARY_FILENAMES", "/none");
    let (code, problem) = end(&command.arg(EXAMPLE).output().unwrap());
    assert_eq!(code, Some(1), "{problem}");
    assert!(problem.contains("cannot be opened") && problem.contains("graphics card"), "{problem}");
}

#[test]
#[ignore = "opens a window for some seconds"]
fn it_starts_and_stays_open() {
    let mut app = program().arg(EXAMPLE).stderr(Stdio::piped()).spawn().unwrap();
    sleep(Duration::from_secs(8));
    let ended = app.try_wait().unwrap();
    let _ = app.kill();
    let output = app.wait_with_output().unwrap();
    assert!(ended.is_none(), "{ended:?}: {}", String::from_utf8_lossy(&output.stderr));
}
