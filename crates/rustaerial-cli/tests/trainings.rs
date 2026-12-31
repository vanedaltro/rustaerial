//! `rustaerial tui --training` in a terminal, with trainings in other processes.

mod common;
#[path = "../../rustaerial-tui/src/testing/pty.rs"]
#[allow(dead_code, reason = "each test program uses only some of it")]
mod pty;

use std::env;
use std::path::Path;
use std::process::{Child, Command, Stdio};
use std::thread::sleep;
use std::time::Duration;

use common::{program, repository};
use portable_pty::CommandBuilder;
use pty::Pty;
use rustaerial_env::{BatchOptions, EnvBatch, Registry, Task};
use rustaerial_format::load_file;
use rustaerial_watch::{Broadcast, Options};
use tempfile::TempDir;

const FOLDER: &str = "RUSTAERIAL_TRAININGS";
const TITLE: &str = "TRAINING_OF_THE_TEST";

/// Not a test, but the training that the tests start in another process, until its input ends.
#[test]
fn training() {
    let Ok(title) = env::var(TITLE) else { return };
    let examples = repository().join("examples").canonicalize().unwrap();
    let text = std::fs::read_to_string(examples.join("hover.toml")).unwrap();
    let task = Task::from_toml(&text).unwrap();
    let path = examples.join(&task.model);
    let builder = load_file(&path).unwrap().builder;
    let options = BatchOptions { envs: 16, threads: Some(1), ..BatchOptions::default() };
    let mut batch = EnvBatch::<f32>::new(&task, &builder, &options, Registry::default()).unwrap();
    let mut broadcast = Broadcast::open(Options { title, ..Options::default() }).unwrap();
    broadcast.show(&batch, Some(&path));
    let input = std::thread::spawn(|| std::io::stdin().read_line(&mut String::new()));
    while !input.is_finished() {
        batch.step().unwrap();
        broadcast.note(&batch);
        sleep(Duration::from_millis(5));
    }
}

/// A training that ends with the test.
struct Training(Child);

impl Training {
    fn start(folder: &Path, title: &str) -> Self {
        let mut command = Command::new(env::current_exe().unwrap());
        command.args(["--exact", "training"]).env(FOLDER, folder).env(TITLE, title);
        Self(command.stdin(Stdio::piped()).stdout(Stdio::null()).spawn().unwrap())
    }

    fn end(&mut self) {
        drop(self.0.stdin.take());
        assert!(self.0.wait().unwrap().success());
    }
}

impl Drop for Training {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

/// A place for sockets, whose paths must be short.
fn folder() -> TempDir {
    tempfile::Builder::new().prefix("ra").tempdir().unwrap()
}

fn watch(folder: &Path, name: &[&str]) -> Pty {
    let mut command = CommandBuilder::new(env!("CARGO_BIN_EXE_rustaerial"));
    command.args(["tui", "--training"]);
    command.args(name);
    command.env(FOLDER, folder);
    Pty::start(command, [80, 24])
}

#[test]
fn a_training_is_found_watched_and_left_alone() {
    let folder = folder();
    let sockets = folder.path().join("t");
    let mut pty = watch(&sockets, &[]);
    pty.wait_for("There are none now");
    let mut first = Training::start(&sockets, "first one");
    pty.wait_for("first one");
    let mut second = Training::start(&sockets, "second one");
    pty.wait_for("second one");
    pty.wait_for("running");
    pty.send("\x1b[B\r");
    pty.wait_for("Return of an episode");
    pty.wait_for("Environments          16");
    pty.send("\t");
    pty.wait_for("env 0");
    pty.wait_for("rad/s");
    pty.send("e12\r");
    pty.wait_for("env 12");
    pty.wait_for("position/z");
    // The rotors turn, which they do not in the file. So this is the state of the training.
    pty.wait_for("\u{2588}");
    // One that crashes takes nothing with it, and what it said last can still be read.
    second.0.kill().unwrap();
    pty.wait_for("crashed or was stopped");
    pty.wait_for("position/z");
    pty.send("\x1b");
    pty.wait_for("Trainings on this machine");
    first.end();
    pty.wait_for("ended");
    pty.send("q");
    assert_eq!(pty.end(), Ok(0));
    pty.wait("restored terminal", Pty::is_restored);
}

#[test]
fn a_training_goes_on_when_its_watcher_is_gone() {
    let folder = folder();
    let sockets = folder.path().join("t");
    let mut pty = watch(&sockets, &["LATER"]);
    pty.wait_for("Waiting for a training");
    let mut training = Training::start(&sockets, "a later one");
    pty.wait_for("Return of an episode");
    pty.hang_up();
    pty.end().ok();
    for key in ["q", "\x03"] {
        let mut other = watch(&sockets, &["later"]);
        other.wait_for("running");
        other.send(key);
        assert_eq!(other.end(), Ok(0));
    }
    // It still makes steps, which the next one sees.
    let last = watch(&sockets, &["later"]);
    let steps = |pty: &Pty| {
        let text = pty.text();
        text.lines().find(|line| line.starts_with(" Steps ")).map(|line| line[..34].to_owned())
    };
    last.wait_for("running");
    last.wait("steps", |pty| steps(pty).is_some());
    let before = steps(&last);
    last.wait("more steps", |pty| steps(pty) != before);
    assert!(training.0.try_wait().unwrap().is_none());
    training.end();
}

/// The training gives up those who read nothing for 10 s. That is no crash.
#[test]
#[cfg(unix)]
fn a_watcher_that_was_stopped_attaches_again() {
    let folder = folder();
    let sockets = folder.path().join("t");
    let mut training = Training::start(&sockets, "a long one");
    let mut pty = watch(&sockets, &["long"]);
    pty.wait_for("Return of an episode");
    pty.send("e3\r");
    pty.wait_for("env 3");
    pty.wait_for("position/z");
    pty.send("\x1a");
    pty.wait("restored terminal", Pty::is_restored);
    sleep(Duration::from_secs(12));
    pty.signal("CONT");
    for _ in 0..100 {
        assert!(!pty.text().contains("crashed"), "{}", pty.text());
        sleep(Duration::from_millis(50));
    }
    // It has the same page and environment, and that flies.
    pty.wait("env 3 of a running training", |pty| {
        let text = pty.text();
        text.contains("running") && text.contains("env 3 ") && text.contains("position/z")
    });
    let before = pty.text();
    pty.wait("new states", |pty| pty.text() != before);
    assert!(training.0.try_wait().unwrap().is_none());
    training.end();
    pty.wait_for("ended");
    pty.send("q");
    assert_eq!(pty.end(), Ok(0));
}

#[test]
fn what_does_not_fit_together_is_refused() {
    let folder = folder();
    let run = |arguments: &[&str]| {
        let output = program(folder.path()).arg("tui").args(arguments).output().unwrap();
        (output.status.code(), String::from_utf8(output.stderr).unwrap())
    };
    let (code, text) = run(&["model.xml", "--training"]);
    assert!(code == Some(2) && text.contains("--training"), "{text}");
    let (code, text) = run(&["--training", "--seed", "1"]);
    assert!(code == Some(2) && text.contains("--seed"), "{text}");
    let (code, text) = run(&[]);
    assert!(code == Some(2) && text.contains("FILE"), "{text}");
}

/// Somebody else could have made the folder.
#[test]
#[cfg(unix)]
fn a_folder_that_others_can_open_is_refused() {
    use std::os::unix::fs::PermissionsExt;
    let folder = folder();
    std::fs::set_permissions(folder.path(), PermissionsExt::from_mode(0o755)).unwrap();
    let mut pty = watch(folder.path(), &[]);
    pty.wait_for("others can open it");
    assert_eq!(pty.end(), Ok(2));
    assert!(pty.is_restored());
}
