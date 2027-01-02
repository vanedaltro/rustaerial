//! The command `tui`: what can be typed after it, and how the program ends then. The app itself
//! is `rustaerial-tui`.

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use clap::{Args, ValueEnum};
use rustaerial_tui::{Look, Source, TuiError};

use crate::arguments::How;
use crate::{End, code, explain, fail};

pub const EXAMPLES: &str = "\
Examples:
  rustaerial tui examples/quadrotor.xml

  Begin with a quadcopter that hovers:
    rustaerial tui examples/quadrotor.xml --set \"actuator/*/control=2.943\" --settle-rotors

  Look at a recording again, with the model that it was made with:
    rustaerial tui examples/quadrotor.xml flight.csv

  Watch a training that runs in another terminal, for example that of the tutorial:
    python training/train.py training/hover.toml --watch
    rustaerial tui --training";

#[derive(Debug, Args)]
pub struct Tui {
    /// The model file, with a recording of it or a start that `rustaerial trim` has written if
    /// there is one
    #[arg(
        required_unless_present = "training",
        num_args = 1..=2,
        value_name = "FILE"
    )]
    files: Vec<PathBuf>,
    /// Watch trainings of yours that run on this machine and allow it. With a part of a
    /// title, or the number of a process, that one is shown as soon as it is there
    #[arg(
        long,
        value_name = "NAME",
        num_args = 0..=1,
        conflicts_with_all = ["files", "strict", "set", "timestep", "seed", "keyframe", "start", "settle_rotors"]
    )]
    #[allow(clippy::option_option, reason = "clap says so whether there was a name")]
    training: Option<Option<String>>,
    /// The colours at the start. The key `T` changes them
    #[arg(long, value_enum, default_value = "terminal")]
    colours: Colours,
    #[command(flatten)]
    how: How,
}

#[derive(Clone, Copy, Debug, ValueEnum)]
enum Colours {
    /// Those that the terminal has for its own text
    Terminal,
    /// Light text on dark, if the terminal has 256 colours or more
    Dark,
    /// Dark text on light, if the terminal has 256 colours or more
    Light,
}

pub fn run(arguments: &Tui, is_json: bool) -> ExitCode {
    let look = match arguments.colours {
        Colours::Terminal => Look::Terminal,
        Colours::Dark => Look::Dark,
        Colours::Light => Look::Light,
    };
    if is_json {
        return fail(End::Usage, "error: --json does not work with tui", &[], is_json);
    }
    let source = match &arguments.training {
        Some(name) => Source::Trainings(name.clone()),
        // Which of the files is the model, the app finds out.
        None => match arguments.how.request(Path::new("")) {
            Ok(start) => Source::Files { files: arguments.files.clone(), start: Box::new(start) },
            Err(error) => return explain(&error, is_json),
        },
    };
    let error = match rustaerial_tui::run(&source, look) {
        Ok(()) => return code(End::Success),
        Err(error) => error,
    };
    let end = match &error {
        TuiError::Session(error) => return explain(error, is_json),
        TuiError::Simulation(_) => End::Simulation,
        #[cfg(unix)]
        TuiError::Signal(signal) => {
            rustaerial_tui::end_by(*signal);
            End::Other
        }
        _ => End::Other,
    };
    fail(end, &format!("error: {error}"), &[], is_json)
}
