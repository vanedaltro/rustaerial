//! What can be typed.

use std::path::PathBuf;

use clap::{Args, Parser, Subcommand, ValueEnum};
use rustaerial_session::{Change, LoadRequest, ModelForm, SessionError};

const EXIT_CODES: &str = "\
Exit codes:
  0  Success
  1  A file exists already or cannot be written, or something else failed
  2  Wrong use, such as an unknown option or value
  3  The model is wrong or cannot be read
  4  The simulation failed: a copy got infinite or undefined numbers";

/// Simulates robots that fly.
///
/// Models are MuJoCo XML files with an <aerial> block for rotors, motors, batteries, drag
/// and the errors of sensors, or URDF files.
#[derive(Debug, Parser)]
#[command(name = "rustaerial", version, after_help = EXIT_CODES, disable_help_subcommand = true)]
pub struct Arguments {
    #[command(subcommand)]
    pub command: Command,
    /// Print the result as JSON. Standard output then has nothing else
    #[arg(long, global = true)]
    pub json: bool,
}

#[derive(Debug, Subcommand)]
pub enum Command {
    /// Say whether a model file is right, and what in it has no effect
    #[command(after_help = "\
Examples:
  rustaerial check examples/quadrotor.xml
  rustaerial check examples/quadrotor.xml --strict --json")]
    Check(Check),

    /// Fly a model and show how it ends
    #[command(after_help = "\
Examples:
  Hover for 5 seconds. `rustaerial inspect` shows which control value this needs:
    rustaerial run examples/quadrotor.xml --set \"actuator/*/control=2.943\" --settle-rotors

  Record the height and the speeds of the rotors, 50 times per second:
    rustaerial run examples/quadrotor.xml --record flight.csv --rate 50 \\
      --value body/chassis/position/z --value \"rotor/*/speed\"

  Another mass, start and step:
    rustaerial run examples/quadrotor.xml --set body/chassis/mass=1.5 \\
      --set \"body/chassis/position=0 0 20\" --timestep 0.001 --seconds 1

  Three copies, of which the last one is heavier:
    rustaerial run examples/quadrotor.xml --copies 3 --set 2:body/chassis/mass=1.5

A run that is stopped with Ctrl-C leaves a recording that can be read.")]
    Run(Run),

    /// Draw a picture of a model
    ///
    /// It needs a graphics card, or on Linux and Windows a driver that draws with the
    /// processor, but no display.
    #[command(after_help = "\
Examples:
  rustaerial render examples/quadrotor.xml --output drone.png

  As it is after two seconds, in another size:
    rustaerial render examples/quadrotor.xml --output later.png --size 640x480 \\
      --set \"actuator/*/control=2.943\" --settle-rotors --seconds 2")]
    Render(Render),

    /// Change where a file has its aerial block
    ///
    /// The portable form opens in MuJoCo too, and the plain form is easier to edit. Both
    /// mean the same. Attributes and comments stay, but not indentation and empty lines.
    #[command(after_help = "\
Examples:
  rustaerial convert examples/quadrotor.xml --to plain --output quadrotor-plain.xml
  rustaerial convert quadrotor-plain.xml --to portable --in-place")]
    Convert(Convert),

    /// Show what a model has, and look for values that can be set or recorded
    #[command(after_help = "\
Examples:
  rustaerial inspect examples/quadrotor.xml
  rustaerial inspect examples/quadrotor.xml battery
  rustaerial inspect examples/quadrotor.xml front_left speed
  rustaerial inspect examples/quadrotor.xml --all --json")]
    Inspect(Inspect),

    /// Measure how long a step takes on this machine
    #[command(after_help = "\
Examples:
  rustaerial bench examples/quadrotor.xml
  rustaerial bench examples/quadrotor.xml --set simulation/integrator=euler \\
    --copies 1,1024 --threads 1,4")]
    Bench(Bench),
}

#[derive(Debug, Args)]
pub struct Check {
    /// The model file
    pub model: PathBuf,
    /// Treat warnings as errors
    #[arg(long)]
    pub strict: bool,
}

/// How a model is loaded and starts.
#[derive(Debug, Args)]
pub struct Start {
    /// The model file. It is never changed
    pub model: PathBuf,
    /// Treat warnings about the model as errors
    #[arg(long)]
    pub strict: bool,
    /// Set a parameter, control value or part of the starting state. Can be repeated.
    /// `*` stands for any name, and `2:` in front means only copy 2, counted from 0
    #[arg(long, value_name = "PATH=VALUE")]
    pub set: Vec<String>,
    /// The length of a step in seconds, instead of that in the file
    #[arg(long, value_name = "SECONDS")]
    pub timestep: Option<f64>,
    /// What all random numbers depend on
    #[arg(long, default_value_t = 0)]
    pub seed: u64,
    /// Start from this keyframe of the file: its name, or its number as @0
    #[arg(long, value_name = "NAME")]
    pub keyframe: Option<String>,
    /// Start with rotors that already turn as their control values ask, except those
    /// whose speed is set
    #[arg(long)]
    pub settle_rotors: bool,
}

#[derive(Debug, Args)]
pub struct Run {
    #[command(flatten)]
    pub start: Start,
    /// How many simulated seconds to fly
    #[arg(long, default_value_t = 5.0, allow_negative_numbers = true)]
    pub seconds: f64,
    /// How many steps to make, instead of a time
    #[arg(long, conflicts_with = "seconds")]
    pub steps: Option<u64>,
    /// Simulated seconds in each real second: 1 is real time. As fast as possible
    /// without it
    #[arg(long, value_name = "FACTOR")]
    pub speed: Option<f64>,
    /// How many copies fly
    #[arg(long, default_value_t = 1)]
    pub copies: usize,
    /// How many threads share the work. All cores without it, if there is enough work
    /// to gain from them. The results are the same
    #[arg(long)]
    pub threads: Option<usize>,
    /// Record to this file, which ends with .csv or .parquet
    #[arg(long, value_name = "FILE")]
    pub record: Option<PathBuf>,
    /// Record this value, or all that a pattern chooses. Can be repeated. Without it,
    /// the motion, controls, rotors, batteries and sensors
    #[arg(long, value_name = "PATH", requires = "record")]
    pub value: Vec<String>,
    /// Rows per simulated second. Without it, 100 or the nearest that fits the step
    #[arg(long, value_name = "HERTZ", requires = "record")]
    pub rate: Option<f64>,
    /// Replace the recording if it exists
    #[arg(long, requires = "record")]
    pub overwrite: bool,
}

#[derive(Debug, Args)]
pub struct Render {
    #[command(flatten)]
    pub start: Start,
    /// The picture, a file which ends with .png
    #[arg(long, value_name = "FILE")]
    pub output: PathBuf,
    /// Look through this camera of the model: its name, or its number as @0. Without it,
    /// the picture shows everything that moves
    #[arg(long, value_name = "NAME")]
    pub camera: Option<String>,
    /// The width and height in pixels
    #[arg(long, value_name = "SIZE", default_value = "1280x720", value_parser = size)]
    pub size: [u32; 2],
    /// Fly for so many simulated seconds first
    #[arg(long, default_value_t = 0.0, allow_negative_numbers = true)]
    pub seconds: f64,
    /// Draw with the processor, even if there is a graphics card
    #[arg(long)]
    pub software: bool,
    /// Replace the picture if it exists
    #[arg(long)]
    pub overwrite: bool,
}

#[derive(Debug, Args)]
pub struct Convert {
    /// The model file
    pub model: PathBuf,
    /// The new form
    #[arg(long, value_name = "FORM")]
    pub to: Form,
    /// The new file
    #[arg(long, value_name = "FILE", required_unless_present = "in_place")]
    pub output: Option<PathBuf>,
    /// Replace the output if it exists
    #[arg(long, requires = "output")]
    pub overwrite: bool,
    /// Change the model file itself, and the files that it includes or attaches
    #[arg(long, conflicts_with = "output")]
    pub in_place: bool,
}

#[derive(Clone, Copy, Debug, ValueEnum)]
pub enum Form {
    /// In a custom text, which MuJoCo accepts and keeps
    Portable,
    /// As an element of its own. MuJoCo refuses it
    Plain,
}

impl From<Form> for ModelForm {
    fn from(form: Form) -> Self {
        match form {
            Form::Portable => Self::Portable,
            Form::Plain => Self::Plain,
        }
    }
}

#[derive(Debug, Args)]
pub struct Inspect {
    #[command(flatten)]
    pub start: Start,
    /// Show the values that have all these words in their path, unit or description
    #[arg(value_name = "WORD")]
    pub words: Vec<String>,
    /// Show all values
    #[arg(long, conflicts_with = "words")]
    pub all: bool,
}

#[derive(Debug, Args)]
pub struct Bench {
    #[command(flatten)]
    pub start: Start,
    /// Numbers of copies to measure, with commas between. 1, 64, 1024 and 16384 without
    /// it
    #[arg(long, value_delimiter = ',')]
    pub copies: Vec<usize>,
    /// Numbers of threads to measure, with commas between. One and all cores without it
    #[arg(long, value_delimiter = ',')]
    pub threads: Vec<usize>,
    /// How often to measure everything. Each time takes about 30 ms per line of the
    /// result
    #[arg(long, default_value_t = 25)]
    pub rounds: usize,
}

impl Start {
    pub fn request(&self) -> Result<LoadRequest, SessionError> {
        let mut changes = Vec::new();
        // First, because an explicit `--set` should win.
        changes.extend(self.timestep.map(|step| Change::new("simulation/timestep", step)));
        for text in &self.set {
            changes.push(change(text)?);
        }
        Ok(LoadRequest {
            strict: self.strict,
            seed: self.seed,
            keyframe: self.keyframe.clone(),
            changes,
            settle_rotors: self.settle_rotors,
            ..LoadRequest::file(&self.model)
        })
    }
}

/// `640x480`.
fn size(text: &str) -> Result<[u32; 2], String> {
    let sides = text.split_once('x').and_then(|(width, height)| {
        Some([width.trim().parse().ok()?, height.trim().parse().ok()?])
    });
    let sides = sides.filter(|sides| !sides.contains(&0));
    sides.ok_or_else(|| "a width and a height are needed, such as 640x480".into())
}

/// `path=value`, or `2:path=value` for one copy. No path begins with a number.
fn change(text: &str) -> Result<Change, SessionError> {
    let copy = text.split_once(':').and_then(|(copy, rest)| Some((copy.parse().ok()?, rest)));
    match copy {
        Some((copy, rest)) => Ok(Change { copy: Some(copy), ..Change::from_text(rest)? }),
        None => Change::from_text(text),
    }
}

#[cfg(test)]
mod tests {
    use clap::CommandFactory;
    use rustaerial_session::Data;

    use super::*;

    #[test]
    fn the_definition_is_consistent() {
        Arguments::command().debug_assert();
    }

    #[test]
    fn a_size_has_two_whole_numbers() {
        assert_eq!(size("640x480"), Ok([640, 480]));
        for wrong in ["640", "640x", "x480", "-1x5", "6.5x5", "640x480x3", "0x5", "5x0", ""] {
            assert!(size(wrong).is_err(), "{wrong}");
        }
    }

    #[test]
    fn a_change_can_be_for_one_copy() {
        let all = change("rotor/a:b/speed=5").unwrap();
        assert_eq!((all.path.as_str(), all.copy), ("rotor/a:b/speed", None));
        let one = change("12:body/a/position=0 0 1").unwrap();
        assert_eq!((one.path.as_str(), one.copy), ("body/a/position", Some(12)));
        assert_eq!(one.to, Data::Vector(vec![0.0, 0.0, 1.0]));
        assert!(change("12:body/a/position").is_err());
    }
}
