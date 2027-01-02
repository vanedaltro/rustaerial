//! What can be typed.

use std::path::{Path, PathBuf};

use clap::{Args, Parser, Subcommand, ValueEnum};
use rustaerial_live::Mark;
use rustaerial_session::{
    Analysis, BatterySettings, Change, LoadRequest, ModelForm, MotorSettings, SavedStart,
    SessionError, Unit,
};

const EXIT_CODES: &str = "\
Exit codes:
  0  Success
  1  A file exists already or cannot be written, there is no steady flight, or something else
     failed
  2  Wrong use, such as an unknown option or value
  3  The model or CAD file is wrong or cannot be read
  4  The simulation failed: a copy got infinite or undefined numbers";

/// Simulates robots that fly.
///
/// Models are MuJoCo XML files with an <aerial> block for rotors, motors, batteries, drag
/// and the errors of sensors, URDF files, or aircraft of JSBSim.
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

  Wind that comes after two seconds and goes after three:
    rustaerial run examples/quadrotor.xml --set \"actuator/*/control=2.943\" \\
      --settle-rotors --at \"2 air/wind=5 0 0\" --at \"3 air/wind=0 0 0\"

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
      --set \"actuator/*/control=2.943\" --settle-rotors --seconds 2

  With arrows for the wind:
    rustaerial render examples/quadrotor.xml --output wind.png --show wind \\
      --set \"air/wind=5 0 0\"")]
    Render(Render),

    /// Change where a file has its aerial block, or convert an aircraft of JSBSim
    ///
    /// The portable form opens in MuJoCo too, and the plain form is easier to edit. Both
    /// mean the same. Attributes and comments stay, but not indentation and empty lines.
    ///
    /// An aircraft of JSBSim becomes one new file that flies in the same way.
    #[command(after_help = "\
Examples:
  rustaerial convert examples/quadrotor.xml --to plain --output quadrotor-plain.xml
  rustaerial convert quadrotor-plain.xml --to portable --in-place

  An aircraft of JSBSim, with a start from the file launch.xml beside it:
    rustaerial convert examples/aircraft/sailplane/sailplane.xml --to plain \\
      --output sailplane.xml --keyframe launch")]
    Convert(Convert),

    /// Make a model of a CAD file, or show what the file has
    ///
    /// Reads STEP, STL, OBJ and glTF files, and the settings of an earlier import. It looks
    /// for rotors, joints, sensors and the battery. These are guesses, each with a reason,
    /// and only those that are confirmed get into the model. The settings beside the model
    /// have all of them, so that you can correct them and import the file again.
    #[command(after_help = "\
Examples:
  Show the parts and what was found, and write nothing:
    rustaerial import examples/cad/quadcopter.step

  Make a model with all that was found:
    rustaerial import examples/cad/quadcopter.step --accept --weighed 0.45 \\
      --battery 4,1.5,0.012 --motor 2400,0.08,0.8 --output drone

  Again, after the drawing or the settings changed:
    rustaerial import drone/quadcopter.import.toml --output drone --overwrite")]
    Import(Import),

    /// Show what a model has, and look for values that can be set or recorded
    #[command(after_help = "\
Examples:
  rustaerial inspect examples/quadrotor.xml
  rustaerial inspect examples/quadrotor.xml battery
  rustaerial inspect examples/quadrotor.xml front_left speed
  rustaerial inspect examples/quadrotor.xml --all --json")]
    Inspect(Inspect),

    /// Find a steady flight, such as a hover, a cruise or a turn, and the controls for it
    ///
    /// All numbers are in SI units, and angles in radians or with `deg`. Without a speed it is a
    /// hover.
    #[command(after_help = crate::analysis::TRIM_EXAMPLES)]
    Trim(crate::analysis::Trim),

    /// Give the linear model around a steady flight, for control design
    ///
    /// It has the matrices A, B, C and D, and the modes in which the vehicle moves by itself.
    #[command(after_help = crate::analysis::LINEARIZE_EXAMPLES)]
    Linearize(crate::analysis::Linearize),

    /// Find the steady flights over a grid, such as all speeds and tilts of a transition
    #[command(after_help = crate::analysis::SWEEP_EXAMPLES)]
    Sweep(crate::analysis::Sweep),

    /// Measure how long a step takes on this machine
    #[command(after_help = "\
Examples:
  rustaerial bench examples/quadrotor.xml
  rustaerial bench examples/quadrotor.xml --set simulation/integrator=euler \\
    --copies 1,1024 --threads 1,4")]
    Bench(Bench),

    /// Watch and control a simulation in the terminal
    ///
    /// It needs a terminal of at least 80 by 24 characters, but no graphics card and no
    /// display, so it also works on another computer. The key `?` shows all keys.
    #[command(after_help = crate::tui::EXAMPLES)]
    Tui(crate::tui::Tui),

    /// Let an assistant such as Claude use rustaerial
    ///
    /// It speaks the Model Context Protocol over standard input and output, and ends when
    /// the assistant closes them. It uses only files in the folders that are named here.
    #[command(after_help = crate::mcp::EXAMPLES)]
    Mcp(crate::mcp::Mcp),
}

#[derive(Debug, Args)]
pub struct Check {
    /// The model file
    pub model: PathBuf,
    /// Treat warnings as errors
    #[arg(long)]
    pub strict: bool,
}

/// A model and how it starts.
#[derive(Debug, Args)]
pub struct Start {
    /// The model file. It is never changed
    pub model: PathBuf,
    #[command(flatten)]
    pub how: How,
}

/// How a model is loaded and starts.
#[derive(Debug, Args)]
pub struct How {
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
    /// Start from this keyframe of the file: its name, or its number as @0. For an aircraft of
    /// JSBSim, the name of a file with initial conditions beside it
    #[arg(long, value_name = "NAME")]
    pub keyframe: Option<String>,
    /// Start from this file, which `rustaerial trim --output` has written. `--set` counts more
    #[arg(long, value_name = "FILE", conflicts_with = "keyframe")]
    pub start: Option<PathBuf>,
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
    /// Change a value during the flight, so many simulated seconds after its beginning, such as
    /// `--at "2 air/wind=5 0 0"`. Can be repeated. PATH=VALUE is that of `--set`
    #[arg(long, value_name = "SECONDS PATH=VALUE")]
    pub at: Vec<String>,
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
    /// Change a value during that flight, so many simulated seconds after its beginning, such as
    /// `--at "2 air/wind=5 0 0"`. Can be repeated. PATH=VALUE is that of `--set`
    #[arg(long, value_name = "SECONDS PATH=VALUE")]
    pub at: Vec<String>,
    /// Draw this on top, with commas between, as the desktop app does
    #[arg(long, value_name = "MARKS", value_delimiter = ',')]
    pub show: Vec<Shown>,
    /// Draw with the processor, even if there is a graphics card
    #[arg(long)]
    pub software: bool,
    /// Replace the picture if it exists
    #[arg(long)]
    pub overwrite: bool,
}

#[derive(Clone, Copy, Debug, ValueEnum)]
pub enum Shown {
    /// Arrows for the thrust of rotors, drag and other forces
    Forces,
    /// Arrows for torques
    Torques,
    /// Arcs for how fast rotors turn
    Speeds,
    /// Arrows for the wind at vehicles, and at rotors where it differs
    Wind,
    /// Where shapes touch, and the forces there
    Contacts,
    /// The centre of mass of each vehicle
    Centers,
    /// The axes of the world and of all bodies
    Frames,
}

impl From<Shown> for Mark {
    fn from(shown: Shown) -> Self {
        match shown {
            Shown::Forces => Self::Forces,
            Shown::Torques => Self::Torques,
            Shown::Speeds => Self::RotorSpeeds,
            Shown::Wind => Self::Wind,
            Shown::Contacts => Self::Contacts,
            Shown::Centers => Self::Centers,
            Shown::Frames => Self::Frames,
        }
    }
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
    /// For an aircraft of JSBSim: the initial conditions that the new file has as its keyframe,
    /// by the name of their file beside the aircraft
    #[arg(long, value_name = "NAME")]
    pub keyframe: Option<String>,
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
pub struct Import {
    /// The CAD file, or the settings of an earlier import, which end with .toml
    pub file: PathBuf,
    /// Write the model, its meshes and the settings into this folder
    #[arg(long, value_name = "FOLDER")]
    pub output: Option<PathBuf>,
    /// Replace files that are there
    #[arg(long, requires = "output")]
    pub overwrite: bool,
    /// Agree with everything that was found, also with guesses that are wrong
    #[arg(long)]
    pub accept: bool,
    /// The unit of length of the file: mm, cm, m, inch or ft
    #[arg(long, value_parser = unit)]
    pub unit: Option<Unit>,
    /// What the model is called. The name of the file without it
    #[arg(long)]
    pub name: Option<String>,
    /// The mass of the whole vehicle in kg, as a scale shows it
    #[arg(long, value_name = "KG")]
    pub weighed: Option<f64>,
    /// The density in kg/m3 of parts of which nobody says one
    #[arg(long, value_name = "KG_PER_M3")]
    pub density: Option<f64>,
    /// The battery: its cells, its capacity in Ah, and its resistance in Ohm if it is known
    #[arg(long, value_name = "CELLS,AH,OHM", value_parser = battery)]
    pub battery: Option<BatterySettings>,
    /// The motor of each rotor: its speed constant in rpm/V, its resistance in Ohm, and its
    /// current without a load in A if it is known. Needs a battery
    #[arg(long, value_name = "KV,OHM,AMPERE", value_parser = motor)]
    pub motor: Option<MotorSettings>,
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
        self.how.request(&self.model)
    }
}

impl How {
    pub fn request(&self, model: &Path) -> Result<LoadRequest, SessionError> {
        let mut changes = Vec::new();
        // First, because an explicit `--set` should win.
        changes.extend(self.timestep.map(|step| Change::new("simulation/timestep", step)));
        for text in &self.set {
            changes.push(Change::for_copies(text)?);
        }
        let mut request = LoadRequest {
            strict: self.strict,
            seed: self.seed,
            keyframe: self.keyframe.clone(),
            changes,
            settle_rotors: self.settle_rotors,
            ..LoadRequest::file(model)
        };
        if let Some(path) = &self.start {
            SavedStart::read(path, &Analysis::default())?.put_into(&mut request)?;
        }
        Ok(request)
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

fn unit(text: &str) -> Result<Unit, String> {
    let known = Unit::ALL.into_iter().find(|unit| unit.to_string() == text);
    known.ok_or_else(|| "mm, cm, m, inch or ft is needed".into())
}

/// `4,1.5,0.012`.
fn battery(text: &str) -> Result<BatterySettings, String> {
    let help = "two or three numbers are needed, such as 4,1.5,0.012";
    let (cells, rest) = text.split_once(',').ok_or(help)?;
    let cells = cells.trim().parse().map_err(|_| help)?;
    match numbers(rest).as_deref() {
        Some([capacity]) => Ok(BatterySettings { cells, capacity: *capacity, resistance: 0.0 }),
        Some(&[capacity, resistance]) => Ok(BatterySettings { cells, capacity, resistance }),
        _ => Err(help.into()),
    }
}

/// `2400,0.08,0.8`.
fn motor(text: &str) -> Result<MotorSettings, String> {
    match numbers(text).as_deref() {
        Some(&[kv, resistance]) => Ok(MotorSettings { kv, resistance, no_load_current: 0.0 }),
        Some(&[kv, resistance, no_load_current]) => {
            Ok(MotorSettings { kv, resistance, no_load_current })
        }
        _ => Err("two or three numbers are needed, such as 2400,0.08,0.8".into()),
    }
}

fn numbers(text: &str) -> Option<Vec<f64>> {
    text.split(',').map(|number| number.trim().parse().ok()).collect()
}

#[cfg(test)]
mod tests {
    use clap::CommandFactory;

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
    fn units_batteries_and_motors_are_short() {
        assert_eq!(unit("inch"), Ok(Unit::Inch));
        assert!(unit("yard").is_err());
        let own = BatterySettings { cells: 4, capacity: 1.5, resistance: 0.0 };
        assert_eq!(battery("4,1.5"), Ok(own));
        assert_eq!(battery("4, 1.5, 0.01"), Ok(BatterySettings { resistance: 0.01, ..own }));
        let own = MotorSettings { kv: 2400.0, resistance: 0.08, no_load_current: 0.0 };
        assert_eq!(motor("2400,0.08"), Ok(own));
        assert_eq!(motor("2400,0.08,1"), Ok(MotorSettings { no_load_current: 1.0, ..own }));
        for wrong in ["", "4", "4,", "a,1", "1,2,3,4"] {
            assert!(battery(wrong).is_err() && motor(wrong).is_err(), "{wrong}");
        }
    }
}
