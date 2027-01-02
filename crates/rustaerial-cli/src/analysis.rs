//! The commands for steady flights and linear models: what can be typed after them, and what
//! they say.

use std::path::PathBuf;

use clap::{Args, ValueEnum};
use rustaerial_session::{
    Analysis, FileRequest, Kind, LinearRequest, LinearSummary, LinearizeRequest, LoadRequest,
    Number, Prefer, Session, SessionError, SpeedOf, SweepRequest, SweepSummary, TrimRequest,
    TrimSummary, axis_from_text, wanted_from_text,
};
use serde::Serialize;

use crate::End;
use crate::arguments::Start;
use crate::commands::{Answer, Loaded};
use crate::text::{counted, line, number, number_of, table};

pub const TRIM_EXAMPLES: &str = "\
Examples:
  Hover, and keep this start for `run --start`, `render`, `tui` and others:
    rustaerial trim examples/quadrotor.xml --output hover.json
    rustaerial run examples/quadrotor.xml --start hover.json

  Climb at 8 m/s:
    rustaerial trim examples/quadrotor.xml speed=8 \"climb angle=20 deg\"

  The tilt of the rotors that needs the least power at 9 m/s:
    rustaerial trim examples/tilt_rotor.xml speed=9 tilt_servo=0..1.6 --prefer power

Names are height, speed, climb angle, track, angle of attack, sideslip, bank, turn rate and
pull-up rate, those of actuators and joints, and the values of an aircraft. Actuators that push
at the vehicle, and the surfaces and throttles of an aircraft, are found without asking. Other
numbers are found if they have two limits, and stay as they are if they are not named.";

pub const LINEARIZE_EXAMPLES: &str = "\
Examples:
  Around a hover, as a file for NumPy. One that ends with .mat is for MATLAB:
    rustaerial linearize examples/quadrotor.xml --output hover.npz

  The pitching motion at 8 m/s only, for a controller that works 100 times per second:
    rustaerial linearize examples/quadrotor.xml speed=8 --state \"tilt up\" \\
      --state \"pitch rate\" --measure pitch --sampled 0.01";

pub const SWEEP_EXAMPLES: &str = "\
Examples:
  Which tilts are possible at which speed:
    rustaerial sweep examples/tilt_rotor.xml --over speed=0..16:9 --over tilt=0..90:19deg

  The least power over the speed, as a table for other programs:
    rustaerial sweep examples/tilt_rotor.xml --over speed=0..20:21 tilt_servo=0..1.6 \\
      --prefer power --output power.csv

The search begins at the first value of each axis, which should be an easy one.";

/// Which steady flight is asked for.
#[derive(Debug, Args)]
pub struct Flight {
    /// A number that is given, such as `speed=8`, or that is to be found between two limits, such
    /// as `tilt_servo=0..1.6`
    #[arg(value_name = "NAME=VALUE")]
    numbers: Vec<String>,
    /// What kind of flight it is
    #[arg(long, value_enum, default_value = "flight")]
    kind: FlightKind,
    /// The body that flies. The first one that can without it
    #[arg(long, value_name = "BODY")]
    vehicle: Option<String>,
    /// What the speed is measured against
    #[arg(long, value_enum, value_name = "WHAT")]
    speed_of: Option<Against>,
    /// What is better if there are many answers
    #[arg(long, value_enum, default_value = "nearest")]
    prefer: Better,
}

#[derive(Clone, Copy, Debug, ValueEnum)]
enum FlightKind {
    /// Any flight. Each number can be given or free
    Flight,
    /// Down without an engine, at the speed that is given
    Glide,
    /// At rest on the ground
    Ground,
    /// As JSBSim: speed and path are given; throttle, elevator and angle of attack are found
    Longitudinal,
    /// As JSBSim: the same with bank, aileron and rudder
    Full,
    /// As JSBSim: a turn with the given `bank`
    Turn,
    /// As JSBSim: a pull-up with the given `load factor`
    PullUp,
}

#[derive(Clone, Copy, Debug, ValueEnum)]
enum Against {
    /// The air around the vehicle
    Air,
    /// The air, as an instrument that is right at sea level shows it
    CalibratedAir,
    /// The ground
    Ground,
}

#[derive(Clone, Copy, Debug, ValueEnum)]
enum Better {
    /// The answer that is nearest to the start
    Nearest,
    /// The least power
    Power,
}

#[derive(Debug, Args)]
pub struct Trim {
    #[command(flatten)]
    start: Start,
    #[command(flatten)]
    flight: Flight,
    /// Write a start for the option `--start` into this file
    #[arg(long, value_name = "FILE")]
    output: Option<PathBuf>,
    /// Replace the file if it exists
    #[arg(long, requires = "output")]
    overwrite: bool,
}

#[derive(Debug, Args)]
pub struct Linearize {
    #[command(flatten)]
    start: Start,
    #[command(flatten)]
    flight: Flight,
    /// Take the start as it is, and do not look for a steady flight
    #[arg(long, conflicts_with = "numbers")]
    no_trim: bool,
    /// Keep this state only. Can be repeated. All without it
    #[arg(long, value_name = "NAME")]
    state: Vec<String>,
    /// An input, by the name of an actuator or of a value of an aircraft. Can be repeated. Those
    /// that the trim found without it
    #[arg(long, value_name = "NAME")]
    input: Vec<String>,
    /// An output: a state, such as altitude, airspeed, pitch or load factor, or a value of an
    /// aircraft. Can be repeated. All states without it
    #[arg(long, value_name = "NAME")]
    measure: Vec<String>,
    /// Go over so many steps of the simulation, with all that it remembers, instead of continuous
    /// time
    #[arg(long, value_name = "COUNT", default_value_t = 0, hide_default_value = true)]
    steps: usize,
    /// Go in steps of so many seconds, in which the inputs stay the same
    #[arg(long, value_name = "SECONDS", conflicts_with = "steps")]
    sampled: Option<f64>,
    /// Write it to this file, which ends with .npz for `NumPy` or .mat for MATLAB
    #[arg(long, value_name = "FILE")]
    output: Option<PathBuf>,
    /// Replace the file if it exists
    #[arg(long, requires = "output")]
    overwrite: bool,
}

#[derive(Debug, Args)]
pub struct Sweep {
    #[command(flatten)]
    start: Start,
    #[command(flatten)]
    flight: Flight,
    /// What changes: `speed=0..30:31` for 31 values from 0 to 30, or `speed=0,5,12`. Can be
    /// repeated
    #[arg(long, value_name = "NAME=VALUES", required = true)]
    over: Vec<String>,
    /// How many threads share the work. All cores without it. The results are the same
    #[arg(long)]
    threads: Option<usize>,
    /// Write all points to this file, which ends with .csv
    #[arg(long, value_name = "FILE")]
    output: Option<PathBuf>,
    /// Replace the file if it exists
    #[arg(long, requires = "output")]
    overwrite: bool,
}

impl Flight {
    fn request(&self) -> Result<TrimRequest, SessionError> {
        let numbers = self.numbers.iter().map(|text| wanted_from_text(text));
        Ok(TrimRequest {
            kind: match self.kind {
                FlightKind::Flight => Kind::Flight,
                FlightKind::Glide => Kind::Glide,
                FlightKind::Ground => Kind::Ground,
                FlightKind::Longitudinal => Kind::Longitudinal,
                FlightKind::Full => Kind::Full,
                FlightKind::Turn => Kind::Turn,
                FlightKind::PullUp => Kind::PullUp,
            },
            vehicle: self.vehicle.clone().unwrap_or_default(),
            numbers: numbers.collect::<Result<_, _>>()?,
            speed_of: self.speed_of.map(|against| match against {
                Against::Air => SpeedOf::Air,
                Against::CalibratedAir => SpeedOf::CalibratedAir,
                Against::Ground => SpeedOf::Ground,
            }),
            prefer: match self.prefer {
                Better::Nearest => Prefer::Nearest,
                Better::Power => Prefer::Power,
            },
        })
    }
}

fn file(path: Option<&PathBuf>, overwrite: bool) -> Option<FileRequest> {
    path.map(|path| FileRequest { path: path.clone(), overwrite })
}

/// The answer of `trim`.
#[derive(Serialize)]
struct Trimmed<'s> {
    #[serde(flatten)]
    loaded: Loaded<'s>,
    trim: &'s TrimSummary,
    /// The start that was written.
    file: Option<PathBuf>,
}

pub fn trim(arguments: &Trim) -> Result<Answer, SessionError> {
    let session = Session::load(&arguments.start.request()?)?;
    let analysis = Analysis::default();
    let trimmed = session.trim(&arguments.flight.request()?, &analysis)?;
    let output = file(arguments.output.as_ref(), arguments.overwrite);
    // A state that is not steady is no start that anybody asked for.
    let output = output.filter(|_| trimmed.summary.is_steady);
    let file = output.map(|file| trimmed.start.write(&file, &analysis)).transpose()?;
    let mut text = flight(&trimmed.summary);
    if let Some(file) = &file {
        line(&mut text, &format!("\nWrote this start to {}", file.display()));
    }
    let answer = Trimmed { loaded: Loaded::from(&session), trim: &trimmed.summary, file };
    let mut answer = Answer::new(text, &answer, session.warnings())?;
    if !trimmed.summary.is_steady {
        answer.end = End::Other;
    }
    Ok(answer)
}

/// The answer of `linearize`.
#[derive(Serialize)]
struct Linear<'s> {
    #[serde(flatten)]
    loaded: Loaded<'s>,
    linear: &'s LinearSummary,
}

pub fn linearize(arguments: &Linearize) -> Result<Answer, SessionError> {
    let session = Session::load(&arguments.start.request()?)?;
    let trim = arguments.flight.request()?;
    let request = LinearizeRequest {
        linear: LinearRequest {
            vehicle: trim.vehicle.clone(),
            states: arguments.state.clone(),
            inputs: arguments.input.clone(),
            outputs: arguments.measure.clone(),
            steps: arguments.steps,
        },
        trim: (!arguments.no_trim).then_some(trim),
        sampled: arguments.sampled,
        output: file(arguments.output.as_ref(), arguments.overwrite),
    };
    let linear = session.linearize(&request, &Analysis::default())?;
    let text = linear_model(&linear);
    Answer::new(
        text,
        &Linear { loaded: Loaded::from(&session), linear: &linear },
        session.warnings(),
    )
}

/// The answer of `sweep`.
#[derive(Serialize)]
struct Swept<'s> {
    #[serde(flatten)]
    loaded: Loaded<'s>,
    sweep: &'s SweepSummary,
}

pub fn sweep(arguments: &Sweep) -> Result<Answer, SessionError> {
    let request = LoadRequest { threads: arguments.threads, ..arguments.start.request()? };
    let session = Session::load(&request)?;
    let axes = arguments.over.iter().map(|text| axis_from_text(text));
    let request =
        SweepRequest { trim: arguments.flight.request()?, axes: axes.collect::<Result<_, _>>()? };
    let output = file(arguments.output.as_ref(), arguments.overwrite);
    let sweep = session.sweep(&request, output.as_ref(), &Analysis::default())?;
    let text = map(&sweep);
    Answer::new(text, &Swept { loaded: Loaded::from(&session), sweep: &sweep }, session.warnings())
}

/// A value with its unit, and an angle in degrees too.
fn with_unit(value: f64, unit: &str) -> String {
    // What the rounding leaves of a zero says nothing to people.
    let value = if value.abs() < 1e-9 { 0.0 } else { value };
    let degrees = value.to_degrees();
    match unit {
        "" | "1" => number(value),
        "rad" => format!("{} rad ({} deg)", number(value), number_of(degrees, 3)),
        "rad/s" => format!("{} rad/s ({} deg/s)", number(value), number_of(degrees, 3)),
        _ => format!("{} {unit}", number(value)),
    }
}

fn flight(summary: &TrimSummary) -> String {
    let mut text = String::new();
    let mut letters = summary.message.chars();
    let first = letters.next().into_iter().flat_map(char::to_uppercase);
    line(&mut text, &format!("{}:", first.chain(letters).collect::<String>()));
    let row = |own: &Number| {
        let of_limit = summary.numbers.iter().find(|number| number.name == own.name);
        let limit = of_limit.and_then(|number| number.limit);
        let limit = limit.map_or(String::new(), |side| format!("at its {side} limit"));
        [String::new(), own.name.clone(), with_unit(own.value, &own.unit), limit]
    };
    let is_control =
        |number: &&Number| !summary.flight.iter().any(|flight| flight.name == number.name);
    text += &table(summary.flight.iter().chain(summary.numbers.iter().filter(is_control)).map(row));
    line(&mut text, &format!("It takes {} W", number(summary.power)));
    if !summary.is_steady {
        line(&mut text, "\nWhat is left:");
        text += &table(summary.left.iter().map(|left| {
            [String::new(), left.name.clone(), format!("{} {}", number(left.value), left.unit)]
        }));
    }
    text
}

fn linear_model(linear: &LinearSummary) -> String {
    let mut text = String::new();
    let time = match linear.timestep {
        Some(step) => format!("in steps of {} s", number(step)),
        None => "in continuous time".into(),
    };
    let LinearSummary { states, inputs, outputs, modes, corners, .. } = linear;
    line(
        &mut text,
        &format!(
            "A linear model {time} with {}, {} and {}",
            counted(states.len(), "state"),
            counted(inputs.len(), "input"),
            counted(outputs.len(), "output")
        ),
    );
    for (title, signals) in [("States", states), ("Inputs", inputs), ("Outputs", outputs)] {
        line(&mut text, &format!("\n{title}:"));
        text += &table(signals.iter().map(|signal| {
            [String::new(), signal.name.clone(), with_unit(signal.value, &signal.unit)]
        }));
    }
    line(&mut text, "\nIts modes, the slowest first:");
    text += &table(modes.iter().map(|mode| {
        let what = if mode.frequency == 0.0 {
            ["stays as it is".into(), String::new()]
        } else if mode.growth == f64::NEG_INFINITY {
            ["is gone after one step".into(), String::new()]
        } else if mode.swing == 0.0 {
            let what = if mode.growth < 0.0 { "dies out" } else { "grows" };
            let times = number_of(1.0 / mode.growth.abs(), 3);
            [format!("{what} 2.7 times in {times} s"), String::new()]
        } else {
            [
                format!("swings with {} rad/s", number_of(mode.frequency, 4)),
                format!("damping {}", number_of(mode.damping, 3)),
            ]
        };
        let [what, damping] = what;
        [String::new(), what, damping]
    }));
    if !corners.is_empty() {
        line(
            &mut text,
            &format!(
                "\nAt a corner of the forces, where no linear model is right: {}",
                corners.join(", ")
            ),
        );
    }
    if let Some(file) = &linear.file {
        line(&mut text, &format!("\nWrote it to {}", file.display()));
    }
    text
}

/// How many lines of a map are shown.
const MOST_LINES: usize = 40;

fn map(sweep: &SweepSummary) -> String {
    let mut text = String::new();
    let SweepSummary { axes, units, points, possible, .. } = sweep;
    let count = points.len();
    line(&mut text, &format!("{} of {count} points have a steady flight", sweep.steady));
    let named = |values: &[f64]| {
        let named = axes.iter().zip(units).zip(values);
        let named =
            named.map(|((name, unit), value)| format!("{name} {}", with_unit(*value, unit)));
        named.collect::<Vec<_>>().join(", ")
    };
    let last = axes.len() - 1;
    let lines = if last == 0 {
        text += &table(points.iter().take(MOST_LINES).map(|point| {
            let power =
                if point.is_steady { format!("{} W", number(point.power)) } else { String::new() };
            [String::new(), named(&point.values), point.mark.clone(), power]
        }));
        count
    } else {
        line(&mut text, &format!("Possible values of {}:", axes[last]));
        text += &table(possible.iter().take(MOST_LINES).map(|stretch| {
            let ends = [stretch.from, stretch.to].map(|end| with_unit(end, &units[last]));
            [String::new(), named(&stretch.at), ends.join(" to ")]
        }));
        possible.len()
    };
    if lines > MOST_LINES {
        line(&mut text, &format!("  and {} more; --output or --json has all", lines - MOST_LINES));
    }
    if let Some(file) = &sweep.file {
        line(&mut text, &format!("\nWrote all points to {}", file.display()));
    }
    text
}
