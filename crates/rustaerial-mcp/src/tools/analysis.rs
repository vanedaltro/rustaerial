//! `trim`, `linearize` and `sweep`.

use std::sync::Arc;

use rustaerial_session::{
    Analysis, FileRequest, Kind, LinearRequest, LinearizeRequest, Number, Prefer, Signal, SpeedOf,
    SweepRequest, TrimRequest, axis_from_text, wanted_from_text,
};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use serde_json::json;

use super::{check_count, check_length, check_paths};
use crate::answer::{Answer, Refusal};
use crate::folders::Guarded;
use crate::work::Call;

pub const TRIM: &str = "\
Find a steady flight of a loaded model, such as a hover, a cruise, a climb, a turn or a glide: a \
state in which no speed changes, and the control values for it. Without a speed it is a hover. \
The search begins where the model is now. With `begin`, the model goes there, so that run starts \
with it. If there is no steady flight, the answer says which number is at its limit and shows the \
nearest state.";

pub const LINEARIZE: &str = "\
Give the linear model x' = A x + B u, y = C x + D u around a steady flight of a loaded model, \
with its modes: how it swings and how fast that dies out. Use it to design a controller or to \
judge stability. A mode that is gone after one step has null for its growth and frequency. Large matrices are cut in the answer; `file` has all of them.";

pub const SWEEP: &str = "\
Find the steady flights for all combinations of some values, such as speeds and tilts of rotors, \
and where there are none. Use it for the corridor of a transition, or for the power over the \
speed. The search begins at the first value of each axis, which should be an easy one, such as \
speed 0.";

/// More points than an assistant can use, and than a call has time for.
const MOST_POINTS: usize = 20_000;

/// What kind of flight.
#[derive(Clone, Copy, Debug, Default, Deserialize, JsonSchema)]
#[serde(rename_all = "kebab-case")]
enum KindArgument {
    /// Any flight. Each number can be given or free.
    #[default]
    Flight,
    /// Down without an engine, at the given speed.
    Glide,
    /// At rest on the ground.
    Ground,
    /// As `JSBSim`: speed and path are given; throttle, elevator and angle of attack are found.
    Longitudinal,
    /// As `JSBSim`: the same with bank, aileron and rudder.
    Full,
    /// As `JSBSim`: a turn with the given `bank`.
    Turn,
    /// As `JSBSim`: a pull-up with the given `load factor`.
    PullUp,
}

/// What a speed is measured against.
#[derive(Clone, Copy, Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "kebab-case")]
enum SpeedArgument {
    /// The air around the vehicle.
    Air,
    /// The air, as an instrument that is right at sea level shows it.
    CalibratedAir,
    /// The ground.
    Ground,
}

/// What is better if there are many answers.
#[derive(Clone, Copy, Debug, Default, Deserialize, JsonSchema)]
#[serde(rename_all = "kebab-case")]
enum PreferArgument {
    /// The answer that is nearest to the start.
    #[default]
    Nearest,
    /// The least power.
    Power,
}

/// Which steady flight.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields, default)]
struct FlightArgument {
    /// Numbers as NAME=VALUE if they are given, or NAME=LOWEST..HIGHEST if they are to be found,
    /// in SI units and radians, or with "deg" at the end. Examples: "speed=12",
    /// "climb angle=5 deg", "tilt=0..90 deg". Names are height, speed, climb angle, track, angle
    /// of attack, sideslip, bank, turn rate, pull-up rate, those of actuators and joints, and the
    /// values of an aircraft. Actuators that push at the vehicle, and the surfaces and throttles
    /// of an aircraft, are found without asking.
    numbers: Vec<String>,
    /// What kind of flight it is.
    kind: KindArgument,
    /// The body that flies. The first one that can without it.
    vehicle: Option<String>,
    /// What the speed is measured against. The air without it.
    speed_of: Option<SpeedArgument>,
    /// What is better if there are many answers.
    prefer: PreferArgument,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TrimArguments {
    /// The name that `load_model` gave, such as model-1.
    model: String,
    /// Which steady flight. A hover without it.
    #[serde(default)]
    flight: FlightArgument,
    /// Whether all copies of the model go there, as their new start. Controllers of the model for
    /// this vehicle are then off, so that the control values stay.
    #[serde(default)]
    begin: bool,
    /// A file for this start, which ends with .json, for `start` of `load_model`. Without it, no
    /// file is written.
    #[serde(default)]
    file: Option<String>,
    /// Whether the file is replaced if it exists.
    #[serde(default)]
    overwrite: bool,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LinearizeArguments {
    /// The name that `load_model` gave, such as model-1.
    model: String,
    /// The steady flight around which it is. A hover without it.
    #[serde(default)]
    flight: FlightArgument,
    /// Whether to look for a steady flight. Otherwise it is around the present state.
    #[serde(default = "yes")]
    around_trim: bool,
    /// The states to keep, such as "pitch rate". All without it.
    #[serde(default)]
    states: Vec<String>,
    /// The inputs, by the names of actuators or of values of an aircraft. Those that the trim
    /// found without it.
    #[serde(default)]
    inputs: Vec<String>,
    /// The outputs: states, such as altitude, airspeed, pitch or load factor, or values of an
    /// aircraft. All states without it.
    #[serde(default)]
    outputs: Vec<String>,
    /// How many steps of the simulation it goes over, with all that it remembers. Continuous time
    /// without it.
    #[serde(default)]
    steps: usize,
    /// The time from step to step in seconds, in which inputs stay the same. Continuous time
    /// without it.
    #[serde(default)]
    sampled_s: Option<f64>,
    /// A file for it, which ends with .npz for `NumPy` or .mat for MATLAB. Without it, no file is
    /// written.
    #[serde(default)]
    file: Option<String>,
    /// Whether the file is replaced if it exists.
    #[serde(default)]
    overwrite: bool,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SweepArguments {
    /// The name that `load_model` gave, such as model-1.
    model: String,
    /// What changes: "speed=0..30:31" for 31 values from 0 to 30, or "speed=0,5,12". The last one
    /// changes fastest, and the answer has where it is possible.
    over: Vec<String>,
    /// What all points have in common.
    #[serde(default)]
    flight: FlightArgument,
    /// A file for all points, which ends with .csv. Without it, no file is written.
    #[serde(default)]
    file: Option<String>,
    /// Whether the file is replaced if it exists.
    #[serde(default)]
    overwrite: bool,
    /// The place of the first point to show. Leave it out at first, and then take `next` of the
    /// answer.
    #[serde(default)]
    from: usize,
}

fn yes() -> bool {
    true
}

/// A number with its name and unit, which is 1 if there is none.
#[derive(Serialize)]
struct Shown<'s> {
    name: &'s str,
    value: f64,
    unit: &'s str,
    #[serde(skip_serializing_if = "Option::is_none")]
    at_limit: Option<&'static str>,
}

fn shown<'s>(name: &'s str, value: f64, unit: &'s str) -> Shown<'s> {
    Shown { name, value, unit: if unit.is_empty() { "1" } else { unit }, at_limit: None }
}

fn numbers(numbers: &[Number]) -> Vec<Shown<'_>> {
    let shown = |own| {
        let Number { name, value, unit, limit }: &Number = own;
        Shown { at_limit: *limit, ..shown(name, *value, unit) }
    };
    numbers.iter().map(shown).collect()
}

fn signals(signals: &[Signal]) -> Vec<Shown<'_>> {
    signals.iter().map(|own| shown(&own.name, own.value, &own.unit)).collect()
}

/// How a vehicle moves by itself.
#[derive(Serialize)]
struct ShownMode {
    growth_per_s: f64,
    swing_rad_per_s: f64,
    frequency_rad_per_s: f64,
    damping_share: f64,
}

#[derive(Serialize)]
struct ShownPoint<'s> {
    at: &'s [f64],
    is_steady: bool,
    mark: &'s str,
    power_w: f64,
    numbers: Vec<Shown<'s>>,
}

impl FlightArgument {
    fn request(&self) -> Result<TrimRequest, Refusal> {
        check_paths(&self.numbers)?;
        let numbers = self.numbers.iter().map(|text| wanted_from_text(text));
        let vehicle = self.vehicle.clone().unwrap_or_default();
        check_length(&vehicle)?;
        Ok(TrimRequest {
            kind: match self.kind {
                KindArgument::Flight => Kind::Flight,
                KindArgument::Glide => Kind::Glide,
                KindArgument::Ground => Kind::Ground,
                KindArgument::Longitudinal => Kind::Longitudinal,
                KindArgument::Full => Kind::Full,
                KindArgument::Turn => Kind::Turn,
                KindArgument::PullUp => Kind::PullUp,
            },
            vehicle,
            numbers: numbers.collect::<Result<_, _>>()?,
            speed_of: self.speed_of.map(|against| match against {
                SpeedArgument::Air => SpeedOf::Air,
                SpeedArgument::CalibratedAir => SpeedOf::CalibratedAir,
                SpeedArgument::Ground => SpeedOf::Ground,
            }),
            prefer: match self.prefer {
                PreferArgument::Nearest => Prefer::Nearest,
                PreferArgument::Power => Prefer::Power,
            },
        })
    }
}

/// Ends with the call, and uses only its files and memory.
fn analysis<'f>(call: &Call, files: &'f Guarded) -> Analysis<'f> {
    Analysis { files, must_stop: Arc::new(call.stop()) }
}

fn output(file: Option<String>, overwrite: bool) -> Option<FileRequest> {
    file.map(|file| FileRequest { path: file.into(), overwrite })
}

pub fn trim(call: &Call, arguments: TrimArguments) -> Result<Answer, Refusal> {
    let request = arguments.flight.request()?;
    let model = call.state.models.get(&arguments.model)?;
    let mut session = model.session()?;
    let files = call.files();
    let analysis = analysis(call, &files);
    let trimmed = session.trim(&request, &analysis)?;
    call.go_on()?;
    let summary = &trimmed.summary;
    let mut words = if summary.is_steady {
        "This is a steady flight.".to_owned()
    } else {
        "There is NO such steady flight: `message` says what is in the way. The numbers are those \
         of the nearest state."
            .to_owned()
    };
    let mut answer = Answer::default();
    let output = output(arguments.file, arguments.overwrite);
    if summary.is_steady {
        if let Some(output) = output {
            let file = trimmed.start.write(&output, &analysis)?;
            words.push_str(" The start is written to `file`.");
            answer = answer.with("file", &file);
        }
        if arguments.begin {
            session.begin(&trimmed.start, &analysis)?;
            words.push_str(" The model is there now, and begins there after a reset.");
        }
    } else if output.is_some() || arguments.begin {
        words.push_str(" The model stays where it is, and no file was written.");
    }
    Ok(answer
        .with_summary(words)
        .with("is_steady", &summary.is_steady)
        .with("message", &summary.message)
        .with("limiting", &summary.limiting)
        .with("flight", &numbers(&summary.flight))
        .with("numbers", &numbers(&summary.numbers))
        .with("power_w", &summary.power)
        .with(
            "left",
            &summary
                .left
                .iter()
                .map(|left| shown(&left.name, left.value, &left.unit))
                .collect::<Vec<_>>(),
        )
        .with("is_best", &summary.is_best)
        .with("restless", &summary.restless))
}

pub fn linearize(call: &Call, arguments: LinearizeArguments) -> Result<Answer, Refusal> {
    let trim = arguments.flight.request()?;
    for names in [&arguments.states, &arguments.inputs, &arguments.outputs] {
        check_paths(names)?;
    }
    let model = call.state.models.get(&arguments.model)?;
    let session = model.session()?;
    let files = call.files();
    let request = LinearizeRequest {
        linear: LinearRequest {
            vehicle: trim.vehicle.clone(),
            states: arguments.states,
            inputs: arguments.inputs,
            outputs: arguments.outputs,
            steps: arguments.steps,
        },
        trim: arguments.around_trim.then_some(trim),
        sampled: arguments.sampled_s,
        output: output(arguments.file, arguments.overwrite),
    };
    let linear = session.linearize(&request, &analysis(call, &files))?;
    let words = if linear.corners.is_empty() {
        "This is the linear model. Each row of a matrix belongs to a state or output, and each \
         column to a state or input. All count from the values that are shown with their names."
    } else {
        "This is the linear model, but `corners` names states and inputs for which none is right: \
         the forces have a corner there."
    };
    let trim = linear.trim.as_ref().map(|trim| numbers(&trim.numbers));
    let modes = linear.modes.iter().map(|mode| ShownMode {
        growth_per_s: mode.growth,
        swing_rad_per_s: mode.swing,
        frequency_rad_per_s: mode.frequency,
        damping_share: mode.damping,
    });
    Ok(Answer::new(words)
        .with("timestep_s", &linear.timestep)
        .with("states", &signals(&linear.states))
        .with("inputs", &signals(&linear.inputs))
        .with("outputs", &signals(&linear.outputs))
        .with("a", &linear.a)
        .with("b", &linear.b)
        .with("c", &linear.c)
        .with("d", &linear.d)
        .with("drift", &linear.drift)
        .with("modes", &modes.collect::<Vec<_>>())
        .with("error_share", &linear.error)
        .with("corners", &linear.corners)
        .with("trim", &trim)
        .with("file", &linear.file))
}

pub fn sweep(call: &Call, arguments: SweepArguments) -> Result<Answer, Refusal> {
    check_count(arguments.over.len())?;
    let axes = arguments.over.iter().map(|text| axis_from_text(text));
    let axes = axes.collect::<Result<Vec<_>, _>>()?;
    axes.iter().try_for_each(|axis| check_length(&axis.name))?;
    let size = axes.iter().fold(1_usize, |size, axis| size.saturating_mul(axis.values.len()));
    if size > MOST_POINTS {
        return Err(Refusal::new(format!(
            "A sweep can have at most {MOST_POINTS} points. Take fewer values."
        )));
    }
    super::check_from(arguments.from, size)?;
    let request = SweepRequest { trim: arguments.flight.request()?, axes };
    let model = call.state.models.get(&arguments.model)?;
    let session = model.session()?;
    let files = call.files();
    let output = output(arguments.file, arguments.overwrite);
    let sweep = session.sweep(&request, output.as_ref(), &analysis(call, &files))?;
    let names = sweep.axes.iter().zip(&sweep.units);
    let names = names.map(|(name, unit)| json!({ "name": name, "unit": unit }));
    let points = sweep.points.iter().skip(arguments.from).map(|point| ShownPoint {
        at: &point.values,
        is_steady: point.is_steady,
        mark: &point.mark,
        power_w: point.power,
        numbers: numbers(&point.numbers),
    });
    Ok(Answer::new(format!("{} of {size} points have a steady flight.", sweep.steady))
        .with("axes", &names.collect::<Vec<_>>())
        .with("possible_on_last_axis", &sweep.possible)
        .with("file", &sweep.file)
        .with_list(
            "points",
            points,
            arguments.from,
            size,
            "call sweep again with `from` as in `next`, or with `file`",
        ))
}
