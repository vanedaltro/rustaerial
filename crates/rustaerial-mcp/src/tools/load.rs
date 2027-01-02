//! `check_model` and `load_model`.

use std::path::Path;

use rustaerial_session::{Analysis, LoadRequest, SavedStart, Session};
use schemars::JsonSchema;
use serde::Deserialize;

use super::{HoverFacts, changes_of, with_gone, with_model};
use crate::answer::{Answer, Refusal};
use crate::state::Model;
use crate::work::Call;

pub const CHECK: &str = "\
Find the errors of a model file, each with its line, and what in the file has no effect. Use it \
after each change of a file, until there are no errors. It keeps nothing. A file without errors \
can still describe something that does not fly: load_model and run show that.";

pub const LOAD: &str = "\
Load a model file and keep it at its start for other tools. The answer has the name to use with \
them, such as model-1, and the hover throttle: the control value that keeps the vehicle where it \
is. To fly with it, load the model again with this value in `set`, with settle_rotors, and with \
all other changes that you want: a new model has none of an older one. The last 8 models are kept, \
and fewer if they are very large: `no_longer_kept` names those that had to go. The file is not changed, and later changes of it have no effect \
until it is loaded again.";

/// The state of each copy needs memory.
const MOST_COPIES: usize = 1024;

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CheckArguments {
    /// The path of the model file: MuJoCo XML or URDF.
    file: String,
    /// Whether warnings are errors.
    #[serde(default)]
    strict: bool,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LoadArguments {
    /// The path of the model file: MuJoCo XML or URDF.
    file: String,
    /// Whether warnings are errors.
    #[serde(default)]
    strict: bool,
    /// Values that are different from the file, each as PATH=VALUE in SI units, such as
    /// "body/chassis/mass=1.5", "body/chassis/position=0 0 20" or "simulation/timestep=0.001".
    /// `*` stands for any name, and "2:" in front means only copy 2, counted from 0. The tool
    /// `list_values` has the paths.
    #[serde(default)]
    set: Vec<String>,
    /// What all random numbers depend on.
    #[serde(default)]
    seed: u64,
    /// The keyframe of the file to start from: its name, or its number as @0. For an aircraft
    /// of JSBSim, the name of a file with initial conditions beside it.
    #[serde(default)]
    keyframe: Option<String>,
    /// A file with a start that the tool `trim` or the command line has saved, instead of a
    /// keyframe. `set` counts more.
    #[serde(default)]
    start: Option<String>,
    /// Whether rotors already turn at the start as their control values ask. Otherwise they
    /// stand still.
    #[serde(default)]
    settle_rotors: bool,
    /// How many copies fly at once, from 1 to 1024, for example with different values.
    #[serde(default = "one")]
    copies: usize,
}

fn one() -> usize {
    1
}

pub fn check(call: &Call, arguments: CheckArguments) -> Result<Answer, Refusal> {
    let request = LoadRequest { strict: arguments.strict, ..LoadRequest::file(arguments.file) };
    let session = Session::load_with(&request, &call.files())?;
    let summary = match session.warnings().len() {
        0 => "The file has no errors.".into(),
        1 => "The file has no errors, but 1 part of it has no effect.".into(),
        count => format!("The file has no errors, but {count} parts of it have no effect."),
    };
    Ok(with_model(Answer::new(summary), &session))
}

pub fn load(call: &Call, arguments: LoadArguments) -> Result<Answer, Refusal> {
    if arguments.copies > MOST_COPIES {
        return Err(Refusal::new(format!("At most {MOST_COPIES} copies can fly at once.")));
    }
    let mut request = LoadRequest {
        strict: arguments.strict,
        seed: arguments.seed,
        keyframe: arguments.keyframe,
        changes: changes_of(&arguments.set)?,
        copies: arguments.copies,
        settle_rotors: arguments.settle_rotors,
        ..LoadRequest::file(arguments.file)
    };
    let files = call.files();
    if let Some(path) = &arguments.start {
        let analysis = Analysis { files: &files, ..Analysis::default() };
        SavedStart::read(Path::new(path), &analysis)?.put_into(&mut request)?;
    }
    let session = Session::load_with(&request, &files)?;
    let answer =
        with_model(Answer::default(), &session).with("hover_control", &HoverFacts::of(&session)?);
    // Nobody would hear of its name.
    if call.must_stop().is_some() {
        return Err(Refusal::new("The call had to stop."));
    }
    let bytes = files.memory_used();
    let model = Model::new(session, bytes);
    let (name, gone) = call.state.models.put(model, bytes);
    Ok(with_gone(answer, &gone).with_summary(format!("The model is loaded as {name}.")))
}
