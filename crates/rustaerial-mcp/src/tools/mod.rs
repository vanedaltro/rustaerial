//! The tools. Each has a file with its arguments, its description and what it does.
//!
//! A new one needs an entry in [`all`]. Its function works on a thread of its own, so it may
//! take its time as long as it asks [`Call::must_stop`]. All files go through
//! [`Call::files`].

#![allow(clippy::needless_pass_by_value, reason = "all tools take their arguments alike")]

mod analysis;
mod files;
mod load;
mod picture;
mod results;
mod run;
mod values;

use std::sync::Arc;

use rmcp::handler::server::common::schema_for_input;
use rmcp::model::{JsonObject, Tool, ToolAnnotations};
use rustaerial_session::{Change, Data, Session, SessionInfo, ValueInfo};
use schemars::JsonSchema;
use serde::Serialize;
use serde::de::DeserializeOwned;
use serde_json::Value;

use crate::answer::{Answer, Refusal};
use crate::work::Call;

/// What a tool does with its arguments.
type Run = Arc<dyn Fn(&Call, JsonObject) -> Result<Answer, Refusal> + Send + Sync>;

/// A tool, for clients and for the server.
pub struct ToolSpec {
    pub tool: Tool,
    pub run: Run,
}

/// What a tool does to files. Clients show it to people, who may have to agree.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Effect {
    /// It changes no file.
    None,
    /// It writes a file, and replaces one if it is told to.
    Writes,
}

/// All tools, in the order in which they are most often needed.
pub fn all() -> Vec<ToolSpec> {
    vec![
        tool("list_files", "List files", Effect::None, files::LIST, files::list),
        tool("check_model", "Check a model", Effect::None, load::CHECK, load::check),
        tool("load_model", "Load a model", Effect::None, load::LOAD, load::load),
        tool("list_values", "List values", Effect::None, values::LIST, values::list),
        tool("set_values", "Set values", Effect::None, values::SET, values::set),
        tool("run", "Run a simulation", Effect::None, run::RUN, run::run),
        tool("read_result", "Read a result", Effect::None, results::READ, results::read),
        tool("save_result", "Save a result", Effect::Writes, results::SAVE, results::save),
        tool("trim", "Find a steady flight", Effect::Writes, analysis::TRIM, analysis::trim),
        tool(
            "linearize",
            "Make a linear model",
            Effect::Writes,
            analysis::LINEARIZE,
            analysis::linearize,
        ),
        tool("sweep", "Map steady flights", Effect::Writes, analysis::SWEEP, analysis::sweep),
        tool("render_image", "Draw a picture", Effect::Writes, picture::RENDER, picture::render),
        tool("convert_model", "Convert a model", Effect::Writes, files::CONVERT, files::convert),
        tool("read_model_file", "Read a model file", Effect::None, files::READ, files::read),
        tool("edit_model_file", "Correct a model file", Effect::Writes, files::EDIT, files::edit),
        tool("write_model_file", "Write a model file", Effect::Writes, files::WRITE, files::write),
    ]
}

fn tool<A: DeserializeOwned + JsonSchema + 'static>(
    name: &'static str,
    title: &str,
    effect: Effect,
    description: &'static str,
    run: fn(&Call, A) -> Result<Answer, Refusal>,
) -> ToolSpec {
    // It only fails for arguments that are no object, which a test would show at once.
    let schema = schema_for_input::<A>().unwrap_or_default();
    let mut schema = Value::Object((*schema).clone());
    simplify(&mut schema);
    let schema = if let Value::Object(schema) = schema { schema } else { JsonObject::new() };
    let hints = ToolAnnotations::with_title(title)
        .read_only(effect == Effect::None)
        .destructive(effect == Effect::Writes)
        .open_world(false);
    let run = move |call: &Call, mut arguments: JsonObject| {
        arguments.values_mut().for_each(without_points);
        let given = serde_json::from_value(Value::Object(arguments.clone()));
        run(call, given.map_err(|error| wrong_arguments::<A>(name, &arguments, &error))?)
    };
    ToolSpec {
        tool: Tool::new(name, description, schema).with_annotations(hints),
        run: Arc::new(run),
    }
}

/// Makes a schema that more assistants understand. An argument that can be left out need not be
/// null as well, and some know only one type for each.
fn simplify(schema: &mut Value) {
    match schema {
        Value::Object(map) => {
            if map.get("default").is_some_and(Value::is_null) {
                map.remove("default");
            }
            if let Some(Value::Array(types)) = map.get_mut("type") {
                types.retain(|own| own != "null");
                if let [only] = &types[..] {
                    let only = only.clone();
                    map.insert("type".into(), only);
                }
            }
            if let Some(Value::String(text)) = map.get_mut("description") {
                *text = text.replace('\n', " ");
            }
            map.values_mut().for_each(simplify);
        }
        Value::Array(list) => list.iter_mut().for_each(simplify),
        _ => {}
    }
}

/// For JSON Schema, 5.0 is a whole number, and some assistants write it like this. `serde` takes
/// only 5. A number with a fraction can be written either way, so all are changed.
fn without_points(value: &mut Value) {
    /// From here on, not every whole number is an `f64`.
    const MOST: f64 = 9_007_199_254_740_992.0;
    if let Value::Number(number) = value
        && let Some(own) = number.as_f64().filter(|_| number.is_f64())
        && own.fract() == 0.0
        && own.abs() < MOST
    {
        #[allow(clippy::cast_possible_truncation, reason = "it is whole and small enough")]
        let whole = own as i64;
        *value = whole.into();
    }
}

/// Says which argument is wrong. The error itself tells only what was expected instead.
fn wrong_arguments<A: DeserializeOwned>(
    tool: &str,
    arguments: &JsonObject,
    error: &serde_json::Error,
) -> Refusal {
    let message = error.to_string();
    // An assistant need not know how Rust names its numbers.
    let shown = ["u64", "usize", "u32"].iter().fold(message.clone(), |text, kind| {
        text.replace(&format!("expected {kind}"), "expected a whole number from 0")
    });
    let refusal =
        Refusal::new(format!("The arguments of {tool} are wrong. Correct them and call again."))
            .with("message", &shown);
    // These two have the name. For the others, it is the one without which the error is gone.
    // There are only a few names, because unknown ones have been refused before.
    if message.starts_with("missing field") || message.starts_with("unknown field") {
        return refusal;
    }
    let is_wrong = |name: &&String| {
        let mut others = arguments.clone();
        others.remove(*name);
        let rest = serde_json::from_value::<A>(Value::Object(others));
        rest.err().is_none_or(|other| other.to_string() != message)
    };
    match arguments.keys().find(is_wrong) {
        Some(name) => refusal.with("argument", name),
        None => refusal,
    }
}

/// The most changes and patterns in one call. Each is compared with all values of a model.
const MOST_PATHS: usize = 200;

/// The most letters of a path and of a search. Comparing takes longer with each of them.
const MOST_LETTERS: usize = 1000;

/// Changes as a person types them.
fn changes_of(texts: &[String]) -> Result<Vec<Change>, Refusal> {
    check_count(texts.len())?;
    let changes = texts.iter().map(|text| Change::for_copies(text));
    let changes = changes.collect::<Result<Vec<_>, _>>()?;
    changes.iter().try_for_each(|change| check_length(&change.path))?;
    Ok(changes)
}

fn check_paths(paths: &[String]) -> Result<(), Refusal> {
    check_count(paths.len())?;
    paths.iter().try_for_each(|path| check_length(path))
}

fn check_count(paths: usize) -> Result<(), Refusal> {
    if paths > MOST_PATHS {
        return Err(Refusal::new(format!(
            "One call can have at most {MOST_PATHS} paths. Use `*`, which stands for any name, \
             or several calls."
        )));
    }
    Ok(())
}

fn check_length(text: &str) -> Result<(), Refusal> {
    if text.chars().nth(MOST_LETTERS).is_some() {
        return Err(Refusal::new(format!(
            "A path or search can have at most {MOST_LETTERS} letters. In a path, `*` stands for \
             any letters of a name."
        ))
        .with("too_long", &text));
    }
    Ok(())
}

/// Leaves out what the client has already. A list that is shorter is a mistake.
fn check_from(from: usize, total: usize) -> Result<(), Refusal> {
    if from > 0 && from >= total {
        return Err(Refusal::new(format!(
            "The list has only {total} items, so there are none left after `from` = {from}."
        )));
    }
    Ok(())
}

/// The unit for a client. The session has no word for one that it does not know.
fn unit_of(info: &ValueInfo, data: &Data) -> &'static str {
    match (info.unit, data) {
        ("", Data::Flag(_) | Data::Text(_) | Data::Nothing) => "none",
        ("", _) => "unknown, because it depends on other values",
        (unit, _) => unit,
    }
}

/// A value now.
#[derive(Serialize)]
struct Shown {
    path: String,
    value: Data,
    unit: &'static str,
}

impl Shown {
    fn new(path: String, info: &ValueInfo, value: Data) -> Self {
        Self { path, unit: unit_of(info, &value), value }
    }
}

/// Says which models or results had to make room. Otherwise a client finds out only when it asks
/// for one of them.
fn with_gone(answer: Answer, names: &[String]) -> Answer {
    if names.is_empty() { answer } else { answer.with("no_longer_kept", &names) }
}

/// What keeps a vehicle where it is.
#[derive(Serialize)]
struct HoverFacts {
    /// Null if there is none.
    value: Option<f64>,
    unit: &'static str,
    /// What to do with it.
    how: String,
}

/// The unit if the actuators have different ones.
const CONTROL: &str = "that of each control";

impl HoverFacts {
    fn of(session: &Session) -> Result<Self, Refusal> {
        let Some(value) = session.hover_control()? else {
            let how = "no single control value for all actuators keeps it where it is. Common \
                       reasons: the turning of the rotors does not cancel out, the thrust is not \
                       above the centre of mass, the vehicle is not level or too heavy, or wind \
                       pushes it. Some vehicles need another value for each actuator"
                .into();
            return Ok(Self { value: None, unit: "none", how });
        };
        // It has actuators, because it hovers.
        let controls = session.find_all("actuator/*/control")?;
        let mut units = controls.iter().map(|(_, info)| info.unit);
        let unit = units.next().filter(|unit| !unit.is_empty() && units.all(|own| own == *unit));
        // The search gives all actuators the same value, whatever they have now.
        let mut same = 0;
        for (path, _) in &controls {
            if session.read(path, 0)? == Data::Number(value) {
                same += 1;
            }
        }
        if same == controls.len() {
            let how =
                "all actuators have this value already. Rotors that turn as it asks from the \
                       start need settle_rotors in load_model"
                    .into();
            return Ok(Self { value: Some(value), unit: unit.unwrap_or(CONTROL), how });
        }
        let mut how = format!(
            "this holds only while every actuator has this value, which {same} of {} have now. To \
             fly with it, call load_model as before, with settle_rotors and in `set` also \
             \"actuator/*/control={value}\". The new model knows nothing of this one: give all \
             other changes again too, also those that were made with set_values",
            controls.len()
        );
        if session.info().copies > 1 {
            how.push_str(
                ". This is the value for copy 0; a copy that is different needs its own, as in \
                 \"1:actuator/*/control=...\"",
            );
        }
        Ok(Self { value: Some(value), unit: unit.unwrap_or(CONTROL), how })
    }
}

/// What a model has, with units.
#[derive(Serialize)]
struct ModelFacts {
    name: String,
    bodies: usize,
    joints: usize,
    actuators: usize,
    rotors: usize,
    batteries: usize,
    sensors: usize,
    mass_kg: f64,
    step_s: f64,
    keyframes: Vec<String>,
    copies: usize,
    time_s: f64,
}

impl From<SessionInfo> for ModelFacts {
    fn from(info: SessionInfo) -> Self {
        Self {
            name: info.model,
            bodies: info.bodies,
            joints: info.joints,
            actuators: info.actuators,
            rotors: info.rotors,
            batteries: info.batteries,
            sensors: info.sensors,
            mass_kg: info.mass,
            step_s: info.timestep,
            keyframes: info.keyframes,
            copies: info.copies,
            time_s: info.time,
        }
    }
}

/// Adds what the model has, and what in its files has no effect, as the command line says it.
fn with_model(answer: Answer, session: &Session) -> Answer {
    let warnings = session.warnings();
    let more = "these are the first; correct them and call again";
    answer.with("model", &ModelFacts::from(session.info())).with_list(
        "warnings",
        warnings.iter().map(|warning| &warning.text),
        0,
        warnings.len(),
        more,
    )
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;
    use crate::folders::Folders;
    use crate::limits::Limits;
    use crate::state::State;

    /// How fast a tool ends after a cancellation depends on the computer. Whether it asks does
    /// not: one that is cancelled before it begins must not get to its end.
    #[test]
    fn tools_that_can_take_long_ask_whether_to_stop() {
        let folder = tempfile::tempdir().unwrap();
        let ball = "<mujoco><worldbody><body name='ball'><freejoint/><geom size='0.1'/></body>\
                    </worldbody></mujoco>";
        std::fs::write(folder.path().join("ball.xml"), ball).unwrap();
        let folders = Folders::open(&[folder.path().to_owned()]).unwrap();
        let state = Arc::new(State::new(folders, Limits::default()));
        let call = |is_stopped: bool, name: &str, arguments: Value| {
            let tool = all().into_iter().find(|spec| spec.tool.name == name).unwrap();
            let Value::Object(arguments) = arguments else { panic!("{arguments}") };
            (tool.run)(&Call::alone(&state, is_stopped), arguments)
        };
        call(false, "load_model", json!({ "file": "ball.xml" })).unwrap();
        call(false, "run", json!({ "model": "model-1", "steps": 5 })).unwrap();
        let values = || {
            let model = state.models.get("model-1").unwrap();
            let session = model.session().unwrap();
            ["simulation/time", "body/ball/position", "body/ball/mass"]
                .map(|path| format!("{:?}", session.read(path, 0).unwrap()))
        };
        let before = values();
        let change = json!(["body/ball/mass=2"]);
        for (name, arguments) in [
            ("load_model", json!({ "file": "ball.xml" })),
            ("list_values", json!({ "model": "model-1", "search": "ball" })),
            ("list_values", json!({ "model": "model-1", "path": "body/*/mass" })),
            ("set_values", json!({ "model": "model-1", "set": change })),
            ("set_values", json!({ "model": "model-1", "set": change, "from_start": true })),
            ("run", json!({ "model": "model-1", "steps": 5 })),
            ("run", json!({ "model": "model-1", "steps": 5, "from_start": true })),
            ("read_result", json!({ "result": "result-1", "values": ["body/*/position"] })),
            ("trim", json!({ "model": "model-1" })),
            ("linearize", json!({ "model": "model-1", "around_trim": false })),
            ("sweep", json!({ "model": "model-1", "over": ["speed=0..3:4"] })),
        ] {
            assert!(call(true, name, arguments.clone()).is_err(), "{name} {arguments}");
            assert_eq!(values(), before, "{name} {arguments}");
            // Nothing else is wrong with it.
            if !["set_values", "run"].contains(&name) {
                call(false, name, arguments).unwrap();
            }
        }
        call(false, "set_values", json!({ "model": "model-1", "set": change })).unwrap();
        assert_ne!(values(), before);
    }

    /// Each argument has words that say what it is, and unknown ones are refused, so that a
    /// wrong name is not ignored.
    #[test]
    fn tools_and_their_arguments_are_described() {
        for ToolSpec { tool, .. } in all() {
            assert!(tool.description.as_ref().is_some_and(|text| text.len() > 40), "{tool:?}");
            let schema = Value::Object((*tool.input_schema).clone());
            assert_eq!(schema["additionalProperties"], false, "{tool:?}");
            for (name, about) in schema["properties"].as_object().unwrap() {
                let text = about["description"].as_str().unwrap();
                assert!(!text.contains('\n'), "{}: {name}", tool.name);
                assert!(about["type"].is_string() || about["$ref"].is_string(), "{about}");
            }
        }
    }
}
