//! `list_values` and `set_values`.

use rustaerial_session::{Data, When};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use super::{HoverFacts, ModelFacts, Shown, changes_of, check_from, check_length, with_gone};
use crate::answer::{Answer, Refusal};
use crate::work::Call;

pub const LIST: &str = "\
Find values of a loaded model, such as masses, positions, speeds, control values and settings, \
with what each is now, its unit, what it means and when it can be changed. Use it to learn the \
paths that load_model, set_values and run take. Without `search` and `path` it lists everything. \
A value that is null is not set, such as a limit that the model does not have.";

pub const SET: &str = "\
Change values of a loaded model, all of them or none. It counts for this loaded model only and \
never for the file. Control values and wind stay as they are set until they are changed again.";

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ListArguments {
    /// The name that `load_model` gave, such as model-1.
    model: String,
    /// Words that must all be in the path, unit or description, such as `front_left speed`. They
    /// are also found inside of longer words. At most 20.
    #[serde(default)]
    search: String,
    /// A path, the beginning of one or a pattern, such as "body/chassis" or "rotor/*/speed".
    #[serde(default)]
    path: Option<String>,
    /// Whose values are shown, counted from 0.
    #[serde(default)]
    copy: usize,
    /// How many values to leave out at the beginning: `next` of the last answer.
    #[serde(default)]
    from: usize,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetArguments {
    /// The name that `load_model` gave, such as model-1.
    model: String,
    /// The changes, each as PATH=VALUE in the unit that `list_values` shows, such as
    /// "actuator/*/control=2.9" or "air/wind=3 0 0". `*` stands for any name, and "2:" in front
    /// means only copy 2, counted from 0.
    set: Vec<String>,
    /// Whether the model goes back to its start first. Some values can only change there.
    #[serde(default)]
    from_start: bool,
}

/// A value with all that an assistant has to know to use it.
#[derive(Serialize)]
struct Listed {
    #[serde(flatten)]
    shown: Shown,
    about: &'static str,
    can_change: &'static str,
    /// The ends of the paths of its numbers.
    #[serde(skip_serializing_if = "<[_]>::is_empty")]
    components: &'static [&'static str],
}

/// Each is compared with the texts of all values.
const MOST_WORDS: usize = 20;

pub fn list(call: &Call, arguments: ListArguments) -> Result<Answer, Refusal> {
    let ListArguments { search, path, copy, from, .. } = arguments;
    check_length(&search)?;
    if search.split_whitespace().count() > MOST_WORDS {
        return Err(Refusal::new(format!("`search` can have at most {MOST_WORDS} words.")));
    }
    path.iter().try_for_each(|path| check_length(path))?;
    let files = call.files();
    let model = call.state.models.get(&arguments.model)?;
    let session = model.session()?;
    // Refuses a copy that does not exist.
    session.read("simulation/copy", copy)?;
    let mut found: Vec<_> = session.search_with(&search, &files)?;
    let mut chosen = Vec::new();
    if let Some(path) = &path {
        let paths: std::collections::HashSet<_> = found.iter().map(|info| &*info.path).collect();
        chosen = session.find_all_with(path, &files)?;
        chosen.retain(|(_, info)| paths.contains(&*info.path));
        found.clear();
    }
    chosen.extend(found.into_iter().map(|info| (info.path.clone(), info)));
    let total = chosen.len();
    check_from(from, total)?;
    // Only those are read for which there is room.
    let values = chosen.into_iter().skip(from).map(|(path, info)| {
        let is_whole = path == info.path;
        let value = session.read(&path, copy).unwrap_or(Data::Nothing);
        Listed {
            shown: Shown::new(path, info, value),
            about: info.description,
            can_change: match info.change {
                When::Never => "never",
                When::AtStart => "only at the start, so use from_start",
                When::Always => "always",
            },
            components: if is_whole { info.components } else { &[] },
        }
    });
    let summary = match total {
        0 => "No value has all of these words. Try fewer or other words.".to_owned(),
        1 => "There is 1 such value.".to_owned(),
        _ => format!("There are {total} such values."),
    };
    let more = "call list_values again with `from` as in `next`, or search for more words";
    let answer = Answer::new(summary).with("copy", &copy);
    let answer = answer.with_list("values", values, from, total, more);
    call.go_on()?;
    Ok(answer)
}

/// What became of a change.
#[derive(Serialize)]
struct Changed {
    path: String,
    /// How many values it chose.
    values: usize,
    first: Shown,
}

pub fn set(call: &Call, arguments: SetArguments) -> Result<Answer, Refusal> {
    let changes = changes_of(&arguments.set)?;
    if changes.is_empty() && !arguments.from_start {
        return Err(Refusal::new("There is nothing to change: `set` is empty."));
    }
    let model = call.state.models.get(&arguments.model)?;
    let mut session = model.session()?;
    let files = call.files();
    if arguments.from_start {
        session.reset_and_change_with(&changes, &files)?;
    } else {
        session.change_with(&changes, &files)?;
    }
    // From here on, the client has to hear of it, so nothing refuses because the time is over.
    let gone = call.state.models.resize(&arguments.model, model.bytes_with_changes(&session));
    let shown = changes.iter().filter_map(|change| {
        let chosen = session.find_all_with(&change.path, &files).ok()?;
        let (path, info) = chosen.first()?;
        let value = session.read(path, change.copy.unwrap_or(0)).ok()?;
        let first = Shown::new(path.clone(), info, value);
        Some(Changed { path: change.path.clone(), values: chosen.len(), first })
    });
    let summary = if arguments.from_start {
        "The model is at its start, with these changes."
    } else {
        "The values are changed."
    };
    let more = "all were changed; list_values shows the others";
    Ok(with_gone(Answer::new(summary), &gone)
        .with("model", &ModelFacts::from(session.info()))
        .with("hover_control", &HoverFacts::of(&session)?)
        .with_list("changes", shown, 0, changes.len(), more))
}
