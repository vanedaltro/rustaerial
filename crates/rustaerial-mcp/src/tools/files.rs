//! Tools for model files: `convert_model`, and those with which an assistant corrects a file
//! if it has no other way to do it.

use std::path::Path;

use rustaerial_session::{
    ConvertRequest, ConvertTarget, Files, ModelForm, convert_with, write_model_with,
};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use super::check_from;
use crate::answer::{Answer, Refusal};
use crate::work::Call;

pub const LIST: &str = "\
List the files in the folders that this server may use, with their sizes: models, tables, meshes \
and results. Use it if nobody has named the model file. Links, and names that begin with a dot, \
are left out.";

pub const CONVERT: &str = "\
Change where a model file has its <aerial> block: portable opens in MuJoCo too, plain is easier \
to edit. Both mean the same. Give either `output` or `in_place`. Attributes and comments stay, but \
not indentation and empty lines. An aircraft of JSBSim (an fdm_config) becomes a new file in \
`output` that flies in the same way.";

pub const READ: &str = "\
Show the lines of a model file or of a table that it uses, for example those around a mistake \
that check_model has found. The lines are texts in JSON, so `<` is written as \\u003c and a quote as \
\\\": to edit_model_file, give the letters that they mean.";

pub const EDIT: &str = "\
Correct a model file: replace exact pieces of its text, all of them or none. The file must exist. \
Use check_model afterwards.";

pub const WRITE: &str = "\
Write a new model file from a complete text. To correct a file that exists, edit_model_file is \
safer. Use check_model afterwards.";

/// What a model is made of. The server writes text to nothing else, such as a program or a
/// setting that happens to be in the folder.
const ENDINGS: [&str; 4] = ["xml", "urdf", "csv", "dat"];
/// Each edit has to search the whole file.
const MOST_EDITS: usize = 100;
/// A longer line is shown in pieces, so that all of it can be read. Some programs write a whole
/// model into one line.
const PIECE: usize = 1000;

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ListArguments {
    /// Only the files in this folder, with everything inside.
    #[serde(default)]
    folder: Option<String>,
    /// How many files to leave out at the beginning: `next` of the last answer.
    #[serde(default)]
    from: usize,
}

#[derive(Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
enum FormArgument {
    /// In a custom text, which MuJoCo accepts and keeps.
    Portable,
    /// As an element of its own. MuJoCo refuses it.
    Plain,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ConvertArguments {
    /// The path of the model file.
    file: String,
    /// The new form.
    to: FormArgument,
    /// The new file.
    #[serde(default)]
    output: Option<String>,
    /// Whether the output is replaced if it exists.
    #[serde(default)]
    overwrite: bool,
    /// Whether the model file itself is changed, and the files that it includes or attaches,
    /// whatever their names end with.
    #[serde(default)]
    in_place: bool,
    /// For an aircraft of JSBSim: the name of a file with initial conditions beside it, which
    /// become the keyframe of the new file.
    #[serde(default)]
    keyframe: Option<String>,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ReadArguments {
    /// The path of the file, which ends with .xml, .urdf, .csv or .dat.
    file: String,
    /// How many lines to leave out at the beginning: `next` of the last answer, or 40 to begin
    /// with line 41. Each piece of a very long line counts as one.
    #[serde(default)]
    from: usize,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct EditArguments {
    /// The path of the file, which ends with .xml, .urdf, .csv or .dat.
    file: String,
    /// What to replace, one after the other, at most 100.
    edits: Vec<Edit>,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct Edit {
    /// A piece of the file, exactly as it is there, with all spaces. It must occur only once, so
    /// take enough of what is around it.
    old: String,
    /// What stands there instead. It can be empty.
    new: String,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WriteArguments {
    /// The path of the file, which ends with .xml, .urdf, .csv or .dat.
    file: String,
    /// All of its text.
    text: String,
    /// Whether the file is replaced if it exists.
    #[serde(default)]
    overwrite: bool,
}

#[derive(Serialize)]
struct Line<'t> {
    #[serde(rename = "line")]
    number: usize,
    /// Where a piece of a very long line begins.
    #[serde(skip_serializing_if = "Option::is_none")]
    column: Option<usize>,
    text: &'t str,
}

/// All lines, those with too many letters in pieces.
fn lines_of(text: &str) -> impl Iterator<Item = Line<'_>> {
    text.lines().enumerate().flat_map(|(number, text)| {
        let mut rest = Some(text);
        let mut column = text.char_indices().nth(PIECE).map(|_| 1);
        std::iter::from_fn(move || {
            let own = rest?;
            let end = own.char_indices().nth(PIECE).map(|(end, _)| end);
            rest = end.map(|end| &own[end..]);
            let line = Line { number: number + 1, column, text: &own[..end.unwrap_or(own.len())] };
            column = column.map(|column| column + PIECE);
            Some(line)
        })
    })
}

/// Refuses files that are no part of a model.
fn check_ending(file: &str) -> Result<(), Refusal> {
    let ending = Path::new(file).extension().and_then(|ending| ending.to_str());
    if ending.is_some_and(|own| ENDINGS.iter().any(|known| own.eq_ignore_ascii_case(known))) {
        return Ok(());
    }
    Err(Refusal::new(format!(
        "Only files that end with .{} can be used here.",
        ENDINGS.join(", .")
    ))
    .with("file", &file))
}

fn text_of(call: &Call, file: &str) -> Result<String, Refusal> {
    check_ending(file)?;
    let refuse = |problem: String| {
        Refusal::new("The file cannot be read.").with("message", &format!("{file}: {problem}"))
    };
    let content = call.files().read(file).map_err(|error| refuse(error.to_string()))?;
    String::from_utf8(content).map_err(|_| refuse("it is no text in UTF-8".into()))
}

pub fn list(call: &Call, arguments: ListArguments) -> Result<Answer, Refusal> {
    let ListArguments { folder, from } = arguments;
    let must_stop = || call.must_stop().is_some();
    let found = call.state.folders.list(folder.as_deref().map(Path::new), must_stop);
    let (files, has_more) = found.map_err(|error| {
        let message = format!("{}: {error}", folder.unwrap_or_default());
        Refusal::new("The folder cannot be read.").with("message", &message)
    })?;
    check_from(from, files.len())?;
    let summary = match (files.len(), has_more) {
        (count, true) => format!(
            "These are {count} of the files. There are too many to look at all: choose a `folder`."
        ),
        (0, _) => "There are no files.".into(),
        (1, _) => "There is 1 file.".into(),
        (count, _) => format!("There are {count} files."),
    };
    let more = "call list_files again with `from` as in `next`, or choose a `folder`";
    Ok(Answer::new(summary).with_list("files", &files[from..], from, files.len(), more))
}

pub fn read(call: &Call, arguments: ReadArguments) -> Result<Answer, Refusal> {
    let ReadArguments { file, from } = arguments;
    let text = text_of(call, &file)?;
    let total = lines_of(&text).count();
    check_from(from, total)?;
    let lines = lines_of(&text).skip(from);
    let more = "call read_model_file again with `from` as in `next`";
    Ok(Answer::new(format!("The file has {} lines.", text.lines().count()))
        .with("file", &file)
        .with_list("lines", lines, from, total, more))
}

pub fn edit(call: &Call, arguments: EditArguments) -> Result<Answer, Refusal> {
    let EditArguments { file, edits } = arguments;
    if edits.is_empty() || edits.len() > MOST_EDITS {
        return Err(Refusal::new(format!("`edits` needs from 1 to {MOST_EDITS} items.")));
    }
    let mut text = text_of(call, &file)?;
    // Windows ends lines with two letters. An assistant sees only one.
    let has_two = text.contains("\r\n");
    let as_in_file = |piece: String| {
        if has_two { piece.replace("\r\n", "\n").replace('\n', "\r\n") } else { piece }
    };
    for (number, Edit { old, new }) in edits.into_iter().enumerate() {
        if call.must_stop().is_some() {
            return Err(Refusal::new("The call had to stop. The file is as it was."));
        }
        let (old, new) = (as_in_file(old), as_in_file(new));
        let refuse = |problem: String| {
            let summary = format!("Edit {} {problem} The file is as it was.", number + 1);
            Refusal::new(summary).with("file", &file).with("old", &old)
        };
        if old.is_empty() {
            return Err(refuse("has an empty `old`. Take a piece of the file.".into()));
        }
        let mut places = text.match_indices(&old).map(|(place, _)| place);
        let Some(place) = places.next() else {
            return Err(refuse(
                "is not possible: the file does not have the text `old`. It must be exactly the \
                 same, with all spaces. read_model_file shows it."
                    .into(),
            ));
        };
        let others = places.count();
        if others > 0 {
            return Err(refuse(format!(
                "is not clear: the file has the text `old` {} times. Take more of what is around \
                 it.",
                others + 1
            )));
        }
        text.replace_range(place..place + old.len(), &new);
        let most = call.state.limits.file_bytes;
        if text.len() as u64 > most {
            return Err(refuse(format!("makes the file larger than {most} bytes.")));
        }
    }
    write_model_with(Path::new(&file), &text, true, &call.files())?;
    Ok(Answer::new("The file is changed. Use check_model to see whether it is right now.")
        .with("file", &file))
}

pub fn write(call: &Call, arguments: WriteArguments) -> Result<Answer, Refusal> {
    let WriteArguments { file, text, overwrite } = arguments;
    check_ending(&file)?;
    write_model_with(Path::new(&file), &text, overwrite, &call.files())?;
    Ok(Answer::new("The file is written. Use check_model to see whether it is right.")
        .with("file", &file)
        .with("size_bytes", &text.len()))
}

pub fn convert(call: &Call, arguments: ConvertArguments) -> Result<Answer, Refusal> {
    let ConvertArguments { file, to, output, overwrite, in_place, keyframe } = arguments;
    let target = match (output, in_place) {
        (Some(path), false) => {
            check_ending(&path)?;
            ConvertTarget::File { path: path.into(), overwrite }
        }
        (None, true) => ConvertTarget::InPlace,
        _ => return Err(Refusal::new("Give either `output` with a new file, or `in_place`.")),
    };
    let form = match to {
        FormArgument::Portable => ModelForm::Portable,
        FormArgument::Plain => ModelForm::Plain,
    };
    let request = ConvertRequest { model: file.into(), form, target, keyframe };
    let summary = convert_with(&request, &call.files())?;
    let words = if summary.written.is_empty() {
        "The file has this form already, so nothing changed."
    } else {
        "The new form is written to `written`."
    };
    let warnings = summary.warnings.iter().map(|warning| &warning.text);
    let more = "these are the first; check_model shows them too";
    Ok(Answer::new(words).with("written", &summary.written).with_list(
        "warnings",
        warnings,
        0,
        summary.warnings.len(),
        more,
    ))
}
