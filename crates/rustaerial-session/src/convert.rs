//! Changes how a model file is written, and not what it means. An aircraft of JSBSim becomes one
//! of our own format.

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{self, ErrorKind, Write};
use std::path::{Path, PathBuf};

use rustaerial::Loader;
use rustaerial::format::{Disk, Files, Form, LoadError, Report};
use serde::{Deserialize, Serialize};

use crate::{Access, Problem, SessionError, Storage};

/// Where a model file has its aerial block.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ModelForm {
    /// In a custom text, which MuJoCo accepts and keeps.
    Portable,
    /// As an element of its own, which is easier to edit. MuJoCo refuses it.
    Plain,
}

/// Where a converted model goes.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ConvertTarget {
    /// Into another file. This works for a model whose block is in the main file.
    File {
        /// The new file.
        path: PathBuf,
        /// Whether an existing file is replaced. The files of the model never are.
        #[serde(default)]
        overwrite: bool,
    },
    /// Into the files of the model, which are replaced.
    InPlace,
}

/// What to convert.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ConvertRequest {
    /// The model file.
    pub model: PathBuf,
    /// What it should become.
    pub form: ModelForm,
    /// Where to write it. An aircraft of JSBSim needs another file.
    pub target: ConvertTarget,
    /// For an aircraft of JSBSim: the name of a file with initial conditions beside it. They
    /// become the keyframe with this name, and the world gets their place, wind and gravity.
    #[serde(default)]
    pub keyframe: Option<String>,
}

/// What a conversion did.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct ConvertSummary {
    /// The form that the model has now.
    pub form: ModelForm,
    /// The files that were written. None if the model already had this form and stays
    /// where it is.
    pub written: Vec<PathBuf>,
    /// What has no effect in the model.
    pub warnings: Vec<Problem>,
}

/// Converts a model file. The result is loaded before anything is written, and must be
/// the same model.
///
/// Attributes and comments stay, but not indentation and empty lines.
///
/// An aircraft of JSBSim becomes a MuJoCo model with an aerial block, in one file. What is not
/// simulated is left out, with a warning.
///
/// # Errors
///
/// [`SessionError::Model`] if the model is wrong, and otherwise what is in the way of the
/// new file.
pub fn convert(request: &ConvertRequest) -> Result<ConvertSummary, SessionError> {
    convert_with(request, &Disk)
}

/// The same with files somewhere else, for example only in one folder.
///
/// # Errors
///
/// As for [`convert`].
pub fn convert_with(
    request: &ConvertRequest,
    storage: &dyn Storage,
) -> Result<ConvertSummary, SessionError> {
    let model_error = |error: LoadError| SessionError::Model(problems(&error.report));
    let form = match request.form {
        ModelForm::Portable => Form::Portable,
        ModelForm::Plain => Form::Plain,
    };
    let read = crate::session::Remembering::new(storage);
    let mut loader = Loader::new().with_files(&read);
    if let Some(start) = &request.keyframe {
        loader = loader.with_start(start);
    }
    let original = loader.load_file(&request.model).map_err(model_error)?;
    let kind = original.document.root().name();
    let mut files = match (kind, &request.target) {
        ("fdm_config", ConvertTarget::File { path, .. }) => {
            let path = name_of(path)?;
            vec![loader.convert_aircraft(&request.model, path, form).map_err(model_error)?.0]
        }
        ("fdm_config", ConvertTarget::InPlace) => {
            return Err(SessionError::Request(
                "JSBSim could not read its aircraft any more, so it is not converted in place; \
                 name a new file"
                    .into(),
            ));
        }
        ("mujoco", _) if request.keyframe.is_some() => {
            return Err(SessionError::Request(
                "only an aircraft of JSBSim is converted with a keyframe; here all of them stay"
                    .into(),
            ));
        }
        ("mujoco", _) => loader.convert_file(&request.model, form).map_err(model_error)?.0,
        _ => {
            return Err(SessionError::Request(format!(
                "only MuJoCo files have an aerial block and only aircraft of JSBSim can get one, \
                 and this is a <{kind}> file"
            )));
        }
    };
    let read = read.into_files();

    if let ConvertTarget::File { path, .. } = &request.target {
        let [file] = &mut files[..] else {
            let others: Vec<_> = files.iter().map(|file| file.path.as_str()).collect();
            return Err(SessionError::Request(format!(
                "the model has its aerial blocks in several files, which have to change \
                 together: {}; copy the folder of the model and convert the copy in place",
                others.join(", ")
            )));
        };
        if read.iter().any(|file| storage.is_same_file(file, path)) {
            return Err(file_error(path, "this file belongs to the model; convert in place"));
        }
        file.path = name_of(path)?.into();
    }

    let main = &files[0];
    let new = NewFiles {
        new: files.iter().map(|file| (&*file.path, &*file.text)).collect(),
        others: storage,
    };
    let converted = Loader::new().with_files(&new).load_text(&main.text, &main.path);
    let main_path = Path::new(&main.path);
    // Most often a mesh or table that is not beside the new file.
    let converted = converted.map_err(|error| {
        file_error(main_path, format!("the model would not load from there:\n{error}"))
    })?;
    let starts_are_equal = converted.scene.keyframes == original.scene.keyframes;
    if converted.model != original.model || !starts_are_equal {
        return Err(file_error(main_path, "it would be another model there"));
    }

    if request.target == ConvertTarget::InPlace && original.document.to_xml() == main.text {
        // Its indentation should not go away for nothing.
        files.remove(0);
    }
    let is_new = matches!(request.target, ConvertTarget::File { overwrite: false, .. });
    let texts: Vec<_> =
        files.iter().map(|file| (Path::new(&file.path), file.text.as_bytes())).collect();
    write(&texts, is_new, storage)?;
    Ok(ConvertSummary {
        form: request.form,
        written: files.into_iter().map(|file| file.path.into()).collect(),
        warnings: problems(&original.warnings),
    })
}

fn problems(report: &Report) -> Vec<Problem> {
    report.messages().iter().map(Problem::from).collect()
}

fn name_of(path: &Path) -> Result<&str, SessionError> {
    path.to_str().ok_or_else(|| file_error(path, "the path is not valid Unicode"))
}

fn file_error(path: &Path, problem: impl Into<String>) -> SessionError {
    SessionError::File { path: path.to_owned(), problem: problem.into() }
}

/// Writes the text of a model into a file, completely or not at all. The model is not checked.
///
/// # Errors
///
/// When the file exists and may not be replaced, is protected, or cannot be written.
pub fn write_model_with(
    path: &Path,
    text: &str,
    overwrite: bool,
    storage: &dyn Storage,
) -> Result<(), SessionError> {
    name_of(path)?;
    write(&[(path, text.as_bytes())], !overwrite, storage)
}

/// The files as they will be with the new ones.
struct NewFiles<'f> {
    new: BTreeMap<&'f str, &'f str>,
    others: &'f dyn Files,
}

impl Files for NewFiles<'_> {
    fn read(&self, path: &str) -> io::Result<Vec<u8>> {
        let new = self.new.get(path).map(|text| text.as_bytes().to_vec());
        new.map_or_else(|| self.others.read(path), Ok)
    }

    fn exists(&self, path: &str) -> bool {
        self.new.contains_key(path) || self.others.exists(path)
    }

    fn refusal(&self, path: &str) -> Option<String> {
        self.others.refusal(path)
    }

    fn reserve(&self, bytes: u64) -> io::Result<()> {
        self.others.reserve(bytes)
    }
}

/// Writes all files beside their places first. So a full disk, or the end of this
/// program, damages none of them.
pub(crate) fn write(
    files: &[(&Path, &[u8])],
    is_new: bool,
    storage: &dyn Storage,
) -> Result<(), SessionError> {
    for (path, _) in files.iter().filter(|_| !is_new) {
        // It could still be exchanged for another one, which nobody expects.
        if storage.permissions(path).is_ok_and(|rights| rights.readonly()) {
            return Err(file_error(path, "this file is protected from writing"));
        }
    }
    let mut ready = Vec::new();
    let result = files.iter().try_for_each(|&(path, content)| {
        let failed = |error: io::Error| match error.kind() {
            ErrorKind::AlreadyExists => {
                file_error(path, "this file exists already, and may not be replaced")
            }
            _ => file_error(path, error.to_string()),
        };
        if is_new {
            // This refuses an existing file, also one that appeared just now.
            let mut new = storage.open(path, Access::New);
            let written = new.as_mut().map(|new| new.write_all(content));
            return match written {
                Ok(Ok(())) => Ok(()),
                Ok(Err(error)) => {
                    drop(new);
                    // Half a file is worse than none.
                    let _ = storage.remove(path);
                    Err(failed(error))
                }
                Err(_) => new.map(drop).map_err(failed),
            };
        }
        // A link stays a link, and what it leads to is replaced.
        let place = storage.real_path(path).unwrap_or_else(|_| path.to_owned());
        let (beside, mut new) = beside(&place, storage).map_err(failed)?;
        ready.push((beside, place.clone()));
        new.write_all(content).map_err(failed)?;
        if let Ok(old) = storage.permissions(&place) {
            new.set_permissions(old).map_err(failed)?;
        }
        Ok(())
    });
    let result = result.and_then(|()| {
        ready.iter().try_for_each(|(beside, place)| {
            storage.rename(beside, place).map_err(|error| file_error(place, error.to_string()))
        })
    });
    if result.is_err() {
        for (beside, _) in &ready {
            // Those that have their name already are no longer there.
            let _ = storage.remove(beside);
        }
    }
    result
}

/// A new file beside another one. Its name is free also if this program converts the same
/// model twice at once, or an earlier one was killed.
fn beside(place: &Path, storage: &dyn Storage) -> io::Result<(PathBuf, File)> {
    let mut number = 0;
    loop {
        let mut name = place.file_name().unwrap_or_default().to_owned();
        name.push(format!(".{}-{number}.new", std::process::id()));
        let path = place.with_file_name(name);
        match storage.open(&path, Access::New) {
            Err(error) if error.kind() == ErrorKind::AlreadyExists && number < 1000 => number += 1,
            result => return result.map(|file| (path, file)),
        }
    }
}
