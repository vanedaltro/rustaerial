//! Changes how a model file is written, and not what it means.

use std::collections::BTreeMap;
use std::fs::{self, OpenOptions};
use std::io::{self, ErrorKind, Write};
use std::path::{Path, PathBuf};

use rustaerial::Loader;
use rustaerial::format::{Disk, Files, Form, LoadError, Report, WrittenFile};
use serde::{Deserialize, Serialize};

use crate::session::is_same_file;
use crate::{Problem, SessionError};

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
    /// Where to write it.
    pub target: ConvertTarget,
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
/// # Errors
///
/// [`SessionError::Model`] if the model is wrong, and otherwise what is in the way of the
/// new file.
pub fn convert(request: &ConvertRequest) -> Result<ConvertSummary, SessionError> {
    let model_error = |error: LoadError| SessionError::Model(problems(&error.report));
    let form = match request.form {
        ModelForm::Portable => Form::Portable,
        ModelForm::Plain => Form::Plain,
    };
    let read = crate::session::Remembering::new(&Disk);
    let loader = Loader::new().with_files(&read);
    let original = loader.load_file(&request.model).map_err(model_error)?;
    let kind = original.document.root().name();
    if kind != "mujoco" {
        return Err(SessionError::Request(format!(
            "only MuJoCo files have an aerial block, and this is a <{kind}> file"
        )));
    }
    let (mut files, _) = loader.convert_file(&request.model, form).map_err(model_error)?;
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
        if read.iter().any(|file| is_same_file(file, path)) {
            return Err(file_error(path, "this file belongs to the model; convert in place"));
        }
        let text = path.to_str();
        file.path = text.ok_or_else(|| file_error(path, "the path is not valid Unicode"))?.into();
    }

    let main = &files[0];
    let new = NewFiles(files.iter().map(|file| (&*file.path, &*file.text)).collect());
    let converted = Loader::new().with_files(&new).load_text(&main.text, &main.path);
    let main_path = Path::new(&main.path);
    // Most often a mesh or table that is not beside the new file.
    let converted = converted.map_err(|error| {
        file_error(main_path, format!("the model would not load from there:\n{error}"))
    })?;
    if converted.model != original.model {
        return Err(file_error(main_path, "it would be another model there"));
    }

    if request.target == ConvertTarget::InPlace && original.document.to_xml() == main.text {
        // Its indentation should not go away for nothing.
        files.remove(0);
    }
    let is_new = matches!(request.target, ConvertTarget::File { overwrite: false, .. });
    write(&files, is_new)?;
    Ok(ConvertSummary {
        form: request.form,
        written: files.into_iter().map(|file| file.path.into()).collect(),
        warnings: problems(&original.warnings),
    })
}

fn problems(report: &Report) -> Vec<Problem> {
    report.messages().iter().map(Problem::from).collect()
}

fn file_error(path: &Path, problem: impl Into<String>) -> SessionError {
    SessionError::File { path: path.to_owned(), problem: problem.into() }
}

/// The disk as it will be with these files.
struct NewFiles<'f>(BTreeMap<&'f str, &'f str>);

impl Files for NewFiles<'_> {
    fn read(&self, path: &str) -> io::Result<Vec<u8>> {
        self.0.get(path).map_or_else(|| Disk.read(path), |text| Ok(text.as_bytes().to_vec()))
    }

    fn exists(&self, path: &str) -> bool {
        self.0.contains_key(path) || Disk.exists(path)
    }
}

/// Writes all files beside their places first. So a full disk, or the end of this
/// program, damages none of them.
fn write(files: &[WrittenFile], is_new: bool) -> Result<(), SessionError> {
    let mut ready = Vec::new();
    let result = files.iter().try_for_each(|file| {
        let path = Path::new(&file.path);
        let failed = |error: io::Error| match error.kind() {
            ErrorKind::AlreadyExists => {
                file_error(path, "this file exists already, and may not be replaced")
            }
            _ => file_error(path, error.to_string()),
        };
        if is_new {
            // This refuses an existing file, also one that appeared just now.
            let mut new = OpenOptions::new().write(true).create_new(true).open(path);
            let written = new.as_mut().map(|new| new.write_all(file.text.as_bytes()));
            return match written {
                Ok(Ok(())) => Ok(()),
                Ok(Err(error)) => {
                    drop(new);
                    // Half a model is worse than none.
                    let _ = fs::remove_file(path);
                    Err(failed(error))
                }
                Err(_) => new.map(drop).map_err(failed),
            };
        }
        // A link stays a link, and what it leads to is replaced.
        let place = path.canonicalize().unwrap_or_else(|_| path.to_owned());
        let mut name = place.file_name().unwrap_or_default().to_owned();
        name.push(format!(".{}.new", std::process::id()));
        let beside = place.with_file_name(name);
        ready.push((beside.clone(), place.clone()));
        fs::write(&beside, &file.text).map_err(failed)?;
        if let Ok(old) = fs::metadata(&place) {
            fs::set_permissions(&beside, old.permissions()).map_err(failed)?;
        }
        Ok(())
    });
    let result = result.and_then(|()| {
        ready.iter().try_for_each(|(beside, place)| {
            fs::rename(beside, place).map_err(|error| file_error(place, error.to_string()))
        })
    });
    if result.is_err() {
        for (beside, _) in &ready {
            // Those that have their name already are no longer there.
            let _ = fs::remove_file(beside);
        }
    }
    result
}
