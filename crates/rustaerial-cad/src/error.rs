use std::error::Error;
use std::fmt;

/// Why a file cannot be used, or what has to be decided first.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct CadError {
    /// The file, or empty if it is about none.
    pub file: String,
    /// The path of the part in the file, if it is about one.
    pub part: Option<String>,
    /// What is wrong.
    pub problem: String,
    /// What to do about it.
    pub help: Option<String>,
}

impl CadError {
    pub(crate) fn new(file: &str, problem: impl Into<String>) -> Self {
        Self { file: file.to_owned(), problem: problem.into(), ..Self::default() }
    }

    pub(crate) fn part(self, path: &str) -> Self {
        Self { part: Some(path.to_owned()), ..self }
    }

    pub(crate) fn help(self, help: impl Into<String>) -> Self {
        Self { help: Some(help.into()), ..self }
    }
}

impl fmt::Display for CadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if !self.file.is_empty() {
            write!(f, "{}: ", self.file)?;
        }
        if let Some(part) = &self.part {
            write!(f, "part '{part}': ")?;
        }
        f.write_str(&self.problem)?;
        match &self.help {
            Some(help) => write!(f, "\n  help: {help}"),
            None => Ok(()),
        }
    }
}

impl Error for CadError {}

/// Something that somebody should know, although the import goes on: what was left out,
/// or assumed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Note {
    /// The path of the part, if it is about one.
    pub part: Option<String>,
    /// What was left out or assumed, and why.
    pub text: String,
}

impl Note {
    pub(crate) fn new(text: impl Into<String>) -> Self {
        Self { part: None, text: text.into() }
    }

    pub(crate) fn of(part: &str, text: impl Into<String>) -> Self {
        Self { part: Some(part.to_owned()), text: text.into() }
    }
}

impl fmt::Display for Note {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.part {
            Some(part) => write!(f, "part '{part}': {}", self.text),
            None => f.write_str(&self.text),
        }
    }
}
