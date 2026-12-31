use std::error::Error;
use std::fmt::{self, Display, Formatter};
use std::path::PathBuf;

use rustaerial::format::{Message, Severity};
use rustaerial::sim::SimulationError;
use serde::Serialize;

/// A mistake or warning in a model file.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Problem {
    /// Whether the model cannot be used. Otherwise something in the file has no
    /// effect.
    pub is_error: bool,
    /// The path of the file, empty for a text without one.
    pub file: String,
    /// The line, from 1, or 0 if it is about the whole file.
    pub line: u32,
    /// The character in the line, from 1, or 0.
    pub column: u32,
    /// The name of the element, empty if it is about none.
    pub element: String,
    /// What is wrong.
    pub message: String,
    /// What was probably meant instead.
    pub suggestion: Option<String>,
    /// All of it in one line for people.
    pub text: String,
}

impl From<&Message> for Problem {
    fn from(message: &Message) -> Self {
        Self {
            is_error: message.severity == Severity::Error,
            file: message.place.file.to_string(),
            line: message.place.line,
            column: message.place.column,
            element: message.element.clone(),
            message: message.text.clone(),
            suggestion: message.suggestion.clone(),
            text: message.to_string(),
        }
    }
}

impl Display for Problem {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.write_str(&self.text)
    }
}

/// An operation that was not possible. The session is then as it was before, except
/// for a run that a recording stopped.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SessionError {
    /// The model file is wrong. Has all mistakes, and the warnings found on the way.
    Model(Vec<Problem>),
    /// There is no such value.
    UnknownValue {
        /// What was asked for.
        path: String,
        /// A value with a similar path.
        suggestion: Option<String>,
    },
    /// A value cannot be read or changed like this.
    Value {
        /// The path of the value.
        path: String,
        /// What is wrong.
        problem: String,
    },
    /// Something else that was asked for makes no sense.
    Request(String),
    /// A recording cannot be written.
    Recording {
        /// Its file.
        path: PathBuf,
        /// What is wrong.
        problem: String,
    },
    /// A new model or picture cannot be written.
    File {
        /// Its file.
        path: PathBuf,
        /// What is wrong.
        problem: String,
    },
    /// This machine cannot draw a picture.
    Graphics(String),
    /// The simulation cannot be made or continued, for example because there is no
    /// memory.
    Engine(String),
}

impl SessionError {
    pub(crate) fn value(path: &str, problem: impl Into<String>) -> Self {
        Self::Value { path: path.to_owned(), problem: problem.into() }
    }
}

impl Display for SessionError {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::Model(problems) => {
                for (index, problem) in problems.iter().enumerate() {
                    write!(f, "{}{problem}", if index == 0 { "" } else { "\n" })?;
                }
                Ok(())
            }
            Self::UnknownValue { path, suggestion } => {
                write!(f, "there is no value '{path}'")?;
                match suggestion {
                    Some(suggestion) => write!(f, "; did you mean '{suggestion}'?"),
                    None => Ok(()),
                }
            }
            Self::Value { path, problem } => write!(f, "{path}: {problem}"),
            Self::Request(problem) | Self::Graphics(problem) | Self::Engine(problem) => {
                f.write_str(problem)
            }
            Self::Recording { path, problem } | Self::File { path, problem } => {
                write!(f, "{}: {problem}", path.display())
            }
        }
    }
}

impl Error for SessionError {}

impl From<SimulationError> for SessionError {
    fn from(error: SimulationError) -> Self {
        Self::Engine(error.to_string())
    }
}
