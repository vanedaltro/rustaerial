//! The program `rustaerial`. It reads arguments, calls one operation of the session
//! layer, and prints what that says.

mod analysis;
mod arguments;
mod commands;
mod mcp;
mod text;
mod tui;

use std::io::{self, ErrorKind, Write};
use std::process::ExitCode;

use arguments::{Arguments, Command};
use clap::Parser;
use commands::Answer;
use rustaerial_session::{Problem, SessionError};
use serde::Serialize;

/// Why the program ends. `arguments::EXIT_CODES` explains them to users.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum End {
    /// Everything is as it was asked for.
    Success = 0,
    /// Most often a file that exists or cannot be written.
    Other = 1,
    /// What was typed makes no sense. `clap` uses the same number.
    Usage = 2,
    /// The model cannot be used.
    Model = 3,
    /// At least one copy failed.
    Simulation = 4,
}

/// What `--json` prints instead of a result.
#[derive(Serialize)]
struct Failure<'e> {
    error: Details<'e>,
}

#[derive(Serialize)]
struct Details<'e> {
    kind: End,
    message: String,
    /// Mistakes and warnings with their places, if the model is wrong.
    problems: &'e [Problem],
}

fn main() -> ExitCode {
    let arguments = match Arguments::try_parse() {
        Ok(arguments) => arguments,
        Err(error) if error.use_stderr() => {
            // Nobody knows yet whether this was meant as an option, but a script that
            // asked for JSON should get some.
            let is_json = std::env::args_os().any(|argument| argument == "--json");
            return fail(End::Usage, error.to_string().trim_end(), &[], is_json);
        }
        // The help and the version are what was asked for.
        Err(error) => return print(&error.to_string(), End::Success),
    };
    if let Command::Tui(tui) = &arguments.command {
        return tui::run(tui, arguments.json);
    }
    if let Command::Mcp(mcp) = &arguments.command {
        return mcp::run(mcp, arguments.json);
    }
    match commands::execute(&arguments.command) {
        Ok(Answer { end, text, json, warnings }) => {
            for warning in &warnings {
                complain(warning);
            }
            print(&if arguments.json { json } else { text }, end)
        }
        Err(error) => explain(&error, arguments.json),
    }
}

fn explain(error: &SessionError, is_json: bool) -> ExitCode {
    let end = match error {
        SessionError::Model(_) => End::Model,
        SessionError::UnknownValue { .. }
        | SessionError::Value { .. }
        | SessionError::Request(_) => End::Usage,
        SessionError::Recording { .. }
        | SessionError::File { .. }
        | SessionError::Graphics(_)
        | SessionError::Engine(_) => End::Other,
    };
    let (message, problems) = match error {
        // Each says itself that it is an error or a warning, and where.
        SessionError::Model(problems) => (error.to_string(), &problems[..]),
        _ => (format!("error: {error}"), &[][..]),
    };
    fail(end, &message, problems, is_json)
}

fn fail(end: End, message: &str, problems: &[Problem], is_json: bool) -> ExitCode {
    complain(message);
    if !is_json {
        return code(end);
    }
    let message = message.strip_prefix("error: ").unwrap_or(message).to_owned();
    let failure = Failure { error: Details { kind: end, message, problems } };
    match commands::to_json(&failure) {
        Ok(json) => print(&json, end),
        Err(_) => code(End::Other),
    }
}

fn code(end: End) -> ExitCode {
    ExitCode::from(end as u8)
}

/// `println!` would panic if the reader is gone, as in `rustaerial inspect ... | head`.
fn print(text: &str, end: End) -> ExitCode {
    let mut out = io::stdout().lock();
    let written = writeln!(out, "{}", text.trim_end()).and_then(|()| out.flush());
    match written {
        Err(error) if error.kind() != ErrorKind::BrokenPipe => {
            complain(&format!("error: the result cannot be written: {error}"));
            code(End::Other)
        }
        _ => code(end),
    }
}

/// For people. If nobody can read it, there is nobody to tell.
fn complain(text: &str) {
    let _ = writeln!(io::stderr(), "{text}");
}
