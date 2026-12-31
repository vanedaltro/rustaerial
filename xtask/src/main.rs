//! Development checks. Run `cargo xtask check` before opening a pull request;
//! continuous integration runs the same command.

mod checks;
mod runner;

use std::io::{self, Write};
use std::path::Path;
use std::process::ExitCode;

use checks::CHECKS;

fn main() -> ExitCode {
    // Paths in the checks begin at the root of the repository.
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    if let Err(error) = std::env::set_current_dir(&root) {
        eprintln!("error: {}: {error}", root.display());
        return ExitCode::FAILURE;
    }
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let names: Vec<&str> = arguments.iter().map(String::as_str).collect();
    let result = match names.as_slice() {
        [] => list(&mut io::stdout()).map(|()| true),
        ["check"] => runner::run_all(CHECKS, &mut io::stdout()),
        [name] if let Some(check) = CHECKS.iter().find(|check| check.name == *name) => {
            runner::run_one(check, &mut io::stdout())
        }
        _ => {
            eprintln!("error: unknown command: {}\n", names.join(" "));
            list(&mut io::stderr()).map(|()| false)
        }
    };
    match result {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(error) => {
            eprintln!("error: cannot write the output: {error}");
            ExitCode::FAILURE
        }
    }
}

fn list(out: &mut impl Write) -> io::Result<()> {
    writeln!(out, "usage: cargo xtask <command>\n\n  {:<14} every check below", "check")?;
    for check in CHECKS {
        writeln!(out, "  {:<14} {}", check.name, check.summary)?;
    }
    Ok(())
}
