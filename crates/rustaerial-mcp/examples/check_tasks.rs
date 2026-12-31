//! Checks the answers to the tasks in `examples/assistant-tasks`, where they are explained:
//!
//! ```sh
//! cargo run -p rustaerial-mcp --example check_tasks -- WORK [TASK...]
//! ```
//!
//! `WORK` is a copy of the folder `tasks` in which somebody has worked.

#[path = "../tests/tasks/check.rs"]
mod check;

use std::path::PathBuf;
use std::process::ExitCode;

fn main() -> ExitCode {
    let mut arguments = std::env::args().skip(1);
    let Some(work) = arguments.next().map(PathBuf::from) else {
        eprintln!("usage: check_tasks WORK [TASK...]");
        return ExitCode::from(2);
    };
    let chosen: Vec<_> = arguments.collect();
    let names = if chosen.is_empty() { check::names() } else { chosen };
    let mut solved = 0;
    for name in &names {
        match check::check(name, &work.join(name)) {
            Ok(()) => {
                solved += 1;
                println!("{name}: solved");
            }
            Err(problem) => println!("{name}: not solved: {problem}"),
        }
    }
    println!("{solved} of {} are solved.", names.len());
    if solved == names.len() { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}
